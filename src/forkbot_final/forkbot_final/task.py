"""FSM movil, seguimiento de ruta y registro de resultados reales de simulacion."""
import json
import os
import math
import time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Odometry, Path as NavPath
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray
from ros_gz_interfaces.msg import Contacts
from .planner import plan, distance, ARRIVAL

COLORS={'red':(1.,0.,0.),'green':(0.,1.,0.),'blue':(0.,0.,1.)}

class Task(Node):
    def __init__(self):
        super().__init__('forkbot_task')
        self.pose=None; self.pose_wall=0.; self.detection=None; self.detect_wall=0.; self.frames=0
        self.state='INICIO'; self.state_since=time.monotonic(); self.history=['INICIO']; self.items=[]; self.results=[]
        self.target=None; self.path=[]; self.idx=0; self.retries=0; self.replans=0; self.collisions=0; self.last_contact=-100.; self.last_pose=None; self.length=0.; self.total_length=0.; self.start_time=0.; self.progress_time=0.; self.progress_pos=None; self.finished=False; self.reason=''; self.last_detection_frame=-1
        self.cmd=self.create_publisher(Twist,'/cmd_vel',10); self.state_pub=self.create_publisher(String,'/forkbot/state',10); self.path_pub=self.create_publisher(NavPath,'/forkbot/path',10); self.mark_pub=self.create_publisher(MarkerArray,'/forkbot/markers',10); self.metric_pub=self.create_publisher(String,'/forkbot/metrics',10)
        self.create_subscription(Odometry,'/odom',self.odom,qos_profile_sensor_data); self.create_subscription(String,'/forkbot/detections',self.detect,10)
        for name in ('obstacle','red','green','blue'):
            self.create_subscription(Contacts,'/contacts/'+name,self.contact,qos_profile_sensor_data)
        self.create_timer(.10,self.tick)
        self.get_logger().info('FSM INICIO: esperando sensores y posicion')

    def odom(self,msg):
        p=msg.pose.pose.position; q=msg.pose.pose.orientation
        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        new=(p.x,p.y)
        if self.last_pose is not None and self.state=='NAVEGAR':
            d=distance(new,self.last_pose)
            if d<.4: self.length+=d; self.total_length+=d
        self.last_pose=new; self.pose=(p.x,p.y,yaw); self.pose_wall=time.monotonic()

    def detect(self,msg):
        try:
            d=json.loads(msg.data); self.detection=d; self.detect_wall=time.monotonic()
        except (ValueError,TypeError): return

    def contact(self,msg):
        if not msg.contacts or self.finished: return
        # Un episodio nuevo por pausa de al menos 0.7 s entre contactos.
        now=time.monotonic()
        if now-self.last_contact>.7:
            self.collisions+=1; self.get_logger().warning('Contacto fisico detectado')
        self.last_contact=now

    def command(self,v=0.,w=0.):
        m=Twist(); m.linear.x=float(v); m.angular.z=float(w); self.cmd.publish(m)

    def change(self,state,reason=''):
        self.command(); self.state=state; self.state_since=time.monotonic(); self.history.append(state); self.reason=reason
        self.get_logger().info(f'FSM {state}: {reason}')

    def publish(self):
        s=String(); s.data=self.state; self.state_pub.publish(s)
        stamp=self.get_clock().now().to_msg(); path=NavPath(); path.header.frame_id='world'; path.header.stamp=stamp
        for x,y in self.path:
            p=PoseStamped(); p.header=path.header; p.pose.position.x=x; p.pose.position.y=y; p.pose.orientation.w=1.; path.poses.append(p)
        self.path_pub.publish(path)
        marks=MarkerArray()
        for i,obj in enumerate(self.items):
            m=Marker(); m.header=path.header; m.ns='detections'; m.id=i; m.type=Marker.SPHERE; m.action=Marker.ADD; m.pose.position.x=obj['x']; m.pose.position.y=obj['y']; m.pose.position.z=.45; m.pose.orientation.w=1.; m.scale.x=m.scale.y=m.scale.z=.3
            m.color.r,m.color.g,m.color.b=COLORS.get(obj['class'],(1.,1.,1.)); m.color.a=.45 if obj.get('done') else .95; marks.markers.append(m)
        m=Marker(); m.header=path.header; m.ns='fsm'; m.id=0; m.type=Marker.TEXT_VIEW_FACING; m.action=Marker.ADD; m.pose.orientation.w=1.; m.pose.position.z=1.25; m.scale.z=.25; m.color.r=m.color.g=m.color.b=m.color.a=1.; m.text=self.state + (' '+self.target['class'] if self.target else '')
        if self.pose: m.pose.position.x=self.pose[0]; m.pose.position.y=self.pose[1]
        marks.markers.append(m); self.mark_pub.publish(marks)

    def result(self,success,reason):
        if self.target is None: return
        d=distance(self.pose,self.xy(self.target)) if self.pose else None
        self.results.append({'class':self.target['class'],'detected_position_m':self.xy(self.target),'success':success,'distance_final_m':d,'time_sim_s':round((self.get_clock().now().nanoseconds-self.start_time)/1e9,3),'path_length_m':self.length,'replans':self.retries,'reason':reason})
        self.target['done']=True; self.target=None; self.path=[]

    @staticmethod
    def xy(obj): return (obj['x'],obj['y'])

    # Guardar los resultados experimentales de la mision.
    def finish(self):
        if not self.finished:
            data={'expected_objects':3,'detected_objects':len(self.items),'successes':sum(x['success'] for x in self.results),'arrival_rate':sum(x['success'] for x in self.results)/3,'total_path_m':self.total_length,'collision_episodes':self.collisions,'replans':self.replans,'state_history':self.history,'objects':self.results,'termination_reason':self.reason}
            out=Path(os.environ.get('FORKBOT_RESULTS_DIR',str(Path.home()/'forkbot_results'))); out.mkdir(parents=True,exist_ok=True); (out/'run.json').write_text(json.dumps(data,indent=2),encoding='utf8')
            self.summary=json.dumps(data); self.finished=True; self.get_logger().info('METRICAS: '+self.summary)
        m=String(); m.data=self.summary; self.metric_pub.publish(m); self.command()

    # Gestionar los estados y transiciones de la navegacion.
    def tick(self):
        self.publish(); now=time.monotonic(); elapsed=now-self.state_since
        if self.state=='FIN': self.finish(); return
        if self.state=='INICIO':
            self.command()
            if self.pose and self.detection and now-self.pose_wall<2 and now-self.detect_wall<3: self.change('DETECTAR')
            elif elapsed>90: self.change('FIN','Sensores no disponibles'); return
        elif self.state=='DETECTAR':
            if not self.items:
                if self.detection and now-self.detect_wall<3:
                    items=self.detection.get('ai',[]); frame=self.detection.get('frame',-1)
                    if frame!=self.last_detection_frame:
                        self.last_detection_frame=frame
                        valid=len(items)==3 and all(distance(self.xy(a),self.xy(b))>.5 for i,a in enumerate(items) for b in items[i+1:])
                        self.frames=self.frames+1 if valid else 0
                        if self.frames>=3: self.items=[dict(a,done=False) for a in items]
                if not self.items:
                    if elapsed>45: self.change('RECUPERACION','No se obtuvieron tres detecciones estables')
                    return
            pending=[o for o in self.items if not o['done']]
            if not pending: self.change('FIN','Objetos procesados'); return
            self.target=min(pending,key=lambda a:distance(self.pose,self.xy(a))); self.length=0.; self.retries=0; self.start_time=self.get_clock().now().nanoseconds; self.change('PLANIFICAR')
        elif self.state=='PLANIFICAR':
            if not self.pose or now-self.pose_wall>2: self.change('RECUPERACION','Odometria ausente'); return
            self.path=plan(self.pose[:2],self.xy(self.target),[self.xy(a) for a in self.items]); self.idx=1
            if not self.path: self.change('RECUPERACION','A* sin ruta segura'); return
            self.progress_pos=self.pose[:2]; self.progress_time=now; self.change('NAVEGAR')
        elif self.state=='NAVEGAR':
            if not self.pose or now-self.pose_wall>2: self.change('RECUPERACION','Odometria perdida'); return
            if now-self.last_contact<.5: self.change('RECUPERACION','Contacto fisico'); return
            if self.idx>=len(self.path): self.change('LLEGADA'); return
            if elapsed>140: self.change('RECUPERACION','Tiempo de ruta agotado'); return
            x,y,yaw=self.pose; p=self.path[self.idx]; d=distance((x,y),p)
            if d<.10:
                self.command(); self.idx+=1; self.progress_time=now; self.progress_pos=(x,y); return
            if distance((x,y),self.progress_pos)>.10: self.progress_pos=(x,y); self.progress_time=now
            err=math.atan2(math.sin(math.atan2(p[1]-y,p[0]-x)-yaw),math.cos(math.atan2(p[1]-y,p[0]-x)-yaw))
            if now-self.progress_time>22: self.change('RECUPERACION','Sin progreso'); return
            w=max(-.75,min(.75,1.7*err)); v=0. if abs(err)>.25 else min(.30,max(.05,.8*d))*math.cos(err)
            self.command(v,w)
        elif self.state=='LLEGADA':
            if distance(self.pose,self.xy(self.target))<=ARRIVAL:
                self.result(True,'Radio de llegada satisfecho'); self.change('DETECTAR')
            else: self.change('RECUPERACION','Fuera del radio de llegada')
        elif self.state=='RECUPERACION':
            self.command()
            if elapsed<2: return
            if self.target is None:
                if self.retries>=2: self.change('FIN','Deteccion insuficiente'); return
                self.retries+=1; self.replans+=1; self.frames=0; self.change('DETECTAR','Reintento de deteccion'); return
            if self.retries>=2:
                reason=self.reason; self.result(False,reason); self.change('DETECTAR','Objeto descartado tras reintentos'); return
            self.retries+=1; self.replans+=1; self.change('PLANIFICAR','Replanificacion')


def main():
    rclpy.init(); node=Task()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        if rclpy.ok(): node.command()
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
