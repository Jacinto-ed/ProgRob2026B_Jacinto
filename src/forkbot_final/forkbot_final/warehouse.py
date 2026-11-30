"""ForkBot: navegación A* y manipulación física autónoma.
No set_pose, teleportation, fake contacts or virtual attachment is used.
Gazebo model poses are used explicitly as simulator instrumentation for docking checks.
"""
import json
import math
import os
import re
import subprocess
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Odometry, Path as NavPath
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String
from visualization_msgs.msg import Marker, MarkerArray
from ros_gz_interfaces.msg import Contacts
from .warehouse_layout import (COLORS, ZONES, OBSTACLES, DOCK_OFFSET, FORK_ROOT, FORK_TIP, LIFT_TARGET, ARRIVAL, EMPTY_RADIUS, LOADED_RADIUS)
from .warehouse_planner import Grid, rectangles, choose_pick, choose_drop, shift, length


def angle(x):
    return math.atan2(math.sin(x), math.cos(x))


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def distance(a, b):
    return math.hypot(a[0]-b[0], a[1]-b[1])


def line_errors(x, y, target, heading, reverse=False):
    """Projection in travel frame; heading is physical orientation of vehicle."""
    a = heading + (math.pi if reverse else 0.)
    dx, dy = target[0]-x, target[1]-y
    return dx*math.cos(a)+dy*math.sin(a), -dx*math.sin(a)+dy*math.cos(a)


class DockAlignmentError(RuntimeError):
    """Geometric alignment error, recoverable before lifting only."""


def dock_geometry(pose, center, heading):
    """Clearance at fork root and tip in the pallet reference frame (metres)."""
    along, cross = line_errors(*pose[:2], center, heading)
    yaw = angle(pose[2]-heading)
    # Forks extend from x=.185 to .545 in the base frame; both have y=+/- .115.
    # Worst lateral error of the four longitudinal ends, including fork width rotation.
    lateral = -cross
    envelope = max(abs(lateral + x*math.sin(yaw) + side*.115*(math.cos(yaw)-1.))
                   for x in (FORK_ROOT,FORK_TIP) for side in (-1.,1.))
    return along, cross, yaw, envelope


def parse_pose(output):
    match = re.search(r'Pose\s*\[\s*XYZ.*?\n\s*\[([^\]]+)\]\s*\n\s*\[([^\]]+)\]', output, re.S)
    if not match:
        raise RuntimeError('No se pudo leer la pose de Gazebo')
    values = tuple(float(v) for v in (match[1]+' '+match[2]).split())
    if len(values) != 6 or not all(math.isfinite(v) for v in values):
        raise RuntimeError('Pose de Gazebo invalida')
    return values


class Warehouse(Node):
    def __init__(self):
        super().__init__('forkbot_warehouse')
        self.pose = self.lift = None
        self.motion = (0., 0.)
        self.odom_stamp = None
        self.odom_seq = 0
        self.last_odom = self.last_lift = self.last_detection = 0.
        self.detection = None
        self.cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.elevator = self.create_publisher(Float64, '/forkbot/lift_cmd', 10)
        self.state_pub = self.create_publisher(String, '/forkbot/state', 10)
        self.metrics_pub = self.create_publisher(String, '/forkbot/metrics', 10)
        self.path_pub = self.create_publisher(NavPath, '/forkbot/path', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/forkbot/markers', 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(JointState, '/joint_states', self.on_joint, qos_profile_sensor_data)
        self.create_subscription(String, '/forkbot/detections', self.on_detection, 10)
        for c in ('obstacle','obstacle_2', *COLORS):
            self.create_subscription(Contacts, '/contacts/'+c, lambda m,c=c:self.on_contact(m,c), qos_profile_sensor_data)
        for c in COLORS:
            for part in ('deck','runner_0','runner_1','runner_2'):
                self.create_subscription(Contacts, '/contacts/'+c+'/'+part, lambda m,c=c:self.on_contact(m,c), qos_profile_sensor_data)
        self.state = 'INICIO'
        self.history = ['INICIO']
        self.active = None
        self.contacts = 0
        self.replans = 0
        self.recoveries = 0
        self.plans = []
        self.positions = {}
        self.carrying = False
        self.contact_log = []
        self.arrivals = set()
        self.last_contact = -100.
        self.unexpected_contact = None
        self.path_length = 0.
        self.results = []
        self.items = []
        self.route = []
        self.last_visual = 0.
        self.out = Path(os.environ.get('FORKBOT_RESULTS_DIR', str(Path.home()/'forkbot_results')))
        self.out.mkdir(parents=True, exist_ok=True)
        self.start_sim = self.get_clock().now().nanoseconds
        self.armed = False

    def on_odom(self,m):
        p,q = m.pose.pose.position,m.pose.pose.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        new = (p.x,p.y,yaw)
        stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
        if self.pose is not None:
            d = distance(new,self.pose)
            if d < .4: self.path_length += d
            dt=stamp-self.odom_stamp if self.odom_stamp is not None else 0.
            if .001<dt<2.:
                self.motion=(d/dt, angle(yaw-self.pose[2])/dt)
        self.odom_stamp=stamp
        self.odom_seq+=1
        self.pose = new
        self.last_odom = time.monotonic()

    def on_joint(self,m):
        if 'lift_joint' in m.name:
            i = m.name.index('lift_joint')
            if i < len(m.position):
                self.lift = m.position[i]
                self.last_lift = time.monotonic()

    def on_detection(self,m):
        try:
            self.detection = json.loads(m.data)
            self.last_detection = time.monotonic()
        except (ValueError,TypeError): pass

    def on_contact(self,m,source):
        for c in m.contacts:
            names = (c.collision1.name,c.collision2.name)
            if not any('forkbot::' in n for n in names): continue
            # Physical support of the target is expected only during handling.
            if source == self.active and (self.carrying or self.state in ('INSERTAR','ELEVAR','DEPOSITAR','RETIRAR')):
                # Runner contact during insertion is lateral interference, not load support.
                if self.state != 'INSERTAR' or not any('runner_' in n for n in names):
                    continue
            now = time.monotonic()
            if now-self.last_contact > .7:
                self.contacts += 1
                self.contact_log.append({"source":source,"names":names,"state":self.state,"pose":self.pose})
            self.last_contact = now
            self.unexpected_contact = f'{source}: {names}'

    def command(self,v=0.,w=0.):
        m=Twist(); m.linear.x=float(v); m.angular.z=float(w); self.cmd.publish(m)

    def spin(self,sec=.05):
        end=time.monotonic()+sec
        while rclpy.ok() and time.monotonic()<end:
            rclpy.spin_once(self,timeout_sec=min(.02,max(0.,end-time.monotonic())))
        if time.monotonic()-self.last_visual>.4:
            self.visualize(); self.last_visual=time.monotonic()

    def check(self):
        self.spin()
        now=time.monotonic()
        if self.unexpected_contact: raise RuntimeError('Contacto no previsto: '+self.unexpected_contact)
        if self.pose is None or now-self.last_odom>3: raise RuntimeError('Odometria ausente o detenida')
        if self.lift is None or now-self.last_lift>3: raise RuntimeError('Estado del elevador ausente')
        if not (-4.65<self.pose[0]<4.65 and -3.55<self.pose[1]<3.55):
            raise RuntimeError('Limite operativo del almacen')
        if not rclpy.ok(): raise RuntimeError('ROS detenido')

    def stop(self):
        # Send zero until new odometry actually shows a settled base.
        start=time.monotonic(); stable=0; last=-1
        while rclpy.ok() and time.monotonic()-start<8.:
            self.command(); self.spin(.05)
            seq=self.odom_seq
            if seq != last:
                last=seq
                if abs(self.motion[0])<.012 and abs(self.motion[1])<.025: stable+=1
                else: stable=0
            if stable>=10: return True
        return False

    def change(self,s,reason=''):
        self.state=s; self.history.append(s)
        self.get_logger().info(f'{s} {self.active or ""}: {reason}')
        self.visualize()

    def visualize(self):
        self.state_pub.publish(String(data=self.state))
        path=NavPath(); path.header.frame_id='world'; path.header.stamp=self.get_clock().now().to_msg()
        for x,y in self.route:
            p=PoseStamped(); p.header=path.header; p.pose.position.x=x; p.pose.position.y=y; p.pose.orientation.w=1.; path.poses.append(p)
        self.path_pub.publish(path)
        marks=MarkerArray()
        colors={'blue':(.12,.3,1.),'red':(1.,.12,.12),'green':(.12,1.,.12)}
        for i,(c,(x,y)) in enumerate(ZONES.items()):
            m=Marker(); m.header=path.header; m.ns='zones'; m.id=i; m.type=Marker.CUBE; m.action=Marker.ADD
            m.pose.position.x=x; m.pose.position.y=y; m.pose.position.z=.012; m.pose.orientation.w=1.
            m.scale.x=m.scale.y=.8; m.scale.z=.015; m.color.r,m.color.g,m.color.b=colors[c]; m.color.a=.40; marks.markers.append(m)
        for j,(ox,oy,ow,oh) in enumerate(OBSTACLES):
            m=Marker(); m.header=path.header; m.ns="obstacles"; m.id=j; m.type=Marker.CUBE; m.action=Marker.ADD
            m.pose.position.x=ox; m.pose.position.y=oy; m.pose.position.z=.3; m.pose.orientation.w=1.
            m.scale.x=ow; m.scale.y=oh; m.scale.z=.6; m.color.r=m.color.g=m.color.b=.55; m.color.a=.85; marks.markers.append(m)
        for i,item in enumerate(self.items):
            m=Marker(); m.header=path.header; m.ns='detections'; m.id=i; m.type=Marker.SPHERE; m.action=Marker.ADD
            c=item['class']; deposited=next((a for a in self.results if a['class']==c and a.get('success')),None)
            xy=deposited['final_pose'] if deposited else self.positions.get(c,(item['x'],item['y']))
            if self.carrying and self.active==c and self.pose: xy=shift(self.pose,self.pose[2],DOCK_OFFSET)
            m.pose.position.x,m.pose.position.y=xy[:2]; m.pose.position.z=.55; m.pose.orientation.w=1.
            m.scale.x=m.scale.y=m.scale.z=.23; m.color.r,m.color.g,m.color.b=colors[c]; m.color.a=.8; marks.markers.append(m)
        if self.pose:
            m=Marker(); m.header=path.header; m.ns='fsm'; m.id=0; m.type=Marker.TEXT_VIEW_FACING; m.action=Marker.ADD
            m.pose.position.x,m.pose.position.y=self.pose[:2]; m.pose.position.z=1.2; m.pose.orientation.w=1.
            m.scale.z=.23; m.color.r=m.color.g=m.color.b=m.color.a=1.; m.text=self.state+' '+(self.active or ''); marks.markers.append(m)
        self.marker_pub.publish(marks)

    def measure(self,c):
        # Read-only ground truth. No modification of the simulator state.
        self.stop()
        proc=subprocess.run(['gz','model','-m',c,'--pose'],capture_output=True,text=True,timeout=20)
        if proc.returncode: raise RuntimeError('Gazebo no pudo medir '+c+': '+proc.stderr[-300:])
        p=parse_pose(proc.stdout+'\n'+proc.stderr)
        self.spin(.3)
        self.check()
        return p

    def turn(self,target):
        # Bound total rotation and converge on the shortest angular displacement.
        start=time.monotonic(); stable=0; swept=0.; previous=self.pose[2]
        if not self.stop(): raise RuntimeError('Base no se estabiliza antes del giro')
        previous=self.pose[2]; initial=abs(angle(target-previous))
        while True:
            self.check(); current=self.pose[2]; err=angle(target-current)
            swept+=abs(angle(current-previous)); previous=current
            if swept>initial+1.0: raise RuntimeError(f'Giro excede presupuesto angular: {swept:.2f} rad')
            if abs(err)<.025 and abs(self.motion[1])<.035:
                self.command(); stable+=1
                if stable>=8: break
            else:
                stable=0; self.command(0.,clamp(1.0*err-.45*self.motion[1],-(.14 if self.carrying else .26),(.14 if self.carrying else .26)))
            if time.monotonic()-start>100: raise RuntimeError('Giro sin convergencia')
        if not self.stop(): raise RuntimeError('Base no se estabiliza despues del giro')
        if abs(angle(target-self.pose[2]))>.045: raise RuntimeError('Giro no converge tras frenar')

    def line(self,target,heading=0.,reverse=False,speed=.25,lat_tol=.045,dock=False):
        """Track a line with gradual cross-track feedback, no in-place turns near a load."""
        self.route=[self.pose[:2],target]; start=time.monotonic(); progress=start
        best=float('inf'); sign=-1. if reverse else 1.
        while True:
            self.check(); x,y,yaw=self.pose
            guard=Grid(self.map(self.active), (LOADED_RADIUS if self.carrying else EMPTY_RADIUS)-.12)
            if not guard.free((x,y)): raise RuntimeError("Huella fuera del corredor seguro en maniobra")
            along,cross=line_errors(x,y,target,heading,reverse)
            if along<=.009:
                self.stop(); along,cross=line_errors(*self.pose[:2],target,heading,reverse)
                if abs(along)>.045 or abs(cross)>lat_tol: raise RuntimeError(f'Error final de linea: longitudinal={along:.3f}, lateral={cross:.3f}')
                if dock and abs(angle(self.pose[2]-heading))>.065: raise RuntimeError('Angulo final de insercion fuera de tolerancia')
                return
            if abs(cross)>.40: raise RuntimeError(f'Desviacion de carril {cross:.3f} m')
            if dock and (abs(cross)>.035 or abs(angle(yaw-heading))>.12):
                raise RuntimeError('Alineacion insegura durante insercion')
            if along<best-.012: best=along; progress=time.monotonic()
            if time.monotonic()-progress>22 or time.monotonic()-start>360: raise RuntimeError('Linea sin progreso')
            look=.45 if dock else .50
            bias=clamp(math.atan2(cross,look),-.15,.15)
            err=angle(heading+bias-yaw)
            if abs(err)>.70: raise RuntimeError('Orientacion incorrecta en carril')
            v=min(speed,max(.015,along*.7))*max(.25,math.cos(err))
            w=clamp(1.1*err-.40*self.motion[1],-.12 if dock else -.22,.12 if dock else .22)
            self.command(sign*v,w)

    # Corregir la alineacion de las horquillas con la tarima.
    def dock_track(self, center, heading, offset, inserting=False):
        """Axis tracking: bounded yaw, no bearing-to-goal rotation near pallet."""
        self.route=[self.pose[:2],shift(center,heading,-offset)]
        start=time.monotonic(); progress=start; best=float('inf')
        guard=Grid(self.map(self.active),EMPTY_RADIUS-.12)
        while True:
            self.check()
            d,cross,yaw,envelope=dock_geometry(self.pose,center,heading)
            remaining=d-offset
            if inserting and (envelope>.055 or abs(yaw)>.10):
                raise DockAlignmentError(f'Inserción fuera de holgura: d={d:.4f}, lateral={cross:.4f}, yaw={yaw:.4f}, envolvente={envelope:.4f}')
            if remaining<=.008:
                self.stop()
                d,cross,yaw,envelope=dock_geometry(self.pose,center,heading)
                self.get_logger().info(f'Acople: distancia={d:.4f}, lateral={cross:.4f}, yaw={yaw:.4f}, envolvente={envelope:.4f}')
                # Entry is not a point to hit at any cost; use the actual fork envelope.
                if abs(d-offset)>.027 or abs(cross)>(.036 if inserting else .038) or (inserting and (abs(yaw)>.075 or envelope>.050)) or (not inserting and abs(yaw)>.23):
                    raise DockAlignmentError(f'Pose final fuera de tolerancia: distancia={d:.4f}, lateral={cross:.4f}, yaw={yaw:.4f}, envolvente={envelope:.4f}')
                return
            if abs(cross)>.30 or abs(yaw)>.75:
                raise DockAlignmentError(f'Eje fuera de tolerancia: d={d:.3f}, lateral={cross:.3f}, yaw={yaw:.3f}')
            if not guard.free(self.pose[:2]): raise RuntimeError('Corredor de acople ocupado')
            if remaining<best-.004: best=remaining; progress=time.monotonic()
            if time.monotonic()-progress>35 or time.monotonic()-start>300:
                raise DockAlignmentError('Acople sin progreso')
            # Desired heading depends on cross-track error, not on the angle to
            # the vanishing goal point. Slow the translation during yaw correction.
            look=.33 if not inserting else .48
            desired=clamp(math.atan2(cross,look),-.23 if not inserting else -.06,.23 if not inserting else .06)
            error=angle(desired-yaw)
            w=clamp(1.1*error-.45*self.motion[1],-.14 if not inserting else -.065,.14 if not inserting else .065)
            speed=.065 if not inserting else .035
            v=min(speed,max(.009,remaining*.5))*max(.12,1.-3.*abs(error))
            self.command(v,w)

    def back_to_staging(self, center, heading, offset=1.65):
        """Reverse along the pallet axis. Never call A* or spin in a retry."""
        start=time.monotonic(); best=float('inf'); progress=start
        guard=Grid(self.map(self.active),EMPTY_RADIUS-.12)
        self.route=[self.pose[:2],shift(center,heading,-offset)]
        while True:
            self.check(); d,cross,yaw,envelope=dock_geometry(self.pose,center,heading)
            remaining=offset-d
            if remaining<=.015:
                self.stop(); return
            if abs(cross)>.28 or abs(yaw)>.38 or not guard.free(self.pose[:2]):
                raise RuntimeError('Retirada de acople fuera del corredor')
            if d<1.03 and envelope>.060: raise RuntimeError('No es seguro retirar las horquillas')
            if remaining<best-.004: best=remaining; progress=time.monotonic()
            if time.monotonic()-progress>35 or time.monotonic()-start>240: raise RuntimeError('Retirada sin progreso')
            # Reverse motion reverses the cross-track steering sign.
            # In the engaged region keep the original heading, then center the base.
            desired=0. if d<1.07 else clamp(-math.atan2(cross,.30),-.20,.20)
            error=angle(desired-yaw)
            self.command(-min(.055,max(.010,remaining*.6)),clamp(1.1*error-.45*self.motion[1],-.13,.13))

    def dock(self,center,heading,result,stage_offset=1.65):
        """A single initial orientation; at most two straight-back retries."""
        stage=shift(center,heading,-stage_offset)
        if not Grid(self.map(self.active),EMPTY_RADIUS-.08).line(stage,shift(center,heading,-DOCK_OFFSET)):
            raise RuntimeError('Acoplamiento intercepta otro obstáculo')
        self.change('ALINEAR',f'eje de tarima {heading:.3f} rad')
        # Already reached the A* staging point in deliver(). No second point-goal.
        self.turn(heading)
        for attempt in range(3):
            self.change('ALINEAR',f'intento {attempt+1}/3, sin giro de retorno')
            try:
                self.dock_track(center,heading,1.12)
                # At this distance the fork tips are still more than .30 m from the pallet.
                # Finish the small angular correction while stationary, before inserting.
                self.turn(heading)
                d,cross,yaw,envelope=dock_geometry(self.pose,center,heading)
                if abs(cross)>.038 or abs(yaw)>.045 or envelope>.050:
                    raise DockAlignmentError(f'Preinsercion no alineada: lateral={cross:.4f}, yaw={yaw:.4f}')
                result['dock_entry']={'attempt':attempt+1,'distance':d,'cross':cross,'yaw':yaw,'fork_envelope':envelope}
                error=distance(self.pose,center); result['distance_final_m']=error
                if error>ARRIVAL: raise DockAlignmentError('Fuera de radio de llegada')
                self.arrivals.add(self.active); result['arrival_success']=True
                self.change('LLEGADA',f'{error:.3f} m')
                self.change('INSERTAR')
                self.dock_track(center,heading,DOCK_OFFSET,inserting=True)
                d,cross,yaw,envelope=dock_geometry(self.pose,center,heading)
                result['dock_final']={'attempt':attempt+1,'distance':d,'cross':cross,'yaw':yaw,'fork_envelope':envelope}
                return
            except DockAlignmentError as exc:
                self.stop()
                d,cross,yaw,envelope=dock_geometry(self.pose,center,heading)
                result.setdefault('dock_attempts',[]).append({'attempt':attempt+1,'reason':str(exc),'distance':d,'cross':cross,'yaw':yaw,'fork_envelope':envelope})
                self.change('RECUPERACION',str(exc)); self.recoveries+=1
                measured=self.measure(self.active)
                if distance(measured,center)>.025 or abs(measured[2]-center[2])>.025 or abs(angle(measured[5]-center[5]))>.05:
                    raise RuntimeError('Tarima se movió durante acople; parada segura') from exc
                if attempt==2: raise RuntimeError('Tres acoples sin convergencia; no se repiten giros') from exc
                self.change('RETIRAR','Retroceso en eje, sin giro completo')
                self.back_to_staging(center,heading,stage_offset)
                measured=self.measure(self.active)
                if distance(measured,center)>.025 or abs(measured[2]-center[2])>.025 or abs(angle(measured[5]-center[5]))>.05:
                    raise RuntimeError('Tarima se movió durante retirada; parada segura')
                self.replans+=1

    # Controlar la altura de la articulacion prismatica.
    def set_lift(self,height):
        self.stop(); start=time.monotonic(); stable=None
        while True:
            self.check(); self.elevator.publish(Float64(data=float(height)))
            if abs(self.lift-height)<.025:
                if stable is None: stable=time.monotonic()
                if time.monotonic()-stable>2.: break
            else: stable=None
            if time.monotonic()-start>65: raise RuntimeError(f'Elevador no alcanza {height:.2f}; medido {self.lift:.3f}')
        self.stop()

    def detect(self, pending):
        """Three consistent camera frames; no station coordinate is used as a target."""
        self.change('DETECTAR'); start=time.monotonic(); frames=0; previous=None; prior={}
        while time.monotonic()-start<65:
            self.check()
            d=self.detection or {}; frame=d.get('frame')
            if frame is None or frame==previous or time.monotonic()-self.last_detection>3: continue
            previous=frame; items=d.get('ai',[])
            by={}
            for a in items:
                c=a.get('class')
                if c in pending and float(a.get('confidence',0))>=.5:
                    xy=(float(a['x']),float(a['y']))
                    if all(math.isfinite(v) for v in xy): by.setdefault(c,[]).append(xy)
            valid=all(len(by.get(c,[]))==1 for c in pending)
            current={c:by[c][0] for c in pending} if valid else {}
            valid=valid and all(distance(a,b)>.55 for i,a in enumerate(current.values()) for b in list(current.values())[i+1:])
            if valid:
                frames=frames+1 if all(c in prior and distance(p,prior[c])<.14 for c,p in current.items()) else 1
                prior=current
                if frames>=3:
                    for c,p in current.items(): self.positions[c]=p
                    for a in items:
                        if a.get('class') in pending:
                            existing=next((i for i in self.items if i['class']==a['class']),None)
                            if existing is None: self.items.append(dict(a))
                            else: existing.update(a)
                    return
            else: frames=0; prior={}
        raise RuntimeError('No se obtuvieron detecciones IA consistentes: '+str(sorted(pending)))

    def map(self,exclude=None):
        return rectangles(OBSTACLES,self.positions,exclude)

    def follow_point(self,target,grid,reverse=False):
        """Control cerrado sobre odometría. El sentido de marcha no altera el objetivo."""
        start=time.monotonic(); progress=start; best=float('inf')
        # Stop before turning and use feedback to absorb the lateral skid-steer displacement.
        self.stop()
        x,y,yaw=self.pose
        if distance(self.pose,target)<.085: return
        initial_heading=math.atan2(target[1]-y,target[0]-x)
        self.turn(angle(initial_heading+(math.pi if reverse else 0)))
        # Near the endpoint, stop/replan rather than chase a point behind the base.
        previous=self.pose[2]; swept=0.
        while True:
            self.check(); x,y,yaw=self.pose; d=distance(self.pose,target)
            if d<.085:
                self.stop()
                if distance(self.pose,target)<.12: return
            swept+=abs(angle(yaw-previous)); previous=yaw
            if swept>math.pi: raise RuntimeError('Seguimiento de punto excede presupuesto angular')
            passed=(target[0]-x)*math.cos(initial_heading)+(target[1]-y)*math.sin(initial_heading)<0.
            if passed and d<.20:
                self.stop()
                if distance(self.pose,target)<.12: return
                raise RuntimeError('Punto A* sobrepasado; recalcular ruta sin giro de persecución')
            if not grid.free((x,y)):
                raise RuntimeError('Huella fuera del corredor seguro durante navegación')
            if d<best-.025: best=d; progress=time.monotonic()
            if time.monotonic()-progress>30 or time.monotonic()-start>360:
                raise RuntimeError('Sin progreso hacia punto A*')
            heading=math.atan2(target[1]-y,target[0]-x)+(math.pi if reverse else 0.)
            err=angle(heading-yaw)
            w=clamp(1.1*err-.45*self.motion[1],-.16 if self.carrying else -.28,.16 if self.carrying else .28)
            v=0. if abs(err)>.30 else min(.13 if self.carrying else .30,max(.025,.65*d))*math.cos(err)
            self.command(-v if reverse else v,w)

    # Detener el robot y atender fallas de navegacion.
    def recover(self,reason):
        self.change('RECUPERACION',str(reason)); self.stop(); self.recoveries+=1
        self.spin(1.0)
        if time.monotonic()-self.last_contact<.8:
            # Do not drive blindly against a persistent physical contact.
            raise RuntimeError('Contacto persistente; parada segura: '+str(reason))
        self.unexpected_contact=None
        self.check()

    # Planificar y seguir la ruta considerando la carga.
    def navigate(self,goal,rects,loaded=False):
        radius=LOADED_RADIUS if loaded else EMPTY_RADIUS
        for attempt in range(3):
            if attempt: self.replans+=1
            self.change('PLANIFICAR','A* con carga' if loaded else 'A* sin carga')
            # A small extra margin is used in the plan; execution permits measured skid.
            grid=Grid(rects,radius); guard=Grid(rects,radius-.23)
            path=grid.plan(self.pose[:2],goal)
            if not path and guard.free(self.pose[:2]):
                # Recompute with the physical (not inflated safety) minimum after skid.
                grid=guard; path=grid.plan(self.pose[:2],goal)
            try:
                if not path: raise RuntimeError('A* no encontró corredor libre')
                self.route=path; self.plans.append({'class':self.active,'loaded':loaded,'path':path,'length_m':length(path),'radius_m':grid.radius,'attempt':attempt+1})
                self.change('TRANSPORTAR' if loaded else 'NAVEGAR',f'A*: {len(path)} puntos, {length(path):.2f} m')
                for point in path[1:]:
                    self.follow_point(point,guard,reverse=loaded)
                    if loaded:
                        cargo=self.measure(self.active)
                        rel=shift(self.pose,self.pose[2],DOCK_OFFSET)
                        if cargo[2]<.09 or distance(cargo,rel)>.13:
                            raise RuntimeError('Carga perdida o desplazada: se detiene la manipulación')
                return
            except RuntimeError as exc:
                if 'Carga perdida' in str(exc): raise
                self.recover(exc)
                if attempt==2: raise
        raise RuntimeError('Replanificación agotada')

    # Recoger, elevar, transportar y depositar la mercancia.
    def deliver(self,c):
        self.active=c; start_length=self.path_length; start=self.get_clock().now().nanoseconds; replans_before=self.replans
        item=next(a for a in self.items if a['class']==c); observed=self.positions[c]
        result={'class':c,'detected_position_m':list(observed),'zone_m':list(ZONES[c]),'success':False,'arrival_success':False}
        self.results.append(result)
        self.object_start=(start_length,start,replans_before)
        choice=choose_pick(self.pose[:2],observed,self.map(),self.map(c))
        if not choice: raise RuntimeError('A* no encontró entrada de horquillas')
        _,heading,stage,_=choice
        self.navigate(stage,self.map())
        # La cámara determina el objetivo. Gazebo se consulta sólo para medir y refinar
        # el acoplamiento milimétrico de esta ampliación, no para seleccionar mercancía.
        p=self.measure(c); result['initial_pose']=p
        if distance(p,observed)>.25 or abs(p[2])>.035 or abs(angle(p[5]))>.09:
            raise RuntimeError('Tarima fuera de la tolerancia de percepción o girada')
        self.positions[c]=p[:2]
        # The actual pallet yaw defines the insertion axis; camera/A* still selects the target.
        heading=angle(heading+p[5])
        stage_offset=distance(stage,observed)
        result['stage_offset_m']=stage_offset
        self.dock(p,heading,result,stage_offset)
        inserted=self.measure(c); result['inserted_pose']=inserted
        if distance(inserted,p)>.035: raise RuntimeError('Tarima desplazada durante inserción')
        self.change('ELEVAR'); self.set_lift(LIFT_TARGET)
        raised=self.measure(c); result['raised_pose']=raised; result['lift_height_m']=self.lift
        if raised[2]-p[2]<.10 or distance(raised,p)>.075: raise RuntimeError('Elevación física no verificada')
        self.carrying=True
        offset=distance(raised,self.pose)
        if not .34<offset<.59: raise RuntimeError('Carga fuera de geometría esperada')
        dest=ZONES[c]; drop=choose_drop(self.pose[:2],dest,self.map(c),offset,heading)
        if not drop: raise RuntimeError('A* no encontró ruta con carga hacia destino')
        _,h,base,stage,retreat,_=drop
        self.navigate(stage,self.map(c),loaded=True)
        self.turn(h)
        self.change('TRANSPORTAR','Aproximación final al depósito en reversa')
        # Refine only longitudinal offset after turns; reject lateral slip.
        carried=self.measure(c); rel=shift(self.pose,h,offset)
        if carried[2]<.09 or distance(carried,rel)>.09: raise RuntimeError('Carga desalineada durante transporte')
        offset=(carried[0]-self.pose[0])*math.cos(h)+(carried[1]-self.pose[1])*math.sin(h)
        base=shift(dest,h,-offset); retreat=shift(base,h,-.95)
        if not Grid(self.map(c),LOADED_RADIUS-.10).line(self.pose[:2],base): raise RuntimeError('Corredor final no libre')
        self.line(base,heading=h,reverse=True,speed=.075,lat_tol=.045)
        carried=self.measure(c); result['carried_pose']=carried
        if carried[2]<.09 or distance(carried,dest)>.13: raise RuntimeError('Carga fuera de destino antes de bajar')
        self.change('DEPOSITAR'); self.set_lift(0.)
        placed=self.measure(c); result['placed_pose']=placed
        if abs(placed[2])>.035 or distance(placed,dest)>.13: raise RuntimeError('Depósito no verificado')
        self.carrying=False; self.change('RETIRAR'); self.line(retreat,heading=h,reverse=True,speed=.055,lat_tol=.055)
        self.change('VERIFICAR'); final=self.measure(c); result['final_pose']=final
        if abs(final[2])>.035 or distance(final,dest)>.13 or distance(final,placed)>.045:
            raise RuntimeError('Carga no permanece en destino tras retirar horquillas')
        self.positions[c]=final[:2]
        result.update(success=True,transport_distance_m=distance(p,final),destination_error_m=distance(final,dest),path_length_m=self.path_length-start_length,time_sim_s=(self.get_clock().now().nanoseconds-start)/1e9,replans=self.replans-replans_before)
        self.change('ENTREGADO'); self.save('En proceso'); self.active=None

    def graph_snapshot(self):
        # Actual graph introspection; not an image from rqt_graph.
        try:
            lines=['digraph ROS {','rankdir=LR;']
            for topic,_ in self.get_topic_names_and_types():
                if topic in ('/rosout','/parameter_events'): continue
                t=json.dumps(topic); lines.append(f'{t} [shape=box];')
                for e in self.get_publishers_info_by_topic(topic):
                    n=json.dumps(e.node_namespace.rstrip('/')+'/'+e.node_name); lines.append(f'{n} -> {t};')
                for e in self.get_subscriptions_info_by_topic(topic):
                    n=json.dumps(e.node_namespace.rstrip('/')+'/'+e.node_name); lines.append(f'{t} -> {n};')
            lines.append('}'); (self.out/'rosgraph.dot').write_text('\n'.join(lines),encoding='utf8')
        except Exception as exc: self.get_logger().warning('Grafo no disponible: '+str(exc))

    def save(self,reason):
        successes=sum(bool(a['success']) for a in self.results)
        data={'mode':'autonomous_astar_physical','expected_objects':3,'detected_objects':len(self.items),'arrivals':len(self.arrivals),'arrival_rate':len(self.arrivals)/3,'successes':successes,'delivery_rate':successes/3,'total_path_m':self.path_length,'collision_episodes':self.contacts,'replans':self.replans,'recovery_attempts':self.recoveries,'contact_log':self.contact_log,'plans':self.plans,'state_history':self.history,'objects':self.results,'termination_reason':reason,'ground_truth_used_for_docking_and_verification':True,'contact_coverage':'obstacle and cargo including deck and runners; intended active support excluded; runner contact during insertion is unexpected','time_sim_s':(self.get_clock().now().nanoseconds-self.start_sim)/1e9}
        tmp=self.out/'warehouse_run.tmp'; tmp.write_text(json.dumps(data,indent=2),encoding='utf8'); tmp.replace(self.out/'warehouse_run.json')
        self.metrics_pub.publish(String(data=json.dumps(data)))
        self.graph_snapshot()
        return data

    # Coordinar la secuencia autonoma de transporte.
    def run(self):
        start=time.monotonic()
        while time.monotonic()-start<100:
            self.spin(.15)
            if self.pose is not None and self.lift is not None and self.detection and self.cmd.get_subscription_count()>0 and self.elevator.get_subscription_count()>0:
                if self.count_publishers('/cmd_vel')>1: raise RuntimeError('Otro controlador /cmd_vel activo')
                self.armed=True; break
        else: raise RuntimeError('Sensores o puentes no disponibles')
        self.start_sim=self.get_clock().now().nanoseconds
        self.check(); self.set_lift(0.); pending=set(COLORS)
        while pending:
            for retry in range(3):
                try: self.detect(pending); break
                except RuntimeError as exc:
                    self.recover(exc)
                    if retry==2: raise
            candidates=[]
            for c in sorted(pending):
                choice=choose_pick(self.pose[:2],self.positions[c],self.map(),self.map(c))
                if choice: candidates.append((choice[0],c))
            if not candidates:
                # Retry perception before giving up; preserve full obstacle margins.
                for attempt in range(2):
                    self.recover('Sin acceso A*; renovar detecciones y alternativas')
                    self.replans+=1; self.detect(pending)
                    for c in sorted(pending):
                        choice=choose_pick(self.pose[:2],self.positions[c],self.map(),self.map(c))
                        if choice: candidates.append((choice[0],c))
                    if candidates: break
                if not candidates:
                    raise RuntimeError('No quedan objetivos con acceso A* seguro: '+str(sorted(pending))+'; pose='+str(self.pose)+'; mapa='+str(self.positions))
            c=min(candidates)[1]
            try: self.deliver(c)
            except RuntimeError as exc:
                # Retry only while no cargo has been engaged; never blindly retry a physical dock.
                l,t,r=self.object_start
                self.results[-1].update(reason=str(exc),path_length_m=self.path_length-l,time_sim_s=(self.get_clock().now().nanoseconds-t)/1e9,replans=self.replans-r)
                if self.state in ('PLANIFICAR','NAVEGAR','ALINEAR','LLEGADA') and not self.carrying and not self.results[-1].get('dock_attempts'):
                    self.recover(exc)
                    # Keep its observed position as an obstacle. Discard with cause.
                    self.change('DESCARTADO',str(exc)); self.active=None; self.save('En proceso con descarte')
                else:
                    self.change('RECUPERACION','Manipulación insegura: parada sin soltar la carga')
                    self.stop(); raise
            pending.remove(c)
        successes=sum(a['success'] for a in self.results)
        reason='Tres depósitos físicos verificados' if successes==3 else f'Misión finalizada: {successes}/3 depósitos'
        self.change('FIN',reason); data=self.save(reason); self.get_logger().info('RESULTADOS: '+json.dumps(data))


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node=Warehouse()
    interrupted=False
    try:
        node.run()
    except (Exception,KeyboardInterrupt) as exc:
        interrupted=isinstance(exc,KeyboardInterrupt)
        reason=str(exc) or 'Interrumpido por usuario'
        if node.results and not node.results[-1]['success']: node.results[-1]['reason']=reason
        if node.armed and rclpy.ok(): node.stop()
        node.change('FALLO',reason); node.save(reason)
        node.get_logger().error('MISION DETENIDA: '+reason)
    finally:
        if node.armed and rclpy.ok(): node.stop()
    # Keep the final state visible in RViz until the launch is closed.
    try:
        while rclpy.ok() and not interrupted and os.environ.get("FORKBOT_VALIDAR")!="1": node.spin(.4)
    except KeyboardInterrupt: pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
