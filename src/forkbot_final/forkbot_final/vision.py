"""Percepcion por camara fija: HSV y MLP en los mismos cuadros, pose por TF2."""
import csv
import os
import json
import time
from pathlib import Path
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener, TransformException
from ament_index_python.packages import get_package_share_directory
from . import detector_core as core
from .ai_classifier import CropClassifier, crop_contour

# Coordenadas de referencia SOLO para evaluar, nunca se publican como detecciones.
TRUTH = {'red': (2.9,.15), 'green': (-2.7,1.55), 'blue':(-.3,-2.65)}
TOP=.45
# Propuestas amplias de objetos cromaticos; amarillo del robot se excluye.
CANDIDATES={'candidate':[((0,95,35),(15,255,255)),((35,95,35),(90,255,255)),((95,95,35),(145,255,255)),((165,95,35),(179,255,255))]}


# Comparar las detecciones con las posiciones de referencia.
def evaluate(detections, truth=TRUTH):
    unused=set(truth); correct=wrong=extra=0; errors=[]
    for item in detections:
        if not unused:
            extra+=1; continue
        k=min(unused,key=lambda k: np.hypot(item['x']-truth[k][0],item['y']-truth[k][1]))
        d=float(np.hypot(item['x']-truth[k][0],item['y']-truth[k][1]))
        if d>.5:
            extra+=1; continue
        unused.remove(k); errors.append(d)
        if k==item['class']: correct+=1
        else: wrong+=1
    return correct,wrong,len(unused),extra,float(np.mean(errors)) if errors else None


class Vision(Node):
    def __init__(self):
        super().__init__('forkbot_vision')
        self.model=CropClassifier.load(str(Path(get_package_share_directory('forkbot_final'))/'models/mlp_color_shape.npz'))
        self.buffer=Buffer(); self.listener=TransformListener(self.buffer,self)
        self.info=None; self.last=0.; self.n=0
        self.warehouse=os.environ.get('FORKBOT_MODE')=='v2'
        self.moving=False
        if self.warehouse:
            self.create_subscription(String,'/forkbot/state',self.on_state,10)
        self.pub=self.create_publisher(String,'/forkbot/detections',10)
        self.create_subscription(CameraInfo,'/camera/camera_info',self.on_info,qos_profile_sensor_data)
        self.create_subscription(Image,'/camera/image_raw',self.on_image,qos_profile_sensor_data)
        out=Path(os.environ.get('FORKBOT_RESULTS_DIR',str(Path.home()/'forkbot_results'))); out.mkdir(parents=True,exist_ok=True)
        self.file=open(out/'vision.csv','w',newline='',encoding='utf8'); self.writer=csv.writer(self.file)
        self.writer.writerow(['frame','method','correct','wrong','missed','extra','mean_position_error_m','processing_ms']); self.file.flush()
        self.get_logger().info('Esperando imagen, camera_info y TF world -> camera_optical_link')

    def on_state(self,msg):
        if msg.data not in ('INICIO','DETECTAR'):
            self.moving=True

    def on_info(self,msg):
        self.info=msg

    # Procesar la imagen y estimar la posicion de los objetos.
    def on_image(self,msg):
        now=time.monotonic()
        if self.info is None or now-self.last<.30: return
        self.last=now
        try:
            tr=self.buffer.lookup_transform('world','camera_optical_link',Time()).transform
        except TransformException: return
        enc=msg.encoding.lower(); channels=4 if enc in ('rgba8','bgra8') else 3
        if enc not in ('rgb8','bgr8','rgba8','bgra8'): return
        try:
            raw=np.frombuffer(msg.data,dtype=np.uint8).reshape(msg.height,msg.step)[:,:msg.width*channels].reshape(msg.height,msg.width,channels)
        except ValueError: return
        img=cv2.cvtColor(raw,{'rgb8':cv2.COLOR_RGB2BGR,'rgba8':cv2.COLOR_RGBA2BGR,'bgra8':cv2.COLOR_BGRA2BGR}[enc]) if enc!='bgr8' else raw
        K=np.array(self.info.k).reshape(3,3)
        if K[0,0]<=0 or K[1,1]<=0: return
        q=tr.rotation; R=core.quat_to_matrix(q.x,q.y,q.z,q.w)
        t=tr.translation; T=np.array([t.x,t.y,t.z])
        top=TOP
        if self.warehouse:
            from .warehouse_layout import CARGO_TOP
            top=CARGO_TOP
        def run(ai):
            start=time.perf_counter(); result=[]
            blobs=core.find_blobs(img,120,2400,CANDIDATES if ai else None)
            for blob in blobs:
                pos=core.pixel_to_world(blob.cx,blob.cy,K,R,T,top)
                if pos is None or abs(pos[0])>4.4 or abs(pos[1])>3.3: continue
                label=blob.color; confidence=None
                if ai:
                    label,_,confidence=self.model.predict(crop_contour(img,blob.contour,margin=5))
                result.append({'class':label,'x':float(pos[0]),'y':float(pos[1]),'z':top,'confidence':confidence})
            return result,(time.perf_counter()-start)*1000
        classical,ct=run(False); neural,nt=run(True)
        self.n+=1
        scores={}
        for method,d,ms in [('classic',classical,ct),('ai',neural,nt)]:
            if self.warehouse and self.moving:
                self.writer.writerow([self.n,method,'','','','','',round(ms,3)])
                continue
            truth=TRUTH
            if self.warehouse:
                from .warehouse_layout import TRUTH as WAREHOUSE_TRUTH
                truth=WAREHOUSE_TRUTH
            score=evaluate(d,truth); scores[method]={'correct':score[0],'wrong':score[1],'missed':score[2],'extra':score[3],'error_m':score[4],'ms':ms}
            self.writer.writerow([self.n,method,*score,round(ms,3)])
        self.file.flush()
        # La FSM recibe exclusivamente candidatos observados por IA, no TRUTH.
        out=String(); out.data=json.dumps({'frame':self.n,'ai':neural,'classic':classical,'evaluation':scores}); self.pub.publish(out)
        if self.n%15==1: self.get_logger().info(f'Imagen {self.n}: IA={len(neural)}, HSV={len(classical)}; IA {nt:.1f} ms')

    def destroy_node(self):
        self.file.close(); return super().destroy_node()


def main():
    rclpy.init(); node=Vision()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
