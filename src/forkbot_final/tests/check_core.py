"""Pruebas independientes de ROS y Gazebo; no son resultados experimentales."""
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import cv2
import numpy as np
from forkbot_final.planner import plan, distance, rect_distance, OBSTACLE, ROBOT_RADIUS, ARRIVAL
from forkbot_final.ai_classifier import CropClassifier
from forkbot_final import detector_core as core

objects=[(2.9,.15),(-2.7,1.55),(-.3,-2.65)]
start=(0.,0.)
for target in [objects[2],objects[1],objects[0]]:
    route=plan(start,target,objects)
    assert route and distance(route[-1],target)<ARRIVAL
    for a,b in zip(route,route[1:]):
        for u in np.linspace(0,1,101):
            p=(a[0]+u*(b[0]-a[0]),a[1]+u*(b[1]-a[1]))
            assert rect_distance(p,OBSTACLE)>=ROBOT_RADIUS-1e-9
            assert all(rect_distance(p,(x,y,.45,.45))>=ROBOT_RADIUS-1e-9 for x,y in objects)
    start=route[-1]
print('PASS: A* alcanza 3 anillos de llegada sin invadir mapa inflado')
model=CropClassifier.load(str(Path(__file__).resolve().parents[1]/'models/mlp_color_shape.npz'))
for label,bgr in [('red',(8,8,230)),('green',(8,210,8)),('blue',(230,8,8))]:
    img=np.full((40,40,3),155,np.uint8); cv2.rectangle(img,(5,5),(34,34),bgr,-1)
    assert model.predict(img)[0]==label
print('PASS: MLP carga y clasifica 3 recortes dibujados de prueba')
K=core.intrinsics_from_fov(640,480,1.25); R=core.quat_to_matrix(2**-.5,-2**-.5,0,0); t=np.array([0.,0.,7.5]); point=np.array([2.9,.15,.45]); uv=core.world_to_pixel(point,K,R,t)
assert np.allclose(core.pixel_to_world(*uv,K,R,t,.45),point)
print('PASS: proyeccion de camara y reconstruccion de punto')
