"""Pruebas de planificación y control ideal, sin afirmar validación física Gazebo."""
import ast, math, re, sys, random, itertools, json, tempfile, os
from pathlib import Path
import xml.etree.ElementTree as ET
root=Path(__file__).resolve().parents[1];sys.path.insert(0,str(root))
from forkbot_final.warehouse_layout import *
from forkbot_final.warehouse_planner import *
from forkbot_final.planner import distance
for p in (root/'urdf').glob('*.xacro'): ET.parse(p)
for p in (root/'worlds').glob('*.sdf'): ET.parse(p)
w=ET.parse(root/'worlds/warehouse.sdf').getroot().find('world')
for c,xy in TRUTH.items():
 m=w.find(f"model[@name='{c}']");assert m.findtext('static')=='false';assert tuple(map(float,m.findtext('pose').split()[:2]))==xy
 assert len(m.findall('link/collision'))==5 and len(m.findall('link/sensor'))==5
 assert tuple(map(float,w.findtext(f"model[@name='zone_{c}']/pose").split()[:2]))==ZONES[c]
for i,r in enumerate(OBSTACLES):
 name='obstacle' if i==0 else f'obstacle_{i+1}'
 m=w.find(f"model[@name='{name}']"); assert tuple(map(float,m.findtext('pose').split()[:2]))==r[:2]
 assert tuple(map(float,m.findtext('link/collision/geometry/box/size').split()[:2]))==r[2:]
assert .115-.045/2>.04/2 and .115+.045/2<.225-.04/2
assert .0425<.064 and .755>DOCK_OFFSET
print('PASS: XML, coherencia del mapa, tarimas dinámicas, sensores y holguras nominales')
for order in itertools.permutations(COLORS):
 start=START;objects=dict(TRUTH); detour=False
 for c in order:
  p=objects[c];rects=rectangles(OBSTACLES,objects);others=rectangles(OBSTACLES,objects,c)
  pick=choose_pick(start,p,rects,others);assert pick,(order,c,'pick')
  _,h,stage,path=pick;grid=Grid(rects,EMPTY_RADIUS)
  assert all(grid.line(a,b) for a,b in zip(path,path[1:]));detour|=len(path)>2
  drop=choose_drop(shift(p,h,-DOCK_OFFSET),ZONES[c],others,heading_hint=h);assert drop,(order,c,'drop')
  _,h,base,stage,retreat,path=drop;grid=Grid(others,LOADED_RADIUS)
  assert all(grid.line(a,b) for a,b in zip(path,path[1:]));assert grid.line(stage,base)
  detour|=len(path)>2;start=retreat;objects[c]=ZONES[c]
 assert detour
print('PASS: seis órdenes de entrega, A* evita obstáculo y demás tarimas, con y sin carga')
# Demonstrate that the planner computes a new path for a changed target and rejects blocked paths.
obs=rectangles(OBSTACLES,TRUTH); p=choose_pick(START,TRUTH['blue'],obs,rectangles(OBSTACLES,TRUTH,'blue'))
changed=dict(TRUTH);changed['blue']=(2.48,2.18)
q=choose_pick(START,changed['blue'],rectangles(OBSTACLES,changed),rectangles(OBSTACLES,changed,'blue'))
assert q and p[2]!=q[2] and p[3]!=q[3]
assert not Grid([(0,0,10,8)],.9).plan(START,(2,2))
print('PASS: objetivo desplazado produce nueva ruta; mapa bloqueado se rechaza')
# Regression R4: after red/blue deliveries, biased green centroid blocks
# the original 1.65 m staging point. Use the exact final pallet poses from
# the user screenshot and representative (not measured) green bias/start.
placed={'red':(-2.34211,2.12657),'blue':(-2.34188,-2.14795),'green':(3.04,.10)}
for gx in (2.96,3.00,3.04,3.08,3.12):
 for gy in (.02,.10,.18):
  placed['green']=(gx,gy)
  for start in ((-3.75,-2.15),(-3.70,-2.18),(-.95,-2.15)):
   rs=rectangles(OBSTACLES,placed); other=rectangles(OBSTACLES,placed,'green')
   choice=choose_pick(start,placed['green'],rs,other)
   assert choice,(gx,gy,start)
   _,heading,stage,path=choice
   assert all(Grid(rs,EMPTY_RADIUS).line(a,b) for a,b in zip(path,path[1:]))
   assert Grid(other,EMPTY_RADIUS).line(stage,shift(placed['green'],heading,-DOCK_OFFSET))
print('PASS: regresión R4; 45 combinaciones de sesgo de cámara y posición de salida, sin reducir radios')
# Execute actual control methods without ROS, against ideal differential kinematics.
source=(root/'forkbot_final/warehouse.py').read_text();tree=ast.parse(source)
selected=[n for n in tree.body if isinstance(n,(ast.FunctionDef,ast.ClassDef)) and n.name in ('angle','clamp','distance','line_errors','parse_pose','Warehouse','DockAlignmentError','dock_geometry')]
class Time:
 t=0.
 def monotonic(self):return self.t
clock=Time()
class Msg:
 def __init__(self,data=0.):self.data=data
class ROS:
 @staticmethod
 def ok():return True
ns=globals().copy();ns.update(Node=object,time=clock,rclpy=ROS(),Float64=Msg)
exec(compile(ast.Module(body=selected,type_ignores=[]),'warehouse_methods','exec'),ns)
assert ns['parse_pose']('Pose [ XYZ (m) ] [ RPY (rad) ]:\n [-0.3 -2.65 .163768]\n [0 0 0]')==(-.3,-2.65,.163768,0.,0.,0.)
class Fake(ns['Warehouse']):
 def __init__(self):
  self.pose=(*START,0.);self.motion=(0.,0.);self.odom_seq=0;self.lift=0.;self.target_lift=0.;self.last_lift=0.;self.active=None;self.carrying=False
  self.positions=dict(TRUTH);self.cargo={c:(*p,0.,0.,0.,0.) for c,p in TRUTH.items()};self.items=[{'class':c,'x':p[0],'y':p[1]} for c,p in TRUTH.items()]
  self.state='INICIO';self.history=[];self.results=[];self.plans=[];self.arrivals=set();self.replans=0;self.recoveries=0;self.path_length=0.;self.route=[];self.last_contact=-100.;self.unexpected_contact=None;self.v=self.w=0.;self.elevator=self;self.grasp=None
 def get_logger(self):return self
 def info(self,msg):pass
 def get_clock(self):return self
 def now(self):return self
 @property
 def nanoseconds(self):return int(clock.t*1e9)
 def publish(self,msg):self.target_lift=msg.data
 def command(self,v=0.,w=0.):self.v=v;self.w=w
 def spin(self,sec=.05):
  dt=sec;clock.t+=dt;x,y,a=self.pose;new=(x+self.v*math.cos(a)*dt,y+self.v*math.sin(a)*dt,ns['angle'](a+self.w*dt));self.path_length+=distance(self.pose,new);self.pose=new;self.motion=(abs(self.v),self.w);self.odom_seq+=1
  delta=self.target_lift-self.lift;self.lift+=max(-.12*dt,min(.12*dt,delta));self.last_lift=clock.t
  if self.active and self.lift>.025 and self.grasp is None and self.state=='ELEVAR':
   c=self.cargo[self.active];expected=shift(self.pose,self.pose[2],DOCK_OFFSET)
   if distance(c,expected)<.06:self.grasp=self.active
  if self.grasp:
   c=self.grasp;xy=shift(self.pose,self.pose[2],DOCK_OFFSET);z=max(0.,self.lift-.021)
   self.cargo[c]=(*xy,z,0.,0.,self.pose[2]);
   if self.lift<.01:self.grasp=None
 def check(self):
  self.spin();
  if self.unexpected_contact:raise RuntimeError(self.unexpected_contact)
 def change(self,s,reason=''):self.state=s;self.history.append(s)
 def measure(self,c):self.stop();return self.cargo[c]
 def save(self,reason):return None
for order in itertools.permutations(COLORS):
 clock.t=0.;sim=Fake()
 for c in order:sim.deliver(c)
 assert all(r['success'] for r in sim.results),order
 assert len(sim.arrivals)==3
print('PASS: métodos reales de misión completan los seis órdenes en modelo cinemático ideal con carga solidaria simulada; NO prueba física')
# A transient injected logical fault triggers RECUPERACION and a new A* plan.
clock.t=0.;sim=Fake(); original=sim.follow_point; once=[False]
def inject(*a,**kw):
 if not once[0]:once[0]=True;raise RuntimeError('falla lógica controlada')
 return original(*a,**kw)
sim.follow_point=inject;sim.deliver('blue');assert sim.results[0]['success'] and sim.replans==1 and 'RECUPERACION' in sim.history
print('PASS: falla lógica transitoria -> RECUPERACION -> A* -> entrega ideal')
# Synthetic skid when turning, plus biased camera centroid. No physical conclusions.
class Skid(Fake):
 def __init__(self):
  super().__init__();self.positions={c:(p[0]-.035,p[1]+.025) for c,p in TRUTH.items()}; self.items=[{'class':c,'x':p[0],'y':p[1]} for c,p in self.positions.items()]
 def turn(self,target):
  old=self.pose[2];super().turn(target)
  if abs(ns['angle'](target-old))>.4:
   x,y,a=self.pose;delta=.085
   self.pose=(x-math.sin(a)*delta,y+math.cos(a)*delta,a)
   if self.grasp:
    c=self.cargo[self.grasp];self.cargo[self.grasp]=(c[0]-math.sin(a)*delta,c[1]+math.cos(a)*delta,*c[2:])
for order in itertools.permutations(COLORS):
 clock.t=0.;sim=Skid()
 for c in order:sim.deliver(c)
 assert all(r['success'] for r in sim.results)
print('PASS: seis órdenes con sesgo de visión y desplazamiento lateral sintético de 8.5 cm al girar')

# Reproduce the failure at entry: lateral/angular displacement after alignment.
class EntryFault(Fake):
 def __init__(self):super().__init__();self.injected=False
 def dock_track(self,center,heading,offset,inserting=False):
  if inserting and not self.injected:
   self.injected=True;x,y,a=self.pose
   self.pose=(x-.065*math.sin(heading),y+.065*math.cos(heading),a+.095)
  return super().dock_track(center,heading,offset,inserting)
clock.t=0.;sim=EntryFault();sim.deliver('red');r=sim.results[0]
assert r['success'] and len(r['dock_attempts'])==1 and r['dock_final']['attempt']==2
assert 'RECUPERACION' in sim.history and r['dock_final']['fork_envelope']<=.050
print('PASS: error lateral/angular inducido al entrar -> retirada -> segundo acople -> depósito ideal')
class ShiftedPallet(EntryFault):
 def dock_track(self,center,heading,offset,inserting=False):
  if inserting and not self.injected:
   p=self.cargo[self.active];self.cargo[self.active]=(p[0]+.05,p[1],*p[2:])
  return super().dock_track(center,heading,offset,inserting)
clock.t=0.;sim=ShiftedPallet()
try:sim.deliver('red');raise AssertionError('debió detenerse')
except RuntimeError as e:assert 'Tarima se movió' in str(e)
assert not sim.results[0]['success'] and not sim.carrying
print('PASS: desplazamiento de tarima durante acople -> parada sin levantar ni reportar entrega')
# Validate yaw / lateral combined geometry independently of the controller.
assert ns['dock_geometry']((0.,0.,0.),(1.,0.),0.)[3]<1e-9
assert ns['dock_geometry']((0.,.02,.12),(1.,0.),0.)[3]>.035
print('PASS: la comprobación geométrica rechaza un error combinado de 2 cm y 0.12 rad')
# Sensitivity to slower simulation, actuator lag and angular gain error (not physics).
class SlowSkid(Skid):
 def __init__(self):super().__init__();self.actual_w=0.;self.actual_v=0.
 def spin(self,sec=.05):
  v,w=self.v,self.w
  alpha=1-math.exp(-sec/.18)
  self.actual_v+=(v*.8-self.actual_v)*alpha
  self.actual_w+=(w*.7-self.actual_w)*alpha
  self.v,self.w=self.actual_v,self.actual_w
  super().spin(sec)
  self.v,self.w=v,w
for order in itertools.permutations(COLORS):
 clock.t=0.;sim=SlowSkid()
 for c in order:sim.deliver(c)
 assert all(r['success'] for r in sim.results)
print('PASS: seis órdenes con deslizamiento sintético, respuesta reducida y retardo de actuadores')
# The retry itself may never call navigation or an in-place turn.
class CountTurns(EntryFault):
 def __init__(self):super().__init__();self.in_dock=False;self.dock_turns=0;self.dock_navigations=0
 def dock(self,*a,**kw):
  self.in_dock=True
  try:return super().dock(*a,**kw)
  finally:self.in_dock=False
 def turn(self,*a,**kw):
  if self.in_dock:self.dock_turns+=1
  return super().turn(*a,**kw)
 def navigate(self,*a,**kw):
  if self.in_dock:self.dock_navigations+=1
  return super().navigate(*a,**kw)
clock.t=0.;sim=CountTurns();sim.deliver('red');assert sim.results[0]['success'] and sim.dock_turns<=4 and sim.dock_navigations==0
print('PASS: reintento de inserción sin volver a A* y sin navegación adicional')
class AlwaysFault(CountTurns):
 def dock_track(self,center,heading,offset,inserting=False):
  if inserting:raise ns['DockAlignmentError']('error persistente inducido')
  return super().dock_track(center,heading,offset,inserting)
clock.t=0.;sim=AlwaysFault()
try:sim.deliver('red');raise AssertionError('debió detenerse')
except RuntimeError as e:assert 'Tres acoples' in str(e),str(e)
assert sim.dock_turns<=4 and sim.dock_navigations==0 and len(sim.results[0]['dock_attempts'])==3 and not sim.results[0]['success']
print('PASS: error persistente -> tres intentos máximo, correcciones angulares acotadas, sin entrega falsa')
# Continuous drift during turns: instantaneous rotation center is offset from base.
# Not a substitute for DART; checks behavior unlike a single discrete displacement.
class OffsetICR(Fake):
 def __init__(self):super().__init__();self.av=0.;self.aw=0.
 def spin(self,sec=.05):
  v,w=self.v,self.w;alpha=1-math.exp(-sec/.14)
  self.av+=(.85*v-self.av)*alpha;self.aw+=(.75*w-self.aw)*alpha
  self.v,self.w=self.av,self.aw
  super().spin(sec)
  x,y,a=self.pose;dy=.045*self.aw*sec
  self.pose=(x-math.sin(a)*dy,y+math.cos(a)*dy,a)
  if self.grasp:
   c=self.cargo[self.grasp];self.cargo[self.grasp]=(c[0]-math.sin(a)*dy,c[1]+math.cos(a)*dy,*c[2:])
  self.v,self.w=v,w
for order in itertools.permutations(COLORS):
 clock.t=0.;sim=OffsetICR()
 for c in order:sim.deliver(c)
 assert all(r['success'] for r in sim.results)
print('PASS: seis órdenes con centro de giro desplazado, deriva continua y actuadores con retardo (modelo cinemático)')
# Worst-case synthetic overshoot: doubled angular gain, delayed physical response.
# This is a stress test of controller feedback, NOT a Gazebo/DART result.
class DoubleAngular(Fake):
 def __init__(self):super().__init__();self.av=0.;self.aw=0.
 def spin(self,sec=.05):
  v,w=self.v,self.w;alpha=1-math.exp(-sec/.35)
  self.av+=(v-self.av)*alpha;self.aw+=(2*w-self.aw)*alpha
  self.v,self.w=self.av,self.aw
  super().spin(sec)
  self.v,self.w=v,w
for order in itertools.permutations(COLORS):
 clock.t=0.;sim=DoubleAngular()
 for c in order:sim.deliver(c)
 assert all(r['success'] for r in sim.results)
print('PASS: seis ordenes con ganancia angular doble y retardo de 0.35 s (modelo sintetico)')
