"""Comprueba evidencias de una corrida física nueva; no simula resultados."""
import json, math, sys
from pathlib import Path
p=Path(sys.argv[1]); errors=[]
try:
    d=json.loads((p/'warehouse_run.json').read_text())
    if d.get('mode')!='autonomous_astar_physical' or d.get('successes')!=3 or d.get('detected_objects')!=3 or d.get('delivery_rate')!=1 or d.get('collision_episodes')!=0 or d.get('state_history',[])[-1:]!=['FIN']:
        errors.append('La misión no termina con 3 entregas y cero contactos no previstos.')
    zones={'blue':(-2.35,-2.15),'red':(-2.35,2.15),'green':(-2.35,0.)}
    objects=d.get('objects',[])
    if len(objects)!=3 or {a['class'] for a in objects}!=set(zones): errors.append('Clases incompletas')
    for a in objects:
        c=a['class']; initial=a['initial_pose']; raised=a['raised_pose']; final=a['final_pose']; carried=a['carried_pose']; placed=a['placed_pose']
        if not all(math.isfinite(x) for pose in (initial,raised,final,carried,placed) for x in pose): errors.append(c+': pose no finita')
        err=math.dist(final[:2],zones[c]); moved=math.dist(initial[:2],final[:2])
        if not a.get('success') or raised[2]-initial[2]<.10 or carried[2]<.09 or abs(final[2])>.035 or err>.13 or math.dist(final[:2],placed[:2])>.045 or moved<.30: errors.append(c+': comprobacion fisica de levantamiento, traslado o deposito no satisfecha')
        print(f'{c}: elevacion {raised[2]-initial[2]:.3f} m; traslado {moved:.3f} m; error destino {err:.3f} m')
    if not (p/'rosbag'/'metadata.yaml').is_file(): errors.append('No existe metadata de rosbag')
except Exception as exc: errors.append('Evidencia insuficiente: '+str(exc))
message='VALIDACION APROBADA: 3/3 depositos comprobados' if not errors else 'VALIDACION NO APROBADA\n'+'\n'.join(errors)
(p/'aceptacion.txt').write_text(message+'\n',encoding='utf8');print(message)
sys.exit(1 if errors else 0)
