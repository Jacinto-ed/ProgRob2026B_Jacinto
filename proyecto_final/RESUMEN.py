"""Resume datos reales de una corrida; nunca inventa métricas faltantes."""
import csv,json,sys,statistics
from pathlib import Path
p=Path(sys.argv[1]); lines=['FORKBOT — RESULTADOS DE EJECUCIÓN']
for name in ('warehouse_run.json','run.json'):
    f=p/name
    if f.exists():
        d=json.loads(f.read_text()); lines += [f'{k}: {d[k]}' for k in ('mode','expected_objects','detected_objects','arrivals','arrival_rate','successes','delivery_rate','total_path_m','collision_episodes','replans','termination_reason') if k in d]
        for o in d.get('objects',[]): lines.append(json.dumps(o,ensure_ascii=False))
        break
else: lines.append('No se obtuvo resultado final: corrida incompleta.')
if (p/'vision.csv').exists():
    rows=list(csv.DictReader((p/'vision.csv').open()))
    for mode in ('classic','ai'):
        samples=[x for x in rows if x['method']==mode]; valid=[x for x in samples if x['correct']!='']; ms=[float(x['processing_ms']) for x in samples if x['processing_ms']!='']
        lines.append(f'{mode}: {len(samples)} cuadros; {len(valid)} cuadros evaluados; procesamiento medio (ms): {statistics.mean(ms):.3f}' if ms else f'{mode}: sin tiempos registrados')
        if valid:
            c,w,m,e=(sum(int(x[k]) for x in valid) for k in ('correct','wrong','missed','extra'))
            lines.append(f'  correctos={c}; erróneos={w}; omitidos={m}; extras={e}; tasa correcta={c/max(1,c+w+m):.4f}')
            err=[float(x['mean_position_error_m']) for x in valid if x['mean_position_error_m'] not in ('','None')]
            if err: lines.append(f'  Error medio de posición (m): {statistics.mean(err):.4f}')
lines.append('Las métricas del modo V2 se evalúan frente a las poses reales sólo al inicio; las detecciones siguen durante la misión.')
(p/'resumen.txt').write_text('\n'.join(lines)+'\n',encoding='utf8');print('\n'.join(lines))
