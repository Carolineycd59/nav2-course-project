from __future__ import annotations
import hashlib, json, time
from pathlib import Path

def _u01(key):
    h=hashlib.sha256(key.encode()).digest(); return int.from_bytes(h[:8],'big')/2**64

def execute(task, waypoint_name, profile_code, output_dir, wait_scale=1.0):
    out=Path(output_dir); out.mkdir(parents=True,exist_ok=True)
    key=f'{profile_code}:{waypoint_name}:{task}'
    rec={'waypoint':waypoint_name,'task':task,'timestamp':time.time(),'status':'OK'}
    if task=='wait': time.sleep(max(0.0,min(5.0,1.0*wait_scale))); rec['wait_sec']=1.0*wait_scale
    elif task=='temperature': rec['temperature_c']=round(22.0+8.0*_u01(key),2); rec['status']='ALERT' if rec['temperature_c']>28.5 else 'OK'
    elif task=='visual_check': rec['anomaly_score']=round(_u01(key),3); rec['status']='ALERT' if rec['anomaly_score']>0.82 else 'OK'
    elif task=='id_scan': rec['asset_id']='EQ-'+str(int(1000+8000*_u01(key))); rec['status']='OK'
    elif task in ('observe','home'): rec['status']='OK'
    else: rec['status']='UNKNOWN_TASK'
    with (out/'inspection_records.jsonl').open('a',encoding='utf-8') as f: f.write(json.dumps(rec,ensure_ascii=False)+'\n')
    return rec
