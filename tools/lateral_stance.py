"""2S: frontal-plane closure, neutral knees, parallel horizontal foot plates."""
from pathlib import Path
import math as m,csv
d=Path(__file__).resolve().parents[1]/'mechanical/assemblies'
with (d/'../skeleton/frame.csv').open() as f:
    p={r['node']:(float(r['y_mm']),float(r['z_mm'])) for r in csv.DictReader(f) if r['H_mm']=='325'}
# Local roll pivots from 2Q and 2R. Positive shift toward character left.
span=p['L_hip'][1]-11-(p['L_ankle'][1]-13)
assert abs(span-79.381)<.001
with (d/'leg_cad/lateral.csv').open('w',newline='',encoding='utf8') as f:
    w=csv.writer(f,lineterminator='\n')
    w.writerow('shift_y drop L_hip_2 R_hip_2 L_ankle_2 R_ankle_2'.split())
    for y in (-12,-10,-8,-5,0,5,8,10,12):
        a=m.asin(y/span)
        drop=span*(1-m.cos(a))
        q=m.degrees(a)
        for s,side in [(1,'L'),(-1,'R')]:
            hip=-s*q;ankle=s*q
            b=m.radians(s*hip)
            assert abs(b+m.radians(s*ankle))<1e-9
            assert abs(p[side+'_hip'][0]+y+span*m.sin(b)-p[side+'_ankle'][0])<1e-8
            assert abs(p[side+'_hip'][1]-11-drop-span*m.cos(b)-(p[side+'_ankle'][1]-13))<1e-8
        w.writerow([y,*[round(t,6) for t in (drop,-q,q,q,-q)]])

