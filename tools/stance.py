"""Symmetric sagittal stance. External vertical force contribution only."""
from pathlib import Path
import math as m,csv
D=Path(__file__).resolve().parents[1]/'mechanical/assemblies'
with (D/'../skeleton/frame.csv').open() as f:
    P={(int(r['H_mm']),r['node']):(float(r['x_mm']),float(r['z_mm'])) for r in csv.DictReader(f)}
def save(name,head,rows):
    with (D/name).open('w',encoding='utf8',newline='') as f:
        w=csv.writer(f,lineterminator='\n')
        w.writerow(head.split())
        for r in rows:w.writerow([round(x,6) if isinstance(x,float) else x for x in r])
poses=[];loads=[]
for h in (300,325,350):
    hip,knee,ankle=[P[h,'L_'+s] for s in ('hip','knee','ankle')]
    l1,l2=m.dist(hip,knee),m.dist(knee,ankle)
    a=m.atan2(knee[0]-hip[0],hip[1]-knee[1])
    b=m.atan2(knee[0]-ankle[0],knee[1]-ankle[1])
    for angle in (0,15,30,45,60,75,90):
        # Additional flexion relative to the slightly bent neutral frame.
        k=a+b+m.radians(angle)
        alpha=m.atan2(l2*m.sin(k),l1+l2*m.cos(k))
        beta=k-alpha
        x=ankle[0]+l2*m.sin(beta)
        z=ankle[1]+l2*m.cos(beta)
        height=z+l1*m.cos(alpha)
        assert abs(x-l1*m.sin(alpha)-hip[0])<1e-6
        assert abs(m.dist((x,z),(hip[0],height))-l1)<1e-6
        if not angle:assert m.dist((x,z),knee)<1e-6
        poses.append([h,angle,m.degrees(alpha-a),m.degrees(b-beta),x,z,height,hip[1]-height])
        # +Y moment of upward force at x=c is (joint_x - c)*F.
        for fraction in (.5,1):
            for c in (-5,0,5):
                loads.append([h,angle,fraction,c,*[(q-c)*9.80665*fraction/1000 for q in (hip[0],x,ankle[0])]])
save('stance.csv','H added_knee hip_1 ankle_1 knee_x knee_z hip_z descent',poses)
save('vertical_moments.csv','H added_knee weight_share pressure_x hip_y_Nm_per_kg knee_y_Nm_per_kg ankle_y_Nm_per_kg',loads)
print(len(poses),'poses',len(loads),'reaction cases')
