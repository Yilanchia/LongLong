"""2P, pitch-only test fixture. Global skeleton coordinates in mm."""
import csv,sys,math as m,json
from pathlib import Path
sys.path.insert(0,str(Path(__file__).parent))
import tail_cad as cad
from OCP.BRepAlgoAPI import BRepAlgoAPI_Fuse
from OCP.gp import gp_Ax1
D=cad.D.parent/'pelvis_cad'
D.mkdir(exist_ok=True)
cad.D=D;cad.log=[];cad.checks=[]
def read(n):
    with (D/n).open(encoding='utf8') as f:return list(csv.DictReader(f))
P={r['node']:tuple(float(r[t+'_mm']) for t in 'xyz') for r in read('../../skeleton/frame.csv') if r['H_mm']=='325'}
Z=P['pelvis'][2];tx=P['C_tail'][0]
def pt(x,y,z):return cad.gp_Pnt(x,y,z+Z)
def cylinder(x,y,z,r,l,d=(0,0,1)):
    return cad.BRepPrimAPI_MakeCylinder(cad.gp_Ax2(pt(x,y,z),cad.gp_Dir(*d)),r,l).Shape()
def cy(x,y,z,r,l):return cylinder(x,y-l/2,z,r,l,(0,1,0))
def block(x,y,z,l,w,h):return cad.box(x,y,z+Z,l,w,h)
cut=cad.boolean
def join(a,b):return cut(a,b,BRepAlgoAPI_Fuse)
def rotate(s,x,y,z,d,angle):
    tr=cad.gp_Trsf()
    tr.SetRotation(gp_Ax1(pt(x,y,z),cad.gp_Dir(*d)),m.radians(angle))
    return cad.BRepBuilderAPI_Transform(s,tr,True).Shape()
# Deck, rear lug, cable hole and two trial spine attachment holes.
deck=join(block(-8,-20,9,16,40,3),block(-23,-7,9,16,14,3))
for x,y,r in [(tx,0,1.6),(-10,0,3),(3,-6,1.25),(3,6,1.25)]:
    deck=cut(deck,cylinder(x,y,8,r,5))
parts={}
for side in ('L','R'):
    _,y,_=P[side+'_hip']
    for center in (y-4.2,y+4.2):
        ear=join(block(-5,center-1,0,10,2,10),cy(0,center,0,5,2))
        deck=join(deck,ear)
    deck=cut(deck,cy(0,y,0,1.6,14))
    kx,ky,kz=P[side+'_knee']
    L=m.hypot(kx,Z-kz)
    link=block(-3.5,y-3,-L,7,6,L)
    for z in (0,-L):
        link=join(link,cy(0,y,z,5,6))
        link=cut(link,cy(0,y,z,1.6,8))
    parts[side+'_link']=rotate(link,0,y,0,(0,-1,0),m.degrees(m.atan2(kx,Z-kz)))
    parts[side+'_pin']=cy(0,y,0,1.5,10.8)
# Vertical tail pivot with transverse pitch-axis bore. Offset support via top journal.
rotor=join(cylinder(tx,0,-5,5,10),cylinder(tx,0,4,3,4.8))
rotor=cut(rotor,cy(tx,0,0,1.6,12))
# Blind-ended upper pin stays above the transverse bore.
rotor=cut(rotor,cylinder(tx,0,3,1,7))
# Shoulder screw approximation. Mating thread surfaces represented as
# concentric major-diameter solids, so thread strength is not evaluated.
stud=join(cylinder(tx,0,3.2,1,6),cylinder(tx,0,8.8,1.5,3.4))
stud=join(stud,cylinder(tx,0,12.1,2.7,1.5))
stud=cut(stud,block(tx-3,-.4,12.9,6,.8,1))
parts.update(rotor=rotor,yaw_pin=stud)
parts={'deck':deck,**parts}
parts={k:cad.write(k,v) for k,v in parts.items()}
cad.pairs('neutral',parts)
cad.write('assembled',cad.group(parts.values()),len(parts))
def pose(hip,yaw,spread=0):
    state=parts.copy()
    for side,s in [('L',1),('R',-1)]:
        state[side+'_link']=rotate(parts[side+'_link'],0,s*P['L_hip'][1],0,(0,-1,0),hip)
        state[side+'_pin']=cad.shift(parts[side+'_pin'],0,s*spread)
    state['rotor']=rotate(parts['rotor'],tx,0,0,(0,0,1),yaw)
    return state
for row in read('../stance.csv'):
    if row['H']!='325' or row['added_knee']=='0':continue
    k=int(row['added_knee'])
    a=float(row['hip_1'])
    state=pose(a,30*m.sin(m.pi*k/90))
    cad.pairs('knee_'+str(k),state)
    if k==60:cad.write('flex60',cad.group(state.values()),7)
for dx in [3,6,9,12]:cad.pairs('pull_'+str(dx),pose(0,0,dx))
def segment(a,b,r):
    d=tuple(y-x for x,y in zip(a,b))
    return cylinder(*a,r,m.hypot(*d),d)
routes=[]
for case,a,b in [('old',(-6,0,121-Z),(tx,0,12)),('passage',(-10,0,18),(-10,0,5))]:
    wire=segment(a,b,2)
    for key,v in parts.items():
        collision=cad.volume(cut(v,wire,cad.BRepAlgoAPI_Common))
        distance=cad.BRepExtrema_DistShapeShape(v,wire).Value()
        routes.append([case,key,round(distance,5),round(collision,5)])
        if case=='passage':assert collision<1e-6
cad.save('routing.csv','route part distance overlap_mm3',routes)
cad.save('roundtrip.csv','name solids mm3 reload_mm3 error',cad.log)
cad.save('pairs.csv','state first second distance overlap_mm3',cad.checks)
print('verified',len(cad.log),len(cad.checks),routes)
views=[parts,pose(27.925464,30*m.sin(m.pi/3)),pose(41.352825,0),pose(0,0,12)]
payload=[[cad.preview(s) for s in state.values()] for state in views]
html=Path(__file__).with_name('pelvis_view.html').read_text(encoding='utf8')
(D/'review.html').write_text(html.replace('/*MODEL*/',json.dumps(payload,separators=(',',':'))),encoding='utf8')
