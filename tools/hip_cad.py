"""2Q offset passive hip. OCP 8, coordinates mm. No actuator assumptions."""
import sys,csv,json,math as m,itertools
from pathlib import Path
sys.path.insert(0,str(Path(__file__).parent))
import tail_cad as c
from OCP.BRepAlgoAPI import BRepAlgoAPI_Fuse
from OCP.gp import gp_Ax1
D=c.D.parent/'hip_cad'
D.mkdir(exist_ok=True)
c.D=D;c.log=[];c.checks=[]
with (D/'../../skeleton/frame.csv').open() as f:
    P={r['node']:tuple(float(r[k+'_mm']) for k in 'xyz') for r in csv.DictReader(f) if r['H_mm']=='325'}
H=P['pelvis'][2]
Y=P['L_hip'][1]
def read(name):
    r=c.STEPControl_Reader()
    assert r.ReadFile(str(D.parent/'pelvis_cad'/(name+'.step')))==c.IFSelect_RetDone
    assert r.TransferRoots()
    return r.OneShape()
def pt(x,y,z):return c.gp_Pnt(x,y,H+z)
def block(x,y,z,l,w,h):return c.box(x,y,H+z,l,w,h)
def cyl(x,y,z,r,l,d=(0,0,1)):
    return c.BRepPrimAPI_MakeCylinder(c.gp_Ax2(pt(x,y,z),c.gp_Dir(*d)),r,l).Shape()
def rollaxis(y,z,r,l):return cyl(-l/2,y,z,r,l,(1,0,0))
def transverse(x,y,z,r,l):return cyl(x,y-l/2,z,r,l,(0,1,0))
def combine(a,b):return c.boolean(a,b,BRepAlgoAPI_Fuse)
def spin(a,y,z,axis,angle):
    t=c.gp_Trsf();t.SetRotation(gp_Ax1(pt(0,y,z),c.gp_Dir(*axis)),m.radians(angle))
    return c.BRepBuilderAPI_Transform(a,t,True).Shape()
cut=c.boolean
def hip(y,drop):
    z=-drop
    fork=combine(block(-4.5,y-3,z,9,6,-z),transverse(0,y,0,4.5,6))
    fork=combine(fork,rollaxis(y,z,3,9))
    fork=cut(fork,block(-2.5,y-5,z-4,5,10,8))
    fork=cut(cut(fork,transverse(0,y,0,1.6,10)),rollaxis(y,z,1.35,12))
    post=combine(rollaxis(y,z,3,4.6),block(-2.3,y-2.3,z-6.5,4.6,4.6,6.5))
    post=cut(post,rollaxis(y,z,1.35,8))
    post=combine(post,cyl(0,y,z-13,1.8,7))
    # Relief groove and a chordal keeper fixed to the rotating thigh.
    groove=cut(cyl(0,y,z-11.25,2.2,1.5),cyl(0,y,z-12,1.15,3))
    post=cut(post,groove)
    kx,_,kz=P['L_knee'];kz-=H
    leg=combine(cyl(0,y,z-15,4.2,8.2),block(-2,y-3,kz,5.5,6,z-14-kz))
    leg=combine(leg,transverse(kx,y,kz,5,6))
    leg=cut(leg,transverse(kx,y,kz,1.6,9))
    leg=cut(leg,cyl(0,y,z-13.5,1.95,8))
    leg=cut(leg,transverse(1.85,y,z-10.5,.55,12))
    return dict(fork=fork,roll_pin=rollaxis(y,z,1.25,9.4),post=post,
                thigh=leg,keeper=transverse(1.85,y,z-10.5,.45,5.4))
def motion(parts,side,drop,pitch,roll,yaw):
    y=side*Y
    out={}
    for n,v in parts.items():
        if n in ('thigh','keeper'):v=spin(v,y,-drop,(0,0,side),yaw)
        if n in ('post','thigh','keeper'):v=spin(v,y,-drop,(side,0,0),roll)
        out[n]=spin(v,y,0,(0,-1,0),pitch)
    return out
deck=read('deck')
def gap(a,b):
    d=c.BRepExtrema_DistShapeShape(a,b)
    assert d.IsDone()
    return d.Value()
cases=[(0,0,0),(28,15,20),(41,0,0),(-15,-10,-20)]
def compare():
    rows=[]
    for d in (8,11,14):
        parts=hip(Y,d)
        for p,r,a in cases:
            trial=motion(parts,1,d,p,r,a)
            dist=min(gap(deck,trial[n]) for n in ('post','roll_pin','thigh'))
            rows.append([d,p,r,a,round(dist,4),d-4-1.6,round(H-P['L_knee'][2]-d-15-5,4)])
    c.save('offsets.csv','drop pitch roll yaw deck_gap bridge_above_slot web_to_knee',rows)
    print(rows)
if __name__=='__main__':compare()


from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
def screen(tag,parts):
    b={}
    for n,s in parts.items():
        box=Bnd_Box();BRepBndLib.Add_s(s,box);b[n]=box
    for i,j in itertools.combinations(parts,2):
        if b[i].IsOut(b[j]):
            c.checks.append([tag,i,j,'box_separated','',0])
            continue
        d=gap(parts[i],parts[j])
        overlap=0 if d>1e-6 else c.volume(cut(parts[i],parts[j],c.BRepAlgoAPI_Common))
        c.checks.append([tag,i,j,'solid',round(d,6),round(overlap,7)])
        if overlap>1e-6:print('HIT',tag,i,j,overlap,flush=True)
def build():
    d=11
    fixed={n:read(n) for n in ('deck','L_pin','R_pin','rotor','yaw_pin')}
    left={k:c.write(k,v) for k,v in hip(Y,d).items()}
    right={k:c.shift(v,0,-2*Y) for k,v in left.items()}
    views=[];delta=[]
    for t,(p,r,a) in enumerate(cases+[(0,-20,0),(0,20,0),(0,0,25),(0,0,-25)]):
        parts=fixed.copy()
        for side,sgn,items in [('L',1,left),('R',-1,right)]:
            transformed=motion(items,sgn,d,p,r,a)
            parts.update({side+'_'+n:v for n,v in transformed.items()})
        tag=f'p{p}_r{r}_a{a}'
        screen(tag,parts)
        dv=d*m.hypot(m.sin(m.radians(r)),1-m.cos(m.radians(r)))
        delta.append([p,r,a,round(dv,5)])
        if t in (0,1):
            c.write(('assembled','combined')[t],c.group(parts.values()),len(parts))
        if t<4:views.append([c.preview(s) for s in parts.values()])
    c.save('knee_delta.csv','pitch roll yaw knee_shift_mm',delta)
    c.save('pairs.csv','pose first second method gap_mm overlap_mm3',c.checks)
    c.save('roundtrip.csv','name solids mm3 reload_mm3 error',c.log)
    print('pairs',len(c.checks),flush=True)
    template=Path(__file__).with_name('hip_view.html')
    if template.exists():
        (D/'review.html').write_text(template.read_text(encoding='utf8').replace('/*MODEL*/',json.dumps(views,separators=(',',':'))),encoding='utf8')
if __name__=='__main__':build()

def clearance_table():
    # Mirrored knee bosses: project a finite cylinder onto global Y.
    # Pitch about Y does not affect this projection.
    rows=[]
    x,_,z=P['L_knee']
    for inward in range(0,221):
        r=m.radians(-inward/10)
        for yaw in range(-25,26):
            a=m.radians(yaw)
            center=Y+x*m.sin(a)*m.cos(r)-(z-H+11)*m.sin(r)
            n=m.cos(r)*m.cos(a)
            half=3*abs(n)+5*m.sqrt(max(0,1-n*n))
            rows.append([inward/10,yaw,round(2*(center-half),5)])
    c.save('medial.csv','inward_deg yaw_deg knee_boss_gap',rows)
    for limit in (0,1,2):
        print(limit,next(r for r in rows if r[2]<limit))
    for deg in (15,16,17,18,19,20):
        print(deg,min(r[2] for r in rows if r[0]==deg))
    assert min(r[2] for r in rows if r[0]==20 and r[1]==0)<0
if __name__=='__main__':clearance_table()

def confirm():
    results=[]
    for r,a in ((-15,-25),(-16,-25),(-17,-25),(-20,0)):
        links=[motion({'thigh':hip(sign*Y,11)['thigh']},sign,11,0,r,a)['thigh'] for sign in (1,-1)]
        results.append([r,a,round(gap(*links),6),round(c.volume(cut(*links,c.BRepAlgoAPI_Common)),8)])
    c.save('medial_check.csv','roll yaw distance overlap_mm3',results)
    assert results[0][2]>2 and results[-1][3]>0
if __name__=='__main__':confirm()
