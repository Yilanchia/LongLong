"""2R: articulated lower body. mm. Reference solids only."""
import sys,math as m,csv,json
from pathlib import Path
sys.path.insert(0,str(Path(__file__).parent))
import hip_cad as h
from hip_cad import c,P,Y,H,transverse as ty,rollaxis as tx,block,combine,cut,spin
from OCP.BRepBndLib import BRepBndLib
from OCP.Bnd import Bnd_Box
D=h.D.parent/'leg_cad'
D.mkdir(exist_ok=True)
c.D=D;c.log=[];c.checks=[]
A=P['L_ankle'][2]-H
K=P['L_knee'];L=m.dist(K,P['L_ankle'])
B=A-13
def make(y):
    # Knee fork and ankle eye, on a single shin aligned initially with Z.
    z=A+L
    sh=combine(block(-3.5,y-3,A,7,6,L-8),ty(0,y,A,4.5,6))
    top=combine(block(-4,y-5.2,z-10,8,10.4,10),ty(0,y,z,4,10.4))
    top=cut(top,block(-5,y-3.2,z-7.5,10,6.4,13))
    sh=combine(sh,top)
    for t in [z,A]:sh=cut(sh,ty(0,y,t,1.6,13))
    # Pitch fork above an orthogonal roll eye.
    rocker=combine(block(-3.5,y-5.2,A-8,7,10.4,8),ty(0,y,A,3.5,10.4))
    rocker=cut(rocker,block(-5,y-3.2,A-5.7,10,6.4,11))
    rocker=cut(rocker,ty(0,y,A,1.6,13))
    rocker=combine(rocker,block(-2.5,y-3.5,B,5,7,6))
    rocker=combine(rocker,tx(y,B,3.5,5))
    rocker=cut(rocker,tx(y,B,1.35,10))
    # Rectangular contact coupon, replaceable after outline review.
    foot=block(-9,y-8,-H,26,16,3)
    stem=combine(block(-4.7,y-4,-H+2,9.4,8,H+B-2),tx(y,B,4,9.4))
    stem=cut(stem,block(-2.7,y-5,B-6,5.4,10,12))
    foot=cut(combine(foot,stem),tx(y,B,1.35,12))
    for x in (-6.7,13):foot=cut(foot,h.cyl(x,y,-H-1,1.1,5))
    return dict(shin=sh,knee_pin=ty(0,y,z,1.5,10.8),pitch_pin=ty(0,y,A,1.5,10.8),
                rocker=rocker,roll_axle=tx(y,B,1.25,9.8),foot=foot)
def translate(v,d):
    tr=c.gp_Trsf();tr.SetTranslation(c.gp_Vec(0,0,d))
    return c.BRepBuilderAPI_Transform(v,tr,True).Shape()
def bounds(v):
    b=Bnd_Box();BRepBndLib.AddOptimal_s(v,b,False,False)
    return b.CornerMin().Coord()
def build():
    fixed={n:h.read(n) for n in ('deck','L_pin','R_pin','rotor','yaw_pin')}
    left=h.hip(Y,11)
    low={n:c.write(n,s) for n,s in make(Y).items()}
    with (D.parent/'stance.csv').open() as f:poses=[r for r in csv.DictReader(f) if r['H']=='325']
    stats=[];view=[]
    for r in poses:
        k=int(r['added_knee']);drop=float(r['descent']);angle=float(r['hip_1'])
        beta=m.degrees(m.atan2(float(r['knee_x']),float(r['knee_z'])-H-A))
        assert abs(L*m.sin(m.radians(beta))-float(r['knee_x']))<.001
        parts={n:translate(v,-drop) for n,v in fixed.items()}
        for side,sign in [('L',1),('R',-1)]:
            for n,v in h.motion(left,1,11,angle,0,0).items():
                parts[side+'_'+n]=translate(c.shift(v,0,(sign-1)*Y),-drop)
            for n,v in low.items():
                if n in ('shin','knee_pin'):v=spin(v,Y,A,(0,1,0),beta)
                parts[side+'_'+n]=c.shift(v,0,(sign-1)*Y)
        assert len(parts)==27
        start=len(c.checks)
        h.screen(str(k),parts)
        hits=sum(row[-1]>1e-6 for row in c.checks[start:])
        floor=min(bounds(parts[s+'_foot'])[2] for s in ('L','R'))
        assert abs(floor)<1e-6
        # Compare reconstructed thigh endpoint against the shin hinge.
        a=m.radians(angle)
        kx=K[0]*m.cos(a)-(K[2]-H)*m.sin(a)
        kz=H-drop+K[0]*m.sin(a)+(K[2]-H)*m.cos(a)
        err=m.hypot(kx-L*m.sin(m.radians(beta)),kz-H-A-L*m.cos(m.radians(beta)))
        assert err<.001
        stats.append([k,angle,beta,drop,round(floor,6),round(err,8),hits])
        if k in (0,60) and not hits:c.write('legs_'+str(k),c.group(parts.values()),27)
        if k in (0,30,60,90):view.append(parts)
    c.save('pose_check.csv','knee hip shin_axis pelvis_drop sole_z knee_mismatch hits',stats)
    c.save('pairs.csv','knee first second method gap overlap',c.checks)
    c.save('roundtrip.csv','name count mm3 reloaded_mm3 difference',c.log)
    print(stats,flush=True)
    return view
if __name__=='__main__':views=build()

def ankle_test():
    low=make(Y)
    results=[]
    for roll in range(0,41,2):
        foot=spin(low['foot'],Y,B,(1,0,0),roll)
        gap=h.gap(foot,low['rocker'])
        overlap=c.volume(cut(foot,low['rocker'],c.BRepAlgoAPI_Common)) if gap<1e-6 else 0
        results.append([roll,round(gap,5),round(overlap,6),round(bounds(foot)[2],5)])
    c.save('bench_roll.csv','tilt gap_to_rocker overlap_mm3 low_z_fixed_axis',results)
    print(results)
if __name__=='__main__':ankle_test()

def render(parts):
    with (D/'pose_check.csv').open() as f:
        poses=[[float(v) for v in r[:4]] for r in list(csv.reader(f))[1:]]
    assert len(poses)==7 and len(parts)==27
    payload=json.dumps([c.preview(s) for s in parts.values()],separators=(',',':'))
    html=Path(__file__).with_name('leg_view.html').read_text(encoding='utf8')
    (D/'review.html').write_text(html.replace('/*MODEL*/',payload).replace('/*POSES*/',json.dumps(poses)),encoding='utf8')
if __name__=='__main__':render(views[0])
