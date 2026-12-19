"""Conditional packaging study. All lengths in mm, not production geometry."""
from pathlib import Path
import csv,math as m
from itertools import product
D=Path(__file__).resolve().parents[1]/'mechanical/assemblies'
def read(name):
    with (D/name).open(encoding='utf8') as f:return list(csv.DictReader(f))
def save(name,cols,rows):
    with (D/name).open('w',encoding='utf8',newline='') as f:
        w=csv.writer(f,lineterminator='\n');w.writerow(cols.split())
        for row in rows:w.writerow([round(x,5) if isinstance(x,float) else x for x in row])
nodes={(int(r['H_mm']),r['node']):tuple(float(r[v+'_mm']) for v in 'xyz')
       for r in read('../skeleton/frame.csv')}
poses=read('stance.csv')
assert len(poses)==21
knee=[];ankle=[];cloth=[];foot=[];assembly=[]
for r in poses:
    H=int(r['H']);a=int(r['added_knee']);s=H/325
    hip,K,A,T=[nodes[H,'L_'+n] for n in ('hip','knee','ankle','toe')]
    x,z,h,drop=[float(r[name]) for name in ('knee_x','knee_z','hip_z','descent')]
    thigh=m.hypot(x,h-z);shin=m.hypot(x,z-A[2])
    assert abs(thigh-m.dist(hip,K))<.002 and abs(shin-m.dist(K,A))<.002
    alpha=m.atan2(x,h-z);beta=m.atan2(x,z-A[2]);theta=alpha+beta
    # Round-ended equal-radius link shells with equal setbacks from knee.
    # Hinge hardware occupies the excluded center, independently of the shells.
    for radius,setback in product((5,6,7),(8,10,12)):
        dist=2*setback*m.cos(theta/2)
        exact=m.hypot(setback*(m.sin(alpha)-m.sin(beta)),setback*(m.cos(alpha)+m.cos(beta)))
        assert abs(exact-dist)<1e-7
        knee.append([H,a,m.degrees(theta),radius,setback,dist-2*radius,(2*radius+1)/(2*m.cos(theta/2))])
    # Horizontal slice through inclined cylindrical shin. Restrict the
    # section to the shaft, excluding the central ankle boss and ornaments.
    for radius,rise in product((4,5,6),(3,6,9)):
        mid=rise*m.tan(beta); half=radius/m.cos(beta)
        assert rise/m.cos(beta)+radius*m.tan(beta)<shin
        ankle.append([H,a,m.degrees(beta),radius,rise,mid+half+.5,half-mid+.5,
                      T[0]-(mid+half+.5)])
    # Back train: projected pixel gap from sole. Keep hips translating vertically.
    for pixels in (1,3,5):
        neutral=pixels*H/225
        cloth.append([H,a,pixels,neutral,drop,neutral-drop,max(0,drop+1-neutral)])
    if a==0:
        for shoe_width,heel in product((16,20,24),(6,9,12)):
            # Pressure point in a hypothetical rectangular contact region.
            # toe allowance accounts for shoe rocker and overhang.
            front=T[0]-4
            for cx,cy in product((-5,0,5),(0,5)):
                foot.append([H,shoe_width,heel,front,cx,cy,min(cx+heel,front-cx,shoe_width/2-abs(cy)),
                             2*A[1]-shoe_width,A[1]-shoe_width/2])
        for rhip,rk,ra in product((7,9),(6,8),(6,8)):
            assembly.append([H,rhip,rk,ra,thigh-rhip-rk-2,shin-rk-ra-2,A[2]-ra-3-1,2*A[1]-2*rk])
save('knee_shell.csv','H knee total_deg radius setback gap setback_for_1',knee)
save('shoe_opening.csv','H knee shin_deg radius rise front_from_axis rear_from_axis toe_projection_spare',ankle)
save('train_lift.csv','H knee pixels initial descent floor_gap lift_for_1',cloth)
save('sole_support.csv','H width heel front cop_x cop_y edge_gap shoe_gap single_support_shift_to_edge',foot)
save('leg_pack.csv','H hip_r knee_r ankle_r thigh_span shin_span below_ankle knee_medial_gap',assembly)
# Joint axial stack and service access, keeping housing and shaft separate.
rows=[]
for H in (300,325,350):
    spacing=2*nodes[H,'L_knee'][1]
    for width,hub,ear in product((12,14,16),(6,8,10),(1,1.5)):
        stack=hub+2*(ear+.2+.5+.7)
        rows.append([H,width,hub,ear,stack,width-stack,spacing-width,spacing-width-(hub+2*(ear+.2))])
save('knee_stack.csv','H outer_width hub ear stack remaining medial_space inner_pull_spare',rows)
# Reconstruct hypothetical single-foot support relative to midline.
assert all(row[-1]>0 for row in foot)
print('cases:',len(knee),len(ankle),len(cloth),len(foot),len(assembly),len(rows))


# Uniform winding compared with ideal cloth fold depth.
# Slack makes the initial skirt hang unchanged. Required lift is convex.
def descent(H,a):
    hip,knee,ankle=[nodes[H,'L_'+n] for n in ('hip','knee','ankle')]
    t=m.dist(hip,knee);s=m.dist(knee,ankle)
    k0=m.atan2(knee[0],hip[2]-knee[2])+m.atan2(knee[0],knee[2]-ankle[2])
    return hip[2]-ankle[2]-m.sqrt(t*t+s*s+2*t*s*m.cos(k0+m.radians(a)))
for r in poses:
    assert abs(descent(int(r['H']),int(r['added_knee']))-float(r['descent']))<.002
results=[]
for H,pixels,limit in product((300,325,350),(1,3,5),(45,60,75,90)):
    initial=pixels*H/225
    for slack in (0,2,4):
        required=[max(0,descent(H,a)+1-initial) for a in range(limit+1)]
        radius=max((v+slack)/m.radians(a) for a,v in enumerate(required) if v>0 and a)
        extra=[max(0,radius*m.radians(a)-slack)-v for a,v in enumerate(required)]
        assert min(extra)>-1e-7
        results.append([H,pixels,limit,slack,required[-1],radius,max(extra),required[-1]/2])
save('skirt_options.csv','H pixels knee_max slack min_lift drum_r max_extra ideal_fold_depth',results)

# Footwear variant: separate decorative flexible cuff and shorter rigid front.
# Required rigid slot over all visited samples, not just at maximum flexion.
openings=[]
for H,limit in product((300,325,350),(45,60,75,90)):
    for rise in (3,6,9):
        selected=[v for v in ankle if v[0]==H and v[1]<=limit and v[3]==5 and v[4]==rise]
        front=max(v[5] for v in selected);rear=max(v[6] for v in selected)
        openings.append([H,limit,rise,front,rear,front+rear])
save('shoe_slot.csv','H knee_max rise forward rear length',openings)

import xml.etree.ElementTree as ET
svg=['<svg xmlns="http://www.w3.org/2000/svg" width="1080" height="640" viewBox="0 0 1080 640">',
     '<rect width="1080" height="640" fill="#101826"/>']
def label(x,y,t,size=16,c='#e9eefb'):
    svg.append(f'<text x="{x}" y="{y}" font-family="Microsoft YaHei,sans-serif" font-size="{size}" fill="{c}">{t}</text>')
def line(x,y,X,Y,c,w=2):
    svg.append(f'<line x1="{x}" y1="{y}" x2="{X}" y2="{Y}" stroke="{c}" stroke-width="{w}" stroke-linecap="round"/>')
mint='#68dfc5';gold='#ffbe7b';red='#ff8999'
label(35,42,'LONG LONG    /    02 J',15,mint)
label(35,83,'屈膝时的后裙与鞋口空间',28)
label(705,80,'325 mm 档   ·   侧视   ·   前方 →',18)
for col,angle in enumerate((0,60,90)):
    r=next(v for v in poses if v['H']=='325' and int(v['added_knee'])==angle)
    x,z,h,drop=[float(r[name]) for name in ('knee_x','knee_z','hip_z','descent')]
    base=35+col*342;X=base+147;Y=450;k=2.55
    svg.append(f'<rect x="{base}" y="110" width="325" height="460" rx="16" fill="#1b293f"/>')
    label(base+25,148,f'屈膝增加 {angle}°',19)
    line(base+25,Y,base+299,Y,'#7c8ba7')
    line(X,Y-h*k,X+x*k,Y-z*k,'#96aef3',15)
    line(X+x*k,Y-z*k,X,Y-29.545*k,'#96aef3',15)
    for xx,zz in ((0,h),(x,z),(0,29.545)):
        svg.append(f'<circle cx="{X+xx*k}" cy="{Y-zz*k}" r="10" fill="#1b293f" stroke="#d9dcff" stroke-width="3"/>')
    line(X-9*k,Y-4,X+17.104*k,Y-4,mint,6)
    line(X-25*k,Y-h*k,X-25*k,Y-(4.33333-drop)*k,gold,4)
    if drop>4.33333:line(X-25*k,Y,X-25*k,Y-(4.33333-drop)*k,red,6)
    label(base+18,535,f'骨盆下降 {drop:.1f} mm')
    label(base+18,558,f'最低提裙量 {max(0,drop+1-4.33333):.1f} mm',16,gold)
label(35,606,'金色为后裙高度标记，红色为未收裙时的穿地量。绿色为试验支撑区，线宽与关节圆仅作示意。',16)
svg.append('</svg>')
ET.fromstring(''.join(svg))
(D/'leg_fit.svg').write_text('\n'.join(svg)+'\n',encoding='utf8')
