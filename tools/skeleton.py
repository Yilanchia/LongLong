"""Generate planning geometry in mm, Z up. No physical part dimensions."""
import csv, math, json
from pathlib import Path
from statistics import median
root=Path(__file__).resolve().parents[1]
sk=root/'mechanical/skeleton'
views=['front','side','back']
sizes=[300,325,350]
def save(path, header, rows):
    with (root/path).open('w',newline='',encoding='utf8') as f:
        w=csv.writer(f,lineterminator='\n')
        w.writerow(header.split())
        w.writerows(rows)
with (sk/'landmarks.csv').open() as f:
    points={r['point']:r for r in csv.DictReader(f)}
def y(k,v):
    return int(points[k][v+'_y'])
def factor(v):
    return y('sole',v)-y('highest',v)
def ratio(k,v):
    return (y('sole',v)-y(k,v))/factor(v)
data=[]
Z={}
for k,r in points.items():
    obs=[ratio(k,v) for v in views if r[v+'_y']]
    Z[k]=median(obs)
    for h in sizes:
        band=int(r['pick_band_px'])
        # Conservative independent picking intervals, clipped to the body.
        lo=min(max(0,(y('sole',v)-2-y(k,v)-band)/(factor(v)+4)) for v in views if r[v+'_y'])
        hi=max(min(1,(y('sole',v)+2-y(k,v)+band)/(factor(v)-4)) for v in views if r[v+'_y'])
        if k in ('highest','sole'): lo=hi=Z[k]
        data.append([h,k,*[round(n*h,2) for n in (Z[k],lo,hi,max(obs)-min(obs))]])
save('mechanical/skeleton/heights.csv','H_mm point median_mm low_mm high_mm view_spread_mm',data)
# x forward from side u=706, y left from front u=572. Symmetric design hypothesis.
nodes={'pelvis':(None,0,0,'hip'),'chest':('pelvis',0,0,'shoulder'),
       'C_head':('chest',1,0,'neck'),'skull':('C_head',2,0,'crown'),
       'C_tail':('pelvis',-13,0,'tail'),'bend':('C_tail',-49,0,'knee'),
       'tip':('bend',-38,0,'ankle')}
axes={'C_head':'Z Y X','C_tail':'Z Y'}
for side,s in [('L_',1),('R_',-1)]:
    for n,p,x,w,z,a in [
        ('shoulder','chest',0,17,'shoulder','-Y X Z'),
        ('elbow','shoulder',-1,25,'elbow','-Y'),
        ('wrist','elbow',-1,32,'wrist','-Y Z'),
        ('fingers','wrist',0,34,'fingertip','-Y'),
        ('hip','pelvis',0,10,'hip','-Y X Z'),
        ('knee','hip',1,10,'knee','Y'),
        ('ankle','knee',0,10,'ankle','Y X'),
        ('toe','ankle',15,10,'sole',''),
        ('wing','chest',-10,14,'wing','Z'),
        ('span','wing',-26,69,'fingertip','')]:
        nodes[side+n]=(p if p in ('chest','pelvis') else side+p,x,s*w,z)
        if a: axes[side+n]=a
# Insert a palm landmark before the distal finger marker.
for s in ['L_','R_']:
    nodes[s+'distal']=(s+'fingers',1,nodes[s+'fingers'][2],'fingertip')
    nodes[s+'fingers']=(s+'wrist',0,nodes[s+'fingers'][2],'knuckle')
Z['knuckle']=(Z['wrist']+Z['fingertip'])/2
def coords(h):
    return {k:(x*h/factor('side'),w*h/factor('front'),Z[z]*h) for k,(_,x,w,z) in nodes.items()}
def vec(a,b):return tuple(x-y for x,y in zip(a,b))
def rounded(a):return [round(x,3) for x in a]
ax=[]
for n,seq in axes.items():
    for j,a in enumerate(seq.split()):
        sign=(-1 if '-' in a else 1)*(-1 if n.startswith('R_') and a[-1]!='Y' else 1)
        ax.append([n,n+'_'+str(j+1),nodes[n][0],*[(sign if c==a[-1] else 0) for c in 'XYZ'],
                   'group_flex' if 'fingers' in n else 'candidate','TBD','TBD'])
save('interfaces/axes.csv','region axis_id parent ux uy uz mode limits_deg drive',ax)
rows=[]
for h in sizes:
    pts=coords(h)
    obj=['# LongLong study only, coordinates mm, Z up']
    for n,(p,*_) in nodes.items():
        rows.append([h,n,p,*rounded(pts[n]),round(math.dist(pts[n],pts[p]),3) if p else 0])
        obj.append('v '+' '.join(map(str,rounded(pts[n]))))
    for i,(n,(p,*_)) in enumerate(nodes.items(),1):
        if p:obj.append(f'g {n}\nl {list(nodes).index(p)+1} {i}')
    (sk/f'frame_{h}.obj').write_text('\n'.join(obj)+'\n',encoding='utf8')
save('mechanical/skeleton/frame.csv','H_mm node parent x_mm y_mm z_mm length_mm',rows)
# Serial rotations about intrinsic axes. Evaluate an open chain with pelvis fixed.
def pose(angles):
    pts=coords(325)
    for n,key,p,*rest in reversed(ax):
        if key not in angles:continue
        a=rest[:3]
        c=math.cos(math.radians(angles[key]))
        s=math.sin(math.radians(angles[key]))
        for b in pts:
            ancestor=nodes[b][0]
            while ancestor and ancestor!=n:ancestor=nodes[ancestor][0]
            if not ancestor:continue
            v=vec(pts[b],pts[n])
            dot=sum(i*j for i,j in zip(a,v))
            pts[b]=tuple(pts[n][i]+v[i]*c+a[i]*dot*(1-c)+s*(a[i-2]*v[i-1]-a[i-1]*v[i-2]) for i in range(3))
    return pts
cases={'neutral':{},'reach':{'shoulder_1':55,'elbow_1':45,'wrist_1':15,'fingers_1':35},
       'fold':{'hip_1':30,'knee_1':60,'ankle_1':-30},
       'wing':{'wing_1':30,'C_tail_1':25,'C_head_2':15}}
samples=[]
for case,angles in cases.items():
    for step in range(11):
        state={s+n:a*step/10 for n,a in angles.items() for s in ([''] if n.startswith('C_') else ['L_','R_'])}
        pts=pose(state)
        for n,(p,*_) in nodes.items():
            if p:assert abs(math.dist(pts[n],pts[p])-math.dist(coords(325)[n],coords(325)[p]))<1e-7
            if n.startswith('L_'):
                x,w,z=pts['R_'+n[2:]]
                assert math.dist(pts[n],(x,-w,z))<1e-7
            samples.append([case,step,n,*rounded(pts[n])])
save('simulation/results/open_chain.csv','case step node x_mm y_mm z_mm',samples)
print(len(ax),'trial axes,',len(samples),'node samples, rigid lengths and symmetry OK')

payload={'views':[['正面',501,155,572,225],['侧面',657,122,706,231],['背面',780,139,854,227]],
         'parents':{n:t[0] for n,t in nodes.items()},
         'poses':{key:[{} for _ in range(11)] for key in cases}}
for key,i,n,*v in samples:payload['poses'][key][i][n]=v
(sk/'poses.js').write_text('const study='+json.dumps(payload,separators=(',',':'))+';\n',encoding='utf8')
with (root/'interfaces/joints.csv').open() as f:
    assert {r['region_id'] for r in csv.DictReader(f)}==set(axes)
for n,key,p,*rest in ax:
    test=pose({key:10})
    for b,(parent,*_) in nodes.items():
        if parent:assert abs(math.dist(test[b],test[parent])-math.dist(coords(325)[b],coords(325)[parent]))<1e-7
print('18 regions mapped, single-axis length checks passed')
