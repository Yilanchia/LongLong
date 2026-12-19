"""LongLong 2O study. Native OCCT solids in mm. Never send for fabrication."""
from pathlib import Path
import csv, math, json, itertools
import OCP
from OCP.gp import gp_Pnt,gp_Dir,gp_Ax2,gp_Vec,gp_Trsf
from OCP.BRepPrimAPI import BRepPrimAPI_MakeCylinder,BRepPrimAPI_MakeBox
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut,BRepAlgoAPI_Common
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.STEPControl import STEPControl_Writer,STEPControl_Reader,STEPControl_AsIs
from OCP.IFSelect import IFSelect_RetDone
from OCP.TopAbs import TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.BRep import BRep_Builder
from OCP.TopoDS import TopoDS_Compound
D=Path(__file__).resolve().parents[1]/'mechanical/assemblies/tail_cad'
D.mkdir(exist_ok=True)
params=json.loads((D/'parameters.json').read_text(encoding='utf8'))
def cx(x,l,r):
    return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x,0,0),gp_Dir(1,0,0)),r,l).Shape()
def cy(l,r,dy=0):
    return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(params['pin_x'],dy-l/2,0),gp_Dir(0,1,0)),r,l).Shape()
def box(x,y,z,a,b,c):return BRepPrimAPI_MakeBox(gp_Pnt(x,y,z),a,b,c).Shape()
def boolean(a,b,op=BRepAlgoAPI_Cut):
    alg=op(a,b)
    assert alg.IsDone()
    return alg.Shape()
def volume(s):
    p=GProp_GProps()
    BRepGProp.VolumeProperties_s(s,p,1e-9)
    return abs(p.Mass())
def check(s,count=1):
    assert BRepCheck_Analyzer(s).IsValid()
    e=TopExp_Explorer(s,TopAbs_SOLID)
    n=0
    while e.More():
        assert volume(e.Current())>0
        n+=1;e.Next()
    assert n==count,(n,count)
def tube(x,l,r,R):
    return boolean(cx(x,l,R),cx(x-1,l+2,r))
def dshaft(x,l,r,flat):
    return boolean(cx(x,l,r),box(x-1,-r-1,flat,l+2,2*r+2,2*r))
def shift(s,x,y):
    tr=gp_Trsf();tr.SetTranslation(gp_Vec(x,y,0))
    return BRepBuilderAPI_Transform(s,tr,True).Shape()
def group(items):
    c=TopoDS_Compound();b=BRep_Builder();b.MakeCompound(c)
    for item in items:b.Add(c,item)
    return c
def write(name,s,n=1):
    check(s,n)
    f=str(D/(name+'.step'))
    w=STEPControl_Writer()
    assert w.Transfer(s,STEPControl_AsIs)==IFSelect_RetDone
    assert w.Write(f)==IFSelect_RetDone
    Path(f).write_bytes(b"\n".join(line.rstrip() for line in Path(f).read_bytes().splitlines())+b"\n")
    rd=STEPControl_Reader()
    assert rd.ReadFile(f)==IFSelect_RetDone and rd.TransferRoots()>0
    b=rd.OneShape();check(b,n)
    v,v2=volume(s),volume(b)
    assert abs(v-v2)<1e-4,(v,v2)
    log.append([name,n,round(v,7),round(v2,7),abs(v-v2)])
    return b
def save(name,cols,rows):
    with (D/name).open('w',encoding='utf8',newline='') as f:
        w=csv.writer(f,lineterminator='\n');w.writerow(cols.split());w.writerows(rows)
def pairs(label,parts):
    for (n,a),(k,b) in itertools.combinations(parts.items(),2):
        dist=BRepExtrema_DistShapeShape(a,b)
        assert dist.IsDone()
        common=volume(boolean(a,b,BRepAlgoAPI_Common))
        assert common<1e-6,(label,n,k,common)
        checks.append([label,n,k,round(dist.Value(),6),round(common,8)])
def build(p):
    R=p['sleeve_r'];g=R-p['groove_depth'];w=p['groove_width']
    x=p['pin_x'];l=p['pin_length'];r=p['pin_r'];b=p['ring_width'];t=p['ring_t']
    assert b<w and b/2>p['hole_r'] and math.hypot(l/2,r)<g
    assert g>p['plug_r']+p['fit'] and R+t<=7
    bore=cy(20,p['hole_r'])
    sleeve=boolean(cx(29,12,R),dshaft(28,14,p['plug_r']+p['fit'],p['flat']+p['fit']))
    sleeve=boolean(boolean(sleeve,tube(x-w/2,w,g,R+1)),bore)
    plug=boolean(dshaft(31,12,p['plug_r'],p['flat']),bore)
    ring=tube(x-b/2,b,g,g+t)
    return dict(sleeve=sleeve,plug=plug,pin=cy(l,r),ring=ring)
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
from OCP.TopAbs import TopAbs_FACE,TopAbs_REVERSED
from OCP.BRep import BRep_Tool
def preview(s):
    mesh=BRepMesh_IncrementalMesh(s,.015,False,.14,False)
    assert mesh.IsDone()
    e=TopExp_Explorer(s,TopAbs_FACE)
    vs=[];fs=[]
    while e.More():
        face=TopoDS.Face(e.Current());loc=TopLoc_Location()
        tri=BRep_Tool.Triangulation_s(face,loc)
        n=len(vs)
        for j in range(1,tri.NbNodes()+1):
            pt=tri.Node(j).Transformed(loc.Transformation())
            vs.append([round(z,7) for z in pt.Coord()])
        for j in range(1,tri.NbTriangles()+1):
            f=[n+i-1 for i in tri.Triangle(j).Get()]
            if face.Orientation()==TopAbs_REVERSED:f.reverse()
            if len({tuple(vs[k]) for k in f})==3:fs.append(f)
        e.Next()
    assert fs
    return vs,fs
if __name__=='__main__':
    log=[];checks=[]
    built=build(params)
    parts={k:write(k,s) for k,s in built.items()}
    pairs('locked',parts)
    write('assembled',group(parts.values()),4)
    # Endpoints only. Ring changes diameter to clear land. No constitutive law.
    R=params['sleeve_r'];w=params['ring_width']
    park_r=math.sqrt(R**2+volume(parts['ring'])/(math.pi*w))
    assert park_r<=7
    service=tube(params['pin_x']-5-w/2,w,R,park_r)
    assert abs(volume(service)-volume(parts['ring']))<1e-5
    for label,dy,dx in [('parked',0,0),('pin_clear',15,0),('separated',15,12)]:
        state=dict(parts,ring=service,pin=shift(parts['pin'],0,dy),plug=shift(parts['plug'],dx,0))
        pairs(label,state)
        if dx:write('separated',group(state.values()),4)
    save('roundtrip.csv','part solid_count native_mm3 read_mm3 abs_error',log)
    save('interference.csv','pose first second distance_mm overlap_mm3',checks)
    print('OK',OCP.__version__,len(log),'STEP files,',len(checks),'pairs')
    payload=[preview(s) for s in [*parts.values(),service]]
    html=Path(__file__).with_name('cad_view.html').read_text(encoding='utf8')
    (D/'review.html').write_text(html.replace('/*MODEL*/',json.dumps(payload,separators=(',',':'))),encoding='utf8')
