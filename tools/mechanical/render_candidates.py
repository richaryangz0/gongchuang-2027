"""Render actual generated B-reps for human review; no vehicle fit claim."""
from pathlib import Path
import math
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from build_mount_candidates import post, box, cut, cylinder, move, compound
from OCP.BRep import BRep_Tool
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.TopAbs import TopAbs_FACE
from OCP.TopAbs import TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
from OCP.STEPControl import STEPControl_Reader

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT/'sw模型/设计候选_20261106'
plt.rcParams['font.sans-serif']=['Microsoft YaHei','SimHei','DejaVu Sans']
plt.rcParams['axes.unicode_minus']=False


def faces(shape):
    BRepMesh_IncrementalMesh(shape, 0.12, False, 0.3, True).Perform()
    result=[]
    it=TopExp_Explorer(shape,TopAbs_FACE)
    while it.More():
        face=TopoDS.Face_s(it.Current())
        loc=TopLoc_Location()
        mesh=BRep_Tool.Triangulation_s(face,loc)
        if mesh:
            tr=loc.Transformation()
            for i in range(1,mesh.NbTriangles()+1):
                ids=mesh.Triangle(i).Get()
                result.append([tuple(mesh.Node(j).Transformed(tr).Coord()) for j in ids])
        it.Next()
    return result


def add(ax,shape,color):
    # The painter's algorithm needs small planar triangles to avoid incorrect
    # overlap between the large tray and elevated PCB in this static preview.
    tris=[]
    pending=[np.array(t) for t in faces(shape)]
    while pending:
        pts=pending.pop()
        if max(np.linalg.norm(pts[i]-pts[(i+1)%3]) for i in range(3)) > 6:
            a,b,c=pts; ab=(a+b)/2;bc=(b+c)/2;ca=(c+a)/2
            pending.extend([np.array(t) for t in [(a,ab,ca),(ab,b,bc),(ca,bc,c),(ab,bc,ca)]])
        else:
            tris.append(pts)
    if not hasattr(ax,'_cad_triangles'):
        ax._cad_triangles=[]; ax._cad_colors=[]
    base=np.array(matplotlib.colors.to_rgb(color))
    light=np.array([-.3,-.4,1.0]); light/=np.linalg.norm(light)
    for tri in tris:
        pts=np.array(tri)
        normal=np.cross(pts[1]-pts[0],pts[2]-pts[0])
        norm=np.linalg.norm(normal)
        shade=.6+.4*abs(np.dot(normal,light))/norm if norm else .6
        ax._cad_triangles.append(tri);ax._cad_colors.append(base*shade)


def axes(ax, limits):
    ax.add_collection3d(Poly3DCollection(ax._cad_triangles,facecolors=ax._cad_colors,
                                        edgecolor='none',linewidth=0,alpha=1))
    ax.set_xlim(*limits[0]); ax.set_ylim(*limits[1]); ax.set_zlim(*limits[2])
    ax.set_box_aspect([b-a for a,b in limits])
    ax.view_init(elev=25,azim=-55)
    ax.set_xlabel('X / mm');ax.set_ylabel('Y / mm');ax.set_zlabel('Z / mm')
    ax.grid(False)


fig=plt.figure(figsize=(13,7),facecolor='#f4f6f8')
ax=fig.add_subplot(121,projection='3d')
for x,d,h,bore in [(0,6,12,2.5),(17,5,10,2.05),(36,10,40,3.3)]:
    add(ax,move(post(d,h,bore),x,0,0),'#cca457' if d<10 else '#aebac5')
axes(ax,((-8,46),(-12,12),(0,44)))
ax.set_title('固定圆柱试画件\nØ6×12 / Ø5×10 / Ø10×40',pad=12)
ax=fig.add_subplot(122,projection='3d')
tray=box(-12.5,-12,0,110,80,3)
holes=[(3.5,3.5),(61.5,3.5),(3.5,52.5),(61.5,52.5)]
for x,y in holes: tray=cut(tray,cylinder(x,y,-1,1.4,5))
for x in (-6,91):
    for y in (-6,62): tray=cut(tray,cylinder(x,y,-1,1.65,5))
add(ax,tray,'#afbac4')
pcb=box(0,0,13,85,56,1.6)
for x,y in holes:
    add(ax,move(post(5,10,2.05),x,y,3),'#cca457')
    pcb=cut(pcb,cylinder(x,y,12,1.35,4))
add(ax,pcb,'#37996d')
axes(ax,((-16,102),(-16,74),(0,45)))
ax.set_title('树莓派4B候选托板 110×80×3\n58×49孔距，M2.5×10固定柱',pad=12)
fig.text(0.5,0.035,'独立候选件 · 未装入总装 · PCB仅外形示意 · 尚未核对层间距、插头和散热器',ha='center',color='#8c4d2e',fontsize=12)
fig.subplots_adjust(left=.02,right=.98,top=.9,bottom=.12,wspace=.03)
fig.savefig(OUT/'固定柱与树莓派候选预览.png',dpi=160)
plt.close(fig)

reader=STEPControl_Reader()
reader.ReadFile(str(ROOT/'.local/mechanical/ODOMETRY_POD_D48_CONCEPT.step'))
reader.TransferRoots()
fig=plt.figure(figsize=(9,7),facecolor='#f4f6f8'); ax=fig.add_subplot(111,projection='3d')
solids=TopExp_Explorer(reader.OneShape(),TopAbs_SOLID)
index=0
while solids.More():
    add(ax,solids.Current(),'#323c48' if index==1 else '#b0becb')
    solids.Next();index+=1
axes(ax,((-18,80),(-28,44),(0,76)))
ax.set_title('被动编码轮模块概念\nØ48轮外形 / Ø6轴 / 双侧摆臂',pad=12)
fig.text(.5,.045,'轮子仅包络，无滚子细节；编码器待选；尚缺弹簧、止挡及完整紧固件',ha='center',fontsize=11,color='#8c4d2e')
fig.subplots_adjust(bottom=.14,top=.86)
fig.savefig(OUT/'编码轮模块概念预览.png',dpi=160)
plt.close(fig)
print('Rendered generated solids; assembly placement remains unverified.')
