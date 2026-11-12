"""Compact floating-pod candidate fitted to measured chassis geometry, mm.

Generic encoder and omni-wheel envelopes remain unselected purchased items.
Ten active spring turns are geometric simplification, not a production drawing.
"""
import json
import math
from pathlib import Path
from build_mount_candidates import box,cylinder,cut,fuse,compound,post,volume
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeEdge,BRepBuilderAPI_MakeWire,BRepBuilderAPI_MakeFace
from OCP.BRepOffsetAPI import BRepOffsetAPI_MakePipe
from OCP.GeomAPI import GeomAPI_PointsToBSpline
from OCP.Geom import Geom_Circle
from OCP.TColgp import TColgp_Array1OfPnt
from OCP.gp import gp_Pnt,gp_Ax2,gp_Dir
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.STEPControl import STEPControl_Writer,STEPControl_Reader,STEPControl_AsIs
from OCP.IFSelect import IFSelect_RetDone
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.BRepBndLib import BRepBndLib
from OCP.Bnd import Bnd_Box

ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/'sw模型/asm/总装4asm - 副本/新增设计_20261106'


def spring(x,y):
    wire_d=.5; mean_radius=2.5; turns=10; height=18.5
    points=TColgp_Array1OfPnt(1,361)
    for i in range(361):
        a=2*math.pi*turns*i/360
        points.SetValue(i+1,gp_Pnt(x+mean_radius*math.cos(a),y+mean_radius*math.sin(a),32.25+height*i/360))
    curve=GeomAPI_PointsToBSpline(points).Curve()
    path=BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(curve).Edge()).Wire()
    tangent=gp_Dir(0,mean_radius,height/(2*math.pi*turns))
    circle=Geom_Circle(gp_Ax2(gp_Pnt(x+mean_radius,y,32.25),tangent),wire_d/2)
    profile=BRepBuilderAPI_MakeFace(BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(circle).Edge()).Wire()).Face()
    swept=BRepOffsetAPI_MakePipe(path,profile).Shape()
    assert BRepCheck_Analyzer(swept).IsValid()
    return swept


def main():
    base=cut(box(-10,-32,51,54,64,4),box(8,-6,50,40,12,6))
    for x in (-6,38):
        for y in (-26,26): base=cut(base,cylinder(x,y,50,1.65,6))
    for y in (-9,9): base=cut(base,cylinder(16,y,50,1.1,6))
    for y in (-20,15):
        bracket=cut(box(-8,y,18,16,5,33),cylinder(0,y-1,24,3.1,7,(0,1,0)))
        base=fuse(base,bracket)
    arms=[]
    for y in (-12,6):
        a=box(-8,y,16,52,6,16)
        a=cut(a,cylinder(0,y-1,24,4,8,(0,1,0)))
        a=cut(a,cylinder(30,y-1,24,6,8,(0,1,0)))
        arms.append(a)
    fork=fuse(fuse(arms[0],arms[1]),box(-8,-6,16,8,12,16))
    fork=cut(fork,cylinder(0,-13,24,3.1,26,(0,1,0)))
    wheel=cut(cylinder(30,-5,24,24,10,(0,1,0)),cylinder(30,-6,24,3,12,(0,1,0)))
    axle=cylinder(30,-16,24,3,32,(0,1,0))
    pivot=cylinder(0,-22,24,3,44,(0,1,0))
    bearings=[cut(cylinder(30,y,24,6,4,(0,1,0)),cylinder(30,y-1,24,3,6,(0,1,0))) for y in (-11,7)]
    bushes=[cut(cylinder(0,y,24,4,6,(0,1,0)),cylinder(0,y-1,24,3.015,8,(0,1,0))) for y in (-12,6)]
    # Compact non-contact magnetic encoder envelope, not a frozen PCB product.
    encoder=box(24,20,20,12,1.6,12)
    for x in (26,34):
        for z in (22,30): encoder=cut(encoder,cylinder(x,19,z,1,4,(0,1,0)))
    magnet=cylinder(30,16,24,3,2,(0,1,0))
    springs=[spring(16,y) for y in (-9,9)]
    guides=[cylinder(16,y,32,1,19) for y in (-9,9)]
    parts=[base,fork,wheel,axle,pivot,encoder,magnet]+bearings+bushes+springs+guides
    names=['frame','fork','wheel_envelope','axle','pivot','encoder_PCB','magnet',
           'bearing_L','bearing_R','bush_L','bush_R','spring_L','spring_R','guide_L','guide_R']
    internal=[]
    boxes=[]
    for p in parts:
        bb=Bnd_Box();BRepBndLib.Add_s(p,bb);boxes.append(bb)
    for i,p in enumerate(parts):
        for j in range(i):
            if boxes[i].IsOut(boxes[j]):continue
            common=BRepAlgoAPI_Common(p,parts[j]).Shape()
            v=abs(volume(common))
            if v>1e-4:internal.append(dict(parts=[names[i],names[j]],volume_mm3=v))
    assert not internal,internal
    shape=compound(parts)
    assert BRepCheck_Analyzer(shape).IsValid()
    scratch=ROOT/'.local/mechanical/ODOMETRY_COMPACT_D48_R4.step'
    writer=STEPControl_Writer();writer.Transfer(shape,STEPControl_AsIs)
    assert writer.Write(str(scratch))==IFSelect_RetDone
    reader=STEPControl_Reader();assert reader.ReadFile(str(scratch))==IFSelect_RetDone
    reader.TransferRoots();assert BRepCheck_Analyzer(reader.OneShape()).IsValid()
    assert math.isclose(volume(reader.OneShape()),volume(shape),rel_tol=1e-6)
    (OUT/scratch.name).write_bytes(scratch.read_bytes())
    k=79000*.5**4/(8*5**3*10)
    info=dict(status='CANDIDATE_STATIC_LAYOUT_NOT_MANUFACTURING_RELEASE',
              wheel_diameter_mm=48,wheel_width_mm=10,axle_mm=6,bearing='MR126 6x12x4',
              encoder_envelope_mm=[12,12,1.6],magnet_envelope='diametrically magnetized D6x2; product not selected',
              pivot_bushing='6x8x6, bore/shaft fit to be specified',
              wheel_arm_mm=30,spring_arm_mm=16,wheel_travel_design_mm=8,
              spring_wire_mm=.5,spring_mean_diameter_mm=5,spring_active_turns=10,
              spring_rate_N_mm=k,spring_free_length_mm=25,spring_installed_length_mm=19,
              wheel_preload_two_springs_N=2*k*6*16/30,
              wheel_rate_N_mm=2*k*(16/30)**2,
              internal_solid_interferences=internal,
              nominal_free_wheel_floor_m=-.088,drive_wheel_exact_min_z_m=-.08508120218,
              required_bottom_windows_mm=[dict(xmin=-34,xmax=36,ymin=-123,ymax=-93),
                                          dict(xmin=-123,xmax=-93,ymin=-28,ymax=42)],
              model_volume_mm3=volume(shape),
              unresolved=['Purchased encoder dimensions/output not frozen','Wheel rollers/hub not detailed',
                          'Bearing retention, screws and closed spring ends need production detailing',
                          'Full travel, side impact, real preload and loaded rolling diameter need verification'])
    (OUT/'odometry_design_parameters.json').write_text(json.dumps(info,ensure_ascii=False,indent=2),encoding='utf-8')
    print(json.dumps(info,ensure_ascii=False,indent=2))


if __name__=='__main__':main()
