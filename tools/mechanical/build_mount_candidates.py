"""Build editable STEP candidates without modifying any source SLDASM/SLDPRT.

Units: mm. This is candidate geometry, not a checked vehicle assembly.
Requires cadquery-ocp 7.7.2. CAD verification checks B-rep validity and
STEP re-import volume, not assembly interference or fabrication readiness.
"""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
local_runtime = ROOT / '.local/mechanical/python'
if local_runtime.exists():
    sys.path.insert(0, str(local_runtime))
    _dll_handles = [os.add_dll_directory(str(p)) for p in
                    sorted({p.parent.resolve() for p in local_runtime.rglob('*.dll')})]

from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepGProp import BRepGProp
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder
from OCP.GProp import GProp_GProps
from OCP.gp import gp_Ax1, gp_Ax2, gp_Dir, gp_Pnt, gp_Trsf, gp_Vec
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPControl import STEPControl_AsIs, STEPControl_Reader, STEPControl_Writer
from OCP.BRep import BRep_Builder
from OCP.TopoDS import TopoDS_Compound


def box(x, y, z, a, b, c):
    return BRepPrimAPI_MakeBox(gp_Pnt(x, y, z), a, b, c).Shape()


def cylinder(x, y, z, r, h, direction=(0, 0, 1)):
    return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x, y, z), gp_Dir(*direction)), r, h).Shape()


def cut(a, b):
    operation = BRepAlgoAPI_Cut(a, b)
    operation.Build()
    assert operation.IsDone(), 'Boolean subtraction failed'
    return operation.Shape()


def fuse(a, b):
    operation = BRepAlgoAPI_Fuse(a, b)
    operation.Build()
    assert operation.IsDone(), 'Boolean union failed'
    return operation.Shape()


def move(shape, x, y, z):
    t = gp_Trsf()
    t.SetTranslation(gp_Vec(x, y, z))
    return BRepBuilderAPI_Transform(shape, t, True).Shape()


def compound(shapes):
    builder = BRep_Builder()
    result = TopoDS_Compound()
    builder.MakeCompound(result)
    for shape in shapes:
        builder.Add(result, shape)
    return result


def volume(shape):
    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape, props)
    return props.Mass()


def post(diameter, height, drill):
    return cut(cylinder(0, 0, 0, diameter / 2, height),
               cylinder(0, 0, -1, drill / 2, height + 2))


def slot(x, y, z, total_length, width, height):
    distance = total_length - width
    a = cylinder(x-distance/2, y, z, width/2, height)
    b = cylinder(x+distance/2, y, z, width/2, height)
    return fuse(fuse(a, b), box(x-distance/2, y-width/2, z, distance, width, height))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--out', type=Path, default=ROOT / 'sw模型/设计候选_20261106')
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    report = []

    def save(name, shape, description, expected=None):
        assert not shape.IsNull()
        assert BRepCheck_Analyzer(shape).IsValid(), name
        v = volume(shape)
        if expected is not None:
            assert math.isclose(v, expected, rel_tol=1e-8), (name, v, expected)
        writer = STEPControl_Writer()
        writer.Transfer(shape, STEPControl_AsIs)
        path = args.out / (name + '.step')
        # OCCT 7.7 uses an ANSI file API on Windows: write to an ASCII scratch path.
        scratch = ROOT / '.local/mechanical' / (name + '.step')
        assert writer.Write(str(scratch)) == IFSelect_RetDone
        reader = STEPControl_Reader()
        assert reader.ReadFile(str(scratch)) == IFSelect_RetDone
        reader.TransferRoots()
        imported = reader.OneShape()
        assert BRepCheck_Analyzer(imported).IsValid()
        assert math.isclose(volume(imported), v, rel_tol=1e-7)
        path.write_bytes(scratch.read_bytes())
        report.append(dict(file=path.name, description=description, volume_mm3=v,
                           brep_valid=True, step_roundtrip_valid=True,
                           sha256=hashlib.sha256(path.read_bytes()).hexdigest()))
        return shape

    p407 = save('F407_POST_D6_H12_M3', post(6, 12, 2.5),
                '候选黄铜圆柱：Ø6×12，Ø2.5为M3底孔表示；两端攻丝深5，不含螺纹牙型。',
                math.pi*(6**2-2.5**2)/4*12)
    ppi = save('PI4_POST_D5_H10_M2P5', post(5, 10, 2.05),
               '候选黄铜圆柱：Ø5×10，Ø2.05为M2.5底孔表示；两端攻丝深4。',
               math.pi*(5**2-2.05**2)/4*10)
    save('CHASSIS_COLUMN_D10_H40_CLEAR_M3', post(10, 40, 3.3),
         '圆柱试画件：6061-T6，Ø10×40，Ø3.3通孔；40mm仅为样件高度，未匹配现有层间距。',
         math.pi*(10**2-3.3**2)/4*40)

    pi_holes = [(3.5, 3.5), (61.5, 3.5), (3.5, 52.5), (61.5, 52.5)]
    support_holes = [(-6, -6), (91, -6), (-6, 62), (91, 62)]
    tray = box(-12.5, -12, 0, 110, 80, 3)
    for x, y in pi_holes:
        tray = cut(tray, cylinder(x, y, -1, 1.4, 5))
    for x, y in support_holes:
        tray = cut(tray, cylinder(x, y, -1, 1.65, 5))
    save('PI4_TRAY_110_80_T3', tray,
         '候选6061-T6托板110×80×3；4×Ø2.8孔对应官方58×49孔距；4×Ø3.3外围孔待匹配底盘。')
    pcb = box(0, 0, 13, 85, 56, 1.6)
    for x, y in pi_holes:
        pcb = cut(pcb, cylinder(x, y, 12, 1.35, 4))
    # This deliberately excludes connectors/heatsink/cables, documented in the report.
    save('PI4_MOUNT_CANDIDATE', compound([tray, pcb] + [move(ppi, x, y, 3) for x, y in pi_holes]),
         '树莓派安装候选；PCB仅外形占位，未建USB/网口/散热器/线缆，不能作完整干涉验收。')

    tray407 = box(-50, -40, 0, 100, 80, 3)
    for x in (-32, 32):
        for y in (-30, 30):
            tray407 = cut(tray407, slot(x, y, -1, 20, 3.3, 5))
    save('F407_ADAPTER_100_80_T3_UNCONFIRMED', tray407,
         '通用转接托板候选100×80×3，4个20×3.3长孔；不代表407实际孔位，需配可调桥条。')
    bridge = box(-45, -6, 0, 90, 12, 3)
    bridge = cut(bridge, slot(0, 0, -1, 65, 3.3, 5))
    save('F407_ADAPTER_BRIDGE_90_12_T3', bridge,
         '可调桥条90×12×3，中部65×3.3长孔；与托板构成两级调节，待确认板卡后装柱。')

    # Odometry concept: separate module, unplaced in vehicle coordinates.
    base = box(-12, -22, 65, 80, 44, 4)
    for x in (-4, 60):
        for y in (-15, 15):
            base = cut(base, cylinder(x, y, 64, 1.65, 6))
    arms = []
    for y in (-12, 6):
        arm = box(-8, y, 16, 72, 6, 16)
        arm = cut(arm, cylinder(0, y-1, 24, 3.1, 8, (0,1,0)))
        arm = cut(arm, cylinder(50, y-1, 24, 6, 8, (0,1,0)))
        arms.append(arm)
    wheel = cut(cylinder(50, -5, 24, 24, 10, (0,1,0)),
                cylinder(50, -6, 24, 3, 12, (0,1,0)))
    shaft = cylinder(50, -16, 24, 3, 56, (0,1,0))
    bearings = [cut(cylinder(50, y, 24, 6, 4, (0,1,0)),
                    cylinder(50, y-1, 24, 3, 6, (0,1,0))) for y in (-11,7)]
    brackets = [cut(box(-8, y, 16, 16, 5, 49),
                    cylinder(0, y-1, 24, 3, 7, (0,1,0))) for y in (-20,15)]
    pivot = cylinder(0, -22, 24, 3, 44, (0,1,0))
    # Encoder is only an envelope; actual coupling/mount is pending selection.
    encoder = cylinder(50, 20, 24, 10, 20, (0,1,0))
    encoder = cut(encoder, cylinder(50, 19, 24, 3.5, 23, (0,1,0)))
    save('ODOMETRY_POD_D48_CONCEPT', compound([base, wheel, shaft, pivot, encoder] + arms + bearings + brackets),
         'Ø48×10被动全向轮方案占位，Ø6轴，两只MR126(6×12×4)轴承，双侧6mm摆臂。'
         '编码器仅Ø20×20占位；尚缺弹簧/止挡/联轴器和真实安装孔；不可直接加工。')
    (args.out / 'geometry_verification.json').write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding='utf-8')
    print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
