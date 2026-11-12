"""Trace actual source dimensions to conditional design checks; no FEA claims."""
import csv
import json
import math
from collections import Counter
from pathlib import Path
from check_strength import shaft,gear,cantilever

ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/'docs/mechanical'


def main():
    j=json.loads((ROOT/'.local/mechanical/active_inventory.json').read_text(encoding='utf-8'))
    counts=Counter(c['path']+'|'+c['configuration'] for c in j['components'])
    rows=[]
    for key,p in j['parts'].items():
        name=Path(p['path']).name
        dims=[v for f in p['features'] for v in f['dimensions']]
        extrusions=[v['value_si']*1000 for f in p['features'] if f['type']=='Extrusion' for v in f['dimensions'] if v['name'].startswith('D1@凸台')]
        boxes=[b['box_m'] for b in p['bodies']]
        diam=sorted(set(round(2*v[-1]*1000,4) for b in p['bodies'] for v in b['cylinders']))
        material='6061-T6 proposed; certificates and load path pending'
        status='NOT RELEASED: actual load path, support and net section pending'
        if p['type']==2:material='assembly';status='Use child-instance load path, not assembly bounding box'
        elif name=='示例.SLDPRT':material='external workstation reference';status='Excluded from vehicle structure/mass'
        elif any(v in name for v in ['轴2','齿轮轴','齿条轴','圆柱齿轮','rack spur','1096']):
            material='45 steel / S45C proposed; heat treatment and certificate pending'
            status='Conditional static checks only; fatigue, keyway, bearing fit and real torque pending'
        elif name.startswith(('35.','42.','80l.')) or any(v in name for v in ['单轴舵机','相机','联轴器','mxl']):
            material='Purchased item; use exact supplier specification'
            status='Vendor torque-speed / shaft load / rating not supplied'
        elif name in ['滑轨.SLDPRT','滑轨滑块.SLDPRT']:
            material='Purchased linear guide/block'
            status='MGN5 geometry; two parallel rails observed; pitch/roll load split pending'
        if name=='滑轨长板.SLDPRT':status='TWO DISCONNECTED SOLIDS: check side-plate bridging; do not model as continuous beam'
        rows.append(dict(file=name,path=p['path'],instances=counts[key],kind=p['type'],
                         body_count=len(boxes),boxes_mm=[[round(v*1000,4) for v in b] for b in boxes],
                         cylinder_diameters_mm=diam,extrusions_mm=extrusions,proposed_material=material,status=status))
    torque=15*.0980665
    ft=1.5*torque*1000/15
    f_normal=ft/math.cos(math.radians(20))
    axle_cases=[dict(part='夹爪齿轮轴',assumed_support_span_mm=42,**shaft(d,f_normal,42,torque*1000)) for d in (5,8)]
    rack_cases=[]
    for t in (.3,.5,torque):
        fn=1.5*t*1000/10/math.cos(math.radians(20))
        # 10mm overhang assumption; shaft helper M=F*L/4, equivalent L=40.
        for d in (5,8):
            s=shaft(d,fn,40,t*1000)
            rack_cases.append(dict(d_mm=d,torque_Nm=t,overhang_assumed_mm=10,
                                   sigma_vm_MPa=s['sigma_vm_MPa'],note='Overhang stress only; helper deflection not used'))
    # Design envelope below is selected for sensitivity, not a measured robot mass.
    plate_cases=[dict(thickness_mm=t,span_mm=L,**cantilever(8*9.81*2/2,L,50,t))
                 for L in (60,90) for t in (2,4,6)]
    D,d,n,G=5,.5,10,79000
    k=G*d**4/(8*D**3*n);C=D/d;wahl=(4*C-1)/(4*C-4)+.615/C
    spring_forces=[k*6,k*(6+8*16/30)]
    spring_stress=[wahl*8*f*D/(math.pi*d**3) for f in spring_forces]
    column_area=math.pi*(10**2-3.3**2)/4
    column_inertia=math.pi*(10**4-3.3**4)/64
    result=dict(status='CONDITIONAL_DESIGN_CHECKS_NOT_FULL_RELEASE',source=j['path'],
                source_components=len(j['components']),source_unique_documents=len(j['parts']),
                gripper_axle_cases=axle_cases,rack_axle_cases=rack_cases,
                actual_gear_m1p5_z20_b5=gear(torque*1000,1.5,20,5,1.5,False),
                actual_gear_m1_z20_b10=gear(torque*1000,1,20,10,1.5,True),
                belt_axle_d8_L44p5=shaft(8,120,44.5,.6971918519*1000),
                spring=dict(wire_mm=d,mean_diameter_mm=D,active_turns=n,rate_N_mm=k,
                            installed_force_N=spring_forces[0],max_force_N=spring_forces[1],
                            corrected_shear_MPa=spring_stress,wheel_initial_preload_N=2*spring_forces[0]*16/30,
                            wheel_preload_at_8mm_N=2*spring_forces[1]*16/30,
                            note='G assumed 79GPa; 65Mn/music wire vendor fatigue rating and end coils pending'),
                plate_cantilever_sensitivity=plate_cases,
                plate_sensitivity_assumptions=dict(vehicle_design_example_kg=8,dynamic_factor=2,
                     strip_load_N=8*9.81*2/2,strip_width_mm=50,cantilever_lengths_mm=[60,90],
                     note='Sensitivity only; not measured vehicle mass or validated chassis load distribution'),
                column_sensitivity=dict(one_column_assumed_load_N=8*9.81*2/2,
                     axial_stress_MPa=(8*9.81*2/2)/column_area,
                     Euler_pinned_critical_N=math.pi**2*68900*column_inertia/70**2,
                     note='Straight column only; thread engagement, preload, holes, joints and plate flexure pending'),
                material_acceptance_targets=dict(aluminium_yield_min_MPa=240,steel_yield_min_MPa=355,
                                                 static_safety_factor_target=2,
                                                 note='Procurement design targets, not measured/certified material values'))
    OUT.mkdir(exist_ok=True)
    (OUT/'实际几何条件校核.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
    with (OUT/'实际装配零件覆盖.csv').open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    (OUT/'实际尺寸与材料清单.json').write_text(json.dumps(rows,ensure_ascii=False,indent=2),encoding='utf-8')
    print(json.dumps(result,ensure_ascii=False,indent=2))


if __name__=='__main__':main()
