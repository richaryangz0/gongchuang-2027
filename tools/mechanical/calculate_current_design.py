"""Reproducible conditional static design calculations; N, mm, MPa.

No FEA, material certificate, motor torque curve or endurance test is implied.
"""
import math,json
from pathlib import Path
from check_strength import gear

ROOT=Path(__file__).resolve().parents[2];OUT=ROOT/'docs/mechanical';OUT.mkdir(exist_ok=True)
SY_STEEL=355.;SY_AL=240.;KS=1.5;KT=2.;SERVO=15*.0980665

def shaft(d,F,M,T,L=0):
 I=math.pi*d**4/64;sig=32*M/(math.pi*d**3);tau_t=16*T/(math.pi*d**3);tau_v=16*F/(3*math.pi*d**2)
 vm=math.sqrt(sig**2+3*(tau_t+tau_v)**2)
 return dict(d_mm=d,bending_MPa=sig,torsion_MPa=tau_t,transverse_shear_MPa=tau_v,nominal_vm_MPa=vm,
             local_vm_envelope_MPa=KT*vm,static_safety_factor=SY_STEEL/(KT*vm) if vm else None,
             twist_bound_deg=32*T*L/(math.pi*80000*d**4)*180/math.pi)

def main():
 gr=[];T=SERVO*KS*1000;F=KS*SERVO*1000/15/math.cos(math.radians(20));L=37.;a=10.5;b=L-a
 bom=json.loads((OUT/'当前BOM原始记录_20261107.json').read_text(encoding='utf-8'))
 claw_mass=next(r['volume_mm3'] for r in bom if r['name']=='夹爪')*2700e-9
 jaw_force=T/30+KS*9.81*(claw_mass+.1)
 for name,multiple in [('夹爪输出轴',1.),('夹爪中间轴',2.)]:
  f=F*multiple;loads=[(f,a)]
  if name=='夹爪输出轴':loads.append((jaw_force,23.))
  r1=sum(force*(L-x)/L for force,x in loads);r2=sum(force*x/L for force,x in loads)
  M=max(r1*x-sum(force*(x-at) for force,at in loads if at<=x) for _,x in loads)
  s=shaft(10,max(r1,r2),M,T,L)
  s.update(part=name,force_N=f,bearing_reactions_N=[r1,r2],bearing_span_mm=L,load_offset_mm=a,
           load_point_deflection_bound_mm=sum(force for force,x in loads)*L**3/(48*205000*(math.pi*10**4/64)),
           transverse_loads_N_and_offsets_mm=loads,bearing_static_reference_factor=840/max(r1,r2),
           load_model='输出轴包含夹持反力及几何估重；中间轴两啮合力取同向叠加上界，不依赖夹角')
  gr.append(s)
 rack=[]
 for motorT in (.15,.3,.5):
  f=KS*motorT*1000/10/math.cos(math.radians(20));e=14.1;span=5.;r1=f*(1+e/span);r2=f*e/span
  s=shaft(10,r1,f*e,KS*motorT*1000);s.update(torque_assumption_Nm=motorT,force_N=f,bearing_reactions_N=[r1,r2],overhang_mm=e,
     bearing_span_mm=span,bearing_static_reference_factor=840/r1,clamp_end_d5=shaft(5,0,0,KS*motorT*1000))
  rack.append(s)
 keys=[]
 for name,t,l in [('夹爪齿轮键',SERVO,5),('夹爪输出轮毂键',SERVO,5),('齿条齿轮键',.5,5)]:
  ft=2*KS*t*1000/10;keys.append(dict(part=name,design_torque_Nm=KS*t,effective_length_mm=l,width_mm=3,height_mm=3,
    shear_MPa=ft/(3*l),bearing_MPa=ft/(1.5*l),note='夹爪轮毂及齿条A型3×3×8平键按直边有效长度5保守计算；齿轮B5按有效5'))
 frames=[];f=rack[-1]['force_N']
 for t in (2,3,4):
  sig=6*f*45.4/(35*t*t);frames.append(dict(backwall_thickness_mm=t,assumed_wall_width_mm=35,lever_mm=45.4,
    force_N=f,nominal_bending_MPa=sig,local_stress_envelope_MPa=KT*sig,static_safety_factor=SY_AL/(KT*sig),
    note='开口架按单背板悬臂包络，底部孔缘与整架扭转仍需验证'))
 pulley_r=30*2.032/(2*math.pi)
 lift=[dict(moving_mass_kg=m,speed_mm_s=v,rpm=v/(30*2.032)*60,
   required_motor_torque_Nm=2*(m*(9.81+.5)+5)*pulley_r/1000/.85) for m in (1,1.5,3) for v in (70,100)]
 spring_d=.5;D=5.;n=10;G=79000;k=G*spring_d**4/(8*D**3*n);C=D/spring_d;wahl=(4*C-1)/(4*C-4)+.615/C
 springs=[]
 for travel in (0,2.91879782,8):
  angle=math.asin(travel/30);contact=24+(8+16*math.sin(angle))/math.cos(angle);length=51-contact;fs=k*(25-length)
  springs.append(dict(wheel_travel_mm=travel,pivot_angle_deg=angle*180/math.pi,installed_length_mm=length,
    spring_force_each_N=fs,wheel_preload_N=2*fs*16/(30*math.cos(angle)),wahl_corrected_shear_MPa=wahl*8*fs*D/(math.pi*spring_d**3)))
 result=dict(status='设计计算；静强度条件校核；未完成全车制造放行',
   inputs=dict(payload_kg=.1,typical_speed_mm_s=70,max_speed_mm_s=100,motor='ALIENTEK PD35S1 CAN，24V；手册给电流上限，未给配套电机转矩曲线',
    servo_limit_kgf_cm=15,vehicle_mass_design_envelope_kg=8,shock_factor=KS,local_stress_envelope_factor=KT,
    steel_yield_procurement_min_MPa=SY_STEEL,al_yield_procurement_min_MPa=SY_AL,static_safety_target=2,
    claw_geometric_mass_kg=claw_mass,minimum_grip_lever_assumption_mm=30,
    strength_envelope_confirmation='已向用户询问偶发堵转及1万次目标，待回复；计算暂按堵转上限保守列出'),
   gripper_shafts=gr,rack_shaft_sensitivity=rack,keys=keys,
   unchanged_belt_shafts=[dict(part='轴2',span_assumption='保守取总长44.5，不是实测轴承跨距',**shaft(8,120,120*44.5/4,.6971918519*1000,44.5)),
     dict(part='轴2短',span_assumption='保守取总长34，不是实测轴承跨距',**shaft(8,120,120*34/4,.6971918519*1000,34))],
   gears=[dict(part='夹爪m1.5 z20 b5',**gear(SERVO*1000,1.5,20,5,KS,False)),
          dict(part='齿条m1 z20 b10',torque_assumption_Nm=.5,**gear(.5*1000,1,20,10,KS,True))],
   rack_motor_frame=frames,lift_drive_sensitivity=lift,springs=springs,
   manufacturing_constraints=['轴承座孔H7与轴h6由同一加工基准定义；键槽根部去毛刺、避免锐角',
    '6800参考公开额定载荷Cr1890N/C0r840N；采购密封型的具体保证值要达到选型值',
    '受力件6061-T6或45钢；板卡托板和编码器非受力支架用PETG打印',
    '底盘2mm板、开窗净截面、5mm级导轨具体型号、张紧力和全部连接件的真实载荷分配尚未完整验收'],
   unverified=['材料证明、加工公差及真实配合','PD35电机24V工作转矩曲线与运动件实际质量','齿面/齿根疲劳与反复堵转温升',
    '全行程硬干涉与电缆包络','四轮贴地悬挂模块的承载、孔位和采购报价','实物预压、滚动轮径、定位误差与标定'],
   sources={'NSK6800':'https://www.nsk.com/my-en/engineering/products/bearings/ball-bearings/deep-groove-ball-bearings/single-row-deep-groove-ball-bearings/6800-apn.html',
    'PD35S1':'https://www.openedv.com/docs/boards/stm32dj/ATK-PD35S1.html',
    'KHK':'https://khkgears.net/new/gear_knowledge/gear-tips/how-to-choose-gears.html'})
 # Scaling and zero-load invariants are independent of the implementation's output labels.
 assert shaft(10,0,0,0)['nominal_vm_MPa']==0
 assert abs(shaft(10,0,100,100)['nominal_vm_MPa']/shaft(20,0,100,100)['nominal_vm_MPa']-8)<1e-10
 assert abs(shaft(10,0,200,200)['nominal_vm_MPa']/shaft(10,0,100,100)['nominal_vm_MPa']-2)<1e-10
 path=OUT/'原生改轴条件校核_20261107.json';path.write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
 print(json.dumps({'gripper_safety':[s['static_safety_factor'] for s in gr],'rack_0p5_safety':rack[-1]['static_safety_factor'],'frame_2mm_safety':frames[0]['static_safety_factor'],'frame_4mm_safety':frames[-1]['static_safety_factor'],'spring_preload':[s['wheel_preload_N'] for s in springs]},indent=2))

if __name__=='__main__':main()
