"""SI-derived N/mm/MPa preliminary sizing. No measured vehicle inputs assumed.

Run: python tools/mechanical/check_strength.py [--inputs PATH] [--out PATH]
Numbers are a deliberately UNCONFIRMED example envelope, not CAD acceptance.
"""
import argparse
import csv
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def shaft(d, force, span, torque, kb=1.7, kt=1.4):
    # Central point load on a simply supported solid shaft. N, mm, Nmm, MPa.
    inertia = math.pi*d**4/64
    moment = force*span/4
    bend = kb*32*moment/(math.pi*d**3)
    shear = kt*16*torque/(math.pi*d**3)
    return dict(d_mm=d, M_Nmm=moment, sigma_vm_MPa=math.hypot(bend, math.sqrt(3)*shear),
                deflection_mm=force*span**3/(48*206000*inertia),
                twist_deg=torque*span/(79000*2*inertia)*180/math.pi)


def cantilever(force, length, width, thickness):
    return dict(sigma_MPa=6*force*length/(width*thickness**2),
                deflection_mm=4*force*length**3/(68900*width*thickness**3))


def gear(torque, module, teeth, width, factor, rack):
    radius = module*teeth/2
    alpha = math.radians(20)
    ft = factor*torque/radius
    y = math.pi*(0.154-0.912/teeth)  # Lewis Y=m convention; avoid extra pi.
    rho = radius*math.sin(alpha)
    reff = rho if rack else rho/2  # Equal gears, at the pitch point.
    reduced_e = 206000/(2*(1-0.3**2))
    return dict(Ft_N=ft, Fr_N=ft*math.tan(alpha), sigma_Lewis_MPa=ft/(width*module*y),
                Hertz_pitch_MPa=math.sqrt(ft/math.cos(alpha)*reduced_e/(math.pi*width*reff)))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--inputs', type=Path, default=ROOT/'docs/mechanical/工况输入_待确认.json')
    parser.add_argument('--out', type=Path, default=ROOT/'docs/mechanical/初算结果.json')
    args = parser.parse_args()
    p = json.loads(args.inputs.read_text(encoding='utf-8'))
    assert p['status'] in ('UNCONFIRMED_EXAMPLE','PARTIALLY_CONFIRMED'), 'Update the model review before declaring verified inputs'
    for key in ('vertical_moving_mass_kg','horizontal_moving_mass_kg','dynamic_factor','shaft_span_mm'):
        assert p[key] > 0
    assert p['dynamic_factor'] >= 1
    assert p['vertical_moving_mass_kg'] >= p['payload_mass_kg']
    assert p['horizontal_moving_mass_kg'] >= p['payload_mass_kg']
    assert 0 < p['belt_efficiency'] <= 1
    fv = p['dynamic_factor']*(p['vertical_moving_mass_kg']*(9.81+p['vertical_accel_m_s2'])+p['vertical_friction_N'])
    fh = p['dynamic_factor']*(p['horizontal_moving_mass_kg']*p['horizontal_accel_m_s2']+p['horizontal_friction_N'])
    r = p['pulley_teeth']*p['belt_pitch_mm']/(2*math.pi)
    torque = fv*r
    tight = p['belt_preload_each_span_N']+fv/2
    slack = p['belt_preload_each_span_N']-fv/2
    assert slack > 0, 'Example loses belt tension; increase preload or change layout'
    eccentric_moment = p['dynamic_factor']*p['vertical_moving_mass_kg']*(9.81+p['vertical_accel_m_s2'])*p['payload_offset_mm']
    block_load = p['guide_transverse_force_N']/2 + eccentric_moment/p['block_spacing_mm']
    key_force = 2*p['example_output_torque_Nm']*1000/p['key_shaft_d_mm']
    effective_key_length = p['key_length_mm']-p['key_width_mm']
    assert effective_key_length > 0
    bolt_positions = [(-15,-10),(-15,10),(15,-10),(15,10)]
    # Tension from overturning around x; shear from direct F. No preload/friction credit.
    bolt_tension = eccentric_moment*10/sum(y*y for x,y in bolt_positions)
    bolt_shear = fv/len(bolt_positions)
    bolt_vm = math.hypot(bolt_tension/5.03, math.sqrt(3)*bolt_shear/5.03)
    results = dict(status='PRELIMINARY_UNCONFIRMED_NOT_VEHICLE_ACCEPTANCE', inputs=p,
        belt=dict(pitch_radius_mm=r, vertical_design_force_N=fv, horizontal_design_force_N=fh,
                  vertical_shaft_torque_Nm=torque/1000,
                  vertical_motor_torque_min_Nm=torque/1000/p['belt_efficiency'],
                  rpm_at_speed=p['vertical_speed_mm_s']/(p['pulley_teeth']*p['belt_pitch_mm'])*60,
                  tight_N=tight, slack_N=slack, pulley_radial_load_N=tight+slack,
                  required_catalog_working_tension_N=tight),
        motor_sensitivity=[dict(available_torque_at_required_rpm_Nm=t,
                                max_vertical_moving_mass_kg=(t*1000*p['belt_efficiency']/r/p['dynamic_factor']-p['vertical_friction_N'])/(9.81+p['vertical_accel_m_s2']))
                           for t in (0.2,0.3,0.4)],
        shafts=[shaft(d,tight+slack,p['shaft_span_mm'],torque) for d in (6,8,10,12)],
        cantilever_plates=[dict(thickness_mm=t,**cantilever(fv,80,30,t)) for t in (3,4,6,8,10)],
        gears=dict(rack_pinion_m1_z20_b10=gear(p['example_output_torque_Nm']*1000,1,20,10,1.5,True),
                   equal_pair_m1p5_z20_b10=gear(p['example_output_torque_Nm']*1000,1.5,20,10,1.5,False)),
        key=dict(effective_length_mm=effective_key_length,force_N=key_force,
                 shear_MPa=key_force/(p['key_width_mm']*effective_key_length),
                 bearing_MPa=key_force/(0.5*p['key_height_mm']*effective_key_length)),
        guides=dict(overturning_moment_Nm=eccentric_moment/1000,
                    max_block_reaction_N=block_load, minimum_C0_per_block_N=3*block_load,
                    note='Two blocks, pitch/yaw moment resolved by 60mm spacing; roll and combined load remain pending.'),
        four_M3_bracket_example=dict(tension_per_extreme_bolt_N=bolt_tension,
                                    shear_per_bolt_N=bolt_shear,combined_vm_MPa=bolt_vm,
                                    note='30x20mm pattern; bolt shank only. Thread stripping, slip, prying and plate bearing pending.'),
        odometry=dict(wheel_diameter_mm=48, example_counts_per_rev=4096,
                      distance_quantum_mm=math.pi*48/4096,
                      spring_preload_N=4, spring_rate_N_mm=0.5, travel_mm=8,
                      lever_arm_mm=50, spring_location_mm=45,
                      encoder_note='4096 counts/rev is a sensitivity example, not selected hardware.'),
        unresolved=['All vehicle CAD dimensions and active configurations',
                    'Material certificates, fatigue life, hardness and heat treatment',
                    'Actual actuator torque-speed and fault/stall/impact loads',
                    'All per-instance shaft, bearing, fastener and bracket interfaces',
                    'Belt working rating, stiffness, tooth jump and vendor tension method',
                    'Guide roll moment, multi-axis combined loads, stiffness and life',
                    'Global chassis load cases, support reactions and tip-over stability'])
    args.out.parent.mkdir(parents=True,exist_ok=True)
    args.out.write_text(json.dumps(results,ensure_ascii=False,indent=2),encoding='utf-8')
    with args.out.with_suffix('.csv').open('w',encoding='utf-8-sig',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=list(results['shafts'][0]))
        writer.writeheader(); writer.writerows(results['shafts'])
    # Independent closed-form scaling and zero-load boundary checks, not solver validation.
    assert shaft(8,0,80,0)['sigma_vm_MPa'] == 0
    assert shaft(8,0,80,0)['deflection_mm'] == 0
    a=shaft(8,100,80,1000); b=shaft(16,100,80,1000)
    assert math.isclose(a['sigma_vm_MPa']/b['sigma_vm_MPa'],8)
    assert math.isclose(a['deflection_mm']/b['deflection_mm'],16)
    assert math.isclose(cantilever(100,80,30,4)['deflection_mm']/cantilever(100,80,30,8)['deflection_mm'],8)
    assert math.isclose(gear(3000,1,20,10,1.5,True)['sigma_Lewis_MPa'],132.14,
                        abs_tol=0.01)
    print('Preliminary calculation and boundary/scaling checks complete. Actual assembly NOT verified.')


if __name__ == '__main__':
    main()
