"""Install two compact pod candidates and below-plate reinforcement frames."""
import json
from pathlib import Path
import sys
import pythoncom
import win32com.client
from sw_api import call,get,connect
from build_sw_mounts import ASSEMBLY,OUT,new_part,profile,circle,finish,post,activate,save
from place_sw_mounts import load


def frame(sw):
    doc=new_part(sw)
    def draw(sm):
        call(sm,'CreateCornerRectangle',-.043,-.032,0,.043,.032,0)
        call(sm,'CreateCornerRectangle',-.035,-.015,0,.035,.015,0)
        for x in (-29,15):
            for y in (-26,26): circle(sm,x,y,1.65)
    profile(doc,draw)
    return finish(sw,doc,'ODO_REINFORCEMENT_86x64_T3_R2',3,'6061-T6; 70x30 window; M3 through bolt clamp; candidate')


def main():
    sys.stdout.reconfigure(encoding='utf-8')
    sw=connect();assembly=get(sw,'ActiveDoc')
    if Path(call(assembly,'GetPathName')).resolve()!=ASSEMBLY.resolve(): raise RuntimeError('Wrong source')
    if not (OUT/'ODO_SUPPORT_D6_H33_M3_PILOT.SLDPRT').exists(): post(sw,'ODO_SUPPORT_D6_H33_M3_PILOT',6,33,2.5)
    if not (OUT/'ODO_REINFORCEMENT_86x64_T3_R2.SLDPRT').exists(): frame(sw)
    if not (OUT/'ODOMETRY_COMPACT_D48_R4.SLDPRT').exists():
        doc=load(sw,OUT/'ODOMETRY_COMPACT_D48_R4.step');save(doc,OUT/'ODOMETRY_COMPACT_D48_R4.SLDPRT')
    activate(sw,assembly)
    if any('ODOMETRY_COMPACT_D48' in get(c,'Name2') for c in call(assembly,'GetComponents',True)):
        raise RuntimeError('Pod layout already started; inspect before repeating')
    ident=[1,0,0,0,1,0,0,0,1]
    rot=[0,-1,0,1,0,0,0,0,1]
    plans=[('ODOMETRY_COMPACT_D48_R4',-22,-108,-88,ident),
           ('ODOMETRY_COMPACT_D48_R4',-108,30,-88,rot),
           ('ODO_REINFORCEMENT_86x64_T3_R2',1,-108,-75,ident),
           ('ODO_REINFORCEMENT_86x64_T3_R2',-108,7,-75,rot)]
    for x in (-28,16):
        for y in (-134,-82):plans.append(('ODO_SUPPORT_D6_H33_M3_PILOT',x,y,-70,ident))
    for x in (-134,-82):
        for y in (36,-8):plans.append(('ODO_SUPPORT_D6_H33_M3_PILOT',x,y,-70,ident))
    mu=call(sw,'GetMathUtility');rows=[]
    for name,x,y,z,r in plans:
        path=OUT/(name+'.SLDPRT');load(sw,path);activate(sw,assembly)
        c=call(assembly,'AddComponent5',str(path),0,'',False,'',x/1000,y/1000,z/1000)
        if not c:raise RuntimeError('Insert failed')
        data=r+[x/1000,y/1000,z/1000,1,0,0,0]
        t=call(mu,'CreateTransform',win32com.client.VARIANT(pythoncom.VT_ARRAY|pythoncom.VT_R8,data))
        assert call(c,'SetTransformAndSolve2',t)
        call(assembly,'ClearSelection2',True);assert call(c,'Select2',False,0);call(assembly,'FixComponent')
        actual=list(get(get(c,'Transform2'),'ArrayData'))
        assert max(abs(a-b) for a,b in zip(actual[:13],data[:13]))<1e-8
        rows.append(dict(name=get(c,'Name2'),transform=actual,fixed=call(c,'IsFixed')))
        print('PLACED',rows[-1]['name'],flush=True)
    call(assembly,'ClearSelection2',True);call(assembly,'ForceRebuild3',False);save(assembly,ASSEMBLY)
    (OUT/'odometry_placement_verification.json').write_text(json.dumps(rows,ensure_ascii=False,indent=2),encoding='utf-8')


if __name__=='__main__':main()
