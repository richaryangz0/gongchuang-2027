"""Replace R1 candidates and regenerate their owned window feature after interference review."""
import json
import sys
import pythoncom
import win32com.client
from sw_api import call,get,connect
from build_sw_mounts import ASSEMBLY,OUT,activate,save
from place_sw_mounts import load
from place_sw_odometry import frame


def main():
    sys.stdout.reconfigure(encoding='utf-8')
    sw=connect();assembly=get(sw,'ActiveDoc')
    if call(assembly,'GetPathName')!=str(ASSEMBLY):raise RuntimeError('Wrong assembly')
    newpod=OUT/'ODOMETRY_COMPACT_D48_R2.SLDPRT'
    newframe=OUT/'ODO_REINFORCEMENT_86x64_T3_R2.SLDPRT'
    if not newpod.exists():save(load(sw,OUT/'ODOMETRY_COMPACT_D48_R2.step'),newpod)
    if not newframe.exists():frame(sw)
    activate(sw,assembly)
    for old,new in [('ODOMETRY_COMPACT_D48.SLDPRT',newpod),('ODO_REINFORCEMENT_86x54_T3.SLDPRT',newframe)]:
        comp=next(c for c in call(assembly,'GetComponents',True) if call(c,'GetPathName').endswith('\\'+old))
        call(assembly,'ClearSelection2',True);assert call(comp,'Select2',False,0)
        assert call(assembly,'ReplaceComponents',str(new),'',True,True),'Replacement failed'
        print('REPLACED',old,new.name,flush=True)
    mu=call(sw,'GetMathUtility');rows=[]
    for c in call(assembly,'GetComponents',True):
        path=call(c,'GetPathName');name=get(c,'Name2')
        if '新增设计_20261106' not in path:continue
        t=list(get(get(c,'Transform2'),'ArrayData'))
        if path.endswith(newpod.name) and t[9]>-.05:t[10]=-.108
        if path.endswith(newframe.name) and t[9]>-.05:t[10]=-.108
        if 'ODO_SUPPORT_D6_H33' in path:
            if t[9]>-.06:t[10]=-.134 if t[10]<-.11 else -.082
            else:t[9]=-.134 if t[9]<-.1 else -.082
        transform=call(mu,'CreateTransform',win32com.client.VARIANT(pythoncom.VT_ARRAY|pythoncom.VT_R8,t))
        # Fixed components must float temporarily before a revised transform is solved.
        call(assembly,'ClearSelection2',True);call(c,'Select2',False,0);call(assembly,'UnfixComponent')
        assert call(c,'SetTransformAndSolve2',transform)
        call(assembly,'ClearSelection2',True);call(c,'Select2',False,0);call(assembly,'FixComponent')
        actual=list(get(get(c,'Transform2'),'ArrayData'))
        assert max(abs(a-b) for a,b in zip(actual,t))<1e-8
        rows.append(dict(name=name,path=path,transform=actual))
    plate=load(sw,ASSEMBLY.parent/'底盘下.SLDPRT');activate(sw,plate)
    f=call(plate,'FeatureByName','DESIGN_ODO_WINDOWS_20261106')
    assert f and call(f,'GetTypeName2') in ('Cut','ICE')
    call(plate,'ClearSelection2',True);assert call(f,'Select2',False,0)
    assert call(get(plate,'Extension'),'DeleteSelection2',1)
    save(plate,ASSEMBLY.parent/'底盘下.SLDPRT')
    activate(sw,assembly);call(assembly,'ForceRebuild3',False);save(assembly,ASSEMBLY)
    (OUT/'revised_placement_verification.json').write_text(json.dumps(rows,ensure_ascii=False,indent=2),encoding='utf-8')


if __name__=='__main__':main()
