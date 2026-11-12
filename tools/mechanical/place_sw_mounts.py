"""Place native candidates using recorded model coordinates, not guessed body axes."""
import json
from pathlib import Path
import sys
import pythoncom
import win32com.client
from sw_api import call,get,connect,byref_int
from build_sw_mounts import ASSEMBLY,OUT,save,activate


def load(sw,path):
    e,w=byref_int(),byref_int()
    if path.suffix.lower() in ('.step','.stp'):
        data=call(sw,'GetImportFileData',str(path))
        doc=call(sw,'LoadFile4',str(path),'',data,e)
    else:
        doc=call(sw,'OpenDoc6',str(path),1,1,'',e,w)
    if doc is None: raise RuntimeError(f'Cannot load {path}: {e.value}')
    return doc


def main():
    sys.stdout.reconfigure(encoding='utf-8')
    sw=connect();assembly=get(sw,'ActiveDoc')
    if Path(call(assembly,'GetPathName')).resolve()!=ASSEMBLY.resolve():
        raise RuntimeError('Wrong source assembly')
    adapter=OUT/'F407_ADAPTER_UNCONFIRMED.SLDPRT'
    if not adapter.exists():
        doc=load(sw,ASSEMBLY.parents[2]/'设计候选_20261106/F407_ADAPTER_100_80_T3_UNCONFIRMED.step')
        save(doc,adapter)
    activate(sw,assembly)
    plans=[]
    ident=[1,0,0,0,1,0,0,0,1]
    rot90=[0,1,0,-1,0,0,0,0,1]
    for x in (-90,90):
        for y in (-55,55): plans.append(('COLUMN_D10_H70_M4_PILOT',x,y,-70,ident))
    for x in (-35,35):
        for y in (-30,30): plans.append(('F407_POST_D6_H12_M3_PILOT',x,y,-70,ident))
    plans.append(('F407_ADAPTER_UNCONFIRMED',0,0,-58,ident))
    for x in (-125,-80):
        for y in (-40,30): plans.append(('TRAY_SUPPORT_D6_H12_M3_PILOT',x,y,2,ident))
    plans.append(('PI4_TRAY_100x70_T3_R2',-77,-52.5,14,rot90))
    for x in (3.5,61.5):
        for y in (3.5,52.5): plans.append(('PI4_POST_D5_H10_M2P5_PILOT',-77-y,-52.5+x,17,ident))
    plans.append(('PI4_PCB_ENVELOPE_85x56',-77,-52.5,27,rot90))
    existing=[get(c,'Name2') for c in call(assembly,'GetComponents',True)]
    if any('COLUMN_D10_H70' in n for n in existing):
        raise RuntimeError('Layout already started; inspect existing components before rerunning')
    mu=call(sw,'GetMathUtility')
    log=[]
    for name,x,y,z,r in plans:
        path=OUT/(name+'.SLDPRT')
        load(sw,path);activate(sw,assembly)
        c=call(assembly,'AddComponent5',str(path),0,'',False,'',x/1000,y/1000,z/1000)
        if c is None: raise RuntimeError(f'Insert {name} failed')
        data=r+[x/1000,y/1000,z/1000,1,0,0,0]
        transform=call(mu,'CreateTransform',win32com.client.VARIANT(pythoncom.VT_ARRAY|pythoncom.VT_R8,data))
        if not call(c,'SetTransformAndSolve2',transform): raise RuntimeError(f'Transform {name} failed')
        call(assembly,'ClearSelection2',True)
        if not call(c,'Select2',False,0): raise RuntimeError(f'Select {name} failed')
        call(assembly,'FixComponent')
        actual=list(get(get(c,'Transform2'),'ArrayData'))
        assert max(abs(a-b) for a,b in zip(actual[:13],data[:13]))<1e-8
        log.append(dict(name=get(c,'Name2'),path=str(path),transform=actual,fixed=call(c,'IsFixed')))
        print('PLACED',log[-1]['name'],x,y,z,flush=True)
    call(assembly,'ClearSelection2',True)
    call(assembly,'ForceRebuild3',False)
    save(assembly,ASSEMBLY)
    (OUT/'placement_verification.json').write_text(json.dumps(log,ensure_ascii=False,indent=2),encoding='utf-8')
    call(assembly,'ShowNamedView2','*Isometric',7)
    call(assembly,'ViewZoomtofit2')
    print('SAVED',ASSEMBLY,'new components',len(log))


if __name__=='__main__':main()
