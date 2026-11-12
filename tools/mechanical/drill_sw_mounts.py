"""Add mounting holes to the authorized copy; verify removed volume analytically."""
import json
import math
from pathlib import Path
import sys
from sw_api import call,get,put,connect
from build_sw_mounts import ASSEMBLY,OUT,profile,circle,save,activate
from place_sw_mounts import load


def volume(doc):
    return sum(call(b,'GetMassProperties',1.0)[3] for b in call(doc,'GetBodies2',0,True))


def drill(sw,filename,points):
    doc=load(sw,ASSEMBLY.parent/filename)
    activate(sw,doc)
    name='DESIGN_MOUNT_HOLES_20261106'
    f=call(doc,'FirstFeature')
    while f:
        if get(f,'Name')==name: return dict(file=filename,status='already present')
        f=call(f,'GetNextFeature')
    before=volume(doc)
    def draw(sm):
        for x,y,d in points: circle(sm,x,y,d/2)
    sketch=profile(doc,draw)
    feature=None
    for direction in (False,True):
        call(doc,'ClearSelection2',True);call(sketch,'Select2',False,0)
        feature=call(get(doc,'FeatureManager'),'FeatureCut3',True,False,direction,1,0,.01,.01,
                     False,False,False,False,0.0,0.0,False,False,False,False,False,
                     True,True,False,False,False,0,0.0,False)
        if feature: break
    if feature is None: raise RuntimeError('Hole cut failed')
    put(feature,'Name',name)
    after=volume(doc)
    expected=sum(math.pi*(d/2000)**2*.002 for x,y,d in points)
    removed=before-after
    if not math.isclose(removed,expected,rel_tol=1e-6):
        raise RuntimeError(f'Unexpected removed volume in {filename}: {removed} vs {expected}; NOT SAVED')
    save(doc,ASSEMBLY.parent/filename)
    print('DRILLED',filename,'count',len(points),'removed_mm3',removed*1e9,flush=True)
    return dict(file=filename,holes_mm=points,removed_mm3=removed*1e9,expected_mm3=expected*1e9)


def main():
    sys.stdout.reconfigure(encoding='utf-8')
    sw=connect();assembly=get(sw,'ActiveDoc')
    if Path(call(assembly,'GetPathName')).resolve()!=ASSEMBLY.resolve(): raise RuntimeError('Wrong assembly')
    columns=[(x,y,4.5) for x in (-90,90) for y in (-55,55)]
    top=columns+[(x,y,3.3) for x in (-125,-80) for y in (-40,30)]
    bottom=columns+[(x,y,3.3) for x in (-35,35) for y in (-30,30)]
    rows=[drill(sw,'底盘上.SLDPRT',top),drill(sw,'底盘下.SLDPRT',bottom)]
    activate(sw,assembly);call(assembly,'ForceRebuild3',False);save(assembly,ASSEMBLY)
    (OUT/'hole_verification.json').write_text(json.dumps(rows,ensure_ascii=False,indent=2),encoding='utf-8')


if __name__=='__main__':main()
