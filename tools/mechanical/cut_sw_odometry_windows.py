"""Cut verified wheel/fork windows and pod mounting holes in the copy's lower plate."""
import json
import math
import sys
from sw_api import call,get,put,connect
from build_sw_mounts import ASSEMBLY,OUT,profile,circle,activate,save
from place_sw_mounts import load
from drill_sw_mounts import volume


def main():
    sys.stdout.reconfigure(encoding='utf-8')
    sw=connect();assembly=get(sw,'ActiveDoc')
    if call(assembly,'GetPathName')!=str(ASSEMBLY):raise RuntimeError('Wrong assembly')
    doc=load(sw,ASSEMBLY.parent/'底盘下.SLDPRT');activate(sw,doc)
    name='DESIGN_ODO_WINDOWS_20261106'
    if call(doc,'FeatureByName',name):raise RuntimeError('Windows already present')
    # Lower plate transform flips local Y and Z relative to top-level CAD coordinates.
    holes=[(x,-y) for x in (-28,16) for y in (-134,-82)]+[(x,-y) for x in (-134,-82) for y in (36,-8)]
    def draw(sm):
        call(sm,'CreateCornerRectangle',-.034,.093,0,.036,.123,0)
        call(sm,'CreateCornerRectangle',-.123,-.042,0,-.093,.028,0)
        for x,y in holes:circle(sm,x,y,1.65)
    before=volume(doc);sketch=profile(doc,draw)
    f=call(get(doc,'FeatureManager'),'FeatureCut3',True,False,False,1,0,.01,.01,
           False,False,False,False,0.,0.,False,False,False,False,False,True,True,False,False,False,0,0.,False)
    if not f:
        call(doc,'ClearSelection2',True);call(sketch,'Select2',False,0)
        f=call(get(doc,'FeatureManager'),'FeatureCut3',True,False,True,1,0,.01,.01,
               False,False,False,False,0.,0.,False,False,False,False,False,True,True,False,False,False,0,0.,False)
    if not f:raise RuntimeError('Window cut failed')
    put(f,'Name',name)
    removed=(before-volume(doc))*1e9
    expected=2*(2*70*30+8*math.pi*1.65**2)
    if not math.isclose(removed,expected,rel_tol=1e-6):raise RuntimeError(f'Unexpected window removal {removed} vs {expected}; NOT SAVED')
    save(doc,ASSEMBLY.parent/'底盘下.SLDPRT')
    activate(sw,assembly);call(assembly,'ForceRebuild3',False);save(assembly,ASSEMBLY)
    (OUT/'odometry_window_verification.json').write_text(json.dumps(dict(removed_mm3=removed,expected_mm3=expected,
                      lower_plate_local_hole_centres_mm=holes,thickness_mm=2),indent=2),encoding='utf-8')
    print('Windows and eight holes cut; verified removed volume mm3',removed)


if __name__=='__main__':main()
