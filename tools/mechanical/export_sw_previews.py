"""Export actual native CAD views; restore reference visibility and global display toggles."""
from pathlib import Path
import sys
import time
import numpy as np
import pythoncom
import win32com.client
from PIL import Image
from sw_api import call,get,put,connect
from build_sw_mounts import ASSEMBLY,OUT,activate,save


def main():
    sys.stdout.reconfigure(encoding='utf-8')
    sw=connect();a=get(sw,'ActiveDoc')
    if call(a,'GetPathName')!=str(ASSEMBLY):raise RuntimeError('Wrong assembly')
    seen=set()
    for c in call(a,'GetComponents',True):
        path=call(c,'GetPathName')
        if '新增设计_20261106' not in path or path in seen:continue
        seen.add(path);doc=call(c,'GetModelDoc2');activate(sw,doc)
        name=Path(path).name
        rgb=(.7,.75,.8)
        if 'PCB' in name:rgb=(.08,.48,.23)
        elif 'POST' in name or 'SUPPORT' in name:rgb=(.8,.58,.19)
        elif 'REINFORCEMENT' in name:rgb=(.24,.48,.7)
        values=win32com.client.VARIANT(pythoncom.VT_ARRAY|pythoncom.VT_R8,list(rgb)+[.3,.8,.25,.15,0.,0.])
        put(doc,'MaterialPropertyValues',values)
        save(doc,Path(path))
    activate(sw,a)
    refs=[c for c in call(a,'GetComponents',True) if get(c,'Name2').startswith('示例-')]
    visibility=[get(c,'Visible') for c in refs]
    ext=get(a,'Extension')
    prefs={i:call(ext,'GetUserPreferenceToggle',i,0) for i in (5,196)}
    mu=call(sw,'GetMathUtility')
    def orient(e,r):
        e=np.array(e,dtype=float);e/=np.linalg.norm(e)
        r=np.array(r,dtype=float);r/=np.linalg.norm(r)
        u=np.cross(e,r)
        matrix=np.column_stack((r,u,e)).ravel().tolist()+[0.,0.,0.,1.,0.,0.,0.]
        transform=call(mu,'CreateTransform',win32com.client.VARIANT(pythoncom.VT_ARRAY|pythoncom.VT_R8,matrix))
        put(get(a,'ActiveView'),'Orientation3',transform)
    try:
        for c in refs:put(c,'Visible',0)
        for i in prefs:call(ext,'SetUserPreferenceToggle',i,0,False)
        call(a,'ClearSelection2',True)
        for name,e,r in [('总装_新增安装件',(-1,-1,.8),(1,-1,0)),('底部_正交轮与加强框',(0,0,-1),(1,0,0))]:
            orient(e,r);call(a,'ViewZoomtofit2');call(a,'GraphicsRedraw2')
            pythoncom.PumpWaitingMessages();time.sleep(.4)
            target=OUT/(name+'.bmp')
            if not call(a,'SaveBMP',str(target),1600,1100):raise RuntimeError('CAD image export failed')
            Image.open(target).save(OUT/(name+'.png'))
    finally:
        for c,v in zip(refs,visibility):put(c,'Visible',v)
        for i,v in prefs.items():call(ext,'SetUserPreferenceToggle',i,0,v)
        orient((-1,-1,.8),(1,-1,0));call(a,'ViewZoomtofit2');call(a,'ClearSelection2',True)
    save(a,ASSEMBLY)
    print('Exported native CAD assembly and underside PNG previews.')


if __name__=='__main__':main()
