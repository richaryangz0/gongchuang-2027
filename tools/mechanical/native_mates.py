"""Locate real planar/cylindrical faces and create ordinary native mates."""
from native_design import *

def frame(comp):
    t=np.array(get(get(comp,'Transform2'),'ArrayData'))
    return t[:9].reshape(3,3),t[9:12]

def faces(comp):
    d=call(comp,'GetModelDoc2')
    for b in call(d,'GetBodies2',0,True) or []:
        for f in call(b,'GetFaces'):yield f

def cylinder(comp,point,axis,radius,tolerance=1e-6):
    R,T=frame(comp);p=np.array(point);a=np.array(axis);a=a/np.linalg.norm(a)
    for f in faces(comp):
        s=call(f,'GetSurface')
        if not call(s,'IsCylinder'):continue
        cy=np.array(get(s,'CylinderParams'));q=cy[:3]@R+T;v=cy[3:6]@R
        if abs(cy[6]-radius)<tolerance and abs(abs(np.dot(a,v))-1)<1e-6 and np.linalg.norm(np.cross(q-p,a))<tolerance:
            return call(comp,'GetCorrespondingEntity',f)
    raise RuntimeError('Cylinder not found '+get(comp,'Name2')+str((point,radius)))

def plane(comp,normal,offset,tolerance=1e-6):
    R,T=frame(comp);a=np.array(normal);a=a/np.linalg.norm(a);found=[]
    for f in faces(comp):
        s=call(f,'GetSurface')
        if not call(s,'IsPlane'):continue
        pl=np.array(get(s,'PlaneParams'));q=pl[3:6]@R+T;n=pl[:3]@R
        if abs(abs(np.dot(a,n))-1)<1e-6 and abs(np.dot(q,a)-offset)<tolerance:
            found.append((call(f,'GetArea'),f))
    if not found:raise RuntimeError('Plane not found '+get(comp,'Name2')+str(offset))
    return call(comp,'GetCorrespondingEntity',max(found,key=lambda x:x[0])[1])

def add(assembly,name,first,second,kind=0,lock_rotation=False,distance=0):
    call(assembly,'ClearSelection2',True)
    null=win32com.client.VARIANT(pythoncom.VT_DISPATCH,None)
    if not call(first,'Select4',False,null):raise RuntimeError('First face selection failed')
    if not call(second,'Select4',True,null):raise RuntimeError('Second face selection failed')
    align=2
    if kind in (0,1,5):
        normals=[];sm=get(assembly,'SelectionManager')
        for i,face in enumerate((first,second),1):
            surf=call(face,'GetSurface')
            if kind==1:
                if not call(surf,'IsCylinder'):break
                n=np.array(get(surf,'CylinderParams')[3:6])
            else:
                if not call(surf,'IsPlane'):break
                n=np.array(get(surf,'PlaneParams')[:3])
            c=call(sm,'GetSelectedObjectsComponent4',i,-1)
            if c:n=n@frame(c)[0]
            normals.append(n)
        if len(normals)==2:align=0 if np.dot(*normals)>=0 else 1
    tracked=[]
    for i in (1,2):
        c=call(get(assembly,'SelectionManager'),'GetSelectedObjectsComponent4',i,-1)
        if c:tracked.append((c,np.array(get(get(c,'Transform2'),'ArrayData'))))
    attempts=[(align,False)]
    if kind in (0,1,5):attempts += [(v,False) for v in (0,1) if v!=align]
    if kind==5:attempts += [(v,True) for v in (align,0,1)]
    m=None;last_error=None
    for alignment,flip in attempts:
        call(assembly,'ClearSelection2',True)
        call(first,'Select4',False,null);call(second,'Select4',True,null)
        error=byref_int()
        trial=call(assembly,'AddMate5',kind,alignment,flip,distance,0.,0.,1.,1.,0.,0.,0.,False,lock_rotation,0,error)
        preserved=all(np.allclose(get(get(c,'Transform2'),'ArrayData'),t,atol=1e-8,rtol=0) for c,t in tracked)
        # New mates describe the reviewed initial layout. Reject mirror solutions.
        if trial is not None and error.value==1 and preserved:
            m=trial;break
        last_error=(error.value,'pose preserved' if preserved else 'mirror/offset solution rejected')
        if trial is not None:call(assembly,'EditUndo2',1)
        if not all(np.allclose(get(get(c,'Transform2'),'ArrayData'),t,atol=1e-8,rtol=0) for c,t in tracked):
            raise RuntimeError(('Mate undo did not restore initial pose',name))
    # swAddMateError_NoError is 1, unlike the file save/open error enums.
    if m is None:raise RuntimeError(('Mate creation failed',name,last_error))
    # Native mate feature is the newest feature, and remains individually editable.
    f=call(assembly,'FirstFeature')
    while f and call(f,'GetTypeName2')!='MateGroup':f=call(f,'GetNextFeature')
    if f:
        sf=call(f,'GetFirstSubFeature');last=None
        while sf:
            if call(sf,'GetTypeName2').startswith('Mate'):last=sf
            sf=call(sf,'GetNextSubFeature')
        if last:put(last,'Name',name)
    call(assembly,'ClearSelection2',True)
    return m

def release(assembly,comp):
    call(assembly,'ClearSelection2',True);call(comp,'Select2',False,0);call(assembly,'UnfixComponent')

