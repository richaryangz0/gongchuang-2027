"""Small native SolidWorks feature helpers. Geometry arguments are millimetres.

No neutral-format import, direct-body replacement or flattened history is used.
"""
from pathlib import Path
import numpy as np
import pythoncom
import win32com.client
from sw_api import call, get, put, connect, byref_int
from build_sw_mounts import activate, new_part, save

ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT/'sw模型/asm/总装4asm - 副本'
OUT = SOURCE/'原生设计'

def arr(values):
    return win32com.client.VARIANT(pythoncom.VT_ARRAY|pythoncom.VT_R8,list(values))

def properties(doc, **values):
    pm=call(get(doc,'Extension'),'CustomPropertyManager','')
    for name,value in values.items(): call(pm,'Add3',name,30,str(value),2)

def volume(doc):
    return sum(call(b,'GetMassProperties',1.0)[3] for b in call(doc,'GetBodies2',0,True) or [])

def planes(doc):
    result=[];f=call(doc,'FirstFeature')
    while f:
        if call(f,'GetTypeName2')=='RefPlane':result.append(f)
        f=call(f,'GetNextFeature')
    return result

def sketch(doc, name, draw, plane=0):
    sm=get(doc,'SketchManager')
    if call(doc,'GetActiveSketch2') is not None:call(sm,'InsertSketch',True)
    call(doc,'ClearSelection2',True)
    if not call(planes(doc)[plane],'Select2',False,0):raise RuntimeError('Plane selection failed')
    call(sm,'InsertSketch',True)
    sk=call(doc,'GetActiveSketch2')
    if sk is None:raise RuntimeError('No active sketch')
    t=np.array(get(get(sk,'ModelToSketchTransform'),'ArrayData'))
    def project(x,y,z):
        return tuple(np.array([x,y,z])/1000 @ t[:9].reshape(3,3)+t[9:12])
    put(sm,'AddToDB',True)
    try:draw(sm,project)
    finally:put(sm,'AddToDB',False)
    call(sm,'InsertSketch',True)
    f=call(doc,'FeatureByPositionReverse',0)
    if not f or call(f,'GetTypeName2')!='ProfileFeature':raise RuntimeError('Sketch feature missing')
    put(f,'Name',name)
    call(doc,'ClearSelection2',True);call(f,'Select2',False,0)
    return f

def circle(sm,xy,r):
    return call(sm,'CreateCircleByRadius',*xy,r/1000)

def extrude(doc, name, length, offset=0, reverse=False, merge=True):
    f=call(get(doc,'FeatureManager'),'FeatureExtrusion2',True,False,reverse,0,0,length/1000,0.0,
           False,False,False,False,0.,0.,False,False,False,False,merge,True,True,
           3 if offset else 0,abs(offset)/1000,offset<0)
    if not f:raise RuntimeError('Extrusion failed: '+name)
    put(f,'Name',name)
    return f

def cut(doc, name, length=None, offset=0, reverse=False):
    through=length is None
    f=call(get(doc,'FeatureManager'),'FeatureCut3',not through,False,reverse,
           1 if through else 0,1 if through else 0,(length or 1)/1000,0.,
           False,False,False,False,0.,0.,False,False,False,False,False,True,True,
           False,False,False,3 if offset else 0,abs(offset)/1000,offset<0)
    if not f:raise RuntimeError('Cut failed: '+name)
    put(f,'Name',name)
    return f

def holes(doc,name,centres,diameter,plane=0,length=None,offset=0,reverse=False):
    before=volume(doc)
    sketch(doc,name+'定位草图',lambda sm,p:[circle(sm,p(*c),diameter/2) for c in centres],plane)
    f=cut(doc,name,length,offset,reverse)
    after=volume(doc)
    if not after<before:raise RuntimeError('Cut removed no material: '+name)
    return f, (before-after)*1e9

def finish(doc,path,**props):
    properties(doc,**props)
    call(doc,'EditRebuild3');call(doc,'ViewZoomtofit2')
    save(doc,Path(path))

def document(sw,filename):
    return next(d for d in call(sw,'GetDocuments') if call(d,'GetTitle')==filename)

