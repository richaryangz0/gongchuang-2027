"""Native SW2024 mounting candidates in the explicitly authorized assembly copy.

Creates individual sketch/extrude parts and fixed-position layout components.
Existing source parts are never changed by this script. Units below are mm.
"""
import json
from pathlib import Path
import sys
import time
import pythoncom
import win32com.client
from sw_api import call, get, put, connect, byref_int

ROOT=Path(__file__).resolve().parents[2]
ASSEMBLY=ROOT/'sw模型/asm/总装4asm - 副本/总装4.SLDASM'
OUT=ASSEMBLY.parent/'新增设计_20261106'


def activate(sw,doc):
    err=byref_int()
    result=call(sw,'ActivateDoc3',call(doc,'GetTitle'),False,0,err)
    if result is None: raise RuntimeError(f'Activation failed: {err.value}')
    pythoncom.PumpWaitingMessages()
    time.sleep(.2)
    if call(get(sw,'ActiveDoc'),'GetPathName')!=call(doc,'GetPathName'):
        raise RuntimeError('Document activation did not take effect')
    return result


def save(doc,path):
    error=call(doc,'SaveAs3',str(path),0,1)
    if error or not path.exists(): raise RuntimeError(f'Save {path}: {error}')
    return 0


def new_part(sw):
    template=call(sw,'GetUserPreferenceStringValue',8)
    doc=call(sw,'NewDocument',template,0,0.0,0.0)
    if not doc: raise RuntimeError('NewDocument failed')
    return doc


def profile(doc,draw):
    sm=get(doc,'SketchManager')
    if call(doc,'GetActiveSketch2') is not None:
        call(sm,'InsertSketch',True)
    call(doc,'ClearSelection2',True)
    f=call(doc,'FirstFeature')
    while f and call(f,'GetTypeName2')!='RefPlane': f=call(f,'GetNextFeature')
    if not f or not call(f,'Select2',False,0): raise RuntimeError('No selected plane')
    call(sm,'InsertSketch',True)
    if call(doc,'GetActiveSketch2') is None: raise RuntimeError('Sketch did not enter edit mode')
    put(sm,'AddToDB',True)
    try:
        draw(sm)
    finally:
        put(sm,'AddToDB',False)
    call(sm,'InsertSketch',True)
    sketch=call(doc,'FeatureByPositionReverse',0)
    if sketch is None or call(sketch,'GetTypeName2')!='ProfileFeature':
        raise RuntimeError('Expected most recent profile feature')
    call(doc,'ClearSelection2',True)
    if not call(sketch,'Select2',False,0): raise RuntimeError('Sketch selection failed')
    return sketch


def extrusion(doc,height):
    f=call(get(doc,'FeatureManager'),'FeatureExtrusion2',True,False,False,0,0,height/1000,0.0,
           False,False,False,False,0.0,0.0,False,False,False,False,True,True,True,0,0.0,False)
    if f is None: raise RuntimeError('Extrusion failed')
    if not call(doc,'GetBodies2',0,True): raise RuntimeError('No solid generated')
    return f


def circle(sm,x,y,r):
    result=call(sm,'CreateCircleByRadius',x/1000,y/1000,0.0,r/1000)
    if result is None: raise RuntimeError('Circle creation failed; check active document')
    return result


def finish(sw,doc,name,height,description):
    feat=extrusion(doc,height)
    put(feat,'Name',name)
    pm=call(get(doc,'Extension'),'CustomPropertyManager','')
    call(pm,'Add3','Design_status',30,'CANDIDATE; NOT FABRICATION RELEASE',2)
    call(pm,'Add3','Design_description',30,description,2)
    call(doc,'ViewZoomtofit2')
    save(doc,OUT/(name+'.SLDPRT'))
    print('CREATED',name,flush=True)
    return doc


def post(sw,name,d,h,bore):
    doc=new_part(sw)
    def draw(sm):
        circle(sm,0,0,d/2)
        if bore: circle(sm,0,0,bore/2)
    profile(doc,draw)
    return finish(sw,doc,name,h,f'OD{d} H{h} pilot{bore} mm; threads simplified; material proposed')


def pi_tray(sw):
    doc=new_part(sw)
    def draw(sm):
        call(sm,'CreateCornerRectangle',-.0075,-.007,0,.0925,.063,0)
        for x in (3.5,61.5):
            for y in (3.5,52.5): circle(sm,x,y,1.4)
        # Supports map to chassis (-125/-80, -40/+30), away from wheel cutouts.
        for x in (12.5,82.5):
            for y in (3,48): circle(sm,x,y,1.65)
    profile(doc,draw)
    return finish(sw,doc,'PI4_TRAY_100x70_T3_R2',3,'6061-T6 proposed; 58x49 board holes; candidate installation')


def pcb(sw):
    doc=new_part(sw)
    def draw(sm):
        call(sm,'CreateCornerRectangle',0,0,0,.085,.056,0)
        for x in (3.5,61.5):
            for y in (3.5,52.5): circle(sm,x,y,1.35)
    profile(doc,draw)
    return finish(sw,doc,'PI4_PCB_ENVELOPE_85x56',1.6,'PCB outline only; connectors/heatsink/cables not included')


def main():
    sys.stdout.reconfigure(encoding='utf-8')
    sw=connect(); assembly=get(sw,'ActiveDoc')
    if Path(call(assembly,'GetPathName')).resolve()!=ASSEMBLY.resolve():
        raise RuntimeError('Active document is not the authorized assembly copy')
    OUT.mkdir(exist_ok=True)
    specs=[('COLUMN_D10_H70_M4_PILOT',10,70,3.3),
           ('F407_POST_D6_H12_M3_PILOT',6,12,2.5),
           ('PI4_POST_D5_H10_M2P5_PILOT',5,10,2.05),
           ('TRAY_SUPPORT_D6_H12_M3_PILOT',6,12,2.5)]
    for name,d,h,bore in specs:
        if not (OUT/(name+'.SLDPRT')).exists(): post(sw,name,d,h,bore)
    if not (OUT/'PI4_TRAY_100x70_T3_R2.SLDPRT').exists(): pi_tray(sw)
    if not (OUT/'PI4_PCB_ENVELOPE_85x56.SLDPRT').exists(): pcb(sw)
    activate(sw,assembly)
    print('Native candidate parts built. Source assembly has not been saved or changed.')


if __name__=='__main__': main()
