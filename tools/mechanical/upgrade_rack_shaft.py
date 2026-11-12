"""Native stepped rack drive shaft and a two-bearing support cartridge."""
import sys
from native_mates import *
from detail_gripper_drive import insert_at, ring_part

def main():
 sys.stdout.reconfigure(encoding='utf-8');sw=connect();a=document(sw,'齿轮齿条.SLDASM');activate(sw,a)
 cs=call(a,'GetComponents',True);sc=next(c for c in cs if '齿轮齿条轴RT-' in get(c,'Name2'));old=call(sc,'GetModelDoc2');p=OUT/'齿条传动阶梯轴.SLDPRT'
 activate(sw,old);assert call(old,'SaveAs3',str(p),0,3)==0
 sd=call(sw,'OpenDoc6',str(p),1,1,'',byref_int(),byref_int());activate(sw,sd)
 sf=call(sd,'FeatureByName','草图1');sk=call(sf,'GetSpecificFeature2');segs=call(sk,'GetSketchSegments')
 vertical=next(seg for seg in segs if call(seg,'GetType')==0 and abs(get(call(seg,'GetStartPoint2'),'X')-get(call(seg,'GetEndPoint2'),'X'))<1e-8)
 call(sd,'ClearSelection2',True);call(sf,'Select2',False,0);call(sd,'EditSketch')
 null=win32com.client.VARIANT(pythoncom.VT_DISPATCH,None);call(vertical,'Select4',False,null)
 dd=call(sd,'AddDimension2',-.020,.007,0.);dim=call(dd,'GetDimension2',0);put(dim,'SystemValue',.005)
 basepoint=call(call(sk,'GetSketchSegments')[0],'GetStartPoint2')
 if not call(basepoint,'SetCoords',-.0125,0.,0.):raise RuntimeError('Could not preserve the original shaft axis')
 call(get(sd,'SketchManager'),'InsertSketch',True);call(sd,'EditRebuild3')
 # Original keyseat starts at Z=11. Its new floor is Z=3.2 (10 mm shaft, 1.8 mm deep).
 put(call(sd,'Parameter','D1@切除-拉伸2'),'SystemValue',.0078);call(sd,'EditRebuild3')
 sketch(sd,'联轴器端截面草图',lambda sm,p:circle(sm,p(0,0,0),2.5),plane=2);extrude(sd,'联轴器端_直径5长9点9',9.9,offset=14.6)
 sketch(sd,'轴承端延长截面草图',lambda sm,p:circle(sm,p(0,0,0),5),plane=2);extrude(sd,'轴承端延长12',12,offset=-12.5,reverse=True)
 sketch(sd,'轴向定位挡肩草图',lambda sm,p:circle(sm,p(0,0,0),6),plane=2);extrude(sd,'定位挡肩_直径12长2',2,offset=14.6,reverse=True)
 holes(sd,'轴承端M4底孔_深8',[(0,0,0)],3.3,plane=2,length=8,offset=-24.5,reverse=True)
 finish(sd,p,材料='45钢调质；屈服保证≥355MPa',加工方式='车削阶梯轴；Ø10 h6精磨轴承段，Ø5联轴器端，3mm键槽；挡肩根部R0.3',规格='总长49；Ø5×9.9，Ø12×2挡肩，承载与轴承段Ø10；M4-6H深6',设计状态='24V PD35S1转矩曲线待确认')
 call(sd,'ClearUndoList')
 # Enlarge the original hybrid bore/keyway while retaining its sketch and cut.
 gd=document(sw,'圆柱齿轮20×1.SLDPRT');activate(sw,gd);sf=call(gd,'FeatureByName','草图4');sk=call(sf,'GetSpecificFeature2')
 segs=call(sk,'GetSketchSegments');top=next(s for s in segs if call(s,'GetType')==0 and not get(s,'ConstructionGeometry') and abs(get(call(s,'GetStartPoint2'),'Y')-.004)<1e-7 and abs(get(call(s,'GetEndPoint2'),'Y')-.004)<1e-7)
 arc=next(s for s in segs if call(s,'GetType')==1 and abs(call(s,'GetRadius')-.0025)<1e-7)
 call(gd,'ClearSelection2',True);call(sf,'Select2',False,0);call(gd,'EditSketch')
 pt=call(top,'GetStartPoint2');x=get(pt,'X');assert call(pt,'SetCoords',x,.0064,0.)
 assert call(arc,'SetRadius',.005)
 call(get(gd,'SketchManager'),'InsertSketch',True);call(gd,'EditRebuild3')
 actual=get(call(top,'GetStartPoint2'),'Y');print('GEAR KEYWAY TOP mm',actual*1000,flush=True)
 if abs(actual-.0064)>1e-6:raise RuntimeError('Gear keyway top did not reach the specified 6.4 mm')
 finish(gd,SOURCE/'圆柱齿轮20×1.SLDPRT',材料='45钢调质，齿面热处理按采购等级',加工方式='采购m1 z20 b10成品；精加工Ø10 H7＋3mm键槽',规格='m1 z20 b10；Ø10 H7，键槽宽3 H9、孔中心至槽顶6.4',设计状态='原生孔与键槽保留')
 call(gd,'ClearUndoList')
 activate(sw,a);call(a,'ClearSelection2',True);call(sc,'Select2',False,0);assert call(a,'ReplaceComponents',str(p),'',False,True)
 flange=next(c for c in call(a,'GetComponents',True) if get(c,'Name2').startswith('电机连接法兰^'));fd=call(flange,'GetModelDoc2');activate(sw,fd)
 holes(fd,'轴承座中心穿孔_10点2',[(0,0,0)],10.2,length=2,offset=57)
 holes(fd,'轴承座四安装孔',[(x,y,0) for x in (-12.5,12.5) for y in (-12.5,12.5)],3.3,length=2,offset=57)
 call(fd,'EditRebuild3');call(fd,'ClearUndoList')
 block=OUT/'齿条轴双轴承座.SLDPRT';d=new_part(sw)
 def plate(sm,p):
  call(sm,'CreateCornerRectangle',*p(-17.5,-17.5,0),*p(17.5,17.5,0));circle(sm,p(0,0,0),5.1)
  for x in (-12.5,12.5):
   for y in (-12.5,12.5):circle(sm,p(x,y,0),1.65)
 sketch(d,'轴承座外形与通孔草图',plate);extrude(d,'轴承座厚度12',12)
 holes(d,'双轴承座孔_19H7深10',[(0,0,0)],19,length=10,offset=12)
 finish(d,block,材料='6061-T6',加工方式='CNC铣削；Ø19 H7深10同装夹镗/铰；底部留2mm挡肩',规格='35×35×12；2×6800；4-Ø3.3 孔距25×25',设计状态='装配评审')
 cap=OUT/'齿条轴承压盖.SLDPRT';d=new_part(sw)
 def cover(sm,p):
  call(sm,'CreateCornerRectangle',*p(-17.5,-17.5,0),*p(17.5,17.5,0));circle(sm,p(0,0,0),8.5)
  for x in (-12.5,12.5):
   for y in (-12.5,12.5):circle(sm,p(x,y,0),1.65)
 sketch(d,'压盖外形及孔草图',cover);extrude(d,'压盖厚度2',2)
 finish(d,cap,材料='6061-T6',加工方式='2mm板激光/CNC落料与孔精修',规格='35×35×2；Ø17；4-Ø3.3 孔距25×25',设计状态='轴承外圈轴向限位')
 activate(sw,a);R,T=frame(flange);axis=np.array([0.,0.,1.])@R;hp=np.array([.0125,.0125,.057])@R+T
 bc=insert_at(sw,a,block,R,np.array([0.,0.,.057])@R+T)
 off=float(np.dot(np.array([0.,0.,.057])@R+T,axis));add(a,'双轴承座底面',plane(bc,axis,off),plane(flange,axis,off))
 add(a,'双轴承座安装孔同心',cylinder(bc,hp,axis,.00165),cylinder(flange,hp,axis,.00165),1,True)
 previous=bc
 for i,z in enumerate((.059,.064),1):
  pos=np.array([0.,0.,z])@R+T;c=insert_at(sw,a,OUT/'轴承_6800_2RS.SLDPRT',R,pos);off=float(np.dot(pos,axis))
  add(a,'齿条轴承'+str(i)+'端面',plane(c,axis,off),plane(previous,axis,off))
  add(a,'齿条轴承'+str(i)+'座孔',cylinder(c,pos,axis,.0095),cylinder(bc,pos,axis,.0095),1,True);previous=c
 cc=insert_at(sw,a,cap,R,np.array([0.,0.,.069])@R+T);off=float(np.dot(np.array([0.,0.,.069])@R+T,axis))
 add(a,'齿条轴承压盖端面',plane(cc,axis,off),plane(bc,axis,off));add(a,'齿条轴承压盖安装孔',cylinder(cc,hp,axis,.00165),cylinder(bc,hp,axis,.00165),1,True)
 shaft=next(c for c in call(a,'GetComponents',True) if get(c,'Name2').startswith('齿条传动阶梯轴-'))
 for label,z,length in [('齿条轴下隔套',.0319,10.5),('齿条轴上隔套',.0524,6.6)]:
  path=ring_part(sw,label,14,10.2,length);pos=np.array([0.,0.,z])@R+T;c=insert_at(sw,a,path,R,pos)
  add(a,label+'同心',cylinder(c,pos,axis,.0051),cylinder(shaft,pos,axis,.005),1,False)
  end=float(np.dot(np.array([0.,0.,.069])@R+T,axis));off=float(np.dot(pos,axis))
  add(a,label+'轴向位置',plane(c,axis,off),plane(shaft,axis,end),5,False,.069-z)
 call(a,'ForceRebuild3',False);save(a,SOURCE/'齿轮齿条.SLDASM');call(a,'ClearUndoList')
 root=document(sw,'总装4.SLDASM');activate(sw,root);call(root,'ForceRebuild3',False);save(root,SOURCE/'总装4.SLDASM')
 print('RACK SHAFT AND TWO BEARINGS SAVED',flush=True)

if __name__=='__main__':main()
