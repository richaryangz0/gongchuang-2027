"""Match A-key rounded ends to the native end-milled slot; preserve source features."""
import sys,math,json
from native_mates import *

def main():
 sys.stdout.reconfigure(encoding='utf-8');sw=connect();a=document(sw,'夹爪.SLDASM');activate(sw,a)
 old=call(a,'FeatureByName','夹爪平键轴向位置')
 if old:call(old,'SetSuppression2',0,2,win32com.client.VARIANT(pythoncom.VT_EMPTY,None))
 key=next(c for c in call(a,'GetComponents',True) if get(c,'Name2').startswith('平键_3乘3乘8-'));shaft=next(c for c in call(a,'GetComponents',True) if get(c,'Name2').startswith('夹爪输出轴-'))
 d=call(key,'GetModelDoc2');put(d,'Visible',True);activate(sw,d)
 failed=call(d,'FeatureByName','A型平键圆端修整草图')
 if failed:
  call(d,'ClearSelection2',True);call(failed,'Select2',False,0);assert call(get(d,'Extension'),'DeleteSelection2',0)
 for cx,sx,side in [(-2.5,-1,'左'),(2.5,1,'右')]:
  for sz,half in [(-1,'下'),(1,'上')]:
   name='A型平键'+side+half+'圆端修整'
   if call(d,'FeatureByName',name):continue
   def corner_profile(sm,p):
    centre=np.array(p(cx,0,0));u=np.array(p(cx+sx*1.5,0,0));v=np.array(p(cx,0,sz*1.5));corner=p(cx+sx*1.5,0,sz*1.5)
    direction=1 if np.cross(u-centre,v-centre)[2]>0 else -1
    call(sm,'CreateArc',*centre,*u,*v,direction);call(sm,'CreateLine',*v,*corner);call(sm,'CreateLine',*corner,*u)
   sketch(d,name+'草图',corner_profile,plane=1);cut(d,name)
 assert abs(volume(d)*1e9-(5*3+math.pi*1.5**2)*3)<.001
 properties(d,材料='45钢',加工方式='采购GB/T1096 A型3×3×8圆端平键；当前模型保留原直端特征并增加圆端修整',规格='A3×3×8；端半径1.5；按有效直边5进行强度计算')
 save(d,OUT/'平键_3乘3乘8.SLDPRT');activate(sw,a);call(a,'ForceRebuild3',False)
 if not call(a,'FeatureByName','圆端平键中心轴向定位'):
  R,T=frame(shaft);axis=R[0];pos=np.array([.021,-.0025,0])@R+T;off=float(np.dot(pos,axis));face=plane(shaft,axis,off)
  pf=call(key,'FeatureByName',get(planes(d)[2],'Name'));assert pf
  null=win32com.client.VARIANT(pythoncom.VT_DISPATCH,None);initial=np.array(get(get(key,'Transform2'),'ArrayData'));ok=False
  for alignment,flip in [(x,y) for x in (0,1) for y in (False,True)]:
   call(a,'ClearSelection2',True);assert call(pf,'Select2',False,1);assert call(face,'Select4',True,null)
   error=byref_int();m=call(a,'AddMate5',5,alignment,flip,.0255,0.,0.,1.,1.,0.,0.,0.,False,False,0,error)
   if m and error.value==1 and np.allclose(get(get(key,'Transform2'),'ArrayData'),initial,atol=1e-8,rtol=0):ok=True;break
   if m:call(a,'EditUndo2',1)
  assert ok,'Rounded-key axial datum mate'
  f=call(a,'FirstFeature')
  while f and call(f,'GetTypeName2')!='MateGroup':f=call(f,'GetNextFeature')
  sf=call(f,'GetFirstSubFeature');last=None
  while sf:
   if call(sf,'GetTypeName2').startswith('Mate'):last=sf
   sf=call(sf,'GetNextSubFeature')
  put(last,'Name','圆端平键中心轴向定位')
 call(a,'ForceRebuild3',False);save(a,SOURCE/'夹爪.SLDASM')
 # The earlier motion trials were not accepted. Remove our two trial mates,
 # retain the original user's mates and the freely translating rack.
 a=document(sw,'齿轮齿条.SLDASM');activate(sw,a);f=call(a,'FirstFeature');trials=[]
 while f:
  if call(f,'GetTypeName2')=='MateGroup':
   sf=call(f,'GetFirstSubFeature')
   while sf:
    if get(sf,'Name').startswith('齿轮齿条啮合_模数1齿数20'):trials.append(sf)
    sf=call(sf,'GetNextSubFeature')
  f=call(f,'GetNextFeature')
 for f in trials:
  call(a,'ClearSelection2',True);call(f,'Select2',False,0);assert call(get(a,'Extension'),'DeleteSelection2',0)
 rack=next(c for c in call(a,'GetComponents',True) if get(c,'Name2').startswith('rack spur'));t=np.array(get(get(rack,'Transform2'),'ArrayData'));t[9]+=math.pi*.525/1000
 assert call(rack,'SetTransformAndSolve2',call(call(sw,'GetMathUtility'),'CreateTransform',arr(t)))
 call(a,'ForceRebuild3',False);save(a,SOURCE/'齿轮齿条.SLDASM');root=document(sw,'总装4.SLDASM');activate(sw,root);call(root,'ForceRebuild3',False);save(root,SOURCE/'总装4.SLDASM')
 print('ROUNDED KEY AND ZERO-OVERLAP INITIAL RACK PHASE SAVED; NO MOTION PASS CLAIM',flush=True)
if __name__=='__main__':main()
