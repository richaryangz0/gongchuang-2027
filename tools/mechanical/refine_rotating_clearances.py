"""Correct rotating-inner-ring spacer clearance while keeping outer-ring shoulders."""
import sys,math
from native_design import *

def resize_circles(sw,d,r0,r1,selected_names=None):
 put(d,'Visible',True);activate(sw,d);items=[];f=call(d,'FirstFeature')
 def visit(f):
  if call(f,'GetTypeName2')=='ProfileFeature' and (selected_names is None or get(f,'Name') in selected_names):
   sk=call(f,'GetSpecificFeature2')
   arcs=[s for s in call(sk,'GetSketchSegments') or [] if call(s,'GetType')==1 and abs(call(s,'GetRadius')-r0/1000)<1e-8]
   if arcs:items.append((f,arcs))
  sf=call(f,'GetFirstSubFeature')
  while sf:visit(sf);sf=call(sf,'GetNextSubFeature')
 while f:visit(f);f=call(f,'GetNextFeature')
 seen=set();count=0
 for sf,arcs in items:
  if get(sf,'Name') in seen:continue
  seen.add(get(sf,'Name'));call(d,'ClearSelection2',True);call(sf,'Select2',False,0);call(d,'EditSketch')
  for s in arcs:
   assert call(s,'SetRadius',r1/1000);count+=1
  call(get(d,'SketchManager'),'InsertSketch',True);call(d,'EditRebuild3')
 if not count:return 0
 print('NATIVE RADIUS',call(d,'GetTitle'),r0,'TO',r1,'COUNT',count,flush=True)
 return count

def main():
 sys.stdout.reconfigure(encoding='utf-8');sw=connect()
 bracket=document(sw,'舵机连接件to齿条.SLDPRT')
 resize_circles(sw,bracket,5.1,8.5,{'双轴穿孔_10点2定位草图'})
 old=call(bracket,'FeatureByName','双轴穿孔_10点2')
 if old:put(old,'Name','双轴内圈避让孔_17')
 properties(bracket,加工方式='CNC；Ø19 H7深5轴承沉孔；2mm外圈挡肩中心Ø17避让转动隔套；4-M3-6H')
 save(bracket,SOURCE/'舵机连接件to齿条.SLDPRT')
 a=document(sw,'齿轮齿条.SLDASM');activate(sw,a)
 for c in call(a,'GetComponents',True):
  if get(c,'Name2').startswith('电机连接法兰^'):
   assert call(c,'SaveVirtualComponent',str(OUT/'齿条电机架.SLDPRT'))
 for title in ['齿条轴双轴承座.SLDPRT','齿条电机架.SLDPRT','齿条电机架_背顶4mm候选.SLDPRT']:
  d=document(sw,title);resize_circles(sw,d,5.1,8.5)
  properties(d,内圈避让='旋转隔套通道Ø17；轴承座Ø19 H7深10，底部挡肩2mm')
  if '^' not in title:save(d,Path(call(d,'GetPathName')))
 for name,length in [('外侧隔套',5.5),('中间轴内隔套',21.5),('输出轴齿轮侧隔套',1.5),('输出轴支承侧隔套',3),('齿条轴上隔套',6.6)]:
  d=document(sw,name+'.SLDPRT');resize_circles(sw,d,7,6)
  properties(d,规格=f'Ø12/Ø10.2×{length}',装配说明='端面只压轴承内圈；外径12按6800推荐内圈挡肩直径，采购2RS实物需核对密封避让')
  save(d,OUT/(name+'.SLDPRT'))
 for title in ['夹爪.SLDASM','齿轮齿条.SLDASM','总装4.SLDASM']:
  a=document(sw,title);activate(sw,a);call(a,'ForceRebuild3',False);save(a,SOURCE/title)
 print('ROTATING CLEARANCES SAVED',flush=True)

if __name__=='__main__':main()
