"""Export real SolidWorks views after verified native edits and color commands."""
import sys,time,json
from PIL import Image
from native_design import *
DELIVERY=ROOT/'outputs/机械设计_20261107'
def main():
 sys.stdout.reconfigure(encoding='utf-8');sw=connect();result=[]
 for title,label in [('总装4.SLDASM','总装原生模型'),('夹爪.SLDASM','夹爪十毫米改轴'),('齿轮齿条.SLDASM','齿条十毫米改轴'),('正交定位轮原生方案_待选型.SLDASM','正交定位轮原生方案'),('齿条电机架_背顶4mm候选.SLDPRT','齿条电机架四毫米候选')]:
  d=document(sw,title);put(d,'Visible',True);activate(sw,d);ext=get(d,'Extension');prefs={p:call(ext,'GetUserPreferenceToggle',p,0) for p in (4,5,6,7,196)}
  refs=[c for c in call(d,'GetComponents',True) if get(c,'Name2').startswith('示例-')] if call(d,'GetType')==2 else []
  vis=[get(c,'Visible') for c in refs]
  try:
   for c in refs:put(c,'Visible',0)
   for p in prefs:call(ext,'SetUserPreferenceToggle',p,0,False)
   call(d,'ClearSelection2',True);call(d,'ShowNamedView2','*等轴测',7);call(d,'ViewZoomtofit2');call(d,'GraphicsRedraw2');pythoncom.PumpWaitingMessages();time.sleep(.4)
   temp=DELIVERY/(label+'.bmp');assert call(d,'SaveBMP',str(temp),1600,1100)
   Image.open(temp).save(DELIVERY/(label+'.png'));result.append(label+'.png');print('NATIVE IMAGE',label,flush=True)
  finally:
   for c,v in zip(refs,vis):put(c,'Visible',v)
   for p,v in prefs.items():call(ext,'SetUserPreferenceToggle',p,0,v)
 # Show the unresolved interface honestly, with the carriage transparent.
 a=document(sw,'总装4.SLDASM');activate(sw,a);allc=call(a,'GetComponents',False);leaf=[c for c in allc if call(call(c,'GetModelDoc2'),'GetType')==1]
 vis=[get(c,'Visible') for c in leaf];paint=[];ext=get(a,'Extension');prefs={p:call(ext,'GetUserPreferenceToggle',p,0) for p in (4,5,6,7,196)}
 try:
  for c in leaf:
   name=get(c,'Name2');keep=name.startswith('齿轮齿条-1/') or any(x in name for x in ['滑台连接件_原零件4','同步带压板-'])
   if not keep:put(c,'Visible',0)
   if '滑台连接件_原零件4' in name or '齿条轴双轴承座-' in name:
    old=list(get(c,'MaterialPropertyValues'));paint.append((c,old));values=old.copy()
    if '滑台连接件' in name:values[7]=.75
    else:values[:3]=[.85,.16,.12];values[7]=0
    put(c,'MaterialPropertyValues',arr(values))
  for p in prefs:call(ext,'SetUserPreferenceToggle',p,0,False)
  call(a,'ClearSelection2',True);call(a,'ShowNamedView2','*等轴测',7);call(a,'ViewZoomtofit2');call(a,'GraphicsRedraw2');time.sleep(.3)
  temp=DELIVERY/'齿条轴承与滑台接口_待确认.bmp';assert call(a,'SaveBMP',str(temp),1600,1100);Image.open(temp).save(temp.with_suffix('.png'))
 finally:
  for c,old in paint:put(c,'MaterialPropertyValues',arr(old))
  for c,v in zip(leaf,vis):put(c,'Visible',v)
  for p,v in prefs.items():call(ext,'SetUserPreferenceToggle',p,0,v)
 a=document(sw,'总装4.SLDASM');activate(sw,a);call(a,'ClearSelection2',True)
 print(json.dumps(result,ensure_ascii=False),flush=True)
if __name__=='__main__':main()
