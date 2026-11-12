"""Load saved assembly sequentially with rendering disabled during each open."""
import sys,time
from native_design import *
def main():
 sys.stdout.reconfigure(encoding='utf-8')
 for _ in range(40):
  try:sw=connect();break
  except Exception:time.sleep(.5)
 put(sw,'Visible',True)
 call(sw,'DocumentVisible',False,2)
 try:
  for title,path in [('ROOT',SOURCE/'总装4.SLDASM'),('POD',OUT/'正交定位轮原生方案_待选型.SLDASM')]:
   e=byref_int();w=byref_int();d=call(sw,'OpenDoc6',str(path),2,1,'',e,w)
   assert d;print('OPEN',title,e.value,w.value,len(call(d,'GetComponents',False)),flush=True)
 finally:call(sw,'DocumentVisible',True,2)
 # No other load may overlap the root or its subassembly load.
 call(sw,'DocumentVisible',False,1)
 try:
  e=byref_int();w=byref_int();d=call(sw,'OpenDoc6',str(OUT/'齿条电机架_背顶4mm候选.SLDPRT'),1,1,'',e,w)
  print('CANDIDATE',bool(d),e.value,w.value,volume(d)*1e9 if d else None,flush=True)
 finally:call(sw,'DocumentVisible',True,1)
 a=document(sw,'总装4.SLDASM');put(a,'Visible',True);activate(sw,a)
 print('SESSION READY',flush=True)
if __name__=='__main__':main()
