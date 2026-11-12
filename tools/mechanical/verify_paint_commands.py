"""Run both standalone commands and verify no geometry/component count changed."""
import sys,json,re
from native_design import *
def main():
 sys.stdout.reconfigure(encoding='utf-8');sw=connect();results=[]
 for title,filename in [('夹爪输出轴.SLDPRT','零件一键上色.swb'),('总装4.SLDASM','装配体一键上色.swb')]:
  d=document(sw,title);put(d,'Visible',True);activate(sw,d)
  geometry=volume(d) if call(d,'GetType')==1 else len(call(d,'GetComponents',False))
  error=byref_int();success=call(sw,'RunMacro2',str(ROOT/'sw模型/宏工具'/filename),'','main',0,error)
  assert success and error.value==0,(filename,success,error.value)
  after=volume(d) if call(d,'GetType')==1 else len(call(d,'GetComponents',False))
  assert abs(after-geometry)<1e-12
  logfile=ROOT/'sw模型/宏工具'/('零件配色_运行记录.txt' if call(d,'GetType')==1 else '装配体配色_运行记录.txt')
  log=logfile.read_text(encoding='utf-16');count=int(re.search(r'处理=(\d+)',log)[1]);skipped=int(re.search(r'跳过=(\d+)',log)[1]);assert count>0 and skipped==0,log
  e=byref_int();w=byref_int();assert call(d,'Save3',1,e,w) and e.value==0
  results.append(dict(command=filename,success=success,error=error.value,geometry_before=geometry,geometry_after=after,colored=count,skipped=skipped))
  print('VERIFIED MACRO',filename,geometry,after,flush=True)
 (ROOT/'docs/mechanical/上色命令实跑核对_20261107.json').write_text(json.dumps(results,ensure_ascii=False,indent=2),encoding='utf-8')
if __name__=='__main__':main()
