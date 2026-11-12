"""Persist custom virtual parts for stable native drawing references."""
import sys
from native_design import *
def main():
 sys.stdout.reconfigure(encoding='utf-8');sw=connect()
 for title,mapping in [('滑轨2.SLDASM',{'零件4^':'滑台连接件_原零件4'}),('总装4.SLDASM',{'齿条承接件^':'齿条承接件','零件6^':'连接件_原零件6'})]:
  a=document(sw,title);put(a,'Visible',True);activate(sw,a)
  for c in call(a,'GetComponents',True):
   for prefix,name in mapping.items():
    if get(c,'Name2').startswith(prefix):
     assert call(c,'SaveVirtualComponent',str(OUT/(name+'.SLDPRT')))
     print('EXTERNAL NATIVE',get(c,'Name2'),call(c,'GetPathName'),flush=True)
  save(a,SOURCE/title)
 print('EXTERNAL DRAWING REFERENCES SAVED',flush=True)
if __name__=='__main__':main()
