"""Keep working references inside the authorized assembly copy, preserving native parts."""
import sys,shutil,json
from native_design import *
def main():
 sys.stdout.reconfigure(encoding='utf-8');sw=connect();dest=SOURCE/'采购参考件';dest.mkdir(exist_ok=True);records=[]
 a=document(sw,'齿轮齿条.SLDASM');activate(sw,a)
 rack=next(c for c in call(a,'GetComponents',True) if 'rack spur rectangular_gb' in get(c,'Name2'))
 old=Path(call(rack,'GetPathName'));p=dest/'模数1直齿齿条_300.SLDPRT'
 shutil.copy2(old,p)
 call(sw,'DocumentVisible',False,1)
 try:
  e=byref_int();w=byref_int();d=call(sw,'OpenDoc6',str(p),1,1,'',e,w);assert d
 finally:call(sw,'DocumentVisible',True,1)
 activate(sw,a);initial=np.array(get(get(rack,'Transform2'),'ArrayData'));call(a,'ClearSelection2',True);call(rack,'Select2',False,0)
 assert call(a,'ReplaceComponents',str(p),get(rack,'ReferencedConfiguration'),False,True)
 c=next(c for c in call(a,'GetComponents',True) if Path(call(c,'GetPathName'))==p)
 assert np.allclose(get(get(c,'Transform2'),'ArrayData'),initial,atol=1e-8,rtol=0)
 records.append(dict(old=str(old),new=str(p),pose_preserved=True));save(a,SOURCE/'齿轮齿条.SLDASM')
 a=document(sw,'滑轨2.SLDASM');activate(sw,a)
 c=next(c for c in call(a,'GetComponents',True) if get(c,'Name2').startswith('皮带2-'))
 old=call(c,'GetPathName');p=dest/'同步带_MXL_长度待定.SLDPRT';assert call(c,'SaveVirtualComponent',str(p));records.append(dict(old=old,new=str(p)))
 save(a,SOURCE/'滑轨2.SLDASM');a=document(sw,'总装4.SLDASM');activate(sw,a);call(a,'ForceRebuild3',False);save(a,SOURCE/'总装4.SLDASM')
 (ROOT/'docs/mechanical/采购参考件引用整理_20261107.json').write_text(json.dumps(records,ensure_ascii=False,indent=2),encoding='utf-8')
 print('NATIVE STANDARD REFERENCES LOCALIZED',flush=True)
if __name__=='__main__':main()
