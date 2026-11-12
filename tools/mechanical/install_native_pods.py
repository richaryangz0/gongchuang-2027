import sys
from native_mates import *

def main():
 sys.stdout.reconfigure(encoding='utf-8');sw=connect();p=OUT/'正交定位轮原生方案_待选型.SLDASM'
 if not any(call(d,'GetPathName')==str(p) for d in call(sw,'GetDocuments')):
  call(sw,'DocumentVisible',False,2)
  try:call(sw,'OpenDoc6',str(p),2,1,'',byref_int(),byref_int())
  finally:call(sw,'DocumentVisible',True,2)
 a=document(sw,'底盘.SLDASM');put(a,'Visible',True);activate(sw,a)
 cs=call(a,'GetComponents',True);olds=[c for c in cs if 'ODOMETRY_COMPACT' in get(c,'Name2')]
 if olds:
  call(a,'ClearSelection2',True);call(olds[0],'Select2',False,0);assert call(a,'ReplaceComponents',str(p),'',True,True)
 cs=call(a,'GetComponents',True)
 for c in cs:
  if not get(c,'Name2').startswith('正交定位轮原生方案_待选型-'):continue
  fc=next(x for x in call(c,'GetChildren') if Path(call(x,'GetPathName')).stem=='定位轮固定架');R,T=frame(fc);pos=np.array([-.006,-.026,.051])@R+T
  post=next(x for x in cs if get(x,'Name2').startswith('定位轮安装支柱-') and np.linalg.norm(frame(x)[1][:2]-pos[:2])<1e-6)
  if call(c,'IsFixed'):
   release(a,c);add(a,get(c,'Name2')+'安装端面',plane(fc,[0,0,1],-.037),plane(post,[0,0,1],-.037))
   add(a,get(c,'Name2')+'安装孔同心',cylinder(fc,pos,[0,0,1],.00165),cylinder(post,pos,[0,0,1],.003),1,True)
  put(c,'Solving',1);print('NATIVE POD MATED',get(c,'Name2'),flush=True)
 call(a,'ForceRebuild3',False);save(a,SOURCE/'底盘.SLDASM');call(a,'ClearUndoList');root=document(sw,'总装4.SLDASM');put(root,'Visible',True);activate(sw,root);call(root,'ForceRebuild3',False);save(root,SOURCE/'总装4.SLDASM');call(root,'ClearUndoList')
 print('ROOT',len(call(root,'GetComponents',True)),'ALL',len(call(root,'GetComponents',False)),flush=True)

if __name__=='__main__':main()
