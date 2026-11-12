"""Keep original Ø8 belt shaft; specify purchased 5×8 coupling, native space model."""
import sys,shutil
from native_mates import *
def main():
 sys.stdout.reconfigure(encoding='utf-8');sw=connect();a=document(sw,'滑轨2.SLDASM');activate(sw,a)
 cs=call(a,'GetComponents',True);co=next(c for c in cs if get(c,'Name2').startswith('梅花联轴器'));sh=next(c for c in cs if get(c,'Name2').startswith('轴2-'));p=SOURCE/'采购参考件/梅花联轴器_5乘8_外径20长30.SLDPRT'
 if not p.exists():shutil.copy2(Path(call(co,'GetPathName')),p)
 call(sw,'DocumentVisible',False,1)
 try:d=call(sw,'OpenDoc6',str(p),1,1,'',byref_int(),byref_int())
 finally:call(sw,'DocumentVisible',True,1)
 put(d,'Visible',True);activate(sw,d)
 if not call(d,'FeatureByName','八毫米输出夹持孔'):
  before=volume(d);holes(d,'八毫米输出夹持孔',[(0,0,0)],8,length=10,offset=10);assert 280<(before-volume(d))*1e9<315
 properties(d,材料='铝合金轮毂＋聚氨酯弹性体',加工方式='采购5×8成品梅花联轴器；此为原生空间改孔示意，不据此改钻现货5×5夹口',规格='轴孔5×8；外径20、总长30；额定转矩选型门槛≥0.85N·m，厂家核对',设计状态='输出孔已匹配原Ø8轴；具体厂家夹紧结构与额定载荷待确认')
 save(d,p);activate(sw,a);pose=np.array(get(get(co,'Transform2'),'ArrayData'));call(a,'ClearSelection2',True);call(co,'Select2',False,0);assert call(a,'ReplaceComponents',str(p),'',False,True)
 co=next(c for c in call(a,'GetComponents',True) if Path(call(c,'GetPathName'))==p);assert np.allclose(get(get(co,'Transform2'),'ArrayData'),pose,atol=1e-8,rtol=0)
 f=call(a,'FirstFeature');errors=[]
 while f:
  if call(f,'GetTypeName2')=='MateGroup':
   s=call(f,'GetFirstSubFeature')
   while s:
    if not call(s,'IsSuppressed') and call(s,'GetErrorCode2',win32com.client.VARIANT(pythoncom.VT_BYREF|pythoncom.VT_BOOL,False)):
     errors.append((get(s,'Name'),s))
    s=call(s,'GetNextSubFeature')
  f=call(f,'GetNextFeature')
 # Only repair the old concentric mate invalidated by this specific bore edit.
 for name,f in errors:
  print('COUPLING MATE RECHECK',name,call(f,'GetTypeName2'),flush=True)
  if call(f,'GetTypeName2')=='MateConcentric':
   call(f,'SetSuppression2',0,2,win32com.client.VARIANT(pythoncom.VT_EMPTY,None));R,T=frame(co);axis=R[2];point=np.array([0,0,.005])@R+T
   add(a,'同步带轴八毫米夹持孔同心',cylinder(co,point,axis,.004),cylinder(sh,point,axis,.004),1,True)
  else:raise RuntimeError(('Non-concentric coupling mate must be reviewed',name))
 call(a,'ForceRebuild3',False);save(a,SOURCE/'滑轨2.SLDASM');root=document(sw,'总装4.SLDASM');activate(sw,root);call(root,'ForceRebuild3',False);save(root,SOURCE/'总装4.SLDASM')
 print('BELT SHAFT DIAMETER UNCHANGED; 5x8 COUPLING SPACE MODEL SAVED',flush=True)
if __name__=='__main__':main()
