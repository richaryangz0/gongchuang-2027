"""Replace the old fixed-coordinate mounting layout with face/hole mates."""
import sys,json
from native_mates import *

def main():
 sys.stdout.reconfigure(encoding='utf-8');sw=connect();a=document(sw,'底盘.SLDASM');activate(sw,a)
 cs=call(a,'GetComponents',True)
 find=lambda key:next(c for c in cs if get(c,'Name2').startswith(key+'-'))
 lower=find('底盘下');upper=find('底盘上');tray=find('树莓派安装托板');controller=find('主控通用托板_板卡孔待定')
 results=[]
 def attach(c,base,z_c,z_base,r_c,r_base,centre=None,top=False):
  if not call(c,'IsFixed'):return
  t=np.array(get(get(c,'Transform2'),'ArrayData'));p=t[9:12] if centre is None else np.array(centre)
  f1=plane(c,[0,0,1],z_c);f2=plane(base,[0,0,1],z_base)
  h1=cylinder(c,p,[0,0,1],r_c);h2=cylinder(base,p,[0,0,1],r_base)
  release(a,c)
  label=get(c,'Name2').split('/')[-1]
  add(a,label+'端面贴合',f1,f2)
  add(a,label+'安装孔同心',h1,h2,1,True)
  call(a,'EditRebuild3')
  actual=np.array(get(get(c,'Transform2'),'ArrayData'))
  assert np.allclose(actual,t,atol=1e-8),(label,t.tolist(),actual.tolist())
  results.append({'组件':label,'固定':call(c,'IsFixed'),'位置变化_mm':float(np.linalg.norm(actual[9:12]-t[9:12])*1000),'配合':'端面重合＋安装孔同心（锁定回转）'})
  print('MATED',label,flush=True)
 for c in cs:
  n=get(c,'Name2')
  if n.startswith('底盘连接立柱-'):attach(c,lower,-.07,-.07,.005,.00225)
  elif n.startswith('主控托板铜柱-'):attach(c,lower,-.07,-.07,.003,.00165)
  elif n.startswith('树莓派托板铜柱-'):attach(c,upper,.002,.002,.003,.00165)
  elif n.startswith('树莓派板卡铜柱-'):attach(c,tray,.017,.017,.0025,.0014)
  elif n.startswith('定位轮安装支柱-'):attach(c,lower,-.07,-.07,.003,.00165)
  elif n.startswith('定位轮窗口加强框-'):
   t=np.array(get(get(c,'Transform2'),'ArrayData'));p=np.array([-29.,-26.,0.])/1000@t[:9].reshape(3,3)+t[9:12]
   attach(c,lower,-.072,-.072,.00165,.00165,p)
 p=np.array([.035,.03,-.058]);post=next(c for c in cs if get(c,'Name2').startswith('主控托板铜柱-') and np.linalg.norm(np.array(get(get(c,'Transform2'),'ArrayData')[9:11])-p[:2])<1e-6)
 attach(controller,post,-.058,-.058,.00165,.003,p)
 p=np.array([-.08,.03,.014]);post=next(c for c in cs if get(c,'Name2').startswith('树莓派托板铜柱-') and np.linalg.norm(np.array(get(get(c,'Transform2'),'ArrayData')[9:11])-p[:2])<1e-6)
 attach(tray,post,.014,.014,.00165,.003,p)
 pcb=find('树莓派4B板卡外形');p=np.array([-.0805,-.049,.027]);post=next(c for c in cs if get(c,'Name2').startswith('树莓派板卡铜柱-') and np.linalg.norm(np.array(get(get(c,'Transform2'),'ArrayData')[9:11])-p[:2])<1e-6)
 attach(pcb,post,.027,.027,.00135,.0025,p)
 save(a,SOURCE/'底盘.SLDASM');root=document(sw,'总装4.SLDASM');activate(sw,root);save(root,SOURCE/'总装4.SLDASM')
 (OUT/'安装件配合核对.json').write_text(json.dumps(results,ensure_ascii=False,indent=2),encoding='utf-8')
 print('CONSTRAINED',len(results),flush=True)

if __name__=='__main__':main()
