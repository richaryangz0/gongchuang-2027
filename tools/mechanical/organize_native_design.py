"""Replace earlier layout primitives with Chinese-named, editable native parts."""
import json,sys
import numpy as np
from native_design import *

NAMES={
 'COLUMN_D10_H70_M4_PILOT':'底盘连接立柱',
 'F407_POST_D6_H12_M3_PILOT':'主控托板铜柱',
 'TRAY_SUPPORT_D6_H12_M3_PILOT':'树莓派托板铜柱',
 'PI4_POST_D5_H10_M2P5_PILOT':'树莓派板卡铜柱',
 'PI4_TRAY_100x70_T3_R2':'树莓派托板',
 'PI4_PCB_ENVELOPE_85x56':'树莓派4B板卡外形',
 'F407_ADAPTER_UNCONFIRMED':'主控通用托板_板卡孔待定',
 'ODO_SUPPORT_D6_H33_M3_PILOT':'定位轮安装支柱',
 'ODO_REINFORCEMENT_86x64_T3_R2':'定位轮窗口加强框',
}

def create_column(sw):
 d=new_part(sw)
 sketch(d,'立柱截面草图',lambda sm,p:circle(sm,p(0,0,0),5))
 extrude(d,'立柱外圆_长70',70)
 holes(d,'下端M4底孔_深10',[(0,0,0)],3.3,length=10,reverse=True)
 holes(d,'上端M4底孔_深10',[(0,0,0)],3.3,length=10,offset=70)
 finish(d,OUT/'底盘连接立柱.SLDPRT',材料='6061-T6',加工方式='车削外圆和端面；两端钻Ø3.3深10，攻M4-6H深8',规格='Ø10×70；两端M4',设计状态='装配评审')
 return d

def create_controller(sw):
 d=new_part(sw)
 def draw(sm,p):
  call(sm,'CreateCornerRectangle',-.05,-.04,0,.05,.04,0)
  for x in (-35,35):
   for y in (-30,30):circle(sm,p(x,y,0),1.65)
 sketch(d,'托板外形与铜柱孔草图',draw)
 extrude(d,'托板厚度3',3)
 def slots(sm,p):
  for x in (-30,30):
   for y in (-14,14):call(sm,'CreateCornerRectangle',*p(x-1.5,y-6,0),*p(x+1.5,y+6,0))
 sketch(d,'线束绑带槽草图',slots);cut(d,'线束绑带槽')
 finish(d,OUT/'主控通用托板_板卡孔待定.SLDPRT',材料='PETG',加工方式='FDM打印；0.2层高，4壁，40%填充；安装孔打印后通孔修整',规格='100×80×3；支柱孔70×60，4-Ø3.3',设计状态='板卡型号与PCB孔待定；现孔仅为托板安装孔')
 return d

def copy_native(sw,old,new):
 d=document(sw,old+'.SLDPRT');activate(sw,d)
 before=volume(d)
 err=call(d,'SaveAs3',str(OUT/(new+'.SLDPRT')),0,3)
 if err:raise RuntimeError(('Native copy failed',old,err))
 nd=call(sw,'OpenDoc6',str(OUT/(new+'.SLDPRT')),1,1,'',byref_int(),byref_int())
 activate(sw,nd)
 # Preserve feature/sketch objects, rename only feature labels created by this task.
 f=call(nd,'FirstFeature');i=0
 while f:
  typ=call(f,'GetTypeName2')
  if typ in ('Boss','BossThin','ICE','Extrusion') and get(f,'Name').isascii():
   i+=1;put(f,'Name',new+'成形'+str(i))
  f=call(f,'GetNextFeature')
 properties(nd,设计状态='装配评审；保留原生草图和特征')
 if '托板'==new[-2:]:properties(nd,材料='PETG',加工方式='FDM打印；孔后加工清理',规格='100×70×3；Pi孔距58×49，4-Ø2.8')
 elif '铜柱' in new:properties(nd,材料='黄铜H59',加工方式='采购成品铜柱；螺纹模型以底孔简化')
 elif '加强框' in new:properties(nd,材料='6061-T6',加工方式='3mm板CNC铣削或激光落料后精修孔')
 elif '安装支柱' in new:properties(nd,材料='6061-T6',加工方式='车削，两端M3攻丝；按成品规格优先采购')
 elif '板卡外形' in new:properties(nd,材料='FR-4',加工方式='采购树莓派4B；模型为板卡外形，未含接口')
 assert abs(volume(nd)-before)<1e-12
 save(nd,OUT/(new+'.SLDPRT'))
 return nd

def main():
 sys.stdout.reconfigure(encoding='utf-8');OUT.mkdir(exist_ok=True)
 sw=connect();asm=document(sw,'总装4.SLDASM');activate(sw,asm)
 record=[]
 for old,new in NAMES.items():
  if not (OUT/(new+'.SLDPRT')).exists():
   if old=='COLUMN_D10_H70_M4_PILOT':create_column(sw)
   elif old=='F407_ADAPTER_UNCONFIRMED':create_controller(sw)
   else:copy_native(sw,old,new)
  activate(sw,asm)
  candidates=[c for c in call(asm,'GetComponents',True) if Path(call(c,'GetPathName')).stem==old]
  before=[list(get(get(c,'Transform2'),'ArrayData')) for c in candidates]
  if not candidates:continue
  call(asm,'ClearSelection2',True);call(candidates[0],'Select2',False,0)
  if not call(asm,'ReplaceComponents',str(OUT/(new+'.SLDPRT')),'',True,True):raise RuntimeError('Replace failed '+old)
  after=[list(get(get(c,'Transform2'),'ArrayData')) for c in call(asm,'GetComponents',True) if Path(call(c,'GetPathName')).stem==new]
  for x in before:
   if not any(np.allclose(x,y,atol=1e-9) for y in after):raise RuntimeError('Replacement moved component '+new)
  record.append({'old':old,'new':new,'instances':len(before)});print('REPLACED',new,len(before),flush=True)
 # Put additions into the user's pre-existing chassis assembly, preserving positions.
 comps=call(asm,'GetComponents',True);chassis=next(c for c in comps if get(c,'Name2')=='底盘-1')
 additions=[c for c in comps if '原生设计' in call(c,'GetPathName') or '新增设计_20261106' in call(c,'GetPathName')]
 transforms={}
 for c in additions:
  transforms.setdefault(call(c,'GetPathName'),[]).append(list(get(get(c,'Transform2'),'ArrayData')))
 if additions:
  selected=win32com.client.VARIANT(pythoncom.VT_ARRAY|pythoncom.VT_DISPATCH,additions)
  if not call(asm,'ReorganizeComponents',selected,chassis):raise RuntimeError('Reorganization failed')
  for path,old_transforms in transforms.items():
   new_transforms=[get(get(c,'Transform2'),'ArrayData') for c in call(asm,'GetComponents',False) if call(c,'GetPathName')==path]
   assert len(old_transforms)==len(new_transforms)
   for t in old_transforms:assert any(np.allclose(v,t,atol=1e-8) for v in new_transforms),path
  print('MOVED INTO CHASSIS',len(additions),flush=True)
 call(asm,'EditRebuild3');save(call(chassis,'GetModelDoc2'),SOURCE/'底盘.SLDASM');save(asm,SOURCE/'总装4.SLDASM')
 (OUT/'中文原生替换记录.json').write_text(json.dumps(record,ensure_ascii=False,indent=2),encoding='utf-8')
 print('ROOT_COMPONENTS',len(call(asm,'GetComponents',True)),flush=True)

if __name__=='__main__':main()
