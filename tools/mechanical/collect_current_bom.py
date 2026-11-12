"""Collect leaf quantities and proposed material/manufacturing metadata."""
import sys,json
from collections import Counter
from native_design import *

PURCHASE={
 '模数1直齿齿条_300':('m1、20°直齿齿条，长300、截面15×10；同系列齿轮实配侧隙','采购成品，端面及安装孔按图改制','45钢调质；齿面硬度由厂家提供'),
 'rack spur rectangular_gb':('m1、20°直齿齿条，长300、截面15×10；与小齿轮同系列，实配侧隙','采购成品，端面和安装孔按图改制','45钢调质；齿面硬度由厂家提供'),
 '42':('PD42S1 CAN配套42步进；核对实际电机铭牌','采购成品','厂家原材料'),
 '35':('PD35S1 CAN配套35步进；24V，曲线待厂家确认','采购成品','厂家原材料'),
 '80l':('80mm麦克纳姆轮；实物A/B左右各2，安装方向核对','采购成品','铝/塑轮毂＋橡胶滚子'),
 '单轴舵机':('15kgf·cm级比赛舵机，具体电压/型号待确认','采购成品','厂家原材料'),
 '金属主舵盘':('与舵机花键匹配；原厂孔位','采购成品','铝合金'),
 '联轴器':('42电机—轮毂接口，按原件型号孔径','采购成品','厂家原材料'),
 '滑轨':('源模型5mm级导轨；长度及型号以采购图确认','采购导轨','轴承钢'),
 '滑轨滑块':('与导轨配套；源模型每轨1滑块','采购滑块','轴承钢'),
 '相机':('现有相机，按实际外壳和接口','采购成品','厂家原材料'),
 '二维码相机':('现有二维码相机','采购成品','厂家原材料'),
 '云台旋转底盘':('源总成外形；减速/支承额定载荷待厂家资料','采购/既有总成','厂家原材料'),
}

def classify(stem):
 if stem in PURCHASE:return '采购'
 if any(v in stem for v in ['梅花联轴器','mxl','MXL','轴承_','铜柱','压簧','衬套','磁铁','编码器空间','全向轮外形','普通平键','平键_','皮带2-','弹簧导柱']):return '采购'
 if stem in ['树莓派4B板卡外形']:return '采购'
 if stem in ['树莓派安装托板','主控通用托板_板卡孔待定']:return '打印'
 return '加工'

def main():
 sys.stdout.reconfigure(encoding='utf-8');sw=connect();a=document(sw,'总装4.SLDASM');counts=Counter();models={};where={}
 for c in call(a,'GetComponents',False):
  if call(c,'GetSuppression')==0:continue
  d=call(c,'GetModelDoc2')
  if not d or call(d,'GetType')!=1:continue
  path=call(c,'GetPathName');stem=Path(path).stem
  if stem=='示例':continue
  key=(path,get(c,'ReferencedConfiguration'));counts[key]+=1;models[key]=d;where.setdefault(key,set()).add(get(c,'Name2').split('/')[0])
 rows=[]
 for (path,config),qty in counts.items():
  d=models[(path,config)];stem=Path(path).stem;category=classify(stem)
  meta={p:call(d,'GetCustomInfoValue','',p) for p in ['材料','加工方式','规格','设计状态']}
  for p,v in meta.items():
   if '未指定' in v:meta[p]=''
  if stem in PURCHASE:
   spec,process,material=PURCHASE[stem];meta={'规格':spec,'加工方式':process,'材料':material,'设计状态':'既有件；采购型号核对'}
  if not meta['材料']:meta['材料']='45钢调质' if any(t in stem for t in ['轴2','轴套','圆柱齿轮','齿条轴']) else '6061-T6（建议，需材料证明）'
  if not meta['加工方式']:meta['加工方式']='采购成品，核对厂家尺寸和额定载荷' if category=='采购' else 'CNC/板料加工；按原生模型与工程图'
  if not meta['规格']:
   meta['规格']='按原生模型；关键尺寸见关联工程图'
   if '梅花联轴器' in stem:meta['规格']='SRJ-C20，5mm孔，按实际两半及弹性体总长核对'
   if 'mxl' in stem:meta['规格']='MXL 30齿，节距2.032，带宽9.525，孔Ø8'
   if '轴2' in stem:meta['规格']='Ø8；长34' if '短' in stem else 'Ø8；长44.5'
   if '普通平键' in stem:meta['规格']='GB/T1096 A型3×3×8'
   if '皮带2-' in stem or stem.startswith('同步带_MXL'):meta['规格']='MXL，宽9.525；齿数按张紧行程确认'
   if '轴套5712' in stem:meta['规格']='源模型Ø7/Ø5，长12，锁紧方式待核'
   if stem in ['主控托板铜柱','树莓派托板铜柱']:meta['规格']='双通铜柱 M3，外径6，高12；两端内螺纹'
   if stem=='树莓派板卡铜柱':meta['规格']='双通铜柱 M2.5，外径5，高10；两端内螺纹'
   if stem=='树莓派4B板卡外形':meta['规格']='Raspberry Pi 4B；安装孔距58×49，4-Ø2.7；孔径仅板卡原孔'
  if stem=='定位轮弹簧导柱':meta['加工方式']='采购Ø2不锈钢光杆，切断9并去毛刺'
  if stem.startswith('平键_'):
   meta['加工方式']='采购GB/T1096 A3×3×8圆端平键' if stem.endswith('8') else '采购B3×3×5直端平键或键钢切断精修'
   meta['材料']='45钢'
  if '普通平键' in stem:meta['材料']='45钢';meta['加工方式']='采购GB/T1096标准平键，去毛刺'
  if 'mxl' in stem:meta['材料']='6061铝合金，表面硬质氧化（按供应商规格）'
  if '梅花联轴器' in stem:meta['材料']='铝合金轮毂＋聚氨酯弹性体'
  if '皮带2-' in stem or stem.startswith('同步带_MXL'):meta['材料']='同步带橡胶/聚氨酯＋承力线，按厂家规格'
  if stem in ['圆柱齿轮20×1.5a','圆柱齿轮20×1.5b','圆柱齿轮20×1.5c']:
   meta['加工方式']='采购m1.5 z20 b5钢齿轮；齿面高频淬火目标45–50HRC；热处理后精加工b/c孔键槽，a保持舵盘接口'
   meta['材料']='45钢调质＋齿面淬硬（工艺、变形与疲劳许用值由供应商保证）'
   meta['设计状态']='齿面Hertz初算约663MPa；需厂家硬度/精度及寿命数据，未通过齿面疲劳校核'
   if stem.endswith('a'):meta['规格']='m1.5 z20 b5；原舵盘接口保持，孔位按原生模型'
  if not meta['设计状态']:meta['设计状态']='源件沿用；强度及加工净截面未完整放行'
  if stem in ['零件6^总装4','连接件_原零件6','滑台连接件_原零件4']:
   meta['材料']='待核载荷后选6061-T6/PETG';meta['设计状态']='原几何保留；用途与载荷核对后决定打印或金属加工'
  if stem=='滑台连接件_原零件4':
   meta['材料']='6061-T6；承载件不用FDM'
   meta['加工方式']='CNC；齿条轴承支承与同步带通道重新定接口后加工'
   meta['设计状态']='总装与新增轴承座干涉；当前几何不可直接投产，接口路线待用户选择'
  if stem in ['齿条轴双轴承座','齿条轴承压盖']:
   meta['设计状态']='子装配可配合；总装与原滑台/同步带夹紧件冲突，布局未冻结'
  if category=='打印':meta['材料']='PETG';meta['加工方式']='FDM，0.2mm层高、4壁、40%填充；先试孔并标定收缩'
  if 'ODOMETRY_COMPACT' in stem:category='停用占位';meta['设计状态']='旧STEP布局，待原生模块完成引用替换，禁止据此加工'
  bodies=call(d,'GetBodies2',0,True) or []; boxes=[call(b,'GetBodyBox') for b in bodies]
  if stem=='滑轨长板':
   meta['规格']='270长、3厚；源模型为2个不相连实体，每组2件，单件轮廓见原生实体'
   meta['加工方式']='两块板分别下料、钻孔；不能按连续40mm宽整板加工或计算刚度'
   meta['设计状态']='1组=2实体零件；连接和导轨跨距待完整校核'
  bbox=[min(b[i] for b in boxes)*1000 for i in range(3)]+[max(b[i] for b in boxes)*1000 for i in range(3,6)] if boxes else None
  rows.append(dict(name=stem,quantity=qty,configuration=config,category=category,material=meta['材料'],process=meta['加工方式'],spec=meta['规格'],status=meta['设计状态'],module='、'.join(sorted(where[(path,config)])),path=path,bbox_mm=bbox,volume_mm3=volume(d)*1e9,body_count=len(bodies)))
 rows.sort(key=lambda r:({'加工':0,'打印':1,'采购':2,'停用占位':3}[r['category']],r['name']))
 out=ROOT/'docs/mechanical/当前BOM原始记录_20261107.json';out.write_text(json.dumps(rows,ensure_ascii=False,indent=2),encoding='utf-8');print('BOM LEAF ITEMS',len(rows),'QUANTITY',sum(r['quantity'] for r in rows),flush=True)

if __name__=='__main__':main()
