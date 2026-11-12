"""Associative native review drawings. Critical manufacturing notes stay editable.

Each custom part receives native projected views and Chinese material/process notes.
This is a review package; incomplete load/fit/vendor interfaces are explicitly named.
"""
import sys,json,math,textwrap
from native_design import *

DELIVERY=ROOT/'outputs/机械设计_20261107'
DRAWINGS=DELIVERY/'原生工程图'
SINGLE_PDF=DELIVERY/'图纸分页'

NOTES={
 '滑台连接件_原零件4':['当前源结构与新增齿条轴承座在总装中重叠；不能据此直接加工。','同步带夹紧件距齿条轴心约6；Ø19轴承需重新布置支承或通道。','保留源几何供接口评审；确认路线后重出带孔位、配合与公差的正式图。'],
 '滑轨长板':['源模型含两个不相连实体；每组2件，分别下料加工。','不能把两片结构按连续40mm宽整板计算弯曲刚度。','导轨型号、两片的实际连接和支承跨距尚未完整校核。'],
 '夹爪中间轴':['Ø10 h6×42；两端M4-6H深6，底孔Ø3.3深8。','齿轮键槽宽3、总长8、深1.8；槽中心距原生X正端13。','精磨两端轴承段；同轴度设计目标0.02；键槽根部去毛刺。'],
 '夹爪输出轴':['Ø10 h6×42；两端M4-6H深6，底孔Ø3.3深8。','两键槽宽3、总长8、深1.8；槽中心距原生X正端13及25.5。','精磨两端轴承段；同轴度设计目标0.02；夹爪轮毂用3×3×8平键。'],
 '齿条传动阶梯轴':['总长39.1：Ø5夹持段10.1＋Ø12挡肩2.4＋Ø10承载段26.6。','轴承末端10长为Ø10 h6；端面M4-6H深6、底孔深8；挡肩根R0.3。','键槽宽3、总长8、深1.8；配A3×3×8，齿轮孔Ø10 H7。'],
 '齿条轴双轴承座':['35×35×12；Ø19 H7沉孔深10；底部2厚外圈挡肩，中心Ø17避让。','4-Ø3.3贯穿，孔中心(±12.5,±12.5)；同装夹精加工两轴承座。'],
 '齿条轴承压盖':['35×35×2；中心Ø17；4-Ø3.3，孔距25×25。','压盖只限位外圈；转动件、密封圈与Ø12轴端垫片不得被夹紧。'],
 '夹爪轴承压盖':['34×58×2；双孔Ø17，中心距30。','4-Ø3.3；孔中心为(±14,±15)，以板中心为原点；两大孔(0,±15)。'],
 '底盘连接立柱':['Ø10×70；两端M4-6H深8，底孔Ø3.3深10。','两端面平行设计目标0.05；四根等高，装配后检查上下板平行。'],
 '定位轮窗口加强框':['86×64×3；中间窗口70×30。','4-Ø3.3，孔距44×52；原生XY孔中心X=-29/15、Y=±26；去毛刺。'],
 '定位轮安装支柱':['Ø6×33；两端M3，底孔Ø2.5；螺纹有效深度至少8。','八根等高；可询购双通柱，非库存规格时车削；定位轮接口尚未冻结。'],
 '树莓派安装托板':['100×70×3；Pi孔中心(3.5,3.5),(61.5,3.5),(3.5,52.5),(61.5,52.5)，Ø2.8。','支柱孔中心(12.5,3),(82.5,3),(12.5,48),(82.5,48)，Ø3.3。','坐标为原生模型XY；PCB孔距58×49；PETG先打试孔片校准。'],
 '主控通用托板_板卡孔待定':['100×80×3；4-Ø3.3支柱孔，孔距70×60；4个3×8扎带槽。','当前不是407板卡安装孔；选定PCB后补孔及接口避让。'],
 '定位轮固定架':['上板4厚，固定孔4-Ø3.3，孔中心X=-6/38、Y=±26，Z=51。','双支耳5厚；摆轴Ø6.2，轴线Y，轴心X0、Z24。','原生坐标与轮模块一致；轮、编码器及行程止挡未采购定型。'],
 '定位轮浮动摆架':['双侧板6厚；摆轴与轮轴中心距30；衬套孔Ø8、有效深6。','MR126孔Ø12深4；轮轴通孔Ø6.2；左右轴承孔同装夹。','此几何适配Ø48×10轮包络；58×34采购候选不能直接装入。'],
 '定位轮轮轴':['Ø6 h6×32；两端轴向限位及轮毂连接随轮型补全。','此评审图不含最终挡圈槽或端螺纹，不作为成品投产图。'],
 '定位轮摆轴':['Ø6×44；两端限位待统一为M3端螺纹或挡圈。','此评审图未完成最终端部止退；不得据此作为最终成品。'],
 '齿条电机架':['保留原背板/顶板2厚；顶面35×35，中心通孔Ø17。','轴承座安装4-Ø3.3，孔距25×25；原2mm背板包络校核不达标。','请比较背顶4mm候选；当前件暂不投产。'],
 '齿条电机架_背顶4mm候选':['背板及顶板向内部各加2，最终4厚；外包络与安装接口不变。','顶面中心Ø17，4-Ø3.3孔距25×25；内角拟R3，刀具圆角需后续建模。','背板静强度包络约3.09；底部孔缘与整架扭转未验证；候选未安装。'],
 '齿轮支撑件':['原5mm腹板；双Ø19 H7贯穿，中心距30；配6800。','4-M3-6H压盖孔；装配轴线及孔位按原生基准，双孔同装夹。'],
 '舵机连接件to齿条':['原7mm腹板；双Ø19 H7深5轴承沉孔，中心距30。','2mm外圈挡肩中心Ø17避让；4-M3-6H；舵机窗口按现有壳体包络。'],
}

def note(d,text,x,y,size=3.,bold=False):
 call(d,'ClearSelection2',True);n=call(d,'InsertNote',text)
 assert n;an=call(n,'GetAnnotation');fmt=call(an,'GetTextFormat',0)
 put(fmt,'CharHeight',size/1000);put(fmt,'TypeFaceName','宋体');put(fmt,'Bold',bold)
 assert call(an,'SetTextFormat',0,False,fmt);assert call(an,'SetPosition2',x,y,0.)
 return n

def compact(text,width=70):
 # ASCII characters occupy about half a CJK character in the drawing font.
 lines=[];line='';count=0.
 for c in text:
  cost=.55 if ord(c)<128 else 1
  if count+cost>width:lines.append(line);line='';count=0
  line+=c;count+=cost
 if line:lines.append(line)
 return lines

def shaft_dimensions(sw,d,views,row):
 if row['name'] not in ['夹爪中间轴','夹爪输出轴']:return []
 result=[];v=views[0];model=document(sw,row['name']+'.SLDPRT');circles=[]
 for b in call(model,'GetBodies2',0,True):
  for edge in call(b,'GetEdges'):
   curve=call(edge,'GetCurve')
   if call(curve,'IsCircle'):
    p=get(curve,'CircleParams')
    if abs(p[6]-.005)<1e-7:circles.append((p,edge))
 assert len(circles)>1
 lo=min(circles,key=lambda p:p[0][0])[1];hi=max(circles,key=lambda p:p[0][0])[1]
 call(d,'ClearSelection2',True);assert call(v,'SelectEntity',lo,False);assert call(v,'SelectEntity',hi,True)
 ol=call(v,'GetOutline');dim=call(d,'AddHorizontalDimension2',(ol[0]+ol[2])/2,ol[1]-.010,0.)
 assert dim;value=get(call(dim,'GetDimension2',0),'SystemValue');print('DIMENSION CHECK',row['name'],value,flush=True);assert abs(value-.042)<1e-7
 result.append(value*1000)
 v=views[2];call(d,'ClearSelection2',True);assert call(v,'SelectEntity',hi,False)
 ol=call(v,'GetOutline');dim=call(d,'AddDiameterDimension2',ol[2]+.014,ol[3]+.010,0.);assert dim
 value=get(call(dim,'GetDimension2',0),'SystemValue');assert abs(value-.010)<1e-7;result.append(value*1000)
 call(d,'ClearSelection2',True);return result

def export(sw,row,index):
 name=row['name'];template=call(sw,'GetUserPreferenceStringValue',10)
 d=call(sw,'NewDocument',template,8,.420,.297);assert d
 sheet=call(d,'GetCurrentSheet');sheetname=call(sheet,'GetName')
 assert call(d,'SetupSheet5',sheetname,8,13,1.,1.,False,'',.420,.297,'',False)
 # The installed template contains a sheet-format feature; changing paper size
 # alone leaves its old border. Remove only that feature in this new drawing.
 f=call(d,'FirstFeature');formats=[]
 while f:
  sf=call(f,'GetFirstSubFeature')
  while sf:
   if call(sf,'GetTypeName2')=='DrTemplate':formats.append(sf)
   sf=call(sf,'GetNextSubFeature')
  f=call(f,'GetNextFeature')
 for f in formats:
  call(d,'ClearSelection2',True);assert call(f,'Select2',False,0);assert call(get(d,'Extension'),'DeleteSelection2',0)
 for pref in (4,5,6,7,196):call(get(d,'Extension'),'SetUserPreferenceToggle',pref,0,False)
 call(d,'ForceRebuild3',False)
 views=[]
 boxes=[(.02,.102,.216,.214),(.02,.224,.216,.269),(.246,.102,.318,.214),(.334,.224,.402,.269)]
 for standard,box in zip(['*前视','*上视','*右视','*等轴测'],boxes):
  x0,y0,x1,y1=box;v=call(d,'CreateDrawViewFromModelView3',row['path'],standard,(x0+x1)/2,(y0+y1)/2,0.)
  assert v,(name,standard);put(v,'UseSheetScale',0);put(v,'ScaleDecimal',1.);call(v,'SetDisplayMode3',False,1,False,False);views.append(v)
 call(d,'ForceRebuild3',False)
 fits=[]
 corners=np.array([[x,y,z] for x in (row['bbox_mm'][0],row['bbox_mm'][3]) for y in (row['bbox_mm'][1],row['bbox_mm'][4]) for z in (row['bbox_mm'][2],row['bbox_mm'][5])])/1000
 for v,box in zip(views,boxes):
  tr=np.array(get(get(v,'ModelToViewTransform'),'ArrayData'));projected=corners@tr[:9].reshape(3,3);dims=np.ptp(projected,axis=0)
  fits.append(min((box[2]-box[0])/max(dims[0],1e-6),(box[3]-box[1])/max(dims[1],1e-6))*.84)
 scales=[.05,.1,.125,.2,.25,1/3,.5,1.,2.,3.,4.]
 scale=max([s for s in scales if s<=min(fits[:3])] or [.05]);iso_scale=max([s for s in scales if s<=fits[3]] or [.05])
 for j,v in enumerate(views):put(v,'ScaleDecimal',scale if j<3 else iso_scale)
 call(d,'ForceRebuild3',False)
 for j,(v,box,label) in enumerate(zip(views,boxes,['主视','俯视','右视','轴测'])):
  ol=np.array(call(v,'GetOutline'));pos=np.array(get(v,'Position'));pos[:2]+=np.array([(box[0]+box[2])/2,(box[1]+box[3])/2])-(ol[:2]+ol[2:])/2
  put(v,'Position',arr(pos));note(d,label+f' 比例{scale if j<3 else iso_scale:g}',(box[0]+box[2])/2-.013,box[1]-.003,2.6)
 dimensions=shaft_dimensions(sw,d,views,row)
 # Border/title lines are ordinary editable native drawing sketch entities.
 call(d,'ActivateView','');sm=get(d,'SketchManager');call(sm,'InsertSketch',True)
 call(sm,'CreateCornerRectangle',.01,.01,0.,.410,.287,0.)
 call(sm,'CreateLine',.010,.093,0.,.410,.093,0.);call(sm,'CreateLine',.292,.010,0.,.292,.093,0.)
 call(sm,'InsertSketch',True)
 note(d,name,.016,.283,4.,True)
 note(d,'评审版 2026-11-07；单位mm；未完成项见技术说明',.205,.282,3.)
 lines=[]
 for text in NOTES.get(name,[]):lines.extend(compact(text,76))
 if name.startswith('圆柱齿轮'):
  lines.extend(compact(row['spec'],76));lines.extend(compact('采购同模数、同压力角成品齿轮后加工孔/键槽；现有齿形仅装配表示，不用轮廓放样加工齿面。',76))
 if '隔套' in name:lines.extend(compact(row['spec']+'；端面修平去毛刺；不得预紧轴承；只接触内圈。',76))
 if not lines:
  b=row.get('bbox_mm')
  if b:lines.append('模型局部XYZ包络：'+ ' × '.join(f'{b[j+3]-b[j]:.2f}' for j in range(3))+'；包络为参考尺寸。')
  lines.extend(compact(row['spec'],76))
 lines.extend(compact('材料：'+row['material'],76));lines.extend(compact('工艺：'+row['process'],76))
 lines.extend(compact('状态：'+row['status'],76))
 if len(lines)>12:raise RuntimeError(('Drawing notes too long',name,len(lines)))
 for j,line in enumerate(lines):note(d,line,.015,.088-j*.0059,2.9)
 titlelines=[f'M{index:03d}  '+name,f'数量：{row["quantity"]}   版本：R1评审',f'主视比例：{scale:g}   A3 第三角法','模型：'+name+'.SLDPRT','尺寸以原生模型＋明确标注为准','待定孔位/强度未闭环项禁止投产']
 for j,line in enumerate(titlelines):
  for k,part in enumerate(compact(line,32)):note(d,part,.298,.084-j*.011-k*.0046,2.8,j==0)
 call(d,'ClearSelection2',True);call(d,'ForceRebuild3',False);call(d,'ViewZoomtofit2')
 save(d,DRAWINGS/(name+'.SLDDRW'))
 error=call(d,'SaveAs3',str(SINGLE_PDF/(f'{index:03d}_'+name+'.pdf')),0,1)
 assert error==0,(name,error)
 title=call(d,'GetTitle');call(sw,'CloseDoc',title)
 print('DRAWING',index,name,'SCALE',scale,flush=True)
 return dict(name=name,drawing=str(DRAWINGS/(name+'.SLDDRW')),pdf=str(SINGLE_PDF/(f'{index:03d}_'+name+'.pdf')),scale=scale,checked_dimensions_mm=dimensions)

def main():
 sys.stdout.reconfigure(encoding='utf-8');sw=connect();DRAWINGS.mkdir(parents=True,exist_ok=True);SINGLE_PDF.mkdir(exist_ok=True)
 data=json.loads((ROOT/'docs/mechanical/当前BOM原始记录_20261107.json').read_text(encoding='utf-8'));rows=[r for r in data if r['category'] in ('加工','打印')]
 candidate=dict(next(r for r in rows if r['name']=='齿条电机架'))
 candidate.update(name='齿条电机架_背顶4mm候选',quantity=1,path=str(OUT/'齿条电机架_背顶4mm候选.SLDPRT'),material='6061-T6，屈服保证≥240MPa',process='CNC一体加工；背板与顶板4厚，外接口保持；内角R3待完善',status='单独候选，未装入总装，底部孔缘与整架扭转待验证')
 rows.append(candidate)
 # Pilot mode for visual verification before batch export.
 names=sys.argv[1:];selected=[(i,r) for i,r in enumerate(rows,1) if not names or r['name'] in names]
 prev=call(sw,'GetUserPreferenceToggle',86);call(sw,'SetUserPreferenceToggle',86,False)
 try:result=[export(sw,r,i) for i,r in selected]
 finally:call(sw,'SetUserPreferenceToggle',86,prev)
 log=DELIVERY/'工程图导出记录.json';old=json.loads(log.read_text(encoding='utf-8')) if log.exists() else []
 result={r['name']:r for r in old+result};log.write_text(json.dumps(list(result.values()),ensure_ascii=False,indent=2),encoding='utf-8')
if __name__=='__main__':main()
