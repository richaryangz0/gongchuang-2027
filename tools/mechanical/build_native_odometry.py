"""Editable native replacement for the earlier imported odometry concept.

Purchased wheel/encoder remain explicitly unselected interface envelopes.
This script does not claim a vendor design or a completed force simulation.
"""
import sys,math,json
from native_mates import *
from detail_gripper_drive import insert_at, ring_part

def make(sw,name,builder,material,process,spec):
 path=OUT/(name+'.SLDPRT')
 if path.exists():
  call(sw,'OpenDoc6',str(path),1,1,'',byref_int(),byref_int());return path
 d=new_part(sw);builder(d)
 finish(d,path,材料=material,加工方式=process,规格=spec,设计状态='原生方案评审；采购接口未冻结')
 call(d,'ClearUndoList');return path

def rect(sm,p,x0,y0,x1,y1):return call(sm,'CreateCornerRectangle',*p(x0,y0,0),*p(x1,y1,0))

def main():
 sys.stdout.reconfigure(encoding='utf-8');sw=connect();OUT.mkdir(exist_ok=True)
 def fixed(d):
  def outline(sm,p):
   pts=[(-10,-32),(44,-32),(44,-6),(8,-6),(8,6),(44,6),(44,32),(-10,32)]
   for v,w in zip(pts,pts[1:]+pts[:1]):call(sm,'CreateLine',*p(*v,0),*p(*w,0))
   for x in (-6,38):
    for y in (-26,26):circle(sm,p(x,y,0),1.65)
   for y in (-9,9):circle(sm,p(16,y,0),1.1)
  sketch(d,'安装板外形及孔草图',outline);extrude(d,'安装板厚4',4,offset=51)
  sketch(d,'两侧支耳草图',lambda sm,p:[rect(sm,p,-8,y,8,y+5) for y in (-20,15)])
  extrude(d,'支耳高度33',33,offset=18)
  holes(d,'摆轴支承孔_6点2',[(0,0,24)],6.2,plane=1)
 framepath=make(sw,'定位轮固定架',fixed,'6061-T6','CNC样件；量产优先改为板件拼装或折弯，待报价','上板4厚；支耳5厚；摆轴Ø6.2')
 def fork(d):
  sketch(d,'双侧摆臂草图',lambda sm,p:[rect(sm,p,-8,y,44,y+6) for y in (-12,6)])
  extrude(d,'摆臂高度16',16,offset=16)
  sketch(d,'后桥连接草图',lambda sm,p:rect(sm,p,-8,-6,0,6));extrude(d,'后桥高度16',16,offset=16)
  holes(d,'摆轴通孔_6点2',[(0,0,24)],6.2,plane=1)
  for side,start in [('左',-6),('右',12)]:holes(d,side+'摆轴衬套孔_8',[(0,0,24)],8,plane=1,length=6,offset=start)
  holes(d,'轮轴通孔_6点2',[(30,0,24)],6.2,plane=1)
  for side,start in [('左',-8),('右',12)]:holes(d,side+'轮轴承沉孔_12深4',[(30,0,24)],12,plane=1,length=4,offset=start)
 forkpath=make(sw,'定位轮浮动摆架',fork,'6061-T6','CNC样件；两侧轴承孔同装夹加工；端部锁紧按采购轮毂细化','有效臂30；双侧板6厚；MR126沉孔')
 wheelpath=ring_part(sw,'全向轮外形占位_待选型',48,6,10,'尼龙轮毂＋TPR滚子（采购件待定）')
 # A wheel envelope is named as such; a smooth cylinder is not sold as an omni wheel.
 for title in ['全向轮外形占位_待选型.SLDPRT']:
  properties(document(sw,title),加工方式='采购90°全向轮；此原生包络不含滚子及锁紧，不能作为加工或采购定型依据',设计状态='轮型待厂家尺寸和报价')
 bearingpath=ring_part(sw,'轴承_MR126',12,6,4,'轴承钢（采购）')
 bushpath=ring_part(sw,'摆轴衬套',8,6.03,6,'含油青铜（采购）')
 def solidshaft(d,diam,length):
  sketch(d,'轴截面草图',lambda sm,p:circle(sm,p(0,0,0),diam/2));extrude(d,'轴长度',length)
 axlepath=make(sw,'定位轮轮轴',lambda d:solidshaft(d,6,32),'45钢','车削Ø6 h6；轮毂夹持和两端轴向限位待轮型确认','Ø6×32')
 pivotpath=make(sw,'定位轮摆轴',lambda d:solidshaft(d,6,44),'45钢','车削Ø6；两端M3内螺纹或轴用挡圈方案待统一','Ø6×44')
 guidepath=make(sw,'定位轮弹簧导柱',lambda d:solidshaft(d,2,9),'不锈钢','采购Ø2光杆切断、去毛刺；导向仅覆盖上端','Ø2×9')
 def spring(d):
  sketch(d,'弹簧中径草图',lambda sm,p:circle(sm,p(0,0,0),2.5))
  call(d,'InsertHelix',False,True,False,False,1,.0185,.00185,10.,0.,0.)
  helix=call(d,'FeatureByPositionReverse',0);put(helix,'Name','弹簧螺旋线_十有效圈')
  fm=get(d,'FeatureManager');definition=call(fm,'CreateDefinition',17)
  put(definition,'CircularProfile',True);put(definition,'CircularProfileDiameter',.0005);put(definition,'Path',helix)
  feat=call(fm,'CreateFeature',definition)
  if not feat:raise RuntimeError('Native circular sweep did not create spring')
  put(feat,'Name','弹簧钢丝扫描_直径0点5')
 springpath=make(sw,'定位轮压簧',spring,'65Mn或琴钢丝（厂家定型）','采购压簧；自由长25，安装长19；有效圈10；封闭端圈与疲劳由厂家确认','线径0.50，中径5，k≈0.494 N/mm；当前CAD为有效圈示意')
 def pcb(d):
  sketch(d,'编码器板卡空间草图',lambda sm,p:rect(sm,p,-6,-6,6,6));extrude(d,'板厚1点6',1.6)
 pcbpath=make(sw,'编码器空间占位_待板型',pcb,'FR-4（采购件）','采购具AB输出的磁编码器；轮轴端磁铁配套；不得据此板卡孔位加工','12×12×1.6，仅空间占位')
 magnetpath=make(sw,'径向磁铁空间占位',lambda d:solidshaft(d,6,2),'径向充磁钕铁硼（采购）','采购，与编码芯片磁场范围匹配','Ø6×2，磁化和间隙须随编码器选型确认')
 # The completed concept remains a separate native assembly, with a single frame datum.
 template=call(sw,'GetUserPreferenceStringValue',9);a=call(sw,'NewDocument',template,0,0.,0.);apath=OUT/'正交定位轮原生方案_待选型.SLDASM';save(a,apath)
 I=np.eye(3);Y=np.array([[1,0,0],[0,0,-1],[0,1,0]])
 base=insert_at(sw,a,framepath,I,np.zeros(3));call(a,'ClearSelection2',True);call(base,'Select2',False,0);call(a,'FixComponent')
 fk=insert_at(sw,a,forkpath,I,np.zeros(3));axis=np.array([0.,1.,0.]);p=np.array([0.,0.,.024])
 add(a,'摆架摆轴同心_允许回转',cylinder(fk,p,axis,.0031),cylinder(base,p,axis,.0031),1,False)
 add(a,'摆架轴向间隙3',plane(fk,axis,-.012),plane(base,axis,-.015),5,False,.003)
 pv=insert_at(sw,a,pivotpath,Y,np.array([0.,-.022,.024]));add(a,'摆轴固定架同心',cylinder(pv,p,axis,.003),cylinder(base,p,axis,.0031),1,True);add(a,'摆轴端面位置',plane(pv,axis,-.022),plane(base,axis,-.020),5,False,.002)
 bearings=[]
 for side,start,facey in [('左',-.012,-.008),('右',.008,.008)]:
  pos=np.array([.030,start,.024]);c=insert_at(sw,a,bearingpath,Y,pos);add(a,side+'轮轴承同心',cylinder(c,pos,axis,.006),cylinder(fk,pos,axis,.006),1,True);add(a,side+'轮轴承挡肩',plane(c,axis,facey),plane(fk,axis,facey));bearings.append(c)
 for side,start in [('左',-.012),('右',.006)]:
  pos=np.array([0.,start,.024]);c=insert_at(sw,a,bushpath,Y,pos);add(a,side+'衬套同心',cylinder(c,pos,axis,.004),cylinder(fk,pos,axis,.004),1,True);add(a,side+'衬套端面',plane(c,axis,start),plane(fk,axis,start))
 axle=insert_at(sw,a,axlepath,Y,np.array([.030,-.016,.024]));add(a,'轮轴轴承同心_允许转动',cylinder(axle,[.030,0,.024],axis,.003),cylinder(bearings[0],[.030,0,.024],axis,.003),1,False);add(a,'轮轴轴向位置',plane(axle,axis,-.016),plane(fk,axis,-.012),5,False,.004)
 wheel=insert_at(sw,a,wheelpath,Y,np.array([.030,-.005,.024]));add(a,'轮毂随轮轴转动',cylinder(wheel,[.030,0,.024],axis,.003),cylinder(axle,[.030,0,.024],axis,.003),1,True);add(a,'轮毂轴向间隙',plane(wheel,axis,-.005),plane(fk,axis,-.006),5,False,.001)
 # Reference envelopes deliberately follow the moving axle; the mounting carrier is not frozen.
 magnet=insert_at(sw,a,magnetpath,Y,np.array([.030,.016,.024]));add(a,'磁铁跟随轮轴',cylinder(magnet,[.030,0,.024],axis,.003),cylinder(axle,[.030,0,.024],axis,.003),1,True);add(a,'磁铁轴端贴合',plane(magnet,axis,.016),plane(axle,axis,.016))
 board=insert_at(sw,a,pcbpath,Y,np.array([.030,.020,.024]))
 add(a,'编码器占位_轴向',plane(board,axis,.020),plane(fk,axis,.012),5,False,.008)
 add(a,'编码器占位_长度',plane(board,[1,0,0],.036),plane(fk,[1,0,0],.044),5,False,.008)
 add(a,'编码器占位_高度',plane(board,[0,0,1],.030),plane(fk,[0,0,1],.032),5,False,.002)
 for side,y in [('左',-.009),('右',.009)]:
  pos=np.array([.016,y,.042]);c=insert_at(sw,a,guidepath,I,pos);add(a,side+'导柱同心',cylinder(c,pos,[0,0,1],.001),cylinder(base,pos,[0,0,1],.0011),1,True);add(a,side+'导柱上端',plane(c,[0,0,1],.051),plane(base,[0,0,1],.051))
  # Coil has a helix feature and a swept wire, not an imported solid.
  sp=insert_at(sw,a,springpath,I,np.array([.016,y,.03225]))
  # Place the spring by its native reference planes. End flexibility is not simulated.
  for j,(normal,at,bt) in enumerate([([1,0,0],.016+.0025,.044),([0,1,0],y+.0025,.012),([0,0,1],.03225,.032)]):
   pass
  # Springs remain design reference components with their explicit native transforms.
  # Do not add false rigid end constraints that would remove the fork's floating DOF.
  properties(call(sp,'GetModelDoc2'),装配说明='名义压缩长度示意；不对弹簧两端添加刚性配合；不代表载荷仿真')
 call(a,'ClearSelection2',True);call(a,'ForceRebuild3',False);save(a,apath);call(a,'ClearUndoList')
 (OUT/'定位轮原生方案说明.json').write_text(json.dumps({'状态':'原生结构评审，非采购冻结或加工放行','保留自由度':'摆架回转、轮轴回转；弹簧有效圈为名义姿态参考','轮与编码器':'仅空间包络；厂家型号/图纸/报价未确认','安装载荷':'弹簧设计计算独立记录，未做运动或受力仿真'},ensure_ascii=False,indent=2),encoding='utf-8')
 print('NATIVE ODOMETRY CONCEPT SAVED',flush=True)

if __name__=='__main__':main()
