"""User-confirmed rotating Ø10 shafts, bearings in the original support webs."""
import sys,json,math
from native_mates import *

def edit_bore(sw,doc,diameter):
    activate(sw,doc)
    for b in call(doc,'GetBodies2',0,True):
        for face in call(b,'GetFaces'):
            s=call(face,'GetSurface')
            if call(s,'IsCylinder'):
                cy=get(s,'CylinderParams')
                if abs(cy[6]-diameter/2000)<1e-7 and abs(cy[0])+abs(cy[1])<1e-7:return '原生中心孔已为Ø10'
    # Edit the original circle, preserving its owning sketch/cut and mating face.
    f=call(doc,'FirstFeature');target=None
    while f:
        if call(f,'GetTypeName2')=='ProfileFeature':
            sk=call(f,'GetSpecificFeature2')
            for seg in call(sk,'GetSketchSegments') or []:
                if call(seg,'GetType')!=1:continue
                if abs(call(seg,'GetRadius')-.0025)>1e-7:continue
                cp=call(seg,'GetCenterPoint2')
                if abs(get(cp,'X'))+abs(get(cp,'Y'))<1e-7:target=(f,seg)
        f=call(f,'GetNextFeature')
    if target is None:raise RuntimeError('Original Ø5 centre bore sketch not found')
    f,seg=target
    dims=[];dd=call(f,'GetFirstDisplayDimension')
    while dd:
        dim=call(dd,'GetDimension2',0);dims.append(dim);dd=call(f,'GetNextDisplayDimension',dd)
    matching=[d for d in dims if abs(get(d,'SystemValue')-.005)<1e-7]
    if len(matching)==1:put(matching[0],'SystemValue',diameter/1000)
    else:
        call(doc,'ClearSelection2',True);call(f,'Select2',False,0);call(doc,'EditSketch')
        if not call(seg,'SetRadius',diameter/2000):raise RuntimeError('Native circle radius edit failed')
        call(get(doc,'SketchManager'),'InsertSketch',True)
    call(doc,'EditRebuild3')
    radii=[get(call(face,'GetSurface'),'CylinderParams')[6] for b in call(doc,'GetBodies2',0,True) for face in call(b,'GetFaces') if call(call(face,'GetSurface'),'IsCylinder')]
    if not any(abs(r-diameter/2000)<1e-7 for r in radii):raise RuntimeError('Enlarged native bore missing')
    return get(f,'Name')

def bearing(sw):
    path=OUT/'轴承_6800_2RS.SLDPRT'
    if path.exists():return document(sw,path.name)
    d=new_part(sw)
    sketch(d,'标准轴承内外径草图',lambda sm,p:[circle(sm,p(0,0,0),9.5),circle(sm,p(0,0,0),5)])
    extrude(d,'轴承宽度5',5)
    finish(d,path,材料='轴承钢GCr15',加工方式='采购标准件；模型为装配外形，不模拟滚动体',规格='6800-2RS，10×19×5',设计状态='标准外形')
    return d

def main():
    sys.stdout.reconfigure(encoding='utf-8');sw=connect();a=document(sw,'夹爪.SLDASM')
    d=document(sw,'夹爪齿轮轴.SLDPRT');activate(sw,d)
    before=volume(d);dim=call(d,'Parameter','D1@草图1')
    if abs(get(dim,'SystemValue')-.005)>1e-8:
        put(dim,'SystemValue',.005);call(d,'EditRebuild3')
        assert abs(volume(d)/before-4)<1e-6
    cy=next(get(call(f,'GetSurface'),'CylinderParams') for b in call(d,'GetBodies2',0,True) for f in call(b,'GetFaces') if call(call(f,'GetSurface'),'IsCylinder'))
    y,z=cy[1]*1000,cy[2]*1000
    if not call(d,'FeatureByName','左端M4底孔_深8'):
        holes(d,'左端M4底孔_深8',[(0,y,z)],3.3,plane=2,length=8,offset=-21,reverse=True)
        holes(d,'右端M4底孔_深8',[(0,y,z)],3.3,plane=2,length=8,offset=21)
    finish(d,SOURCE/'夹爪齿轮轴.SLDPRT',材料='45钢调质，屈服保证≥355MPa',加工方式='车削；轴承配合段Ø10 h6精磨；两端M4-6H深6；键槽待轴向堆叠核定',规格='Ø10×42；两端M4',设计状态='原生轴径修改；锁紧与配合继续核对')
    for label in ('b','c'):
        gd=document(sw,'圆柱齿轮20×1.5'+label+'.SLDPRT')
        sk=edit_bore(sw,gd,10)
        finish(gd,SOURCE/('圆柱齿轮20×1.5'+label+'.SLDPRT'),材料='45钢调质；齿面热处理状态待供应商确认',加工方式='优先采购m1.5 z20 齿宽5成品，精加工Ø10 H7孔与传扭键槽',规格='m1.5 z20 b5；Ø10 H7',设计状态='保留原齿形与原生中心孔特征')
        print('ENLARGED ORIGINAL BORE',label,sk,flush=True)
    # Derive current shaft axes in the original servo bracket's coordinate frame.
    activate(sw,a);call(a,'ForceRebuild3',False)
    cs=call(a,'GetComponents',True);frame_c=next(c for c in cs if get(c,'Name2').startswith('舵机连接件to齿条-'))
    R,T=frame(frame_c);axes=[]
    for c in cs:
        if not get(c,'Name2').startswith('夹爪齿轮轴-'):continue
        r,t=frame(c);pd=call(c,'GetModelDoc2')
        cp=next(np.array(get(call(f,'GetSurface'),'CylinderParams')) for b in call(pd,'GetBodies2',0,True) for f in call(b,'GetFaces') if call(call(f,'GetSurface'),'IsCylinder') and abs(get(call(f,'GetSurface'),'CylinderParams')[6]-.005)<1e-7)
        q=(cp[:3]@r+t-T)@R.T;axes.append(q)
    axes.sort(key=lambda q:q[2]);assert len(axes)==2
    assert abs(np.linalg.norm((axes[0]-axes[1])[1:])-.030)<1e-6
    sy=float(axes[0][1]*1000)
    support=document(sw,'齿轮支撑件.SLDPRT');activate(sw,support)
    if not call(support,'FeatureByName','双轴承安装孔_19'):
        holes(support,'双轴承安装孔_19',[(0,sy,20),(0,sy,50)],19,plane=2)
        holes(support,'压盖M3底孔',[(0,sy+dy,zz) for dy in (-14,14) for zz in (20,50)],2.5,plane=2)
    finish(support,SOURCE/'齿轮支撑件.SLDPRT',材料='6061-T6',加工方式='CNC铣削；两孔Ø19 H7同装夹镗/铰；4-M3-6H；承载件不用FDM',规格='保留原5mm支承腹板；6800轴承孔',设计状态='装配评审')
    bracket=call(frame_c,'GetModelDoc2');activate(sw,bracket)
    if not call(bracket,'FeatureByName','双轴穿孔_10点2'):
        holes(bracket,'双轴穿孔_10点2',[(0,sy,float(q[2]*1000)) for q in axes],10.2,plane=2)
        holes(bracket,'双轴承沉孔_19深5',[(0,sy,float(q[2]*1000)) for q in axes],19,plane=2,length=5)
        holes(bracket,'压盖M3底孔',[(0,sy+dy,float(q[2]*1000)) for dy in (-14,14) for q in axes],2.5,plane=2)
    finish(bracket,SOURCE/'舵机连接件to齿条.SLDPRT',材料='6061-T6',加工方式='CNC铣削；Ø19 H7深5轴承沉孔，余2mm为轴承外圈挡肩；4-M3-6H',设计状态='装配评审；保留原生轮廓与舵机开口')
    bearing(sw);activate(sw,a)
    R,T=frame(frame_c);mu=call(sw,'GetMathUtility');bearingR=np.array([[0,1,0],[0,0,1],[1,0,0]])
    cs=call(a,'GetComponents',True);support_c=next(c for c in cs if get(c,'Name2').startswith('齿轮支撑件-'))
    report=[]
    for side,x in [('外侧',-42),('内侧',-5)]:
        for i,q in enumerate(axes,1):
            pos=np.array([x/1000,sy/1000,q[2]])@R+T
            rot=bearingR@R;data=rot.ravel().tolist()+pos.tolist()+[1,0,0,0]
            c=call(a,'AddComponent5',str(OUT/'轴承_6800_2RS.SLDPRT'),0,'',False,'',*pos)
            if not c:raise RuntimeError('Bearing insert failed')
            call(c,'SetTransformAndSolve2',call(mu,'CreateTransform',arr(data)))
            base=support_c if side=='外侧' else frame_c
            ax=np.array([1.,0,0])@R;off=float(np.dot(pos,ax))
            add(a,side+'轴承'+str(i)+'端面',plane(c,ax,off),plane(base,ax,off))
            add(a,side+'轴承'+str(i)+'座孔',cylinder(c,pos,ax,.0095),cylinder(base,pos,ax,.0095),1,True)
            report.append({'部位':side,'轴序':i,'型号':'6800-2RS','中心_舵机架坐标_mm':[x+2.5,sy,float(q[2]*1000)]})
            print('BEARING MATED',side,i,flush=True)
    call(a,'ForceRebuild3',False);save(a,SOURCE/'夹爪.SLDASM')
    root=document(sw,'总装4.SLDASM');activate(sw,root);call(root,'ForceRebuild3',False);save(root,SOURCE/'总装4.SLDASM')
    (OUT/'夹爪轴承安装记录.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
    print('GRIPPER Ø10 + FOUR BEARINGS SAVED',flush=True)

if __name__=='__main__':main()
