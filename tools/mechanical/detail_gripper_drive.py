"""Positive keys, bearing covers and measured axial spacers for the Ø10 gripper."""
import sys,json
from native_mates import *

def axis_cylinder(doc,radius=.005):
    return next(np.array(get(call(f,'GetSurface'),'CylinderParams')) for b in call(doc,'GetBodies2',0,True) for f in call(b,'GetFaces') if call(call(f,'GetSurface'),'IsCylinder') and abs(get(call(f,'GetSurface'),'CylinderParams')[6]-radius)<1e-7)

def keyseat(doc,name,x,axis_y):
    if call(doc,'FeatureByName',name):return
    def draw(sm,p):
        slot=call(sm,'CreateSketchSlot',0,0,.003,*p(x-2.5,0,0),*p(x+2.5,0,0),0.,0.,0.,1,True)
        if slot is None:raise RuntimeError('Native straight keyseat sketch failed')
    sketch(doc,name+'草图',draw,plane=1)
    cut(doc,name,length=2.3,offset=axis_y+5.5)

def keyway(doc,name,centre,radial,depth=None,offset=0):
    if call(doc,'FeatureByName',name):return
    radial=np.array(radial[:2]);radial/=np.linalg.norm(radial);tangent=np.array([-radial[1],radial[0]])
    def draw(sm,p):
        xy=[np.array(centre[:2])+rr*radial+tt*tangent for rr,tt in [(0,-1.5),(6.4,-1.5),(6.4,1.5),(0,1.5)]]
        for u,v in zip(xy,xy[1:]+xy[:1]):call(sm,'CreateLine',*p(*u,0),*p(*v,0))
    sketch(doc,name+'草图',draw)
    cut(doc,name,length=depth,offset=offset)

def insert_at(sw,a,path,R,T):
    doc=call(sw,'OpenDoc6',str(path),1,1,'',byref_int(),byref_int());activate(sw,a)
    c=call(a,'AddComponent5',str(path),0,'',False,'',*T)
    if not c:raise RuntimeError('Insert failed '+str(path))
    call(c,'SetTransformAndSolve2',call(call(sw,'GetMathUtility'),'CreateTransform',arr(np.array(R).ravel().tolist()+list(T)+[1,0,0,0])))
    return c

def key_part(sw,length):
    path=OUT/('平键_3乘3乘'+str(length)+'.SLDPRT')
    if path.exists():return path
    d=new_part(sw)
    sketch(d,'平键截面草图',lambda sm,p:call(sm,'CreateCornerRectangle',*p(-length/2,0,0),*p(length/2,3,0)))
    extrude(d,'平键宽度3',3,offset=-1.5)
    finish(d,path,材料='45钢，屈服保证≥355MPa',加工方式='3×3键钢切断、铣端面去毛刺；B型直端',规格='3×3×'+str(length),设计状态='装配评审')
    return path

def ring_part(sw,name,od,id,length,material='6061-T6'):
    path=OUT/(name+'.SLDPRT')
    if path.exists():return path
    d=new_part(sw)
    sketch(d,'隔套截面草图',lambda sm,p:[circle(sm,p(0,0,0),od/2),circle(sm,p(0,0,0),id/2)])
    extrude(d,'隔套长度',length)
    finish(d,path,材料=material,加工方式='车削或精密管料切断后端面精修；去毛刺',规格=f'Ø{od}/Ø{id}×{length}',设计状态='轴向间隙按装配修配，不作轴承预紧')
    return path

def cap_part(sw):
    path=OUT/'夹爪轴承压盖.SLDPRT'
    if path.exists():return path
    d=new_part(sw)
    def draw(sm,p):
        call(sm,'CreateCornerRectangle',*p(-17,-29,0),*p(17,29,0))
        for z in (-15,15):
            circle(sm,p(0,z,0),8.5)
            for yy in (-14,14):circle(sm,p(yy,z,0),1.65)
    sketch(d,'压盖外形及孔草图',draw);extrude(d,'压盖厚度2',2)
    finish(d,path,材料='6061-T6',加工方式='2mm铝板激光/CNC落料，钻孔精修毛刺',规格='34×58×2；2-Ø17；4-Ø3.3',设计状态='外圈限位；中孔让开旋转内圈和端垫')
    return path

def main():
    sys.stdout.reconfigure(encoding='utf-8');sw=connect();a=document(sw,'夹爪.SLDASM');activate(sw,a)
    cs=call(a,'GetComponents',True);fr=next(c for c in cs if get(c,'Name2').startswith('舵机连接件to齿条-'));frR,frT=frame(fr)
    claw=next(c for c in cs if get(c,'Name2').startswith('夹爪-'));clR,clT=frame(claw)
    gears={letter:next(c for c in cs if get(c,'Name2').startswith('圆柱齿轮20×1.5'+letter+'-')) for letter in ['b','c']}
    source=document(sw,'夹爪齿轮轴.SLDPRT');records=[]
    shaft_components=[c for c in cs if get(c,'Name2').startswith('夹爪齿轮轴-')]
    for oldc in shaft_components:
        r,t=frame(oldc);cy=axis_cylinder(source);q=(cy[:3]@r+t-frT)@frR.T
        letter='b' if q[2]<-.035 else 'c';newname='夹爪输出轴' if letter=='b' else '夹爪中间轴';path=OUT/(newname+'.SLDPRT')
        if not path.exists():
            activate(sw,source);assert call(source,'SaveAs3',str(path),0,3)==0
        sd=call(sw,'OpenDoc6',str(path),1,1,'',byref_int(),byref_int());activate(sw,sd)
        gr,gt=frame(gears[letter]);gb=call(call(call(gears[letter],'GetModelDoc2'),'GetBodies2',0,True)[0],'GetBodyBox')
        gearcentre=(np.array([0.,0.,(gb[2]+gb[5])/2])@gr+gt-t)@r.T
        x=float(gearcentre[0]*1000);assert abs(x-8)<.001
        cy=axis_cylinder(sd);keyseat(sd,'齿轮平键槽_3宽8长',x,cy[1]*1000)
        if letter=='b':keyseat(sd,'夹爪输出平键槽_3宽8长',-4.5,cy[1]*1000)
        finish(sd,path,材料='45钢调质；Ø10 h6轴承段',加工方式='车削、精磨；3mm立铣刀铣封闭键槽；两端M4-6H深6',规格='Ø10×42；键槽3宽、8总长、深1.8',设计状态='装配评审')
        activate(sw,a);call(a,'ClearSelection2',True);call(oldc,'Select2',False,0)
        assert call(a,'ReplaceComponents',str(path),'',False,True)
        sc=next(c for c in call(a,'GetComponents',True) if get(c,'Name2').startswith(newname+'-'))
        sr,st=frame(sc);gr,gt=frame(gears[letter]);radial=np.array([0.,1.,0.])@sr@gr.T
        gd=call(gears[letter],'GetModelDoc2');activate(sw,gd);keyway(gd,'传扭平键槽_3宽',(0,0),radial)
        save(gd,Path(call(gd,'GetPathName')))
        if letter=='b':
            cd=call(claw,'GetModelDoc2');activate(sw,cd);keyway(cd,'输出轴平键槽_3宽',(0,7),np.array([0.,1.,0.])@sr@clR.T,17,17)
            before_bodies=len(call(cd,'GetBodies2',0,True))
            holes(cd,'齿轮旋转让位_直径34',[(0,7,0)],34,length=5.4,offset=23.7)
            assert len(call(cd,'GetBodies2',0,True))==before_bodies,'Relief disconnected claw'
            finish(cd,SOURCE/'夹爪.SLDPRT',材料='6061-T6',加工方式='CNC铣削；Ø10 H7轴孔与3mm键槽；齿轮侧做局部旋转让位',设计状态='让位后须核对夹指根部净截面')
        records.append((sc,letter,x,float(cy[1]*1000)))
        print('KEYED NATIVE SHAFT',newname,flush=True)
    # Servo body dimensions come from actual planar faces; flanges remain on the bracket.
    fd=call(fr,'GetModelDoc2');activate(sw,fd)
    if not call(fd,'FeatureByName','舵机主体让位_每边0点5'):
        sketch(fd,'舵机主体让位草图',lambda sm,p:call(sm,'CreateCornerRectangle',*p(0,-32.5,-50.401),*p(0,-11.5,-9.401)),plane=2)
        cut(fd,'舵机主体让位_每边0点5')
        save(fd,SOURCE/'舵机连接件to齿条.SLDPRT')
    # Positive keys are ordinary assembly components, with three real face mates.
    for sc,letter,x,ay in records:
        sr,st=frame(sc);gr,gt=frame(gears[letter]);gd=call(gears[letter],'GetModelDoc2')
        key_plan=[(5,x,gears[letter])]+([(8,-4.5,claw)] if letter=='b' else [])
        for length,kx,hub in key_plan:
            path=key_part(sw,length);pos=np.array([kx,ay+3.2,0])/1000@sr+st
            kc=insert_at(sw,a,path,sr,pos);axis_y=np.array([0.,1.,0.])@sr;axis_z=np.array([0.,0.,1.])@sr;axis_x=np.array([1.,0.,0.])@sr
            off_y=float(np.dot(pos,axis_y));off_z=float(np.dot(pos+axis_z*.0015,axis_z));off_x=float(np.dot(pos+axis_x*length/2000,axis_x))
            add(a,'平键底面_'+letter+str(length),plane(kc,axis_y,off_y),plane(sc,axis_y,off_y))
            add(a,'平键传扭面_'+letter+str(length),plane(kc,axis_z,off_z),plane(hub,axis_z,off_z))
            # A centred 8 mm key in a 17 mm hub uses a distance mate from the hub end.
            if length==5:add(a,'平键端面_'+letter,plane(kc,axis_x,off_x),plane(hub,axis_x,off_x))
            else:
                # Shaft keyseat end is a semicircle: use the shaft end plane at local X=21.
                endoff=float(np.dot(np.array([21.,ay,0])/1000@sr+st,axis_x))
                add(a,'夹爪平键轴向位置',plane(kc,axis_x,off_x),plane(sc,axis_x,endoff),5,False,abs(endoff-off_x))
            print('KEY MATED',letter,length,flush=True)
    bearingR=np.array([[0,1,0],[0,0,1],[1,0,0]])
    for sc,letter,x,ay in records:
        sr,st=frame(sc);cy=axis_cylinder(call(sc,'GetModelDoc2'));q=(cy[:3]@sr+st-frT)@frR.T;z=q[2];sy=q[1]
        spans=[(-37,5.5,'外侧隔套')]+([(-26.5,1.5,'输出轴齿轮侧隔套'),(-8,3,'输出轴支承侧隔套')] if letter=='b' else [(-26.5,21.5,'中间轴内隔套')])
        for start,length,label in spans:
            path=ring_part(sw,label,14,10.2,length);pos=np.array([start/1000,sy,z])@frR+frT
            c=insert_at(sw,a,path,bearingR@frR,pos);ax=np.array([1.,0,0])@frR
            add(a,label+'同心'+letter,cylinder(c,pos,ax,.0051),cylinder(sc,pos,ax,.005),1,False)
            # Position from its actual shaft end datum with a scalar distance.
            off=float(np.dot(pos,ax));shaft_end=float(np.dot(np.array([0,sy,z])@frR+frT,ax))
            add(a,label+'轴向位置'+letter,plane(c,ax,off),plane(sc,ax,shaft_end),5,False,abs(shaft_end-off))
    path=cap_part(sw);activate(sw,a)
    support=next(c for c in call(a,'GetComponents',True) if get(c,'Name2').startswith('齿轮支撑件-'))
    for start,base,side,contact in [(-44,support,'外侧',-42),(0,fr,'内侧',0)]:
        pos=np.array([start/1000,float(q[1]),-.035])@frR+frT;c=insert_at(sw,a,path,bearingR@frR,pos);ax=np.array([1.,0,0])@frR
        off=float(np.dot(np.array([contact/1000,float(q[1]),-.035])@frR+frT,ax))
        add(a,side+'压盖端面',plane(c,ax,off),plane(base,ax,off))
        hp=np.array([contact/1000,float(q[1])+.014,-.020])@frR+frT
        add(a,side+'压盖安装孔',cylinder(c,hp,ax,.00165),cylinder(base,hp,ax,.00125),1,True)
        print('BEARING COVER MATED',side,flush=True)
    call(a,'ForceRebuild3',False);save(a,SOURCE/'夹爪.SLDASM');call(a,'ClearUndoList')
    root=document(sw,'总装4.SLDASM');activate(sw,root);call(root,'ForceRebuild3',False);save(root,SOURCE/'总装4.SLDASM')
    print('GRIPPER DRIVE DETAILING SAVED',flush=True)

if __name__=='__main__':main()
