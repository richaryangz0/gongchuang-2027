"""Use full purchased-part geometry and physical abutting faces for axial location."""
import sys
from native_mates import *
from detail_gripper_drive import insert_at

def suppress(doc,name):
 f=call(doc,'FeatureByName',name)
 if f:call(f,'SetSuppression2',0,2,win32com.client.VARIANT(pythoncom.VT_EMPTY,None))

def main():
 sys.stdout.reconfigure(encoding='utf-8');sw=connect();a=document(sw,'夹爪.SLDASM');activate(sw,a)
 cs=call(a,'GetComponents',True);fr=next(c for c in cs if get(c,'Name2').startswith('舵机连接件to齿条-'));R,T=frame(fr);ax=np.array([1.,0,0])@R;rot=np.array([[0,1,0],[0,0,1],[1,0,0]])@R;mu=call(sw,'GetMathUtility')
 for c in cs:
  name=get(c,'Name2');stem=Path(call(c,'GetPathName')).stem
  if '隔套' not in stem:continue
  r,t=frame(c);q=(t-T)@R.T;letter='b' if q[2]<-.035 else 'c'
  start={'外侧隔套':-.037,'中间轴内隔套':-.0265,'输出轴齿轮侧隔套':-.0265,'输出轴支承侧隔套':-.008}[stem]
  suppress(a,stem+'轴向位置'+letter)
  p=np.array([start,q[1],q[2]])@R+T
  assert call(c,'SetTransformAndSolve2',call(mu,'CreateTransform',arr(rot.ravel().tolist()+p.tolist()+[1,0,0,0])))
  if stem=='外侧隔套':
   contact=-.037;neighbour=next(b for b in cs if get(b,'Name2').startswith('轴承_') and np.linalg.norm((frame(b)[1]-T)@R.T-np.array([-.042,q[1],q[2]]))<1e-5)
  elif stem=='输出轴齿轮侧隔套':
   contact=-.0265;neighbour=next(b for b in cs if get(b,'Name2').startswith('圆柱齿轮20×1.5b-'))
  else:
   contact=-.005;neighbour=next(b for b in cs if get(b,'Name2').startswith('轴承_') and np.linalg.norm((frame(b)[1]-T)@R.T-np.array([-.005,q[1],q[2]]))<1e-5)
  off=float(np.dot(np.array([contact,q[1],q[2]])@R+T,ax));add(a,stem+'端面定位'+letter,plane(c,ax,off),plane(neighbour,ax,off))
  assert np.allclose(frame(c)[0],rot,atol=1e-7);assert np.allclose(frame(c)[1],p,atol=1e-7)
  print('SPACER CONTACT VERIFIED',name,flush=True)
 save(a,SOURCE/'夹爪.SLDASM');call(a,'ClearUndoList')
 # Correct the motor coupling end using all three coupling bodies, not a single body box.
 d=document(sw,'齿条传动阶梯轴.SLDPRT');activate(sw,d)
 suppress(d,'联轴器端_直径5长9点9');suppress(d,'定位挡肩_直径12长2')
 if not call(d,'FeatureByName','联轴器夹持端精车_直径5'):
  sketch(d,'夹持端环形切除草图',lambda sm,p:[circle(sm,p(0,0,0),7),circle(sm,p(0,0,0),2.5)],plane=2)
  cut(d,'联轴器夹持端精车_直径5',length=10.1,offset=14.6)
  sketch(d,'齿轮定位挡肩草图',lambda sm,p:circle(sm,p(0,0,0),6),plane=2);extrude(d,'齿轮定位挡肩_长2点4',2.4,offset=4.5,reverse=True)
 finish(d,OUT/'齿条传动阶梯轴.SLDPRT',规格='总长39.1；Ø5夹持段10.1，Ø12挡肩2.4，Ø10承载与轴承段',加工方式='车削、轴承段Ø10 h6精磨；键槽3×8深1.8；端M4-6H深6；挡肩根R0.3')
 a=document(sw,'齿轮齿条.SLDASM');activate(sw,a);cs=call(a,'GetComponents',True);fr=next(c for c in cs if get(c,'Name2').startswith('电机连接法兰^'));R,T=frame(fr);ax=np.array([0.,0.,1.])@R
 for name in ['联轴器五毫米夹持段同心','轴肩贴合联轴器端面','齿条轴上隔套轴向位置','齿条轴下隔套轴向位置']:suppress(a,name)
 shaft=next(c for c in cs if get(c,'Name2').startswith('齿条传动阶梯轴-'));cou=next(c for c in cs if get(c,'Name2').startswith('梅花联轴器'))
 pos=np.array([0,0,.035])@R+T;add(a,'联轴器完整夹持孔同心',cylinder(shaft,pos,ax,.0025),cylinder(cou,pos,ax,.0025),1,True)
 off=float(np.dot(np.array([0,0,.040])@R+T,ax));add(a,'定位挡肩贴合联轴器外端',plane(shaft,ax,off),plane(cou,ax,off))
 lower=next(c for c in cs if get(c,'Name2').startswith('齿条轴下隔套-'));call(a,'ClearSelection2',True);call(lower,'Select2',False,0);call(a,'EditDelete')
 upper=next(c for c in cs if get(c,'Name2').startswith('齿条轴上隔套-'));pos=np.array([0,0,.0524])@R+T
 assert call(upper,'SetTransformAndSolve2',call(mu,'CreateTransform',arr(R.ravel().tolist()+pos.tolist()+[1,0,0,0])))
 gear=next(c for c in cs if get(c,'Name2').startswith('圆柱齿轮20×1-'));off=float(np.dot(pos,ax));add(a,'上隔套贴合齿轮端面',plane(upper,ax,off),plane(gear,ax,off))
 assert np.allclose(frame(upper)[0],R,atol=1e-7);assert np.allclose(frame(upper)[1],pos,atol=1e-7)
 call(a,'ForceRebuild3',False);save(a,SOURCE/'齿轮齿条.SLDASM');call(a,'ClearUndoList');root=document(sw,'总装4.SLDASM');activate(sw,root);call(root,'ForceRebuild3',False);save(root,SOURCE/'总装4.SLDASM')
 print('AXIAL STACKS CORRECTED AND VERIFIED',flush=True)

if __name__=='__main__':main()
