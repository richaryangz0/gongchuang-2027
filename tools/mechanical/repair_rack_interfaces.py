"""Preserve original features and replace only invalid interface mates."""
import sys,math
from native_mates import *

def main():
 sys.stdout.reconfigure(encoding='utf-8');sw=connect();a=document(sw,'齿轮齿条.SLDASM')
 gd=document(sw,'圆柱齿轮20×1.SLDPRT');activate(sw,gd)
 old=call(gd,'FeatureByName','切除-拉伸2')
 assert call(old,'SetSuppression2',0,2,win32com.client.VARIANT(pythoncom.VT_EMPTY,None))
 if not call(gd,'FeatureByName','十毫米孔与平键槽'):
  def draw(sm,p):
   h=math.sqrt(5**2-1.5**2)
   call(sm,'CreateArc',*p(0,0,0),*p(-1.5,h,0),*p(1.5,h,0),1)
   for v,w in [((1.5,h,0),(1.5,6.4,0)),((1.5,6.4,0),(-1.5,6.4,0)),((-1.5,6.4,0),(-1.5,h,0))]:call(sm,'CreateLine',*p(*v),*p(*w))
  sketch(gd,'十毫米孔与平键槽草图',draw);cut(gd,'十毫米孔与平键槽')
 save(gd,SOURCE/'圆柱齿轮20×1.SLDPRT');call(gd,'ClearUndoList');activate(sw,a)
 empty=win32com.client.VARIANT(pythoncom.VT_EMPTY,None)
 for name in ['同心2','重合2','宽度2','同心4','宽度3']:
  f=call(a,'FeatureByName',name);call(f,'SetSuppression2',0,2,empty)
 cs=call(a,'GetComponents',True);shaft=next(c for c in cs if get(c,'Name2').startswith('齿条传动阶梯轴-'));coupler=next(c for c in cs if get(c,'Name2').startswith('梅花联轴器'));gear=next(c for c in cs if get(c,'Name2').startswith('圆柱齿轮20×1-'));key=next(c for c in cs if get(c,'Name2').startswith('gb'))
 fr=next(c for c in cs if get(c,'Name2').startswith('电机连接法兰^'));R,T=frame(fr);axis=np.array([0.,0.,1.])@R;cp=np.array([0,0,.025])@R+T
 add(a,'联轴器五毫米夹持段同心',cylinder(shaft,cp,axis,.0025),cylinder(coupler,cp,axis,.0025),1,True)
 off=float(np.dot(np.array([0,0,.0299])@R+T,axis));add(a,'轴肩贴合联轴器端面',plane(shaft,axis,off),plane(coupler,axis,off))
 add(a,'齿轮十毫米孔同心',cylinder(shaft,cp,axis,.005),cylinder(gear,cp,axis,.005),1,False)
 sr,st=frame(shaft);n=np.array([0.,1.,0.])@sr;off=float(np.dot(np.array([0.,.0015,.004])@sr+st,n))
 add(a,'平键与轴槽侧面',plane(key,n,off),plane(shaft,n,off))
 gr,gt=frame(gear);n=np.array([1.,0.,0.])@gr;off=float(np.dot(np.array([.0015,.0055,0.])@gr+gt,n))
 add(a,'平键与齿轮槽侧面',plane(key,n,off),plane(gear,n,off))
 call(a,'ForceRebuild3',False);save(a,SOURCE/'齿轮齿条.SLDASM');call(a,'ClearUndoList');root=document(sw,'总装4.SLDASM');activate(sw,root);call(root,'ForceRebuild3',False);save(root,SOURCE/'总装4.SLDASM')
 print('RACK INTERFACES REPAIRED',flush=True)

if __name__=='__main__':main()
