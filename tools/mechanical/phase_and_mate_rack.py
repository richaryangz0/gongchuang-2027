"""Set measured zero-overlap mesh phase, add native m1/z20 rack-pinion coupling."""
import sys,json,math
from native_mates import *
def main():
 sys.stdout.reconfigure(encoding='utf-8');sw=connect();a=document(sw,'齿轮齿条.SLDASM');activate(sw,a)
 cs=call(a,'GetComponents',True);rack=next(c for c in cs if get(c,'Name2').startswith('rack spur'));gear=next(c for c in cs if get(c,'Name2').startswith('圆柱齿轮20×1-'))
 mu=call(sw,'GetMathUtility');start=np.array(get(get(rack,'Transform2'),'ArrayData'));phase=math.pi*.525
 def move(t):return call(rack,'SetTransformAndSolve2',call(mu,'CreateTransform',arr(t)))
 v=start.copy();v[9]+=phase/1000;assert move(v)
 def overlap():
  mgr=get(a,'InterferenceDetectionManager');put(mgr,'TreatCoincidenceAsInterference',False);put(mgr,'IncludeMultibodyPartInterferences',False)
  value=sum(get(i,'Volume')*1e9 for i in call(mgr,'GetInterferences') or [] if any('rack spur' in get(x,'Name2') for x in get(i,'Components')))
  call(mgr,'Done');return value
 assert overlap()<1e-6
 # Select the longest straight rack edge; no guessed screen points.
 edges=[]
 for b in call(call(rack,'GetModelDoc2'),'GetBodies2',0,True):
  for edge in call(b,'GetEdges'):
   curve=call(edge,'GetCurve')
   if call(curve,'IsLine'):
    p=call(edge,'GetStartVertex');q=call(edge,'GetEndVertex')
    if p and q:
     pts=np.array(call(q,'GetPoint'))-np.array(call(p,'GetPoint'))
     if abs(pts[0])>.25:edges.append((np.linalg.norm(pts),edge))
 assert edges
 edge=call(rack,'GetCorrespondingEntity',max(edges,key=lambda x:x[0])[1]);R,T=frame(gear);face=cylinder(gear,T,R[2],.005)
 sm=get(a,'SelectionManager');sd=call(sm,'CreateSelectData');rd=call(sm,'CreateSelectData');put(sd,'Mark',64);put(rd,'Mark',128)
 records=[];good=False
 for reverse in (False,True):
  call(a,'ClearSelection2',True);assert call(edge,'Select4',False,sd);assert call(face,'Select4',True,rd)
  definition=call(a,'CreateMateData',13);put(definition,'DiameterType',0);put(definition,'DiameterVal',.020);put(definition,'Reverse',reverse)
  feature=call(a,'CreateMate',definition);assert feature
  put(feature,'Name','齿轮齿条啮合_模数1齿数20')
  initial={get(c,'Name2'):np.array(get(get(c,'Transform2'),'ArrayData')) for c in cs}
  test=[]
  for j in (0,1,2,3,4):
   tr=v.copy();tr[9]+=j*math.pi/4/1000;solved=move(tr);ov=overlap();test.append(dict(travel_mm=j*math.pi/4,solved=solved,overlap_mm3=ov))
   print('MESH TEST',reverse,j,solved,ov,flush=True)
  assert move(v)
  # Full one-tooth sample is a rigid-body geometry check, not contact/fatigue analysis.
  good=all(x['solved'] and x['overlap_mm3']<.05 for x in test)
  records.append(dict(reverse=reverse,tests=test,accepted=good))
  if good:break
  assert call(feature,'SetSuppression2',0,2,win32com.client.VARIANT(pythoncom.VT_EMPTY,None))
  for c in cs:
   call(c,'SetTransformAndSolve2',call(mu,'CreateTransform',arr(initial[get(c,'Name2')])) )
  call(a,'ClearSelection2',True)
 if not good:
  assert move(start)
  print('NO COUPLING ACCEPTED; START RESTORED',flush=True)
 else:
  call(a,'ForceRebuild3',False);save(a,SOURCE/'齿轮齿条.SLDASM');root=document(sw,'总装4.SLDASM');activate(sw,root);call(root,'ForceRebuild3',False);save(root,SOURCE/'总装4.SLDASM')
  print('RACK PHASE AND KINEMATIC MATE SAVED',phase,flush=True)
 (ROOT/'docs/mechanical/齿条啮合配合验证_20261107.json').write_text(json.dumps({'phase_offset_mm':phase,'tests':records,'saved':good},ensure_ascii=False,indent=2),encoding='utf-8')
if __name__=='__main__':main()
