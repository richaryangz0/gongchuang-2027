"""One-pitch phase study; restore the starting CAD pose, never save the sweep."""
import sys,json,math
from native_mates import *
def main():
 sys.stdout.reconfigure(encoding='utf-8');sw=connect();a=document(sw,'齿轮齿条.SLDASM');put(a,'Visible',True);activate(sw,a)
 c=next(c for c in call(a,'GetComponents',True) if get(c,'Name2').startswith('rack spur'))
 mu=call(sw,'GetMathUtility');t=np.array(get(get(c,'Transform2'),'ArrayData'));results=[]
 def sample(dx):
  v=t.copy();v[9]+=dx/1000
  moved=call(c,'SetTransformAndSolve2',call(mu,'CreateTransform',arr(v)))
  mgr=get(a,'InterferenceDetectionManager');put(mgr,'TreatCoincidenceAsInterference',False);put(mgr,'IncludeMultibodyPartInterferences',False)
  ov=sum(get(i,'Volume')*1e9 for i in call(mgr,'GetInterferences') or [] if any('rack spur' in get(x,'Name2') for x in get(i,'Components')))
  call(mgr,'Done');actual=(get(get(c,'Transform2'),'ArrayData')[9]-t[9])*1000
  row=dict(offset_mm=dx,actual_mm=actual,solved=moved,overlap_mm3=ov);results.append(row);print(row,flush=True)
 try:
  for j in range(-4,5):sample(j*math.pi/8)
  best=min(results,key=lambda x:x['overlap_mm3'])['offset_mm']
  for j in (-2,-1,1,2):sample(best+j*math.pi/40)
 finally:
  assert call(c,'SetTransformAndSolve2',call(mu,'CreateTransform',arr(t)))
  assert np.allclose(get(get(c,'Transform2'),'ArrayData'),t,atol=1e-8,rtol=0)
  call(a,'EditRebuild3');call(a,'ClearSelection2',True)
 (ROOT/'docs/mechanical/齿条相位扫描_20261107.json').write_text(json.dumps(results,ensure_ascii=False,indent=2),encoding='utf-8')
 print('STARTING POSE RESTORED; NO SAVE',flush=True)
if __name__=='__main__':main()
