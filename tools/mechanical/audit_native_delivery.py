"""Read-only final geometry/mate audit. CAD values in metres, volumes in mm³."""
import json,sys
from native_design import *

def audit(sw,title):
 a=document(sw,title);put(a,'Visible',True);activate(sw,a)
 call(a,'ClearSelection2',True);call(a,'ForceRebuild3',False)
 mates=[];f=call(a,'FirstFeature')
 while f:
  if call(f,'GetTypeName2')=='MateGroup':
   sf=call(f,'GetFirstSubFeature')
   while sf:
    if call(sf,'GetTypeName2').startswith('Mate'):
     mates.append(dict(name=get(sf,'Name'),suppressed=call(sf,'IsSuppressed'),error=call(sf,'GetErrorCode2',win32com.client.VARIANT(pythoncom.VT_BYREF|pythoncom.VT_BOOL,False))))
    sf=call(sf,'GetNextSubFeature')
  f=call(f,'GetNextFeature')
 mgr=get(a,'InterferenceDetectionManager')
 for p,v in [('TreatCoincidenceAsInterference',False),('TreatSubAssembliesAsComponents',False),('IncludeMultibodyPartInterferences',False)]:put(mgr,p,v)
 overlaps=[dict(components=[get(c,'Name2') for c in get(i,'Components')],volume_mm3=get(i,'Volume')*1e9) for i in call(mgr,'GetInterferences') or [] if not any('示例-' in get(c,'Name2') for c in get(i,'Components'))]
 call(mgr,'Done')
 components=[dict(name=get(c,'Name2'),fixed=call(c,'IsFixed'),path=call(c,'GetPathName'),transform=list(get(get(c,'Transform2'),'ArrayData'))) for c in call(a,'GetComponents',True)]
 print(title,'MATE ERRORS',[(x['name'],x['error']) for x in mates if x['error'] and not x['suppressed']],'OVERLAPS',len(overlaps),flush=True)
 for row in sorted(overlaps,key=lambda x:-x['volume_mm3'])[:8]:
  if row['volume_mm3']>1:print('OVERLAP',row,flush=True)
 return dict(mates=mates,overlaps=overlaps,components=components)

def main():
 sys.stdout.reconfigure(encoding='utf-8');sw=connect()
 result={t:audit(sw,t) for t in ['夹爪.SLDASM','齿轮齿条.SLDASM','正交定位轮原生方案_待选型.SLDASM','底盘.SLDASM','总装4.SLDASM']}
 (ROOT/'docs/mechanical/原生装配最终核对_20261107.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')

if __name__=='__main__':main()
