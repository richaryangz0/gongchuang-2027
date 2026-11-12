"""Native static solid interference check; filters newly added design components."""
import json
from pathlib import Path
import sys
from sw_api import call,get,put,connect

ROOT=Path(__file__).resolve().parents[2]


def main():
    sys.stdout.reconfigure(encoding='utf-8')
    sw=connect();d=get(sw,'ActiveDoc')
    mgr=get(d,'InterferenceDetectionManager')
    put(mgr,'TreatCoincidenceAsInterference',False)
    put(mgr,'TreatSubAssembliesAsComponents',False)
    put(mgr,'IncludeMultibodyPartInterferences',False)
    interferences=call(mgr,'GetInterferences') or []
    rows=[]
    for i in interferences:
        comps=get(i,'Components')
        paths=[call(c,'GetPathName') for c in comps]
        names=[get(c,'Name2') for c in comps]
        rows.append(dict(components=names,paths=paths,volume_mm3=get(i,'Volume')*1e9,
                         involves_new=any('新增设计_20261106' in p for p in paths),
                         reference_only=any(n.startswith('示例-') for n in names)))
    call(mgr,'Done')
    out=ROOT/'.local/mechanical/native_interference.json'
    out.write_text(json.dumps(rows,ensure_ascii=False,indent=2),encoding='utf-8')
    print(json.dumps(dict(total=len(rows),new=[r for r in rows if r['involves_new']]),ensure_ascii=False,indent=2))


if __name__=='__main__':main()
