"""Read active assembly: references, transforms, native dimensions and bodies."""
import json
from pathlib import Path
import sys
from sw_api import call, get, connect

ROOT = Path(__file__).resolve().parents[2]


def inspect():
    sw = connect()
    doc = get(sw, 'ActiveDoc')
    if doc is None or call(doc, 'GetType') != 2:
        raise RuntimeError('Expected active assembly')
    result = dict(path=call(doc,'GetPathName'), dirty=call(doc,'GetSaveFlag'),
                  sw_version=call(sw,'RevisionNumber'), components=[], parts={}, errors=[])
    checkpoint=ROOT/'.local/mechanical/active_inventory.json'
    comps = call(doc,'GetComponents',False)
    for c in comps:
        path = call(c,'GetPathName')
        name = get(c,'Name2')
        entry = dict(name=name,path=path,configuration=get(c,'ReferencedConfiguration'),
                     suppression=call(c,'GetSuppression'))
        try:
            t = get(c,'Transform2')
            entry['transform']=list(get(t,'ArrayData')) if t else None
            entry['box_m']=call(c,'GetBox',False,False)
        except Exception as e:
            result['errors'].append([name,'transform/box',str(e)])
        result['components'].append(entry)
        key = path + '|' + entry['configuration']
        if key in result['parts']:
            continue
        pd = call(c,'GetModelDoc2')
        if pd is None:
            continue
        part = dict(path=path,type=call(pd,'GetType'),features=[],bodies=[])
        result['parts'][key]=part
        print('Inspect',Path(path).name,flush=True)
        vendor=Path(path).name.lower().startswith(('35.','42.','80l.','le-mxl','gb')) or any(x in Path(path).name for x in ('相机','单轴舵机','联轴器'))
        try:
            f = call(pd,'FirstFeature')
            seen_features=set()
            while f and len(seen_features)<250:
                feat=dict(name=get(f,'Name'),type=call(f,'GetTypeName2'),dimensions=[])
                tag=(feat['name'],feat['type'])
                if tag in seen_features: break
                seen_features.add(tag)
                dd=call(f,'GetFirstDisplayDimension')
                while dd and len(feat['dimensions'])<100:
                    dim=call(dd,'GetDimension2',0)
                    feat['dimensions'].append(dict(name=get(dim,'FullName'),value_si=get(dim,'SystemValue')))
                    dd=call(f,'GetNextDisplayDimension',dd)
                part['features'].append(feat)
                f=call(f,'GetNextFeature')
        except Exception as e:
            result['errors'].append([name,'features',str(e)])
        if part['type']==1 and not vendor:
            try:
                bodies=call(pd,'GetBodies2',0,True) or []
                for b in bodies:
                    body=dict(box_m=call(b,'GetBodyBox'),mass_properties_density_1=call(b,'GetMassProperties',1.0),cylinders=[])
                    if not any(x in Path(path).name for x in ('圆柱齿轮','滑轨滑块','滑轨.SLDPRT')):
                        for face in call(b,'GetFaces'):
                            surf=call(face,'GetSurface')
                            if call(surf,'IsCylinder'):
                                body['cylinders'].append(get(surf,'CylinderParams'))
                    part['bodies'].append(body)
            except Exception as e:
                result['errors'].append([name,'bodies',str(e)])
        checkpoint.write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
    return result


if __name__=='__main__':
    sys.stdout.reconfigure(encoding='utf-8')
    out=ROOT/'.local/mechanical/active_inventory.json'
    result=inspect()
    out.write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
    print(json.dumps(dict(path=result['path'],components=len(result['components']),
                         unique_parts=len(result['parts']),errors=result['errors']),ensure_ascii=False,indent=2))
