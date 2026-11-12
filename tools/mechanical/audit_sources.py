"""File-level mechanical coverage/provenance. Does not infer assembly instances."""
import csv
import hashlib
import json
from pathlib import Path

ROOT=Path(__file__).resolve().parents[2]
SOURCE=ROOT/'sw模型/asm/总装4asm - 副本'
OUT=ROOT/'docs/mechanical'


def classify(name):
    if '齿轮' in name and '轴' not in name and '支撑' not in name:
        return '齿轮/齿条','齿根弯曲、齿面接触疲劳、磨损、齿宽、背隙与连接'
    if '轴2' in name or '齿轮轴' in name or '齿条轴' in name:
        return '轴','实际台阶/槽、弯扭静强度与疲劳、挠度、扭角、轴承与轴向定位'
    if '滑轨' in name or '滑块' in name:
        return '导向/结构','C/C0、三个方向力矩、组合载荷、寿命、基座刚度与精度'
    if 'mxl' in name.lower():
        return '同步带轮','张力与齿载、轮毂/键/紧定连接、轴承径向载荷、轮缘'
    if '1096' in name:
        return '平键','实际有效长度、剪切、挤压、键槽削弱与轮毂壁厚'
    if name.startswith(('35.','42.')) or '舵机' in name and '连接' not in name:
        return '执行器','精确型号、工作转速扭矩曲线、轴承允许载荷、堵转与供电'
    if '相机' in name and '连接' not in name:
        return '传感器','安装刚度、连接孔、视野和线束运动包络'
    if '80l' in name:
        return '驱动轮','单轮反力、轮毂/电机连接、侧向冲击、驱动能力与倾覆'
    return '板/连接件/其他','弯曲挠度、孔边承压与净截面、螺栓组、螺纹拔出、疲劳/屈曲与装配'


def main():
    OUT.mkdir(parents=True,exist_ok=True)
    files=sorted(p for p in SOURCE.iterdir() if p.suffix.lower() in ('.sldprt','.sldasm') and not p.name.startswith('~$'))
    manifest=[]
    with (OUT/'零件校核覆盖.csv').open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.writer(f)
        w.writerow(['文件名','文件层级','类别','所需检查','实际实例数','当前证据/状态'])
        for p in files:
            kind,checks=classify(p.name)
            assembly=p.suffix.lower()=='.sldasm'
            w.writerow([p.name,'装配体' if assembly else '零件',kind,checks,'待读取',
                        '仅文件级清点；活动配置、尺寸和装配实例尚未取得；未完成校核'])
            manifest.append(dict(path=p.relative_to(ROOT).as_posix(),bytes=p.stat().st_size,
                                 sha256=hashlib.sha256(p.read_bytes()).hexdigest()))
    (OUT/'源文件清单_SHA256.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2),encoding='utf-8')
    print(f'File-level inventory: {len(files)} files. Assembly instances and all-part strength acceptance PENDING.')


if __name__=='__main__':
    main()
