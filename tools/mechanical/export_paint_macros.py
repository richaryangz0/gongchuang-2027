from pathlib import Path

ROOT=Path(__file__).resolve().parents[2]
source=Path(__file__).with_name('一键功能配色.bas')
s=source.read_text(encoding='utf-8')
dest=ROOT/'sw模型/宏工具';dest.mkdir(exist_ok=True)
(dest/source.name).write_text(s,encoding='utf-8')
(dest/'一键功能配色.swb').write_bytes(s.replace('\n','\r\n').encode('gbk'))
common=s[:s.rfind('Sub main()')]
for filename,entry in [('装配体一键上色','AssemblyColorMain'),('零件一键上色','PartColorMain')]:
    text=common+'Sub main()\n    '+entry+'\nEnd Sub\n'
    (dest/(filename+'.swb')).write_bytes(text.replace('\n','\r\n').encode('gbk'))
(dest/'使用说明.md').write_text('''装配体和零件各有一个独立命令。

打开相应文档，工具 → 宏 → 运行，选择对应 .swb 文件，入口 main。
如需固定按钮：工具 → 自定义 → 命令 → 宏，将“新建宏按钮”拖到工具栏，分别绑定这两个文件。

装配体按零件功能配色；零件按拉伸、旋转、切除、圆角等特征配色。
只改外观，不改材料物性、尺寸或配合，不自动保存模型。重复运行得到相同配色。
源代码 .bas 为 UTF-8，SWB 为本机兼容的 GBK。
''',encoding='utf-8')
print('Two standalone coloring commands exported.')
