"""Combine SW review exports and render every page for visual QA."""
from pathlib import Path
import sys,json,subprocess,shutil
from pypdf import PdfReader,PdfWriter
from PIL import Image,ImageOps,ImageDraw
ROOT=Path(__file__).resolve().parents[2];OUT=ROOT/'outputs/机械设计_20261107'
def main():
 sys.stdout.reconfigure(encoding='utf-8');files=sorted((OUT/'图纸分页').glob('*.pdf'))
 assert len(files)==45,len(files)
 writer=PdfWriter()
 for f in files:
  reader=PdfReader(f);assert len(reader.pages)==1,f
  assert abs(float(reader.pages[0].mediabox.width)-1190.55)<2
  writer.append(reader,outline_item=f.stem.split('_',1)[1])
 target=OUT/'机械加工与打印评审图册.pdf';writer.write(target)
 assert len(PdfReader(target).pages)==45
 deps=Path('C:/Program Files/WindowsApps/OpenAI.CodexPrimaryRuntime.v26-1105-1297-0_26.1105.1297.0_x64__3k8sg7r9htsxt/dependencies')
 exe=next(deps.rglob('pdftoppm.exe'));qa=OUT/'图纸视觉核对';qa.mkdir(exist_ok=True)
 subprocess.run([str(exe),'-scale-to','900','-png',str(target),str(qa/'页')],check=True,stdout=subprocess.DEVNULL,stderr=subprocess.PIPE)
 pages=sorted(qa.glob('页-*.png'))
 assert len(pages)==45,len(pages)
 contacts=[]
 for start in range(0,len(pages),9):
  contact=Image.new('RGB',(1800,1320),'#d5dce0')
  for j,p in enumerate(pages[start:start+9]):
   im=Image.open(p).convert('RGB');im.thumbnail((590,416))
   x=(j%3)*600+(600-im.width)//2;y=(j//3)*440+20
   contact.paste(im,(x,y));ImageDraw.Draw(contact).text((x+5,y-16),str(start+j+1),fill='black')
  dest=qa/f'总览_{start+1:02d}-{min(start+9,45):02d}.png';contact.save(dest);contacts.append(str(dest))
 for number in [12,13,18,22,36,44,45]:
  subprocess.run([str(exe),'-f',str(number),'-l',str(number),'-scale-to','1800','-singlefile','-png',str(target),str(qa/f'重点_{number:02d}')],check=True,stdout=subprocess.DEVNULL,stderr=subprocess.PIPE)
 print(json.dumps({'pdf':str(target),'pages':len(pages),'contact_sheets':contacts},ensure_ascii=False),flush=True)
if __name__=='__main__':main()
