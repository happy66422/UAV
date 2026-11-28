from pathlib import Path
import zipfile,json,hashlib,shutil
ROOT=Path(__file__).resolve().parent
files=[p for p in ROOT.rglob('*') if p.is_file() and not any(x in p.relative_to(ROOT).parts for x in ['__pycache__','runs','logs','qa']) and p.suffix!='.zip' and p.name!='文件校验.json']
hashes={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in files}
(ROOT/'文件校验.json').write_text(json.dumps(hashes,ensure_ascii=False,indent=2),encoding='utf8')
with zipfile.ZipFile(ROOT/'无人机协同仿真平台V3.zip','w',zipfile.ZIP_DEFLATED) as z:
    for p in files:z.write(p,'无人机协同仿真平台/'+str(p.relative_to(ROOT)))
    if ROOT/'文件校验.json' not in files:z.write(ROOT/'文件校验.json','无人机协同仿真平台/文件校验.json')
print(ROOT/'无人机协同仿真平台V3.zip')
