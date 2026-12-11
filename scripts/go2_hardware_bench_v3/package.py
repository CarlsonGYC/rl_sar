"""Freeze the five validated ONNX/config packages into a portable installer bundle."""
import argparse,hashlib,json,shutil
from pathlib import Path
from run_compare import POLICIES


def main():
    p=argparse.ArgumentParser();p.add_argument('--policy-root',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    if a.output.exists():raise SystemExit('Output already exists; choose a new directory')
    source=Path(__file__).resolve().parent;shutil.copytree(source,a.output,ignore=shutil.ignore_patterns('__pycache__','tests','policies','manifest.json'))
    for name in POLICIES:
        src=a.policy_root/name;dest=a.output/'policies'/name;dest.mkdir(parents=True)
        receipt=json.loads((src/'export_receipt.json').read_text())
        for filename in ['config.yaml','policy.onnx']:
            digest=hashlib.sha256((src/filename).read_bytes()).hexdigest()
            if receipt['files'][filename]!=digest:raise ValueError('Export identity mismatch '+name+'/'+filename)
            shutil.copy2(src/filename,dest/filename)
        shutil.copy2(src/'export_receipt.json',dest/'export_receipt.json')
    files={str(p.relative_to(a.output)):hashlib.sha256(p.read_bytes()).hexdigest() for p in a.output.rglob('*') if p.is_file()}
    (a.output/'manifest.json').write_text(json.dumps(dict(schema=3,policies=POLICIES,files=files),indent=2)+'\n')
    print(a.output.resolve())


if __name__=='__main__':main()
