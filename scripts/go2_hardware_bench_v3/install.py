"""Non-actuating install/build only; never executes rl_real_go2 except capabilities."""
import argparse,hashlib,json,shutil,subprocess
from pathlib import Path
from patch_source import patch
from run_compare import controller_running


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--root',type=Path,required=True);ap.add_argument('--no-build',action='store_true');a=ap.parse_args();root=a.root.resolve();bundle=Path(__file__).resolve().parent
    if controller_running():raise SystemExit('Controller is active; installation refused')
    manifest=json.loads((bundle/'manifest.json').read_text())
    for file,digest in manifest['files'].items():
        if hashlib.sha256((bundle/file).read_bytes()).hexdigest()!=digest:raise ValueError('Bundle hash mismatch: '+file)
    for name in manifest['policies']:
        for filename in ['config.yaml','policy.onnx']:
            dest=root/'policy/go2'/name/filename;src=bundle/'policies'/name/filename
            if dest.exists() and hashlib.sha256(dest.read_bytes()).digest()!=hashlib.sha256(src.read_bytes()).digest():raise ValueError('Existing policy differs; preserve it and resolve explicitly: '+str(dest))
    runtime=root/'scripts/go2_hardware_bench_v3';launcher=root/'scripts/run_go2_fixed_compare_v3.sh'
    if runtime.exists() or launcher.exists():raise ValueError('V3 runtime/launcher already exists; preserve it and install a newly named version explicitly')
    if not a.no_build and not (root/'scripts/build_go2.sh').is_file():raise ValueError('Missing project build_go2.sh')
    patch(root)
    for name in manifest['policies']:
        dest=root/'policy/go2'/name;dest.mkdir(exist_ok=True)
        for file in (bundle/'policies'/name).iterdir():
            if not (dest/file.name).exists():shutil.copy2(file,dest/file.name)
    runtime=root/'scripts/go2_hardware_bench_v3'
    if runtime.exists():raise ValueError('V3 runtime already exists; preserve its evidence; install a newly named version explicitly')
    shutil.copytree(bundle,runtime,ignore=shutil.ignore_patterns('policies','__pycache__'))
    launcher=root/'scripts/run_go2_fixed_compare_v3.sh'
    launcher.write_text('#!/usr/bin/env bash\nset -euo pipefail\nroot="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"\nexec python3 "$root/scripts/go2_hardware_bench_v3/run_compare.py" --root "$root" --interface "${1:-eth1}" "${@:2}"\n');launcher.chmod(0o755)
    # Existing legacy launcher/defaults are retained. This explicit V3 entry is reviewed separately.
    if not a.no_build:
        subprocess.run(['bash',str(root/'scripts/build_go2.sh')],cwd=root,check=True)
        if b'GO2_BENCH_V3 guarded_command point_goal feedback_watchdog tilt_guard' not in (root/'cmake_build/bin/rl_real_go2').read_bytes():raise ValueError('Rebuilt executable lacks V3 marker; do not run it')
        subprocess.run([str(root/'cmake_build/bin/rl_real_go2'),'--bench-capabilities'],cwd=root,check=True)
    print('Installed:',launcher,'; no motors were started')


if __name__=='__main__':main()
