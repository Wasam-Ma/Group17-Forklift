#!/usr/bin/env bash
# Build an isolated Jazzy-compatible copy of the team's forklift package.
set -e
repo="${1:?Usage: bash scripts/prepare_forklift.sh /path/to/Group17-Forklift}"
runtime="${2:-/tmp/mdp-keran-forklift-${UID}}"
mkdir -p "$runtime/src"
python3 - "$repo" "$runtime" <<'PY'
from pathlib import Path
import sys,shutil
repo,runtime=map(Path,sys.argv[1:])
target=runtime/'src/group17_forklift'
shutil.copytree(repo/'src/group17_forklift',target,dirs_exist_ok=True)
p=target/'launch/sim.launch.py'
s=p.read_text().replace('LogInfo, LogError, EmitEvent','LogInfo, EmitEvent').replace('LogError(msg=','LogInfo(msg=')
p.write_text(s)
p=target/'tools/model.py'
# Harmonic cannot resolve percent-encoded non-ASCII file URIs in this model.
s=p.read_text().replace('version="1.12"','version="1.9"').replace('.as_uri()', '.as_posix()')
p.write_text(s)
print('Compatibility copy:',runtime)
PY
source /opt/ros/jazzy/setup.bash
cd "$runtime"
colcon build --base-paths src
printf 'Source this before launching: %s/install/setup.bash\n' "$runtime"
