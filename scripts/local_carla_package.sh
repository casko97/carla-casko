#!/usr/bin/env bash
set -uo pipefail
root=/home/casko/phd-code/carla-casko
engine=/home/casko/phd-code/carla-casko-engine
out="$root/Dist/CARLA_local_retry_20261124"
log="$root/Dist/CARLA_local_retry_20261124.log"
status="$root/Dist/CARLA_local_retry_20261124.status"
mkdir -p "$root/Dist"
exec >>"$log" 2>&1
if [[ -e "$out" || -e "$status" || -e "$out.tar.gz" ]]; then
  echo 'Existing output or status found; refusing to overwrite.'
  exit 1
fi
cd "$root/Unreal/CarlaUE4" || exit 1
cpus=$(python3 -c 'import os; print(",".join(map(str, sorted(os.sched_getaffinity(0))[:6])))')
echo "Starting $(date -Is), CPU affinity $cpus"
setsid taskset -c "$cpus" "$engine/Engine/Build/BatchFiles/RunUAT.sh" BuildCookRun \
  -project="$root/Unreal/CarlaUE4/CarlaUE4.uproject" -nocompileeditor -nop4 \
  -cook -cookall -stage -archive -package -clientconfig=Shipping -ue4exe=UE4Editor \
  -prereqs -targetplatform=Linux -build -utf8output -unattended -nopak \
  -archivedirectory="$out" &
uat=$!
(
  consecutive=0
  while kill -0 "$uat" 2>/dev/null; do
    read -r available swapfree < <(awk '/^MemAvailable:/ {m=$2} /^SwapFree:/ {s=$2} END {print m, s}' /proc/meminfo)
    if (( available < 1572864 && swapfree < 262144 )); then ((consecutive+=1)); else consecutive=0; fi
    if (( consecutive >= 3 )); then
      echo "$(date -Is) Critical memory pressure; requesting cook termination."
      kill -TERM -- "-$uat"
      exit 1
    fi
    sleep 10
  done
) &
guard=$!
wait "$uat"
rc=$?
kill "$guard" 2>/dev/null || true
if (( rc != 0 )); then echo "Cook failed: $rc"; printf 'cook failed: %s\n' "$rc" > "$status"; exit "$rc"; fi
set -e
trap 'printf "finalization failed\n" > "$status"' ERR
package="$out/LinuxNoEditor"
[[ -x "$package/CarlaUE4.sh" ]]
mkdir -p "$package/PythonAPI" "$package/HDMaps" "$package/Import"
rsync -a --exclude='__pycache__' --exclude='*.pyc' "$root/PythonAPI/" "$package/PythonAPI/"
rsync -a "$root/Co-Simulation/" "$package/Co-Simulation/"
rsync -a "$root/Unreal/CarlaUE4/Content/Carla/HDMaps/" "$package/HDMaps/"
cp "$root/LICENSE" "$package/LICENSE"
cp "$root/CHANGELOG.md" "$package/CHANGELOG"
cp "$root/Docs/release_readme.md" "$package/README"
cp "$root/Util/ImportAssets.sh" "$package/ImportAssets.sh"
printf '0.9.15-local\n' > "$package/VERSION"
python3 - "$root" "$engine" "$package" <<'PY'
from pathlib import Path
import subprocess, sys
root, engine, package = map(Path, sys.argv[1:])
src = root / 'Unreal/CarlaUE4/Content/Carla/Maps'
dst = package / 'CarlaUE4/Content/Carla/Maps'
maps = sorted(p.relative_to(src) for p in src.rglob('*.umap'))
missing = [str(p) for p in maps if not (dst / p).is_file()]
if not maps or missing:
    print('Missing maps:', *missing, sep='\n')
    raise SystemExit('Map validation failed')
head = lambda p: subprocess.check_output(['git', '-C', str(p), 'rev-parse', 'HEAD'], text=True).strip()
(package / 'LOCAL_BUILD_INFO.txt').write_text(f'CARLA commit: {head(root)}\nEngine commit: {head(engine)}\nSource map files: {len(maps)}\nMissing map files: 0\n')
print(f'Validated {len(maps)} map files.')
PY
tar -czf "$out.tar.gz" -C "$package" .
printf 'complete\n' > "$status"
echo "Completed $(date -Is): $out.tar.gz"
