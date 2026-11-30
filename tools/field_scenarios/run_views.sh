#!/bin/bash
# Camera stills (chase, driver, side, top, overview, rover camera) of a field world of make_gz_worlds.py in ONE container
# of the SIM image, with the GPU D3D12 / Ogre 1 render settings of steering.gz_views (docs/steering/GZ_DEMO_KO.md),
# --network none, 4 CPUs, 4 GiB. 관절 직접 조종 시연 틀 · 안전 사슬 없음 · 평가에 쓰지 않음 · 자리값 기반 SIM 결과.
# One heavy measurement at a time: the steering stack must NOT run at the same time (the script refuses).
#   bash tools/field_scenarios/run_views.sh <world> [ground] [spawn "s,d,heading"] [label] [clip_s] [camera_far]
#   e.g. bash tools/field_scenarios/run_views.sh apple_row2 flat 0,0,0 apple_start
#        bash tools/field_scenarios/run_views.sh pear_row1 flat 0,0.35,20.6 pear_turned
#        bash tools/field_scenarios/run_views.sh apple_row2 flat 10,0,0 apple_clip 12 150   (12 s open-loop clip, MP4)
# Environment:
#   UBTS_FIELD_WORLDS_DIR  build folder of make_gz_worlds.py (required)
#   UBTS_FIELD_RUNS_DIR    output folder outside the repository (required); results in <it>/views_<label>_<n>/
#   UBTS_STEER_IMAGE       SIM image (default ubts-steer-sim:wf17)
#   UBTS_DEMO_FONT_FILE    host TTF with Hangul for the overlay text (optional)
#   UBTS_RENDER_SOFTWARE=1 software rendering (Mesa llvmpipe, ogre2 headless) instead of the WSLg GPU path
#   UBTS_GALLIUM_DRIVER, UBTS_GPU_ADAPTER   GPU path values (default d3d12, Intel; as compose.ubts-steer.yaml)
#   UBTS_HEAVY_LOCK        optional: a folder that must exist before the run (a team's heavy-measurement lock)
#   UBTS_DOCKER_BUDGET     optional: a memory reservation tool called as "<it> acquire|release --label ... --gib 4"
set -u
W=${1:?world: apple_row2 | pear_row1 | corridor_1119}; G=${2:-flat}; SP=${3:-0,0,0}; LABEL=${4:-${W}_${G}}
CLIP=${5:-0}; FAR=${6:-}
HERE=$(cd "$(dirname "$0")" && (pwd -W 2>/dev/null || pwd))
WORLDS=${UBTS_FIELD_WORLDS_DIR:?set UBTS_FIELD_WORLDS_DIR to the build folder of make_gz_worlds.py}
RUNS=${UBTS_FIELD_RUNS_DIR:?set UBTS_FIELD_RUNS_DIR to an output folder outside the repository}
IMAGE=${UBTS_STEER_IMAGE:-ubts-steer-sim:wf17}
PROFILE=/opt/ubts/sim/ubts/steering/profiles/front_steer_v1_spec_20261116.yaml
export MSYS_NO_PATHCONV=1
if [ ! -f "$WORLDS/$W/MANIFEST.json" ]; then echo "no $WORLDS/$W/MANIFEST.json: run make_gz_worlds.py first"; exit 2; fi
if [ -n "${UBTS_HEAVY_LOCK:-}" ] && [ ! -d "$UBTS_HEAVY_LOCK" ]; then
  echo "take the heavy-measurement lock first ($UBTS_HEAVY_LOCK)"; exit 4
fi
if docker ps --format '{{.Names}}' | tr -d '\r' | grep -q -E '^ubts-steer-'; then
  echo "a ubts-steer container runs: stop the stack first (one heavy measurement at a time)"; exit 4
fi
K=1; while [ -e "$RUNS/views_${LABEL}_$K" ]; do K=$((K+1)); done
OUT=$RUNS/views_${LABEL}_$K; mkdir -p "$OUT"
EXTRA=""
[ "$CLIP" != "0" ] && EXTRA="$EXTRA --clip-s $CLIP"
[ -n "$FAR" ] && EXTRA="$EXTRA --camera-far $FAR"
FONT_ARGS=(); FONT_OPT=""
if [ -n "${UBTS_DEMO_FONT_FILE:-}" ]; then
  FONT_ARGS=(-v "$UBTS_DEMO_FONT_FILE:/fonts/overlay.ttf:ro" -e UBTS_DEMO_FONT=/fonts/overlay.ttf)
  FONT_OPT="--font /fonts/overlay.ttf"
fi
if [ "${UBTS_RENDER_SOFTWARE:-0}" = "1" ]; then
  RENDER=(-e UBTS_RENDER_ENGINE=ogre2 -e UBTS_HEADLESS_RENDERING=1 -e LIBGL_ALWAYS_SOFTWARE=1
          -e EGL_PLATFORM=surfaceless -e GALLIUM_DRIVER=llvmpipe)
else
  RENDER=(--device /dev/dxg -v /usr/lib/wsl/lib:/usr/lib/wsl/lib:ro -v /usr/lib/wsl/drivers:/usr/lib/wsl/drivers:ro
          -v /mnt/host/wslg/.X11-unix:/tmp/.X11-unix:ro -e UBTS_RENDER_ENGINE=ogre -e UBTS_HEADLESS_RENDERING=0
          -e LIBGL_ALWAYS_SOFTWARE=0 -e GALLIUM_DRIVER="${UBTS_GALLIUM_DRIVER:-d3d12}"
          -e MESA_D3D12_DEFAULT_ADAPTER_NAME="${UBTS_GPU_ADAPTER:-Intel}" -e DISPLAY=:0 -e EGL_PLATFORM=x11
          -e LD_LIBRARY_PATH=/usr/lib/wsl/lib)
fi
if [ -n "${UBTS_DOCKER_BUDGET:-}" ]; then
  python -I "$UBTS_DOCKER_BUDGET" acquire --label field-views --gib 4 --wait-s 600 | tail -1 || exit 3
fi
docker run --rm --cpus 4 --memory 4g --network none --name ubts-steer-field-views \
  -v "$HERE":/field_tools:ro -v "$WORLDS":/field_worlds:ro -v "$OUT":/runs ${FONT_ARGS[@]+"${FONT_ARGS[@]}"} \
  -e PYTHONPATH=/opt/ubts/raydeps:/opt/ubts/dashboard:/opt/ubts/sim/ubts -e PYTHONDONTWRITEBYTECODE=1 \
  -e FIELD_WORLDS_ROOT=/field_worlds -w /opt/ubts/sim/ubts "${RENDER[@]}" -e GZ_PARTITION=ubts-steer-field-views \
  "$IMAGE" bash -c "python3 -B /field_tools/gz_field_views.py --world $W --ground $G --spawn=$SP --out /runs \
    --profile $PROFILE $FONT_OPT $EXTRA > /runs/views.log 2>&1; echo views exit \$?"
echo "docker exit $?"
if [ -n "${UBTS_DOCKER_BUDGET:-}" ]; then
  python -I "$UBTS_DOCKER_BUDGET" release --label field-views | tail -1
fi
echo "stills: $OUT/run/stills (raw: *_raw.png), log: $OUT/views.log, summary: $OUT/VIEWS.json (자리값 기반 SIM 결과)"
