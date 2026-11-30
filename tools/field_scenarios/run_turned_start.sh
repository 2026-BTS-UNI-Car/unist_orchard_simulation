#!/bin/bash
# One closed-loop turned-start run on the user steering stack with a field world (compose.field_scenarios.yaml), with
# the fixed-camera frames, the rover camera and the ground-truth log. 자리값 기반 SIM 결과 (판정 아님); truth is for
# evaluation only (the executor never sees it).
# The stack must already run with compose.field_scenarios.yaml (README_KO.md 5) and the car must stand.
#   bash tools/field_scenarios/run_turned_start.sh <label> <s> <d> <heading_deg> [seconds] [rover_camera_seconds]
#        [controller]
#   e.g. bash tools/field_scenarios/run_turned_start.sh apple_h20L 0 0.35 20.6 480 150 final
#   heading_deg = world yaw (nose left +); the executor sees a heading error of -heading_deg.
#   controller: base | final (data/scenarios.json controllers.gazebo) or a controller JSON; default base. It is sent
#   with steering.exec_run start (the SIM hook 'controller'), so it replaces UBTS_STEER_EXEC_CONTROLLER for this run.
#   The rover camera only for the first rover_camera_seconds (about 5 MB/s of JPEG frames at 30 fps).
# Steps: stack and scene check (a field_world block) -> no ACTIVE run -> rover to (s, d, heading) with gz_splice.py
# pose -> 20 s settle -> gz_cam_grab.py (fixed cameras top, start + /sim/ground_truth) and capture_media.py camera in
# the background -> steering.exec_run start in the executor container (Start, Arm, one go; ends at the row end, a stop
# or the time limit) -> stop the grabbers -> executor log (newest file) -> truth metrics + plot -> MP4 of the top camera.
# Environment: UBTS_FIELD_RUNS_DIR (the folder mounted at /field_out, required), UBTS_STEER_PROJECT (default
# ubts-steer), UBTS_FFMPEG (ffmpeg for the MP4; default the one on PATH, skipped when there is none).
set -u
LABEL=${1:?label}; S=${2:?s}; D=${3:?d}; H=${4:?heading_deg}; SECS=${5:-420}; CAMSECS=${6:-150}; CTRL=${7:-base}
HERE=$(cd "$(dirname "$0")" && (pwd -W 2>/dev/null || pwd))
REPO=$(cd "$(dirname "$0")/../.." && (pwd -W 2>/dev/null || pwd))
RUNS=${UBTS_FIELD_RUNS_DIR:?set UBTS_FIELD_RUNS_DIR to the folder mounted at /field_out}
PROJECT=${UBTS_STEER_PROJECT:-ubts-steer}
SIM=$PROJECT-sim-1; EXE=$PROJECT-executor-1
FF=${UBTS_FFMPEG:-$(command -v ffmpeg || true)}
export MSYS_NO_PATHCONV=1 PYTHONDONTWRITEBYTECODE=1 PYTHONIOENCODING=utf-8
PYJ='import json,sys;d=json.load(open(sys.argv[1],"rb"));print(json.dumps(d["controllers"]["gazebo"][sys.argv[2]],separators=(",",":")))'
case "$CTRL" in
  base|final) CTRL_JSON=$(python -I -B -c "$PYJ" "$HERE/data/scenarios.json" "$CTRL") ;;
  *) CTRL_JSON=$CTRL ;;
esac
K=1; while [ -e "$RUNS/${LABEL}_$K" ]; do K=$((K+1)); done
RUN=${LABEL}_$K; OUT=$RUNS/$RUN; COUT=/field_out/$RUN
mkdir -p "$OUT"
log() { echo "[$(date '+%H:%M:%S')] $*" | tee -a "$OUT/session.log"; }
log "turned-start run $RUN: s $S d $D heading $H, controller $CTRL_JSON (자리값 기반 SIM 결과)"
docker exec $SIM printenv FIELD_WORLD FIELD_GROUND | tr -d '\r' | tr '\n' ' ' | tee -a "$OUT/session.log"; echo
docker exec $SIM sh -c 'python3 -c "import json;m=json.load(open(\"/runtime/steer/scene/scene_manifest.json\"));o=m[\"field_world\"];print(o[\"world_id\"],o[\"ground\"],m[\"sdf_sha256\"][:16])"' \
  | tr -d '\r' | tee -a "$OUT/session.log" || { log "the running scene is not a field world splice: stop"; exit 2; }
docker exec $EXE python3 -B -m steering.exec_run status > "$OUT/status_before.txt" 2>&1
log "status before: $(tail -1 "$OUT/status_before.txt")"
if grep -q ' ACTIVE/' "$OUT/status_before.txt"; then log "a run is ACTIVE: do not touch, stop here"; exit 3; fi
docker exec $SIM /ros_entrypoint.sh python3 -B /field_tools/gz_splice.py pose --s "$S" --d "$D" --heading "$H" \
  > "$OUT/pose.txt" 2>&1; log "pose -> $(tail -1 "$OUT/pose.txt")"
sleep 20
log "grabbers start ($SECS s)"
docker exec $SIM /ros_entrypoint.sh python3 -B /field_tools/gz_cam_grab.py --out $COUT --seconds "$SECS" \
  --cams top,start --stop-file $COUT/STOP > "$OUT/grab.console.txt" 2>&1 &
GP=$!
python -I -B "$REPO/tools/steer_sim/capture_media.py" camera --project "$PROJECT" --seconds "$CAMSECS" \
  --out "$OUT/media/cam" > "$OUT/cam.console.txt" 2>&1 &
CP=$!
sleep 15
log "exec_run start"
docker exec $EXE python3 -B -m steering.exec_run start --controller "$CTRL_JSON" --limit-s "$SECS" \
  > "$OUT/run.txt" 2>&1; RC=$?
log "  -> exit $RC :: $(tail -2 "$OUT/run.txt" | head -1) :: $(tail -1 "$OUT/run.txt")"
sleep 3; touch "$OUT/STOP"
wait $GP; log "grab: $(tail -1 "$OUT/grab.console.txt" | cut -c1-300)"
wait $CP; log "rover camera: $(tail -1 "$OUT/cam.console.txt" | cut -c1-200)"
docker exec $EXE python3 -B -m steering.exec_run status > "$OUT/status_after.txt" 2>&1
log "status after: $(tail -1 "$OUT/status_after.txt")"
mkdir -p "$OUT/exec_log"
NEWEST=$(docker exec $EXE sh -c 'ls -t /run/ubts-steer/exec/log/row_executor_*.jsonl | head -1' | tr -d '\r')
docker cp "$EXE:$NEWEST" "$OUT/exec_log/" > /dev/null 2> "$OUT/exec_log_cp.err"; log "executor log: $(ls "$OUT/exec_log")"
python -I -B "$HERE/gz_truth_metrics.py" "$OUT" --plot > "$OUT/metrics.console.txt" 2>&1
log "metrics: $(cut -c1-300 "$OUT/metrics.console.txt")"
if [ -d "$OUT/top" ] && [ -n "$FF" ]; then
  "$FF" -y -loglevel error -framerate 40 -i "$OUT/top/top_%06d.jpg" -c:v libx264 -crf 23 -pix_fmt yuv420p \
    -movflags +faststart "$OUT/top_4x.mp4" && log "top camera video: $OUT/top_4x.mp4 (10 Hz frames at 40 fps = 4x)"
fi
log "end (exit $RC)"
exit $RC
