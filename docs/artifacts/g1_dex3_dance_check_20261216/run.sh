#!/usr/bin/env bash
# Runs the dance check for bad_hit, catch_long and wave_x3 (the tool's smallest margin, 0.05 m).
# Needs GEAR_SONIC_MODEL_DIR, GEAR_SONIC_SCENE and GEAR_SONIC_SCENE_29DOF (see
# sonic_dance_check.py); PY is the python to use.
# With dance names as arguments (`run.sh bad_hit`) only those dances run. Any other name is refused
# with exit code 2 before anything is removed or run.
# Outputs (run.npz, videos, motion files): $OUT/<dance>/ ; report.md and report.json are copied
# to $ART/<dance>/ only when that run produced a verdict (exit code 0, 2, 3 or 4), its verdict.json
# (parsed as JSON: top-level "verdict" and "dance"; for PASS also the approved file, named
# <dance>_dex3.npz, and its SHA-256) says the same thing (0 PASS, 2 NOT_FIXED, 3 INVALID, 4 REGRESSION) and both reports
# exist; the copy goes through temporary names, so a failed copy leaves no report.
# OUT and ART are required (no defaults, so that a run cannot replace the approved motions and
# reports by accident): give a new run its own, fresh OUT and ART (README.md, "A new run"; ART needs
# fidelity.json and clearance.json). Missing or empty: a message and exit code 2, nothing done.
# This script never removes anything in an output directory: the runner retires old state itself,
# under its lock, so an exit code 0, 2, 3 or 4 means it has rewritten verdict.json. Exit code 5 or 1
# means "no result for this dance": nothing is copied. Old reports in $ART/<dance>/ are removed.
# A dance that ends NOT_FIXED, INVALID or REGRESSION is a result, not an error.
# Exit status: 0 when the dances that ran all produced a verdict and their reports were copied;
# 1 when any of them did not (an exception, exit code 1; a refusal, 5; a failed copy; ...) or the
# clearance step failed. One summary line per run at the end.
set -u
if [ -z "${OUT:-}" ] || [ -z "${ART:-}" ]; then
  echo "run.sh: OUT and ART are required (the output directory and the artifact directory of this run)" >&2
  exit 2
fi
cd "$(dirname "$0")/../.."
cd "$(git rev-parse --show-toplevel)"
PY=${PY:-python}
DATA=${DATA:-dimos/robot/unitree/g1/test_data/motion_player}
export MUJOCO_GL=egl PYTHONPATH=$PWD
CHECK=("$PY" -m dimos.robot.unitree.g1.sonic_dance_check)

# only these names; checked before anything is removed or run
for name in "$@"; do
  # plain string comparisons: a `case` pattern would follow an inherited nocasematch
  if [ "$name" != bad_hit ] && [ "$name" != catch_long ] && [ "$name" != wave_x3 ]; then
    echo "run.sh: unknown dance '$name' (allowed: bad_hit, catch_long, wave_x3)" >&2
    exit 2
  fi
done

if [ ! -f "$ART/clearance.json" ]; then
  "${CHECK[@]}" clearance --fidelity "$ART/fidelity.json" --out "$ART/clearance.json" || {
    echo "clearance step failed: no clearance.json, nothing run"
    exit 1
  }
fi

SUMMARY=()

# verdict_ok <verdict> <dance> <out dir>: verdict.json is a JSON object whose top-level "verdict"
# and "dance" are those given; for PASS the named file is <dance>_dex3.npz, exists and has the
# recorded SHA-256
verdict_ok() {
  "$PY" -c '
import hashlib, json, sys
from pathlib import Path
want, dance, out = sys.argv[1:4]
try:
    v = json.loads((Path(out) / "verdict.json").read_text())
    ok = isinstance(v, dict) and v.get("verdict") == want and v.get("dance") == dance
    if ok and want == "PASS":
        f = Path(out) / v["file"]
        ok = f.name == v["file"] == dance + "_dex3.npz"
        ok = ok and hashlib.sha256(f.read_bytes()).hexdigest() == v["sha256"]
except (OSError, ValueError, KeyError, TypeError):
    ok = False
sys.exit(0 if ok else 1)
' "$@"
}

# check <dance> <out dir> <artifact subdir> [extra args]: sets RESULT_OK (0 = verdict and copy)
check() {
  local dance=$1 out=$2 art=$3
  shift 3
  local rc=0 what
  # nothing from an earlier run stays in the artifact directory
  RESULT_OK=1
  if ! rm -f "$ART/$art/report.md" "$ART/$art/report.json"; then
    SUMMARY+=("$art: ERROR, old artifact reports could not be removed, nothing run")
    return
  fi
  "${CHECK[@]}" --motion "$DATA/$dance.npz" --out "$out" --fidelity "$ART/fidelity.json" \
    --clearance "$ART/clearance.json" "$@" || rc=$?
  case $rc in
    0) what=PASS ;;
    2) what=NOT_FIXED ;;
    3) what=INVALID ;;
    4) what=REGRESSION ;;
    5) what="REFUSED (exit code 5)" ;;
    *) what="ERROR (exit code $rc)" ;;
  esac
  case $rc in
    0 | 2 | 3 | 4)
      if [ -f "$out/report.md" ] && [ -f "$out/report.json" ] &&
        verdict_ok "$what" "$dance" "$out" &&
        mkdir -p "$ART/$art" &&
        cp "$out/report.md" "$ART/$art/.report.md.tmp" &&
        cp "$out/report.json" "$ART/$art/.report.json.tmp" &&
        mv "$ART/$art/.report.md.tmp" "$ART/$art/report.md" &&
        mv "$ART/$art/.report.json.tmp" "$ART/$art/report.json"; then
        RESULT_OK=0
        what="$what, reports copied to $ART/$art/"
      else
        rm -f "$ART/$art/.report.md.tmp" "$ART/$art/.report.json.tmp" \
          "$ART/$art/report.md" "$ART/$art/report.json"
        what="$what, but verdict.json, the reports or the copy failed"
      fi
      ;;
  esac
  SUMMARY+=("$art: $what")
}

failed=0
DANCES=("$@")
[ "${#DANCES[@]}" -gt 0 ] || DANCES=(bad_hit catch_long wave_x3)
for dance in "${DANCES[@]}"; do
  check "$dance" "$OUT/$dance" "$dance" --compare
  [ "$RESULT_OK" -eq 0 ] || failed=1
done

echo "--- summary ---"
printf '%s\n' "${SUMMARY[@]}"
exit "$failed"
