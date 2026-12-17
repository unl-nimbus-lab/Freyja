#!/usr/bin/env bash
# Runs Freyja closed-loop scenarios against the simulated multirotor and checks the results.
# Usage: run_demo.sh [scenario ...]   (default: hover circle waypoint wind_off wind_on)
# Outputs (CSV traces, summary.txt) go to $DEMO_OUT, or a new temporary directory.
set -u
# shellcheck disable=SC1091
source /catkin_ws/devel/setup.bash

OUT="${DEMO_OUT:-$(mktemp -d -t freyja_demo.XXXXXX)}"
mkdir -p "$OUT"
SCENARIOS=("$@")
[ ${#SCENARIOS[@]} -eq 0 ] && SCENARIOS=(hover circle waypoint wind_off wind_on)
WIND_N="${DEMO_WIND_N:-0.95}"   # [N] = 1 m/s^2 on the 0.95 kg vehicle
SUMMARY="$OUT/summary.txt"
: > "$SUMMARY"

run() {  # name, launch args...
  local name=$1; shift
  echo "[demo] ===== scenario: $name ====="
  timeout 120 roslaunch --screen freyja_demo demo.launch scenario:="$name" out_dir:="$OUT" "$@" \
    > "$OUT/$name.log" 2>&1
  grep -E "^\[sim\] METRICS|LQR:|Bias|ERROR|Traceback" "$OUT/$name.log" | head -20
  grep -E "^\[sim\] METRICS" "$OUT/$name.log" | tail -1 >> "$SUMMARY"
}

for s in "${SCENARIOS[@]}"; do
  case "$s" in
    hover)    run hover    example_number:=0 duration:=25 settle:=10 ;;
    circle)   run circle   example_number:=1 duration:=40 settle:=15 ;;
    waypoint) run waypoint use_examples:=false use_waypoint:=true duration:=30 settle:=0 goal:="[0.0,0.0,-10.0]" ;;
    wind_off) run wind_off example_number:=0 duration:=35 settle:=20 bias_compensation:=off wind_n:="$WIND_N" ;;
    wind_on)  run wind_on  example_number:=0 duration:=35 settle:=20 bias_compensation:=on  wind_n:="$WIND_N" ;;
    *) echo "[demo] unknown scenario $s"; exit 2 ;;
  esac
done

echo "[demo] ===== summary ($SUMMARY) ====="
cat "$SUMMARY"
python3 - "$SUMMARY" <<'PY'
import sys

limits = {  # metric, threshold [m]
    "hover": ("rms", 0.05),
    "circle": ("rms", 0.20),
    "waypoint": ("final", 0.10),
    "wind_off": (None, None),
    "wind_on": ("rms", 0.10),
}
res = {}
for line in open(sys.argv[1]):
    kv = dict(tok.split("=", 1) for tok in line.split()[2:] if "=" in tok)
    res[kv["scenario"]] = kv
ok = True
for name, (key, lim) in limits.items():
    if name not in res:
        continue
    if key is None:
        print("[demo] %-9s rms=%s m (reference: no bias compensation)" % (name, res[name]["rms"]))
        continue
    val = float(res[name][key])
    good = val < lim
    ok &= good
    print("[demo] %-9s %s=%.4f m (limit %.2f) %s" % (name, key, val, lim, "ok" if good else "FAIL"))
if "wind_off" in res and "wind_on" in res:
    off, on = float(res["wind_off"]["rms"]), float(res["wind_on"]["rms"])
    good = on < 0.5 * off
    ok &= good
    print("[demo] bias compensation reduces wind error %.3f -> %.3f m (%.0f%%) %s"
          % (off, on, 100 * (1 - on / off), "ok" if good else "FAIL"))
missing = [n for n in limits if n not in res]
if missing and len(res) < len(limits):
    print("[demo] scenarios without metrics: %s" % ", ".join(missing))
print("[demo] RESULT: %s" % ("PASS" if ok and res else "FAIL"))
sys.exit(0 if ok and res else 1)
PY
