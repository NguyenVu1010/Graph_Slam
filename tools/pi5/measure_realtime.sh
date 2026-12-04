#!/usr/bin/env bash
# Per-thread latency and CPU of the estimator under the ADR-033 scheduling options
# (docs/realtime.md). Replays one recording with mss_bench at the sensor rate (--pace) in
# several cases and prints one table: front-end (per scan), backend (per keyframe) and loop
# search (per search) latency p50 / p95 / max in ms, CPU per thread as % of one core, drops and
# the scheduling settings applied / failed.
#
# Usage: tools/pi5/measure_realtime.sh <default.yaml> <mssdata-dir> [--overlay x.yaml]
#          [--bench PATH] [--pace X] [--out DIR] [--cases LIST]
#   --bench  mss_bench binary (default: build/bench/mss_bench, then mss_bench on PATH)
#   --pace   replay speed, 1 = real time (default 1: latency is only meaningful paced)
#   --out    results directory (default results/realtime/<date-time>); one sub-directory per case
#   --cases  comma-separated subset of: seq, seq-pin-fifo, thr, thr-pin, thr-pin-fifo
#            (default: all five). seq = deterministic: true (one thread), thr = deterministic:
#            false (front-end + backend + loop threads); pin = realtime.pin_cores (the cores of
#            the YAML, 1 / 2 / 3 by default), fifo = SCHED_FIFO on the front-end.
# Without CAP_SYS_NICE / an rtprio limit the fifo cases still run: the setting is skipped,
# warned about and shows in the "rt" column as a failure (docs/realtime.md: how to grant it).
# Exit: 0 every case ran (mss_bench exit 0 or 3), 2 usage error or a case failed.
# Writes only under --out. Needs bash and python3 (standard library only).
set -euo pipefail

usage() {
  echo "usage: $0 <default.yaml> <mssdata-dir> [--overlay x.yaml] [--bench PATH] [--pace X]" \
    "[--out DIR] [--cases seq,seq-pin-fifo,thr,thr-pin,thr-pin-fifo]" >&2
}
[ $# -ge 2 ] || { usage; exit 2; }
config="$1"
data="$2"
shift 2
overlay=()
bench=""
pace=1
out="results/realtime/$(date +%Y%m%d-%H%M%S)"
cases="seq,seq-pin-fifo,thr,thr-pin,thr-pin-fifo"
while [ $# -gt 0 ]; do
  case "$1" in
    --overlay) overlay=(--overlay "$2"); shift 2 ;;
    --bench) bench="$2"; shift 2 ;;
    --pace) pace="$2"; shift 2 ;;
    --out) out="${2%/}"; shift 2 ;;
    --cases) cases="$2"; shift 2 ;;
    -h | --help) usage; exit 0 ;;
    *) echo "unknown argument: $1" >&2; usage; exit 2 ;;
  esac
done
if [ -z "$bench" ]; then
  if [ -x build/bench/mss_bench ]; then
    bench=build/bench/mss_bench
  elif command -v mss_bench >/dev/null 2>&1; then
    bench="$(command -v mss_bench)"
  else
    echo "mss_bench not found: pass --bench PATH" >&2
    exit 2
  fi
fi
[ -f "$config" ] || { echo "no such config: $config" >&2; exit 2; }
[ -d "$data" ] || { echo "no such recording: $data" >&2; exit 2; }
mkdir -p "$out"

# The limits that decide whether pinning, SCHED_FIFO and mlockall can work.
{
  echo "host: $(uname -srm), $(nproc) cores online"
  echo "ulimit -r (rtprio): $(ulimit -r), ulimit -l (memlock KiB): $(ulimit -l), ulimit -e (nice): $(ulimit -e)"
  if [ -r /proc/sys/kernel/sched_rt_runtime_us ]; then
    echo "sched_rt_runtime_us: $(cat /proc/sys/kernel/sched_rt_runtime_us)" \
      "(of sched_rt_period_us $(cat /proc/sys/kernel/sched_rt_period_us))"
  fi
  if command -v getpcaps >/dev/null 2>&1; then
    echo "capabilities: $(getpcaps $$ 2>&1 | tail -1)"
  fi
} | tee "$out/environment.txt"

flags_for() {
  case "$1" in
    seq) echo "--mode sequential" ;;
    seq-pin-fifo) echo "--mode sequential --pin-cores --sched-fifo" ;;
    thr) echo "--mode threaded" ;;
    thr-pin) echo "--mode threaded --pin-cores" ;;
    thr-pin-fifo) echo "--mode threaded --pin-cores --sched-fifo" ;;
    *) return 1 ;;
  esac
}

status=0
IFS=',' read -r -a case_list <<<"$cases"
for c in "${case_list[@]}"; do
  if ! flags="$(flags_for "$c")"; then
    echo "unknown case: $c" >&2
    exit 2
  fi
  echo "== $c: $bench ... $flags --pace $pace" >&2
  set +e
  # shellcheck disable=SC2086 # $flags is a list of options
  "$bench" "$config" "$data" "${overlay[@]}" --out "$out/$c" --pace "$pace" $flags \
    >"$out/$c.log" 2>&1
  rc=$?
  set -e
  if [ "$rc" -ne 0 ] && [ "$rc" -ne 3 ]; then
    echo "case $c failed (exit $rc), see $out/$c.log" >&2
    status=2
  fi
  grep -E "^\[WARN\]|realtime" "$out/$c.log" | sort -u | sed "s/^/   $c: /" >&2 || true
done

python3 -I - "$out" "${case_list[@]}" <<'EOF' | tee "$out/table.txt"
import json
import pathlib
import sys

out = pathlib.Path(sys.argv[1])
cols = ("case", "fe p50", "fe p95", "fe max", "be p50", "be p95", "be max", "lp p50", "lp p95",
        "lp max", "cpu fe", "cpu be", "cpu lp", "cpu all", "drops", "rt ok/fail")
rows = []
for case in sys.argv[2:]:
    path = out / case / "bench.json"
    if not path.exists():
        rows.append((case,) + ("-",) * (len(cols) - 1))
        continue
    b = json.loads(path.read_text())
    wall = max(b["replay_wall_s"], 1e-9)

    def pct(cpu_s: float, wall: float = wall) -> str:
        return f"{100.0 * cpu_s / wall:.0f}%"

    drops = (b["n_dropped_scans"] + b["n_backend_keyframes_dropped"] +
             b["n_loop_requests_dropped"] + b["n_backend_updates_dropped"])
    rows.append((
        case,
        f"{b['scan_process_ms_p50']:.2f}", f"{b['scan_process_ms_p95']:.2f}",
        f"{b['scan_process_ms_max']:.2f}",
        f"{b['backend_keyframe_ms_p50']:.2f}", f"{b['backend_keyframe_ms_p95']:.2f}",
        f"{b['backend_keyframe_ms_max']:.2f}",
        f"{b['loop_search_ms_p50']:.2f}", f"{b['loop_search_ms_p95']:.2f}",
        f"{b['loop_search_ms_max']:.2f}",
        pct(b["frontend_cpu_s"]), pct(b["backend_cpu_s"]), pct(b["loop_cpu_s"]),
        pct(b["process_cpu_s"]),
        str(drops),
        f"{b['n_realtime_applied']}/{b['n_realtime_failures']}",
    ))
widths = [max(len(str(r[i])) for r in rows + [cols]) for i in range(len(cols))]
for r in [cols] + rows:
    print("  ".join(str(v).rjust(w) for v, w in zip(r, widths, strict=True)))
print("latency in ms (fe: per scan, be: per backend keyframe, lp: per loop search; on the "
      "sequential path be includes lp). cpu: % of one core over the replay wall time; cpu all: "
      "the whole process (GTSAM/TBB workers included). drops: scans + keyframes + loop requests "
      "+ backend updates refused. rt: realtime settings applied / failed.")
EOF
echo "results: $out" >&2
exit "$status"
