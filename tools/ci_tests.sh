#!/bin/sh
# The checks and the tests CI runs on a built tree, side by side instead of one after the other.
#
#   sh tools/ci_tests.sh [PYTHON] [counts]
#
#   PYTHON   the Python 3 command (default python3; "python" on Windows)
#   counts   also check the counts quoted in the documents (tools/refresh_counts.py, which
#            asks git for the files: not in an exported tree)
#
# The scenario cases take nearly all of the time and use all processors but one
# (tools/run_scenarios.py). Each check and the unit tests are one process, so they are started
# first, in the background, with their output in build/ci/<name>.log, and the scenario cases run
# in front of them. When the scenarios end, the output of every background part is printed in
# its own block with its result and its time, then a table of all parts. Every part runs to its
# end whatever the others do; the exit status is 1 when any of them failed.
#
# Run it after "make all" (it builds nothing itself beyond what make finds out of date). The
# parts are those of "make params-check", "make trace", "make rules", the glossary, counts and
# aural checks, "make validate" and "make test".

PY=${1:-python3}
COUNTS=${2:-}
LOG=build/ci
mkdir -p "$LOG"
rm -f "$LOG"/*.log "$LOG"/*.rc
NAMES=""

# part NAME COMMAND...: run a command in the background, its output and result in $LOG.
part() {
    name=$1
    shift
    NAMES="$NAMES $name"
    (
        t0=$(date +%s)
        "$@" > "$LOG/$name.log" 2>&1
        echo "$? $(($(date +%s) - t0))" > "$LOG/$name.rc"
    ) &
}

part faults      "$PY" tools/gen_faults.py --check
part params      "$PY" tools/gen_params.py --check
part func-names  "$PY" tools/gen_func_names.py --check
part advice      "$PY" tools/gen_advice.py --check
part robustness  "$PY" tools/gen_robustness.py --check
part tool-tests  "$PY" tests/tools/test_data_tools.py
part trace       "$PY" tools/trace.py --check
part rules       "$PY" tools/check_rules.py --check
part glossary    "$PY" tools/gen_glossary.py --check
if [ -n "$COUNTS" ]; then
    part counts  "$PY" tools/refresh_counts.py --check
fi
part aural       "$PY" tools/gen_aural.py --check
part unit-tests  make unit
part flight-model "$PY" tools/validate_flight_model.py --check --no-plots

t0=$(date +%s)
make scenarios
scen_rc=$?
scen_s=$(($(date +%s) - t0))
wait

failed=""
table=""
for name in $NAMES; do
    rc=1
    s=0
    if [ -f "$LOG/$name.rc" ]; then
        read -r rc s < "$LOG/$name.rc"
    fi
    if [ "$rc" = 0 ]; then
        res=ok
        echo "::group::$name: ok, $s s"
        cat "$LOG/$name.log"
        echo "::endgroup::"
    else
        res=FAILED
        failed="$failed $name"
        echo "==== $name: FAILED (exit status $rc), $s s ===="
        cat "$LOG/$name.log"
        echo "==== end of $name ===="
    fi
    table="$table$(printf '  %-12s %-6s %4s s' "$name" "$res" "$s")
"
done
if [ "$scen_rc" != 0 ]; then
    failed="$failed scenarios"
fi
echo
echo "Parts (side by side; the scenarios in front, the others in the background):"
printf '%s' "$table"
printf '  %-12s %-6s %4s s\n' scenarios "$([ "$scen_rc" = 0 ] && echo ok || echo FAILED)" "$scen_s"
if [ -n "$failed" ]; then
    echo "FAILED:$failed (the output of each part is in its block above)"
    exit 1
fi
echo "all parts passed"
