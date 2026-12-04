# Build and test

*Part of the [AZOS](../README.md) documentation.*

What to install first, and how CI runs (a Windows job and a WSL Ubuntu job on one self-hosted
runner): [SETUP.md](SETUP.md).

```
make            # unit tests, scenario tests, the vision evaluation and the simulator
make test       # the unit test cases and the closed-loop scenarios (scenarios in parallel)
make scenarios-serial   # the scenarios one after the other in one process
make scenarios-long     # on demand: KLAX to KSFO over the real terrain (AZOS_TERRAIN=<folder>)
make sitl       # the simulator only
make coverage   # tests built with gcov instrumentation
make trace      # requirements traceability check (Python 3)
make rules      # coding rules (tools/check_rules.py): 0 findings
make counts     # rewrite the counts the documents quote (CI checks them: refresh_counts.py --check)
make params     # regenerate the parameter headers and fault catalogues from params/ and faults/,
                # the function names of the fault records (tools/gen_func_names.py) and the
                # alert advice table from advice/ (tools/gen_advice.py) and the robustness
                # table from robustness/ (tools/gen_robustness.py)
make params-check  # check them: in step with the databases and sources, values in range, codes unique,
                # an advice entry for every crew alert, a robustness entry for every fault code;
                # also the aural clips and the tests of the tools
make nosdl      # simulator and unit tests built without SDL3 (in build/nosdl), unit tests run
```

Constants and fault codes are not written in the code: every value is an entry of the parameter
database (`params/*.ini`, with unit, range and source) and every fault code an entry of the fault
catalogue database (`faults/*.ini`). The `*_params.h`, `azos_limits.h`, `azos_faults.h`,
`bus_faults.h` and `fcs_faults.h` headers are generated from them; edit the database and run
`make params` ([design/parameters.md](design/parameters.md),
[design/fault-catalogue.md](design/fault-catalogue.md)). The advice of the crew alerts
is a third database (`advice/cas.ini`, [design/alert-advice.md](design/alert-advice.md)):
a new alert in the CAS table needs its entry there.

`make test` runs <!--n:cases_unit-->463<!--/n--> unit test cases and <!--n:cases_scn-->218<!--/n--> closed-loop
scenarios. The scenario tests fly with nominal sensor noise. Set `AZOS_NOISE=off` or `AZOS_NOISE=high` to
use another level.

`make scenarios` (and `make test`) runs the scenario cases in parallel with
`tools/run_scenarios.py`: one process per case, longest first, CPUs - 1 at a time
(`SCEN_JOBS=N` to change), the longest case on a processor core of its own when it would
otherwise outlast all the others. It prints the full output of each failed case and fails if any
case fails. The scenario binary takes `--list`, `--case NAME` and `--shard I/N` (every N-th case from
the I-th) to run part of the suite by hand. `python tools/obstacle_sweep.py --exe <scenario
binary>` flies the close-obstacle vision mission with the block moved over a 27-point grid and
prints the clearance of each run ([sensed-obstacles.md](design/sensed-obstacles.md)
section 9).

`python3 tools/trace.py --sdd --matrix` regenerates the design description
(`docs/do178c/SDD-LLR.md`) and the trace matrix from the source.

The unit tests (`tests/unit/`) exercise the kernel and the flight software functions. The
scenario tests (`tests/scenarios/`) fly the three lanes against the helicopter model: take-off
and hover, wind, cruise, HOVER from cruise, 20 m/s head and tail winds (the forward-flight law follows the airspeed), a
10 m/s cross wind in cruise and on a mission leg (nose in the relative wind, track held with a
crab angle), lane hardover and halt, sensor faults, CCDL babble,
engine start, hot and hung starts, blow-out and relight, engine failures, rotor governing,
autorotation entry, the automatic autorotative landing, a tail rotor drive failure in cruise, in
the hover, in the climb-out and on a mission, master warning and caution, maintenance mode, IBIT, complete missions between
airports (calm, wind, go-around, engine failure, pilot override, bad uploads), flights among
obstacles (the example scenarios, a route flown into a wall, the landing check) and the fault log
across a power cycle, and every drive-train, oil and fuel failure from the sensor to the crew alert:
fuel starvation, pumps and filter, low fuel and endurance, a fuel leak, engine and gearbox oil
loss, chip lights, a freewheel overspeed and vibration, with no false alerts in normal flight;
and every electrical failure: a generator, a short on each bus, the battery alone to the end of
its charge, power interrupts with the restart of a lane in flight, and both DC buses lost.

Airborne code (kernel, port, HAL, flight software) builds with `-Wall -Wextra -Wpedantic
-Wshadow -Wconversion -Wdouble-promotion -Wstrict-prototypes -Wmissing-prototypes -Wcast-qual
-Wundef -Wformat=2 -Werror`. It uses no dynamic memory and no recursion.
