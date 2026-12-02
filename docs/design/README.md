# AZOS design notes

These notes explain how AZOS works, for engineers who are new to the project. They sit beside
the DO-178C life-cycle data in [../do178c/](../do178c/README.md): the requirements say **what**
the software must do, these notes explain **how** and **why**, with equations, diagrams and
the reasoning behind the numbers.

| Document | What it contains |
|---|---|
| [glossary.md](glossary.md) | Every term and abbreviation (helicopter, flight control, redundancy, engine, RTOS, DO-178C, simulator), and a data dictionary generated from the code: every ground-station signal, status field, structure field, constant and enumeration |
| [control-law-design.md](control-law-design.md) | The triplex architecture (partitions, schedule, CCDL, voting, monitoring, engagement), the three control laws and their gains, response types and mode logic, guidance, engine control (FADEC), health and crew alerting, and the simulator model |
| [obstacle-avoidance.md](obstacle-avoidance.md) | How the flight management plans a path round, over or through the obstacles of the MISSION map: the margin and inflated octagons, the visibility-graph A* search, the climb over, the landing point's final or steep approach, and the bounded work per frame |
| [os-timing.md](os-timing.md) | Execution time and frame deadline on the host: the two clocks (the thread's processor time for budgets, real time for the 50 ms frame deadline), how each is read on Windows and POSIX, the fault codes, the `fault os` timing injections and measured numbers |
| [heli-model.md](heli-model.md) | The ground station's 3D helicopter model and its glTF export (`assets/models/azos_heli.glb`): axes, units, every articulated node with its pivot, sign and driving signal |
| [parameters.md](parameters.md) | The parameter database (`params/`): why, its format, the generator and importer, and the generated tables of every constant with unit, range, source and review status |
| [fault-catalogue.md](fault-catalogue.md) | The fault catalogue database (`faults/`): what an entry says, the checks, and the generated tables of every fault code with severity, crew alert, maintenance message and detection |
| [google-tiles-budget.md](google-tiles-budget.md) | The monthly and daily caps on Google Photorealistic 3D Tiles requests, the usage file shared by the Unreal IG and the browser, and how clients write it |

**Where to start.** Read section 1 of [control-law-design.md](control-law-design.md) for the
picture, keep the [glossary](glossary.md) open beside it, and follow the `file:function`
references into the code.

**Keeping them current.** The data dictionary in the glossary is generated:

```
python3 tools/gen_glossary.py           # rewrite the generated tables
python3 tools/gen_glossary.py --check   # exit 1 if they are out of date
```

The rest is written by hand and was checked against the code on `develop` at commit 573c173.
When you change a control law, a mode, a limit or the model, update the matching section.

## To be added after merge

Other work is being added in parallel. These documents and sections will follow it:

- **To be added after merge: [noise-models.md](noise-models.md)**: sensor noise models and input
  filters.
- **To be added after merge: [../icd/avionics-buses.md](../icd/avionics-buses.md)**: the avionics
  bus interfaces (an interface control document, kept with the ground-station protocol in
  [../icd/](../icd/ground-station-protocol.md)).
- **To be added after merge: flight management and missions**: routes, missions and new autopilot
  modes (control-law-design.md sections 4.5 and 5).
- **To be added after merge: new RTOS features**: control-law-design.md section 2.
- **To be added after merge: real-world imagery and terrain**: effects on height above ground and
  ground contact (control-law-design.md sections 5.6 and 8.10).
- **To be added after merge: graphics and audio**: ground-station display and aural alerts
  (control-law-design.md section 7.6).

After each merge, run `python3 tools/gen_glossary.py` so that new constants, structures and
enumerations appear in the glossary, then add the new terms by hand.
