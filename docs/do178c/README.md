# AZOS DO-178C life cycle data

This folder holds the software life cycle data of AZOS, laid out the way a DO-178C project
lays it out. AZOS is a **demonstration project**: the documents are a working template, written
for this code base, but nothing here has been reviewed or accepted by a certification
authority, no tool has been qualified, and the structural coverage and independence objectives
are planned, not achieved. [SAS.md](SAS.md) gives the honest status.

## Document tree

| Document | DO-178C data item | What it contains |
|---|---|---|
| [FHA.md](FHA.md) | input from the system safety process (not a DO-178C item) | functions, failure conditions, classifications and the resulting DAL of each partition |
| [../safety/](../safety/README.md) | system safety assessment (not a DO-178C item) | the system as built: system FHA, fault trees, FMEA, common cause analysis, failure conditions against tests, an options note |
| [PSAC.md](PSAC.md) | 11.1 Plan for Software Aspects of Certification | system and software overview, levels, life cycle, tools, partitioning, open issues |
| [SDP.md](SDP.md) | 11.2 Software Development Plan | development processes, environment, transition criteria |
| [SVP.md](SVP.md) | 11.3 Software Verification Plan | reviews, analyses, tests, coverage, independence |
| [SCMP.md](SCMP.md) | 11.4 Software Configuration Management Plan | identification, baselines, change control, problem reports |
| [SQAP.md](SQAP.md) | 11.5 Software Quality Assurance Plan | process assurance and conformity review |
| [SRS-standards.md](SRS-standards.md) | 11.6 Software Requirements Standards | how HLRs and LLRs are written and identified |
| [SDS-standards.md](SDS-standards.md) | 11.7 Software Design Standards | Doxygen blocks, `@llr` and `@trace`, design rules |
| [SCS.md](SCS.md) | 11.8 Software Code Standards | C99 subset, warning set, rules and known deviations |
| [SRS-HLR.md](SRS-HLR.md) | 11.9 Software Requirements Data | the high-level requirements |
| [SDD-LLR.md](SDD-LLR.md) | 11.10 Design Description (low-level requirements) | **generated**: every LLR by source file |
| [SVCP.md](SVCP.md) | 11.13 Software Verification Cases and Procedures | how to run each verification activity and where results go |
| [trace-matrix.md](trace-matrix.md) | 11.21 Trace Data | **generated**: HLR to LLR to test |
| [SCI.md](SCI.md) | 11.16 Software Configuration Index (and 11.15 environment) | the configuration items and the build environment |
| [SAS.md](SAS.md) | 11.20 Software Accomplishment Summary | status against the plans, deviations, open problems |

The software architecture is described in the SRS system overview (section 1.3), in
`kernel/include/azos/azos.h` (kernel model) and in `apps/fcs/include/fcs_lane.h` and
`apps/fcs/src/fcs_lane.c` (partitions, schedule and ports of a lane). The Doxygen output
(`doxygen Doxyfile`, written to `docs/doxygen/`) renders the same source comments, with the
`@llr` and `@trace` tags shown as labelled paragraphs.

## Trace flow

```
 FHA.md                failure conditions -> DAL of each partition
   |
 SRS-HLR.md            ### HLR-FCS-040 Flight envelope protections     (what)
   |                      ^
   |                      | @trace HLR-FCS-040, ...                    (child names parent)
 source code           /** @llr LLR-FCS-GUI-015 The collective limit shall ...
 (kernel ports hal       *  @trace HLR-FCS-040, HLR-FCS-017 */          (how, one block
  apps)                 static void protections(...)                     per function)
   |                      ^
   |                      | @verifies LLR-FCS-UTL-001 ... HLR-FCS-040  (test names what it checks)
 tests/unit            /* @verifies ... */ static void t_util_limits(void)
 tests/scenarios       (closed-loop tests against the simulator in sim/)
   |
 tools/trace.py        --check   errors on broken links, reports untested LLRs
                       --sdd     writes SDD-LLR.md
                       --matrix  writes trace-matrix.md
```

Every link is written once, in the child: an LLR names its parent HLRs, a test names the
requirements it verifies. The tool builds the reverse direction (HLR to LLRs to tests) and the
two generated documents from those tags, so they cannot drift from the code.

## Keeping the data current

```
python3 tools/trace.py --check            # same as: make trace
python3 tools/trace.py --sdd --matrix     # regenerate SDD-LLR.md and trace-matrix.md
```

Run both before a merge to `develop`; commit the regenerated files with the change that caused
them. `--check` fails on: an LLR tracing to an HLR missing from the SRS, an HLR with no LLR,
an LLR with no `@trace`, the same LLR ID with two different texts, and an `@verifies` tag naming
an unknown ID. LLRs without a test are listed as warnings.
