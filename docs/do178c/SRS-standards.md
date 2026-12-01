# Software Requirements Standards

| Document | Revision | Status |
|---|---|---|
| AZOS-SRSTD | Draft A | Demonstration project. Not reviewed by a certification authority. |

This standard applies to the high-level requirements in [SRS-HLR.md](SRS-HLR.md) and to the
text of the low-level requirements written with `@llr` in the source (the placement of LLRs in
the source is in [SDS-standards.md](SDS-standards.md)).

## 1 Identifiers

| Kind | Format | Example |
|---|---|---|
| High-level requirement | `HLR-<AREA>-<NNN>` | `HLR-FCS-040` |
| Low-level requirement | `LLR-<AREA>-<SUB>-<NNN>` | `LLR-FCS-GUI-015` |

- `AREA` is one of `AZOS` (kernel), `HAL`, `FCS` (flight control software); for LLRs also
  `PORT` (processor port). `SUB` names the module, for example `CFG`, `SCH`, `PRT` in the
  kernel, `SITL`, `HOST` for implementations, `VOT`, `NAV`, `GUI`, `ENG`, `BIT` in the FCS.
- `NNN` is three digits. Numbers are grouped by function with gaps for growth.
- An identifier is never reused, even after the requirement is deleted. A deleted HLR is listed
  as withdrawn in the SRS introduction.
- Each `SUB` code should name one module only (see SAS.md: `ENG` is currently used both for
  lane engagement in `fcs_p0_io.c` and for engine control in `fcs_engine.c`).

## 2 Form of a requirement

1. **"Shall".** Each requirement contains the word "shall" and states what the software shall
   do. Descriptive text that is not a requirement does not use "shall". Lists of conditions
   (for example the branches of a state machine) still use "shall" in each requirement.
2. **One behaviour.** A requirement states one behaviour, or one behaviour under a stated list
   of conditions. If a requirement needs "and also", it is split.
3. **Verifiable.** The behaviour can be shown by test, or where that is impossible by analysis
   or review; thresholds, times and limits are given as numbers with units or as named
   constants that exist in the code (`VOT_OUTPUT_THRESHOLD (0.06)`).
4. **Unambiguous.** Terms are used consistently: "lane", "partition", "process", "minor frame",
   "engaged", "voted out", "valid", "fresh", "available" have the meanings of the SRS and the
   code.
5. **Units.** SI units; angles in degrees or radians, always stated (the code works in
   radians); engine values in percent and degrees Celsius; inceptor and servo positions
   normalised (-1..1, collective lever 0..1).
6. **No design in HLRs.** An HLR names inputs, outputs, modes and limits seen from outside its
   component. Gains, filter forms and data structures belong to LLRs.
7. **Robustness.** Each requirement that takes an input states the response to invalid input
   (NULL, out of range, not finite, stale) where the input can be invalid.

## 3 High-level requirement entries

Each HLR in SRS-HLR.md has exactly this layout, which `tools/trace.py` reads:

```markdown
### HLR-FCS-040 Flight envelope protections

- **Requirement:** The FCS shall ...
- **Rationale:** ...
- **Allocation:** P0
- **DAL:** A
```

- The heading is `### `, the ID, one space and a short title (no ID elsewhere in the heading).
- `Requirement` contains "shall"; `DAL` is one letter A to E. Missing either is an error of the
  trace check. A field may wrap onto lines indented by two spaces.
- The DAL is that of the component or partition the requirement is allocated to (FHA.md).

## 4 Trace tags

| Tag | Written in | Names |
|---|---|---|
| `@trace` | the Doxygen block holding the LLRs | the parent HLRs of every LLR of that block, comma-separated, on one line or wrapped |
| `@verifies` | a comment directly above a test function | the LLRs and HLRs the test verifies, separated by spaces, wrapping onto further comment lines if needed |

Every LLR has at least one parent HLR; every HLR has at least one LLR. A requirement that does
not follow from a parent (a derived requirement) must be identified and given to the safety
assessment. AZOS has no tag for derived requirements yet; classifying the existing LLRs is an
open item (SAS.md).

## 5 Checks

`python3 tools/trace.py --check` enforces sections 1, 3 and 4 mechanically: unknown or
malformed IDs, HLRs without LLRs, LLRs without `@trace`, duplicate LLR IDs with different text,
and `@verifies` tags naming unknown IDs are errors; an LLR without "shall" is a warning. The
other rules are checked by review (SVP.md).
