# Software Configuration Management Plan (SCMP)

| Document | Revision | Status |
|---|---|---|
| AZOS-SCMP | Draft A | Demonstration project. Not reviewed by a certification authority. |

## 1 Scope

Everything needed to build, verify and certify the software is a configuration item: source
code, build files, tests, tools written for the project, and these documents. The list is in
[SCI.md](SCI.md).

## 2 Configuration identification

- The repository is one git repository hosted on GitHub. Every file is identified by its path
  and by the git commit that contains it; a commit hash identifies a complete configuration.
- The software version is defined in code: `AZOS_VERSION` in `kernel/include/azos/azos.h` and
  `FCS_VERSION` in `apps/fcs/include/fcs_types.h`. The maintenance `params` command reports
  both, together with the CRC of the AZOS configuration tables.
- A released baseline is an annotated git tag (`vMAJOR.MINOR.PATCH`) on `main`, whose message
  names the SCI revision. No release tag exists yet.
- Generated files that are kept under CM (`docs/do178c/SDD-LLR.md`,
  `docs/do178c/trace-matrix.md`) are regenerated and committed with the change that affects
  them. Build output (`build/`), coverage data and the Doxygen output (`docs/doxygen/`) are not
  kept under CM; they can be rebuilt from a commit (see `.gitignore`).

## 3 Baselines and branches

| Branch | Purpose |
|---|---|
| `main` | released baselines only |
| `develop` | integration branch; every merge must meet the SDP transition criteria |
| `feature/<name>`, `docs/<name>` | one change each, merged to `develop` with a merge commit that names it |

History on `main` and `develop` is never rewritten (no force push). A baseline is never
changed; a correction is a new commit and, for a release, a new tag.

## 4 Change control

1. A change starts from a problem report or a planned feature (a GitHub issue).
2. It is made on its own branch, with requirements, design (LLR), code and tests changed
   together.
3. A pull request to `develop` runs CI (build, `make test` and the trace check on Windows and on
   Ubuntu). The author also regenerates the SDD and trace matrix.
4. The change is reviewed (see SVP.md for the checklists) and merged only when CI passes and
   review findings are closed.

## 5 Problem reporting

Problems found in any life cycle data are recorded as GitHub issues with: the affected items
and baseline (commit), a description, the safety effect if any, the decision (fix, defer or
reject, with the reason), and the commit that closes it. Open problems at a baseline are listed
in SAS.md.

## 6 Configuration status accounting

The state of every item is given by git: `git log` per file, the tags for baselines, and the
issue tracker for problem reports. SCI.md lists the items of the current baseline and how to
produce the full file list with content hashes (`git ls-files -s`).

## 7 Archive, retrieval and release

The GitHub repository is the master copy; every developer clone is a full copy of the history.
For a released baseline, a source archive (`git archive`) and the CI logs of the tagged commit
are kept with the release. Retrieval of any baseline is `git checkout <tag or commit>`.

## 8 Software life cycle environment control

Tool versions used for a baseline (compiler, make, Python, gcovr, Doxygen) are recorded in
SCI.md. CI runs on a self-hosted runner on the developer's PC (label `azos` in
`.github/workflows/ci.yml`), whose compilers are those in SCI.md; a real baseline would use a
controlled build machine or pinned images instead of a personal computer.

## 9 Data control categories

| Category | Items | Control |
|---|---|---|
| CC1 (full CM, problem reporting, release control) | source code, Makefile, SRS-HLR.md, tests, `tools/trace.py`, plans and standards | everything in sections 2 to 7 |
| CC2 (identification, protection, retrieval) | CI logs, review records, generated reports | kept with the baseline, not change-controlled |
