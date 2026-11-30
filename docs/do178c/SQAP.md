# Software Quality Assurance Plan (SQAP)

| Document | Revision | Status |
|---|---|---|
| AZOS-SQAP | Draft A | Demonstration project. Not reviewed by a certification authority. No independent QA function exists. |

## 1 Purpose

Software quality assurance (SQA) gives confidence that the life cycle processes follow the
approved plans and standards, and that the delivered software matches its life cycle data.

## 2 Organisation and independence

DO-178C requires SQA to be performed with independence (by someone with the authority to ensure
corrective action and who is not responsible for the work being assessed). AZOS has one
developer, so **SQA independence is not achieved**. The activities below are written as they
would be performed by an independent SQA engineer; in this project they are self-assessments
and are recorded as such.

## 3 Activities

| Activity | When | How | Record |
|---|---|---|---|
| Plan review | before a baseline | check the plans exist, agree with each other and with DO-178C objectives for each DAL | SQA record |
| Process audit | sampled, at least once per merge to `main` | pick merged pull requests and check they met the SDP transition criteria: CI passed, trace check passed, LLR and test tags present, review done | SQA record with findings |
| Standards audit | sampled | check a sample of requirements, LLR blocks and code against SRS-standards, SDS-standards and SCS | SQA record |
| Transition criteria check | each merge to `develop` and `main` | the criteria table of SDP.md | pull request checklist |
| Problem report audit | before a baseline | every open problem report has a decision and a safety assessment | SQA record |
| Tool and environment audit | before a baseline | the tool versions in SCI.md match those used in CI and in the build | SQA record |
| Conformity review | before a release | the software and data in the release are complete and identified: the tag builds, tests pass, SCI.md lists what is in the tag, SAS.md states deviations | conformity review record |

## 4 Deviations and corrective action

A finding that a plan or standard was not followed is raised as a problem report (see SCMP.md)
and is either corrected, or accepted as a documented deviation with a reason and listed in
SAS.md.

## 5 Records

SQA records are short Markdown files kept with the baseline they assess (for example
`docs/do178c/records/sqa-<date>.md`). None exist yet.
