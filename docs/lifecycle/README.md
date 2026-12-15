# Software lifecycle documentation (exercise)

> **Disclaimer.** This folder is a documentation exercise on a hobby/portfolio
> firmware. It is lifecycle documentation *structured after* IEC 62304
> (medical device software lifecycle) and ISO 14971 (risk management for
> medical devices). It is not a medical device, it is not intended for any
> clinical or production use, and no person or body has reviewed it against
> either standard; nothing here says that the requirements of either
> standard are satisfied. The firmware has only been run in simulation
> (Zephyr `native_sim`); the NUCLEO-G474RE image is built in CI but has
> never run on hardware. The "surgical-robot joint actuator" is an imagined
> context, chosen so that the risk analysis has a concrete setting. No text
> of either standard is reproduced here: clause numbers are given for
> orientation only, and all wording is the author's own.

## Why this exists

Medical-robotics software teams work inside a documented lifecycle: a plan,
a safety class, requirements with IDs, an architecture that shows where
risk controls live, a risk file, a SOUP list, trace from requirement to test
result, and a release record. This package shows what that looks like when
applied to a real code base that already has tests: the requirements are
derived from the behaviour the firmware has today, every risk control points
at the code that implements it, and every verification claim points at a
test that exists and passed in a recorded run.

## Documents

| # | Document | Content | Rough clause map |
|---|---|---|---|
| 1 | [01_development_plan.md](01_development_plan.md) | Lifecycle model, deliverables, configuration management, problem resolution, tools | IEC 62304 5.1, 8, 9 |
| 2 | [02_safety_classification.md](02_safety_classification.md) | Assumed use, software safety class and rationale | IEC 62304 4.3 |
| 3 | [03_requirements.md](03_requirements.md) | Software requirements with IDs (table generated from YAML) | IEC 62304 5.2 |
| 4 | [04_architecture.md](04_architecture.md) | Software items and units, interfaces, segregation | IEC 62304 5.3, 5.4 |
| 5 | [05_risk_management.md](05_risk_management.md) | Hazards, hazardous situations, harms, scales, controls, residual risk | ISO 14971 5 to 8; IEC 62304 7 |
| 6 | [06_soup.md](06_soup.md) | SOUP: versions, purpose, known anomalies with sources, risk | IEC 62304 5.3.3, 5.3.4, 7.1.3, 8.1.2 |
| 7 | [07_traceability.md](07_traceability.md) | Requirement -> item -> risk control -> test -> result (generated) | IEC 62304 5.1.1, 7.3.3 |
| 8 | [08_anomalies.md](08_anomalies.md) | Problem reports and known anomalies | IEC 62304 5.8.2, 5.8.3, 9 |
| 9 | [09_release_checklist.md](09_release_checklist.md) | Release checklist for a tagged build | IEC 62304 5.8 |

Data and tools:

| Path | Content |
|---|---|
| [trace/requirements.yaml](trace/requirements.yaml) | Requirements, with their items, tests and evidence files |
| [trace/architecture.yaml](trace/architecture.yaml) | Software system, items, units, SOUP items |
| [trace/risk.yaml](trace/risk.yaml) | Severity / probability scales, risk matrix, risk controls, hazards |
| [../../tools/lifecycle/trace.py](../../tools/lifecycle/trace.py) | Checks every reference and generates the tables and the trace report |
| [../../tests/lifecycle/test_trace.py](../../tests/lifecycle/test_trace.py) | pytest: the generator must fail on dangling references |
| [../../results/lifecycle/](../../results/lifecycle/) | The twister run and pytest log the trace points at, and the generated summary numbers |

## Keeping it in sync

```bash
# after a twister run:
west twister -T app -T tests -p native_sim -p nucleo_g474re -O build/twister-out
python3 tools/lifecycle/trace.py --extract-twister build/twister-out/twister.json --commit <sha>
python3 -m pytest tests/dbc -v -p no:cacheprovider > results/lifecycle/dbc_pytest_output.txt
python3 tools/lifecycle/trace.py --write      # regenerate tables and report
python3 -m pytest tests/lifecycle -v          # dangling-reference tests
```

CI runs `trace.py --check` (fails if a generated file is stale), checks the
links again against the twister run of that CI job, and runs the pytest
suite.
