# 9. Release checklist

> **Disclaimer.** Documentation exercise on a hobby/portfolio firmware:
> lifecycle documentation structured after IEC 62304 / ISO 14971. The
> firmware is not a medical device and has only run in simulation (Zephyr
> native_sim). The surgical-robot joint actuator is an imagined context. No
> text of either standard is reproduced; clause numbers are for orientation.
> See [README.md](README.md).

Rough clause map: IEC 62304 5.8 (software release).

"Release" here means an annotated git tag on a commit, with the records
below committed. It does not mean a product release; nothing in this
repository is released for any use other than study.

## 9.1 Checklist

| # | Check | How | State at `lifecycle-docs` |
|---|---|---|---|
| 1 | Working tree clean, commit identified | `git status`, `git describe --always` | done for each commit on the branch |
| 2 | Twister passes on native_sim, NUCLEO builds | `west twister -T app -T tests -p native_sim -p nucleo_g474re` | yes, see [results/lifecycle/twister_summary.md](../../results/lifecycle/twister_summary.md) |
| 3 | DBC check passes | `python -m pytest tests/dbc` | yes, [results/lifecycle/dbc_pytest_output.txt](../../results/lifecycle/dbc_pytest_output.txt) |
| 4 | Trace has no dangling references and the generated files are current | `tools/lifecycle/trace.py --check` | yes (CI step) |
| 5 | Trace-tool tests pass | `python -m pytest tests/lifecycle` | yes, [results/lifecycle/lifecycle_pytest_output.txt](../../results/lifecycle/lifecycle_pytest_output.txt) |
| 6 | SIL metrics match the committed ones | CI step "Check results match the committed numbers" | runs in CI; no SIL change on this branch |
| 7 | Coverage report produced | `tools/coverage.sh` | CI artifact; [results/coverage/summary.md](../../results/coverage/summary.md) unchanged on this branch |
| 8 | Every requirement gap and partial coverage is listed | [07_traceability.md](07_traceability.md) "Gaps" | yes |
| 9 | Known residual anomalies listed and evaluated | [08_anomalies.md](08_anomalies.md) | yes |
| 10 | Residual risk reviewed | [05_risk_management.md](05_risk_management.md) 5.7, 5.8 | yes: **not acceptable for any real use** |
| 11 | SOUP versions recorded and anomaly sources read again | [06_soup.md](06_soup.md) | yes, read 2026-12-15 |
| 12 | Build is reproducible from the repository | `west.yml` pin, SDK version, `prj.conf` / overlays in git | yes for the source; the toolchain is not archived |
| 13 | Firmware images archived with the tag | CI artifact `motor-controller-firmware-results` (ELF, BIN) | CI artifacts expire; no permanent archive (gap) |
| 14 | Hardware verification | - | **not done** (PR-005) |
| 15 | Independent review of documents and code | - | **not done** (one-person project) |

## 9.2 Release record template

```
Tag:                 <name>, commit <sha>
Firmware sources:    lib/, app/ at <sha>; Zephyr <sha> (west.yml)
Toolchain:           Zephyr SDK <ver>, host GCC <ver>
Test record:         results/lifecycle/twister_cases.json (<n> passed, <n> not run)
Trace:               docs/lifecycle/07_traceability.md (<n> requirements, <n> without tests)
Open anomalies:      PR-... (see 08_anomalies.md)
Residual risk:       <statement>
Not done:            <list>
```
