# Formation recovery validation

The original commit is 2fd2a73180b9d94044a0ee47454229f9bf1de018. The follow-up uses the flight code from revision/formation-validation. All results are simulations. The tests cover the detector, the corrected sender clock and the displacement feedback alternatives. No paper has been submitted.

## How to interpret the evidence

| Question | Evidence | Scope |
|---|---|---|
| Is changing membership proven stable? | Routh test for the prescribed phase and speed on a fixed straight path | No switching, string stability or collision-avoidance theorem |
| Did the timestamp error matter? | Four fresh pairs for each of 15 scenarios. Nominal route time changed from 129.0 to 141.3 s. Across all scenarios the paired mean difference was +9.73 s. | Both versions passed 60/60. This comparison cannot retrospectively correct the archived noise, size and shape sweeps. |
| Does lower speed account for the improvement? | Reanalysis of the original 12 matched stress cases. Command changes increased closest separation in 12/12 pairs, with a median gain of 4.63 m. Slowing alone improved 7/12. | The command changes bundle multiple mechanisms. Cases were selected after observing failures. |
| Does the new detector work? | Three paired 1 km ArduCopter weaving missions per controller. The original detected 0/3 and the optional rule detected 3/3. | The nominal, curved and rejoining controls all passed with no false removals. One period and amplitude. Three positive trials allow a one-sided 95% detection lower bound of only 36.8% under independent identical trials. |
| Do path links beat robust couplings? | All three methods passed 24/24. Mean RMS error was 1.39 m for path, 1.37 m for W-MSR and 1.40 m for Huber. The path had no clear advantage. | Adapted algorithms share fault detection, braking and membership logic. These are component comparisons. |
| What remains for field validation? | [Physical study plan](paper/flight_validation.md) | No physical tests, independent telemetry measurements or hardware safety claims. |

## Reproduction details

- [Timing data](results/revision/timing.jsonl) use 91000 + 100 times the scenario index + repetition. The script preserves the order in pearls/scenarios.py and uses repetitions 0 through 3.
- [Coupling data](results/revision/coupling.jsonl) use 101000 + 100 times the index + repetition for nominal, slow, erratic, spoofed, offline and outage. Each comparator shares the same seed in its block.
- [New SITL data](results/revision/weave.jsonl) use the matched model, five vehicles, 3x requested speed, seeds 130 through 132 for weaving and 133 for nominal, curved and returning. The SITL random generator also receives the scenario index. Each vehicle has its own simulator process. Process scheduling introduces run-to-run variation.
- The original JSONL files preserve the original scores, including any non-standard NaN sentinel. New result files encode missing values as null. Scoring uses 10 Hz samples. The 2 m centre threshold and 1 m envelope threshold belong to different studies.
- The analysis checks for missing pairs, duplicates and inconsistent mission scores. Bootstrap draws resample complete pairs within scenario. The paired 95% intervals address seed variability conditional on the chosen scenarios.
- Software used here includes Linux x86-64, Python 3.12.14, NumPy 2.3.5, Matplotlib 3.10.8, pymavlink 2.4.50, MAVProxy 1.8.75 and ArduCopter 4.7.3 (d9c5097c). The [installer](sitl/install_linux.sh) pins both hashes and the [telemetry check](sitl/verify_proxy.py) reads a disarmed SITL heartbeat through MAVProxy. The experimental harness connects directly over TCP.
- All 69 tests outside SITL passed. The three-vehicle SITL smoke test completed its mission but exceeded the strict clock-skew check at 8x. It passed at 3x with the unchanged 0.2 s limit. The original 381 SITL missions were audited from saved data. They were not flown again.

## Submission scope

The long draft retains the historical airframe and noise sections. The shorter draft uses the PaperCept conference template and omits identifying text. Its working limit is eight US Letter pages including references under the [IROS 2026 call](https://2026.ieee-iros.org/contribute/call-for-papers). Verify the [IROS 2027 instructions](https://2027.ieee-iros.org/) when available. The arXiv metadata retains the original author name and leaves the licence choice open. The archive includes the preprint sources and figures only. The project package includes the follow-up code and raw mission summaries.
