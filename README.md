# String of Pearls

Fault-tolerant drone swarm formation. Each drone is a pearl on a virtual string that slides
along the route. The string slows down for a slow pearl, votes off a misbehaving one, and
re-ties itself when one lands or goes offline.

## Revision experiments

The [full preprint](paper/paper.pdf) and [anonymous IROS draft](paper/iros.pdf) share the same follow-up results. [Validation notes](VALIDATION.md) describe the design and scope. See the [hardware study plan](paper/flight_validation.md) for proposed future work. No physical aircraft were flown.

- The phase in a new controller's packet is aligned to its timestamp. The original emulator results below, including the first noise sweep, use the old packet timing. Use the paired timing experiment for corrected travel times.
- The SITL default remains `jerk_aware`. The optional `alternating` controller adds a signed excursion test. The `trim` and `huber` alternatives use that test and replace path links with robust all-peer displacement feedback.
- The published baseline commit is `2fd2a73`. The follow-up adds 120 emulator timing missions, 72 emulator coupling missions and nine ArduCopter SITL missions in `results/revision/`. The original logs remain unchanged.

### Rebuild or rerun

On x86-64 Linux, `bash sitl/install_linux.sh` installs the official ArduCopter 4.7.3 simulator and checks both SHA-256 digests. A source build remains available via `sitl/build.sh`. For just the emulator and analysis, install `requirements.txt`. For the PDFs, install pdfLaTeX, latexmk, Poppler, IEEEtran, algorithms and algorithmicx. The conference uses the [PaperCept class](https://ras.papercept.net/conferences/support/files/ieeeconf.zip).

### Commands

    source .venv/bin/activate
    python sitl/verify_proxy.py
    python -m pytest -q
    python scripts/braking_pairs.py
    python scripts/report_revision.py
    bash paper/make_arxiv.sh
    python scripts/audit_paper.py

The build script compiles both manuscripts, extracts the generated `paper/arxiv.tar.gz` to a clean directory, recompiles it and checks the extracted PDF text against the full preprint. Use a fresh output directory to execute trials without touching the included data. Runners skip completed cells.

    python scripts/recheck.py timing 2 --output results/raw/repeat
    python scripts/recheck.py coupling 2 --output results/raw/repeat
    bash scripts/check_weave.sh results/raw/repeat/weave.jsonl

The report reads the tracked data under `results/revision/`. To analyse a new campaign independently, run the following from the repository root after completing all three designs. It writes figures and LaTeX outputs to a separate directory.

    mkdir -p results/raw/paper/figures
    PYTHONPATH=scripts python -c 'from pathlib import Path; import report_revision as r; r.DATA=Path("results/raw/repeat"); r.OUT=Path("results/raw/paper"); r.main()'


## Original results

Five drones, 1 km, 1350 simulated missions in total:

| Noise level | Success |
|---|---|
| 0 to 1 (nominal) | 100 % (300/300 in the main study, closest approach 3.0 m) |
| 2 | 93 % |
| 3 | 71 % |
| 4 | 0 %: healthy drones get voted off |

Swarms of 7 and 10 drones, and line and vee shapes, succeeded in all 50 runs each at nominal noise.

### Real airframes, speeds and link lengths

`pearls/airframes.py` models the EFT E610P (24 kg sprayer), ZMR250 (0.55 kg racer), Tarot 650 Sport
(2.7 kg) and OMD Shadow (35 kg lifter): lean limit, autopilot acceleration limit, tilt lag, top
speed, size. Every controller limit is derived from them. Each airframe flies all 15 scenarios at
2, 5 and 10 m/s with 5, 10 and 20 m links (2700 runs, `results/fleet.jsonl`). A collision is an
edge-to-edge gap under 1 m. Short links on large drones cannot absorb a hard-braking neighbour at
speed, so the string is capped at the link's *headway speed* (paper, Eq. 9 and Table IV).

```bash
python scripts/study.py results/fleet.jsonl fleet 5           # main grid
python scripts/study.py results/fleet_cv.jsonl fleet_cv 1     # ablation: old barrier, no cap
python scripts/report_fleet.py
```

```python
from pearls.sim import run; from pearls.metrics import evaluate
evaluate(run("slow", frame="tarot650", speed=10.0, spacing=5.0))
```

### On real ArduPilot (SITL)

381 missions on ArduCopter 4.7.3 SITL, one autopilot per drone, 1 km, noise level 1
(`results/sitl.jsonl`). Each cell is missions succeeded / flown and the closest approach of any two
airborne drones. "Matched" (the default here) gives SITL the emulator's drag and limits; "stock" is
SITL's default quad.

| Scenario | original | guarded | revised | original, stock quad | revised, stock quad | revised, 15 drones |
|---|---|---|---|---|---|---|
| nominal | 4/4, 9.3 m | 4/4, 9.7 m | 8/8, 10.0 m | 2/2, 9.2 m | 2/2, 10.1 m | 3/3, 9.7 m |
| curved | 4/4, 9.8 m | 4/4, 9.9 m | 8/8, 10.1 m | 1/2, 5.8 m | 2/2, 10.5 m | 3/3, 10.2 m |
| slow | 4/4, 3.8 m | 4/4, 7.1 m | 8/8, 9.1 m | 2/2, 3.6 m | 2/2, 9.2 m | 3/3, 9.0 m |
| slow_temporary | 3/4, 4.3 m | 3/4, 0.7 m | 7/8, 6.1 m | 2/2, 4.8 m | 2/2, 8.7 m | 3/3, 8.8 m |
| stalled | 0/4, 1.0 m | 3/4, 1.9 m | 8/8, 5.1 m | 2/2, 2.8 m | 2/2, 5.1 m | 3/3, 5.2 m |
| drift | 4/4, 7.7 m | 4/4, 9.1 m | 8/8, 9.8 m | 2/2, 6.2 m | 2/2, 10.4 m | 3/3, 9.9 m |
| erratic | 0/4, 8.6 m | 0/4, 9.0 m | 0/8, 8.8 m | 1/2, 4.5 m | 0/2, 10.1 m | 0/3, 9.5 m |
| spoofed | 4/4, 9.8 m | 4/4, 10.0 m | 8/8, 9.8 m | 0/2, 9.7 m | 2/2, 10.2 m | 3/3, 6.3 m |
| offline | 4/4, 9.8 m | 4/4, 9.8 m | 8/8, 9.0 m | 2/2, 9.8 m | 2/2, 10.4 m | 3/3, 9.5 m |
| landing | 4/4, 3.6 m | 0/4, 0.0 m | 8/8, 6.1 m | 1/2, 0.8 m | 2/2, 5.0 m | 3/3, 6.3 m |
| crash | 4/4, 9.7 m | 4/4, 9.5 m | 8/8, 9.9 m | 2/2, 9.5 m | 2/2, 9.8 m | 3/3, 10.1 m |
| front_lost | 4/4, 9.9 m | 4/4, 9.8 m | 8/8, 10.0 m | 2/2, 10.2 m | 2/2, 10.6 m | 3/3, 10.3 m |
| outage | 4/4, 8.1 m | 4/4, 6.4 m | 8/8, 5.1 m | 2/2, 8.0 m | 2/2, 5.0 m | 3/3, 3.1 m |
| two_lost | 4/4, 4.7 m | 4/4, 5.8 m | 8/8, 7.3 m | 2/2, 4.0 m | 2/2, 7.4 m | 3/3, 6.8 m |
| cascade | 1/4, 0.3 m | 2/4, 1.4 m | 8/8, 6.6 m | 1/2, 0.5 m | 2/2, 5.7 m | 3/3, 6.6 m |
| **All** | 48/60, 0.3 m | 48/60, 0.0 m | 111/120, 5.1 m | 24/30, 0.5 m | 28/30, 5.0 m | 42/45, 3.1 m |

- **Original** is `--controller base`, **guarded** adds the airframe study's hard-braking barrier, and
  **revised** (`jerk_aware`, the default on SITL) also plans with ArduPilot's jerk limit.
- On the emulator all three pass every run (`results/sitl_emulator.jsonl`, 405 of 405, 45 with 15 drones).

What differs on ArduPilot:

- **Near-collisions when a pearl stops or lands** (original 6 of 60, guarded 8 of 60). ArduPilot limits
  jerk (`PSC_NE_JERK`, 5 m/s^3 by default) and the emulator does not, so a follower brakes late,
  overshoots and backs into the pearl behind. The revised controller had none in 195 missions.
- **The reshaped commands do the work, not the lower speed.** In the 12 landing / stalled / cascade
  missions each, near-collisions were: guarded 7, only slower 6, only the commands 0, both 0,
  guarded with `PSC_NE_JERK 20` 0. The lower speed cap makes a nominal mission about 36 % longer than guarded.
- **`erratic` still fails.** The drone weaves about 7.5 m to each side but is not voted off, and the
  scoring expects it to be. It came near no one, but the detector misses this fault.
- **Votes against healthy drones** happen with an unusually large GNSS bias (about 2 m), and with the
  original controller on the stock quad, which is near its lean limit at 8 m/s into the wind.

```bash
bash sitl/build.sh                                   # clones and builds ArduCopter 4.7.3 (Linux)
python -m pearls.sitl --scenario offline             # one mission, faster than real time (--speedup)
python -m pearls.sitl --scenario all --seeds 4 --out results/sitl.jsonl
python -m pearls.sitl -n 15 --scenario landing --speedup 3
python -m pearls.sitl --scenario landing --controller guarded --limits matched_jerk20
python scripts/sitl_emulator.py                      # the same scenarios on the emulator (resumable)
python scripts/report_sitl.py                        # tables, figure and numbers for the paper
bash sitl/mavproxy_demo.sh 3 300                     # real time, through MAVProxy
```

Re-fly a mission whose `skew_p99` (spread of the autopilots' clocks) or `lag_p99` (how far the control
loop is behind them) is over 0.1 s: the computer was too busy or `--speedup` too high. On 4 cores,
four fleets of 5 at 6x or two fleets of 15 at 3x were fine.

## Install

```bash
python3 -m venv .venv && source .venv/bin/activate && pip install -r requirements.txt
```

## Use

| What | Command |
|---|---|
| One-click GUI (pick a scenario, replay it) | `bash run.sh`, then open http://127.0.0.1:7352 |
| Every scenario once, in the terminal | `python scripts/quick.py [noise] [seed] [variant]` |
| Real-time run, one process per drone over UDP | `python -m pearls.live demo --scenario offline --length 300` |
| Emulated autopilots only | `python -m pearls.live serve -n 5` |
| Watch drone 1 in MAVProxy (while `serve` or `demo` runs) | `mavproxy.py --master=udpout:127.0.0.1:7360` |
| Tests | `python -m pytest` |

Scenarios: `nominal curved slow slow_temporary stalled drift erratic spoofed offline landing
crash front_lost outage two_lost cascade`. Add your own in `pearls/scenarios.py`.

Noise level 1 is nominal (0.5 m GNSS bias, 3 m/s wind with gusts, 10 % packet loss, about 70 ms
delay). 0 turns all noise off; the study goes up to 4.

## Reproduce the original emulator tables

```bash
python scripts/study.py results/runs.jsonl main 20                          # resumable
python scripts/study.py results/runs.jsonl noise,ablation,size,shape 10
python scripts/report.py && python scripts/report_fleet.py && bash paper/make_arxiv.sh
```

`results/runs.jsonl` contains the legacy study. Its scripts explicitly use the old timestamp convention for reproducibility. The separate follow-up uses both conventions.

## Layout

- `pearls/airframes.py`: airframe profiles and the controller limits derived from them
- `pearls/agent.py`: the algorithm, one `Agent` per drone, with all gains in `Params`
- `pearls/vehicle.py`: quadrotor and autopilot emulator, noise model
- `pearls/sim.py`: deterministic lockstep simulator; `pearls/live.py`: real-time UDP
- `pearls/scenarios.py`, `pearls/metrics.py`: faults and scoring

## Using a real autopilot

`python -m pearls.live pearl --id 0 -n 5 --master <endpoint> --epoch <unix time>` runs one
drone's controller against a MAVLink endpoint. Give all drones the same `--epoch`. The peer link
is localhost-only, positions are relative to `LAT0/LON0` in `pearls/vehicle.py`, and there is no
ranging sensor, so spoofing is not detected. This runner
has flown a nominal 300 m mission on SITL through MAVProxy, never on hardware.
