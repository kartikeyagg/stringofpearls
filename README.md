# String of Pearls

Fault-tolerant drone swarm formation. Each drone is a pearl on a virtual string that slides
along the route. The string slows down for a slow pearl, votes off a misbehaving one, and
re-ties itself when one lands or goes offline.

**Paper:** [paper/paper.pdf](paper/paper.pdf)

> The paper's results come from a quadrotor emulator speaking the ArduCopter GUIDED-mode MAVLink
> subset. The swarm has since been flown on **ArduPilot SITL** (below), where it does worse. It has
> not been flown on hardware.

## Results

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

Five ArduCopter 4.7.3 SITL instances, 1 km, noise level 1, 150 missions (`results/sitl.jsonl`).
Each cell is missions succeeded / flown and the closest approach of any two airborne drones.

| Scenario | base controller, matched limits | guarded controller, matched limits | base controller, stock limits |
|---|---|---|---|
| nominal | 4/4, 9.4 m | 4/4, 9.2 m | 2/2, 9.3 m |
| curved | 4/4, 9.7 m | 4/4, 9.7 m | 2/2, 10.1 m |
| slow | 4/4, 3.7 m | 4/4, 7.1 m | 2/2, 3.5 m |
| slow_temporary | 3/4, 4.2 m | 3/4, 0.8 m | 2/2, 4.7 m |
| stalled | 3/4, 1.2 m | 4/4, 2.3 m | 2/2, 3.2 m |
| drift | 4/4, 7.8 m | 4/4, 9.2 m | 2/2, 6.2 m |
| erratic | 0/4, 8.4 m | 0/4, 8.7 m | 1/2, 4.2 m |
| spoofed | 4/4, 9.5 m | 4/4, 9.8 m | 0/2, 9.9 m |
| offline | 4/4, 9.8 m | 4/4, 9.8 m | 2/2, 9.8 m |
| landing | 4/4, 4.3 m | 0/4, 0.1 m | 1/2, 1.0 m |
| crash | 4/4, 9.4 m | 4/4, 9.4 m | 2/2, 9.8 m |
| front_lost | 4/4, 9.8 m | 4/4, 9.4 m | 2/2, 10.2 m |
| outage | 4/4, 8.3 m | 4/4, 6.6 m | 2/2, 8.0 m |
| two_lost | 4/4, 4.7 m | 4/4, 5.8 m | 2/2, 4.4 m |
| cascade | 1/4, 0.2 m | 3/4, 0.4 m | 0/2, 0.9 m |
| **All** | 51/60, 0.2 m | 50/60, 0.1 m | 24/30, 0.9 m |

"Matched" gives SITL the emulator's drag and speed / acceleration limits; "stock" is SITL's default
quad. "Guarded" adds the airframe study's hard-braking barrier. On the emulator both controllers
pass all 15 scenarios (8 seeds each, 240/240). What differs on ArduPilot:

- **Near-collisions when a pearl stops or lands.** The next pearl brakes and backs up into the one
  behind. ArduPilot limits jerk (`PSC_NE_JERK`, 5 m/s^3 by default) and the emulator does not. With
  `PSC_NE_JERK 20`, the 16 stalled / landing / cascade missions re-flown went from 7 to 14 successes.
- **`erratic`** mostly "fails" without danger: ArduPilot smooths the weave so much that the drone is
  not voted off, while the scoring expects it to be.
- **Stock quad:** at 8 m/s into a 3 m/s wind it already leans about 30 deg, its limit, so it can slide
  wide in turns. Fly slower or raise `ATC_ANGLE_MAX`.
- **Votes against healthy drones** happen with an unusually large GNSS bias (about 2 m).

```bash
bash sitl/build.sh                                   # clones and builds ArduCopter 4.7.3 (Linux)
python -m pearls.sitl --scenario offline             # one mission, 5x real time (--speedup)
python -m pearls.sitl --scenario all --seeds 4 --out results/sitl.jsonl
python -m pearls.sitl --scenario landing --controller guarded --limits matched_jerk20
python scripts/report_sitl.py
bash sitl/mavproxy_demo.sh 3 300                     # real time, through MAVProxy
```

Re-fly missions whose `skew_p99` (spread of the autopilots' clocks) is over 0.1 s: the computer
was too busy or `--speedup` too high. 20 of the 150 were re-flown for that reason.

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

## Reproduce the paper

```bash
python scripts/study.py results/runs.jsonl main 20                          # resumable
python scripts/study.py results/runs.jsonl noise,ablation,size,shape 10
python scripts/report.py && python scripts/report_fleet.py && bash paper/make_arxiv.sh
```

`results/runs.jsonl` already holds every run in the paper, so the last line alone rebuilds it.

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
