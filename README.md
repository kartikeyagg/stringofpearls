# String of Pearls

Fault-tolerant drone swarm formation. Each drone is a pearl on a virtual string that slides
along the route. The string slows down for a slow pearl, votes off a misbehaving one, and
re-ties itself when one lands or goes offline.

**Paper:** [paper/paper.pdf](paper/paper.pdf)

> The vehicles are a quadrotor emulator speaking the ArduCopter GUIDED-mode MAVLink subset.
> **This has not been run on ArduPilot SITL or on hardware.**

## Results

Five drones, 1 km, 1350 simulated missions in total:

| Noise level | Success |
|---|---|
| 0 to 1 (nominal) | 100 % (300/300 in the main study, closest approach 3.0 m) |
| 2 | 93 % |
| 3 | 71 % |
| 4 | 0 %: healthy drones get voted off |

Swarms of 7 and 10 drones, and line and vee shapes, succeeded in all 50 runs each at nominal noise.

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
python scripts/report.py && (cd paper && latexmk -pdf paper.tex)
```

`results/runs.jsonl` already holds every run in the paper, so the last line alone rebuilds it.

## Layout

- `pearls/agent.py`: the algorithm, one `Agent` per drone, with all gains in `Params`
- `pearls/vehicle.py`: quadrotor and autopilot emulator, noise model
- `pearls/sim.py`: deterministic lockstep simulator; `pearls/live.py`: real-time UDP
- `pearls/scenarios.py`, `pearls/metrics.py`: faults and scoring

## Using a real autopilot (untested)

`python -m pearls.live pearl --id 0 -n 5 --master <endpoint> --epoch <unix time>` runs one
drone's controller against a MAVLink endpoint. Give all drones the same `--epoch`. The peer link
is localhost-only, positions are relative to `LAT0/LON0` in `pearls/vehicle.py`, and there is no
ranging sensor, so spoofing is not detected. Try it only in SITL first.
