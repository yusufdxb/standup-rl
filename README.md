# Standup

A 101 g robot with two hobby servos that gets back on its feet when you knock it over. The policy is trained in simulation and runs entirely on an ESP32-C3 microcontroller.

After an idea by [pathofseb](https://github.com/pathofseb/standup). I designed, printed, soldered, trained and programmed my own version.

<a href="https://youtube.com/shorts/btpTydog7Jg"><img src="docs/media/hardware_demo_thumb.jpg" alt="The robot lying on its side after a push, and standing a moment later."></a>
<sub>The real robot, tipped over by hand. <a href="https://youtube.com/shorts/btpTydog7Jg">28-second video</a></sub>

| Knocked over by hand | Stood up again | Median time |
|---|---|---|
| 50 falls in random directions | **49** | 2.3 s |
| 15 falls in one 300 s session, armed once | **15** | 1.7 s |

One robot, one table, USB-C power, 10 December 2026. Standing means tilted less than 15 degrees and still for 1 s. 39 of the 49 stood on the first attempt, 10 on the second; the 50th was cut off by a power reset.

## What I built

- **The body:** four printed parts, two MG90S-class servos, a motion sensor and a hand-soldered board.
- **The policy:** a small network trained with PPO on MuJoCo Warp, with randomized servo strength, delay, friction and cable force. It sees only the motion sensor; the servos report no position.
- **The firmware:** the network in 8-bit integers at 50 Hz. A whole control step takes 3.5 ms of the 20 ms available.
- **The supervisor:** detects a fall, starts the policy, recognizes standing and stops on faults.
- **The record:** raw trial logs, figures that rebuild from them, and a digital twin that replays them.

## How it works

<picture><source media="(prefers-color-scheme: dark)" srcset="docs/figures/flow-dark.svg"><img src="docs/figures/flow-light.svg" alt="Training in MuJoCo gives an 8-bit policy for the ESP32-C3. It reads the motion sensor and moves two servos. A supervisor detects falls and stops on faults."></picture>

No computer or network is in the control loop.

## Run it

Check the files, then let the deployed policy stand up in simulation, on the CPU:

```bash
git clone https://github.com/yusufdxb/standup-rl.git && cd standup-rl
python3 tools/verify_artifacts.py
uv venv --python 3.12 .venv-sim
uv pip install --python .venv-sim/bin/python torch==2.15.0 \
    --index-url https://download.pytorch.org/whl/cpu
uv pip install --python .venv-sim/bin/python -r env/requirements-sim.txt
.venv-sim/bin/python -I src/evaluate.py --root "$PWD" \
    --ckpt export/ft4_s0/actor_only.pt --episodes 10 \
    --sets nominal,on_side,upside_down --workers 3 --out eval/quickstart
```

To build one: [parts and assembly](docs/BUILD.md), [wiring](docs/ELECTRONICS.md), [firmware](docs/FIRMWARE.md). **Keep fingers clear of the arm while it is armed; only unplugging the cable stops it independently of the software** ([safety](docs/QUICKSTART.md#safety)).

## Evidence

[Every trial, with failures and limitations](docs/RESULTS.md) · [Campaign report](docs/CAMPAIGN_RESULTS.md) · [Simulation and its gaps to the robot](docs/SIMULATION.md) · [Comparison with a scripted controller](docs/BASELINE_COMPARISON.md) · [All documents](docs/README.md)

Software MIT, hardware CERN-OHL-P-2.0, data and media CC BY 4.0 ([details](LICENSING.md)). [Citation](CITATION.cff)
