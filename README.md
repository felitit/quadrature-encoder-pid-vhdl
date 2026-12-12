# Quadrature Encoder and PID Motor Control in VHDL

> VHDL-2008 design that decodes a quadrature encoder and controls the position, velocity and acceleration of a DC motor with three PID instances, verified in closed-loop simulation.

![Three PID loops running together: position, velocity, acceleration and motor command](docs/assets/t5_birlikte.png)

## Overview

The RTL runs from a single 50 MHz clock and updates the control loop at 10 kHz. Encoder A/B signals are synchronized, glitch filtered and x4 decoded into a position count. An estimator derives velocity and acceleration, and three instances of one generic PID entity track separate references. Arithmetic is signed Q16.16 with rounding and saturation.

The motor and encoder are behavioral VHDL models used by the testbenches. The design has been verified in simulation only; it has not been synthesized or run on hardware.

![Block diagram](docs/assets/blok_sema.png)

## Features

- x4 quadrature decoding (1024 PPR, 4096 counts per revolution) with a 2-FF synchronizer and glitch filter
- Position, velocity and acceleration estimation in rev, rev/s and rev/s²
- Generic PID with anti-windup, output saturation and a filtered derivative term
- `mode` selects which PID drives the motor (`00` off, `01` position, `10` velocity, `11` acceleration)
- `all_on` runs all three PIDs and drives the motor with the saturated sum of their outputs
- Self-checking testbenches for every block and for the closed loop

## Simulation results

| Scenario | Result |
| :--- | :--- |
| Position step, 1 rev | 0.1 % overshoot, 0.148 s settling time |
| Velocity step, 20 rev/s | 0.054 s settling time |
| Three PIDs on a trapezoidal velocity profile | 0.019 rev maximum position error |

## Tech Stack

- VHDL-2008 (`numeric_std`), simulated with NVC
- Bash and batch scripts for running the testbenches
- Python 3 and matplotlib for plots and the HTML viewer

## Getting Started

### Prerequisites

- [NVC](https://www.nickg.me.uk/nvc/) 1.23 or newer
- Bash (Git Bash on Windows) for `tools/sim.sh`
- Python 3 with matplotlib, only to regenerate the figures

### Running the tests

```bash
git clone https://github.com/felitit/quadrature-encoder-pid-vhdl.git
cd quadrature-encoder-pid-vhdl
bash tools/sim.sh top tb_top sim/top.f
```

The arguments are the output folder under `build/`, the testbench entity and the file list.

| File list | Testbench | Covers |
| :--- | :--- | :--- |
| `sim/arch.f` | `tb_pme_pkg` | Fixed-point helpers |
| `sim/encoder.f` | `tb_encoder` | Decoder and filter |
| `sim/estimator.f` | `tb_estimator` | Velocity and acceleration estimation |
| `sim/pid.f` | `tb_pid` | PID core |
| `sim/plant.f` | `tb_dc_motor` | Motor and encoder models |
| `sim/top.f` | `tb_top` | Closed loop, one PID at a time (T1-T4) |
| `sim/top_all.f` | `tb_top_all` | Closed loop, all three PIDs (T5-T7) |

On Windows, `run_tests.bat` runs all of them.

## Usage

Open `docs/simulasyon.html` in a browser to replay the closed-loop runs. It needs no server or network connection.

To regenerate the figures and the viewer:

```bash
PME_WAVE=1 bash tools/sim.sh encoder tb_encoder sim/encoder.f
bash tools/sim.sh top tb_top sim/top.f
bash tools/sim.sh top tb_top_all sim/top_all.f
python tools/plot_results.py
python tools/build_viewer.py
```

## Repository layout

```text
rtl/     synthesizable sources (package, encoder, estimator, pid, top)
tb/      testbenches and the motor/encoder models
sim/     compile order for each testbench
tools/   simulation, plotting and viewer scripts
docs/    specification, report, images and viewer
```

The [specification](docs/SPEC.md), the [project report](docs/report.docx), the viewer and the figure labels are in Turkish.

## Roadmap / Future Improvements

- [ ] Synthesis, timing analysis and testing on an FPGA board
- [ ] Testing with a real motor and retuning the gains
- [ ] Motor model is linear: add Coulomb friction, dead band and a PWM stage
- [ ] Known limitation: acceleration control has a steady-state error of about 3.6 %

## License

MIT. See [LICENSE](LICENSE).
