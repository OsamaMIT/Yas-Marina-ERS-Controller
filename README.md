# Yas Marina F1 ERS Preview Deployment Controller

A modular MATLAB implementation of a distance-domain, repeatable-lap ERS
deployment controller. FastF1 telemetry defines Yas Marina's reference speed,
throttle and braking zones. A nonlinear plant, cyclic energy constraint and
discrete adjoint then optimize a hypothetical 2026-style deployment schedule.

This is an educational engineering model, not an estimate of any team's real
control software, energy state or power-unit calibration.

## What you need

- MATLAB Online or desktop MATLAB
- Optimization Toolbox (`quadprog`)
- Python 3.10+ for the one-time FastF1 export
- The Python package in `requirements.txt`

An institutional MATLAB license with Optimization Toolbox is sufficient. The
heavy work runs in MATLAB; Python is only the data-ingestion bridge.

## First run

From the project folder in a Python terminal:

```bash
python -m pip install -r requirements.txt
python tools/export_fastf1_yas_marina.py
```

Upload or sync the complete folder, including the generated CSV, to MATLAB
Drive. In MATLAB Online, make this folder the Current Folder and run:

```matlab
run_yas_marina
```

The default is the fastest lap from 2025 Abu Dhabi qualifying. Select a driver
with `--driver VER`, or change year/session/file settings in
`+config/yasMarina.m`. The exporter and loader intentionally fail clearly if
real telemetry is missing; they never substitute a synthetic lap.

## Architecture

| Module | Responsibility |
|---|---|
| `+config` | One place for telemetry, vehicle, ERS, controller and solver settings |
| `+trackmodel` | CSV validation, periodic resampling, corner/brake zones and harvest opportunities |
| `+plant` | Nonlinear 1 m vehicle/energy update, lap simulation and local Jacobians |
| `+rules` | Replaceable speed-dependent deployment-power envelope |
| `+strategy` | Fixed/greedy targets, QP feasibility projection and adjoint optimization |
| `+sensitivity` | Whole-lap reverse adjoint and independent gradient checks |
| `+analysis` | Fair strategy table and engineering plots |
| `+validation` | Toolbox checks, self-tests and final acceptance checks |
| `+util` | Sparse interpolation, differences and clipping helpers |

The entry script leaves a `results` structure in the MATLAB workspace. It
contains every trajectory, the commands, comparison table, gradient-check
table, configuration and processed track.

## Key design decisions

1. **FastF1 defines zones, not the answer.** Treating the recorded speed as a
   hard full-lap trajectory would suppress the time benefit of added electric
   power. The loader uses telemetry around braking and low-throttle regions;
   the plant determines acceleration elsewhere.
2. **Periodic spatial origin.** The lap is rotated to its slowest apex. Initial
   and final speed match, and command power is fixed to zero at that boundary,
   which makes the cyclic state physically interpretable.
3. **1 m plant and 5 m command grid.** The 5 m block is adequate spatial
   resolution, while ramp limits are expressed in W/s. Since `dt = ds/v`, the
   same hardware transient limit is respected at every speed.
4. **Cyclic energy is the fair race-lap constraint.** `Greedy depleting` is
   retained only as a non-repeatable upper-bound comparison. `Greedy cyclic`,
   fixed derating and adjoint optimized all target the same terminal energy.
5. **Adjoint plus sequential QP.** Local three-state Jacobians are evaluated
   along one forward trajectory. One reverse sweep produces the lap-wide ROI
   map; sparse QPs enforce energy, legal power, physical capacity and slew.
6. **Harvest opportunities are fixed per planning pass.** They are derived
   from unpowered mechanical braking work and gated by the recorded FastF1
   brake channel. This avoids claiming the public telemetry contains actual
   ERS recovery data.

## Reading the output

`CyclicValid` is the first filter when comparing strategies. A faster row that
ends below the starting energy is not a sustainable race-lap strategy. The ROI
plot is marginal lap-time value in seconds per MJ; larger positive values mean
electrical energy is more valuable at that distance.

Hard constraints make the plant piecewise differentiable. The gradient check
therefore selects up to three knots away from braking, clipping and saturation.
If no such knot exists it skips the check rather than reporting a misleading
failure at an active-set switch.

## Model limitations

- FastF1 public car data are sampled comparatively coarsely and do not expose
  battery state, MGU-K torque, tyre state or a team's control modes.
- The longitudinal model does not yet include elevation, wind, tyre load
  sensitivity, gear-dependent ICE maps, thermal derating or traffic.
- The 2025 reference telemetry and 2026-style power rule form a scenario; the
  simulated lap time should not be compared directly with the recorded lap.
- Before drawing conclusions, run plant-grid and command-grid convergence,
  perturb vehicle parameters, and compare multiple valid laps/drivers.

## Primary references

- [FastF1 session API](https://docs.fastf1.dev/api_reference/api_autogen/fastf1.get_session.html)
- [FastF1 fastest-lap telemetry example](https://docs.fastf1.dev/gen_modules/examples_gallery/telemetry/plot_speed_traces.html)
- [FastF1 telemetry channels](https://docs.fastf1.dev/api_reference/telemetry.html)
- [FIA 2026 Formula 1 Technical Regulations, Section C, Issue 20](https://www.fia.com/system/files/documents/fia_2026_f1_regulations_-_section_c_technical_-_iss_20_-_2026-08-05.pdf)
