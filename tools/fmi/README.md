# FMI harnesses

Each model of this library gets one harness that compiles it with Rumoca
(`--target fmi3`) and runs it as an FMI 3 Co-Simulation FMU in the `world`
runtime (github.com/PSecLab/world), with physical acceptance checks on the
trace.

## Setup

`./setup.sh` at the library root ([SETUP.md](../../SETUP.md)) sets up everything
the harnesses use, pinned in this repository: Rumoca with the FMI 3 C profile
(`third_party/rumoca`, branch `rumoca-bitcode-v1`), the `world` runtime
(`third_party/world`, built under its `build/`), the Modelica Standard Library
4.0.0 (`third_party/msl`) and the Python of `build/venv`. `local.env` is only
for replacing one of them (`local.env.example`).

```
harnesses/<Model>/
  Makefile      MODEL := <Model> (+ WRAPPER / EXPECT_REFUSAL); include ../../harness.mk
  world.toml    world configuration (generated from the FMU interface)
  harness.c     the scenario: which inputs get which signals, what is printed
  checks.toml   physical acceptance checks over the trace
  Wrapper.mo    only for components that cannot stand alone (wired to sources/loads)
  out/          build products: model.fmu, bindings, harness binary, trace.csv
```

## Use

```sh
cd harnesses/Systems.Propulsion.Motors.FirstOrderSpeed
make run        # build FMU + bindings + harness, simulate, evaluate checks.toml
make view       # world's read-only trace observer
python3 tools/run_all.py [filter...]   # every harness; results/summary.md
python3 sweep.py sweep/                 # export every library model; sweep/status.jsonl
```

New harness: `../../build/venv/bin/python tools/new_harness.py <Model>`
(add `--wrapper Wrapper.mo --wrapper-model <Name>` or `--expect-refusal TEXT`).
It writes `world.toml` from the FMU and a starting `harness.c`/`checks.toml`.

## Shared pieces

| file | role |
|---|---|
| `harness.mk` | build rules every harness includes |
| `lib/fire_harness.{h,c}` | the driver: signals (constant/step/ramp/sine/pulse/function), time loop, zero-order-hold inputs, output sampling, finiteness |
| `lib/imu_motion.h` | the rigid-body motion shared by the IMU harnesses (level and at rest, then a constant roll rate) |
| `tools/make_fmu.py` | Rumoca `--target fmi3` for a FIRE model or wrapper, then `build_fmu.py` |
| `tools/build_fmu.py` | compiles a source FMU into `binaries/x86_64-linux/<id>.so` |
| `tools/fire_compile.py` | the one Rumoca command line for this library, model enumeration, machine settings |
| `tools/new_harness.py`, `fmu_vars.py` | harness scaffolding from the FMU's model description |
| `tools/check_trace.py` | evaluates `checks.toml` over `out/trace.csv`; a check with `known = "reason"` states a contract a known defect breaks (reported KNOWN, or FIXED once it passes, without failing the harness) |
| `tools/expect_refusal.py` | harness of a deliberately invalid model: export must be refused |
| `tools/run_all.py` | batch build/run/summary |
| `sweep.py` | export every library model with one Rumoca binary (status per model) |
| `lib/fmi3-headers` | the FMI 3 C headers (BSD-2, Modelica Association) |
| `vehicle/` | the generic vehicle harness (below) |

The pinned Rumoca (`RUMOCA`, default `third_party/rumoca/target/release/rumoca`)
is the compiler the harnesses use; rebuilding it at another commit re-exports
every FMU (each harness's FMU depends on it).

`harness.mk` also takes `LIBRARY_SOURCES` (compile against another
ModelicaCPSLibrary source root, e.g. a fire-compose staged copy),
`HARNESS_SOURCES`/`EXTRA_INCLUDES`/`HARNESS_DEPS` (several C sources) and
`FMU_DEPS`; `make_fmu.py --library-root` is the matching option. A scenario
may set `control` in `fh_scenario_t`: a callback at every communication point
that reads world outputs and writes world inputs (closed loop).

Inputs are applied as a zero-order hold at each communication point, as a
co-simulation master does. Array variables are addressed per element
(`m.R_wb[3]`, 1-based, row-major). A time event (`sample`) that falls on a
communication point acquires the inputs held over the step before it (the
left limit), and one at t = 0 the inputs' start values; the sampled-sensor
checks evaluate their truth accordingly.

A harness usually covers one model. `Systems.Sensing.IMU.FidelityComparison`
is the exception: its `Wrapper.mo` runs every IMU fidelity under one motion
and checks them against each other.

## Vehicle harness

`vehicle/` flies any fire-compose multirotor (QuadX, HexaX, OctoX,
CoaxialX8; propulsion P0..P3) as an FMI 3 Co-Simulation FMU in `world`, under
a generic closed-loop flight controller, through a scripted mission, with
checks on the truth record.

```sh
cd vehicle
make VEHICLE=configs/quad.toml run       # emit, export, build, fly, check
make VEHICLE=configs/hex_p2.toml all     # build only; also: view, clean
make VEHICLE=test-configs/octo.toml MISSION=my_mission.toml run
python3 ../tools/run_all.py --vehicles [CONFIG...]   # every config; results/vehicles/
```

`VEHICLE` is a fire-compose configuration, relative to `vehicle/` or to the
library root.

### Build path

`tools/vehicle.py prepare` (called by the Makefile):

1. `fire-compose emit CONFIG --profile vio` into
   `<library>/build/fmi-vehicle/<config>/`: `<Model>.mo` (extends
   `Exports.FMU.CopterInterface`), `<Model>.manifest.json` and the staged
   `sources/ModelicaCPSLibrary`. fire-compose only writes under `build/`, and
   files are only rewritten when their content changes, so the FMU is
   re-exported only when the composition or library changed.
2. Writes `vehicle/out/<config>/`, an ordinary harness directory whose
   generated `Makefile` sets `WRAPPER` to the emitted model,
   `LIBRARY_SOURCES` to the staged copy and the vehicle C sources, then includes
   `harness.mk`. From there everything is as for the other harnesses:
   `make_fmu.py` → `rumoca --target fmi3` → `build_fmu.py` → `out/model.fmu`;
   `wm_generate.py world.toml` → bindings; harness → `out/trace.csv` →
   `check_trace.py checks.toml`.

| generated in `out/<config>/` | |
|---|---|
| `world.toml` | inputs `pwm_1..pwm_N`; outputs accel, gyro, mag, gps, vel_ned, yaw_deg, baro_altitude_m; traces truth (`p_w`, `v_w`, `R_wb`, `omega_b`), `pwm`, `commands.normalizedCommand`, `rotorSpeed`, gear contact, chassis mass/CG/inertia |
| `vehicle_config.h` | `VEHICLE` (vehicle description), `MISSION`, sensor/PWM glue to the bindings |
| `checks.toml` | `checks.template.toml` filled for the vehicle and mission |
| `vehicle.json`, `mission.json` | the same description and timeline as data (`vehicle.py metrics`) |
| `out/controller.csv` | estimate, reference, thrust, tilt and rotor commands every 10 ms |

### Vehicle description (`src/vehicle.h`, from the manifest)

Rotor count and PWM channel count; mass, CG and inertia about the CG
(aggregate or assembled budgets, combined as
`Chassis.Functions.combineMassProperties` does); per rotor the hub position
relative to the CG, thrust direction `R_br e3`, drag reaction per newton
`R_br (0,0,-spinSign) kQ/kT`, spin sign, `actuatorIndex` channel, kT, kQ;
the steady-state speed → command map of the propulsion fidelity
(`command = c0 + c1 w + c2 w^2`: P0 `w/omegaMax`, P1 `w/(Kv V)`, P2 the
DC-equivalent `u V = R i + k w`, `k i = b w + kQ w^2`, P3 the same with
`k = 2 ke`, `R = 2 RPhase` and the diode drop); the speed at full command;
the hover speed and command (minimum-norm allocation of `m g`); the motor time
constant at hover (`tau`, `tauOmega`, or `J/(k^2/R + b + 2 kQ w)`); PWM
calibration; GNSS origin; sensor lever arms. The checks verify mass, CG and
inertia against the FMU's own `plant.chassis`.

### Flight controller (`src/controller.c`)

Firmware-in-the-loop: it reads only the FMU's sensor outputs, never `truth`.

- Estimator: complementary (Mahony) attitude filter, gyro integration with
  accelerometer tilt and magnetometer heading corrections (the field reference
  is learned at initialization from `yaw_deg`); position from GNSS (lat/lon
  back to local NED), height from the barometer, velocity from GNSS, all moved
  from the sensor mounts to the CG. It initializes once the specific force
  reads `g` (at rest), so a vehicle that starts in the air settles first.
- Reference: speed/acceleration-limited path to the phase target, smoothed by
  a critically damped second-order filter at the attitude bandwidth, so the
  velocity and acceleration feed-forward is continuous; yaw rate-limited.
- Cascade: position P → velocity PI (+ feed-forward) → thrust vector
  `m (a - g e3)` with a tilt limit → desired attitude (body z along the
  thrust, commanded heading) → SO(3) attitude error (Lee) P → body-rate PI →
  torque `J alpha + w x J w`.
- Allocation: pseudo-inverse `B' (B B')^-1` of the 4 x n effectiveness matrix
  (collective thrust, three torques per newton of rotor thrust), so any rotor
  count and layout works, coaxial included; yaw is scaled back first when a
  rotor would leave its thrust range. Thrust → speed `sqrt(T/kT)` → command
  map → PWM via `actuatorIndex` (rotors sharing a channel are averaged;
  unused channels stay at `pwm_min`).
- Gains are bandwidths: rate `0.5/tau_a` (damping ~0.7 against the actuator
  lag, limited to 4..20 1/s), attitude rate/2.5, velocity attitude/3,
  position velocity/3, vertical velocity `0.35/tau_a` with a critically damped
  integrator; mass and inertia make them forces and torques. Motors slower
  than 30 ms (voltage-driven P2/P3, `tau ~ 0.09..0.17 s`) get a per-rotor
  lead-lag `(tau s + 1)/(tau_a s + 1)` on the speed demand (lead ratio at most
  5), so the loops see `tau_a = 30 ms` and keep P0 bandwidths.
- Integrators (vertical velocity always; horizontal velocity and body rate
  once 0.3 m up) absorb the command-map error of P1..P3, supply droop and
  CG offsets.
- Landing: `land` phases descend at `land_speed`; touchdown (within 15 cm of
  home height, vertical speed < 0.1 m/s for 0.5 s) disarms.
- If a flying phase commands more than 1.3 m g for 2 s without leaving the
  ground,
  the harness reports `insufficient thrust` and ends the run (run_all:
  run-failed with that reason).

### Mission (`mission.toml`)

Phases of kind `idle` (disarmed), `fly` (to `target = [north, east, up]` m
relative to the arming point, `yaw_deg` relative to the arming heading) and
`land`, with reference limits and the controller period (`step_s`, the world
communication step). The default: 1 s on the ground, take off to 2 m, hover,
3 m north, yaw 90 deg, back, descend to 0.5 m, land, disarm (49 s).

### Checks (`checks.template.toml`)

Filled per vehicle and per mission phase that lists them (`checks = [...]`):
per vehicle, finiteness, tilt < 30 deg throughout, at rest at arming, and the
description's mass/CG/inertia against the FMU; `reach`: position, altitude
and heading at `reach_by_s` (default the phase end); `hold` (hover): altitude
and position error, levelness, no PWM channel saturated (command in
[0.02, 0.95]) and every rotor at its allocated hover speed `sqrt(T/kT)`;
`landed`: at rest, back at home height and position, every channel at zero
command, every leg in contact. Tolerances (`[tolerances]`, overridable in the
mission) may scale with the vehicle (`arm`, `mass`, ...); defaults: waypoint
0.10 + 0.2 arm m, altitude 0.10 m, hover 0.05 m, heading 3 deg.

`vehicle/test-configs/` holds harness-only vehicles: `octo.toml` (OctoX, P0,
permuted channels), `coaxial.toml` (CoaxialX8, P1) and `quad_p3_hover.toml`
(`configs/quad_p3.toml` with one pole pair and 0.25 mH, which can hover; see
below). Config file names must be unique across directories (the build
directories are named after them).

## Status (2026-11-04, Rumoca rumoca-bitcode-v1 708e9f32)

All 100 harnesses pass (4 of them are deliberately invalid chassis
configurations whose export must be refused).

`python3 sweep.py` exports 106 of the library's 129 models. Of the other 23:
- 13 are components that cannot stand alone (parameters without values,
  connectors left open); their harnesses go through a `Wrapper.mo`.
- 4 are the invalid chassis configurations above.
- 4 GNSS models (`Systems.Sensing.GNSS.ObservableSensor`,
  `Tests.GnssObservables`, `Tests.GnssEphemeris`, `Examples.GnssRange`) hit
  Rumoca gaps in the PVT solver function (`solvePvt`) or an external-function
  call (LAPACK) in a when-clause; no harness.
- `Tests.ImuDigitalErrors` exports and runs with Rumoca 465d8763 (after this
  sweep); no harness yet.
- `Tests.ThreePhaseAveraging` needs runtime events.

Sensor harnesses (sampled GNSS, range and multi-fidelity IMU models): every
IMU fidelity (`StatisticalSensor`, `ErrorSensor`, `DigitalSensor`,
`DeviceSensor`, `ElectromechanicalSensor`, `AcousticSensor`) is driven by the
motion of `lib/imu_motion.h` and checked for its sample grid, the stationary
and rolling readings against closed forms at the acquisition epoch, and its
residual statistics against the configured noise;
`Systems.Sensing.IMU.FidelityComparison` runs them side by side on one RNG
stream (ErrorSensor and AcousticSensor equal DeviceSensor exactly; the device
readout adds at most LSB/2 + analog lag to StatisticalSensor, measured 6.8
mm/s2 and 0.5 mrad/s; the MEMS physics of ElectromechanicalSensor adds 1.2
mm/s2 and a -0.07 % gyro scale error).

Known failures and Rumoca defects found by these harnesses:
- Fixed in Rumoca 465d8763: two when-clauses activated by the same `sample()`
  (GNSS `StatisticalSensor`'s draw and its `SampledDelivery`'s acquisition)
  ran in the wrong order, so `Tests.GnssStatistical` stopped at t = 0.001 s on
  its own "Independent RNG streams collapsed" assertion; and an FMI override
  of a tunable parameter that sets a `sample()` clock did not move the time
  events.
- Fixed in Rumoca 13724e65: `Tests.RangePhysics` failed initialization on
  its parallel ray. `Range.Sensor` divides by n.d in the branch that the
  event-generating `parallelRay` relation deselects, and the FMU evaluated it
  with the relation at its start value (false). A `noEvent`-guarded safe
  denominator would make the library robust either way.
- `ElectromechanicalSensor` (and `Tests.ImuElectromechanical`) fail in the
  first step with a 1 ms communication step ("Comb overlap exceeded": the
  1 kHz drive mode diverges inside the FMU's integration of the step); 0.5 ms
  and below run, the harnesses use 0.25 ms.

### Vehicle status (2026-11-04, Rumoca e32964fc)

Default mission, `python3 tools/run_all.py --vehicles`:

| config | result | hover alt. error | worst waypoint error (xy / alt / yaw) | max tilt |
|---|---|---|---|---|
| quad (P0) | 43/43 | 0.01 cm | 3.4 cm / 0.11 cm / 0.60 deg | 9.1 deg |
| quad_p1 | 43/43 | 0.01 cm | 3.4 cm / 0.11 cm / 0.60 deg | 9.1 deg |
| quad_p2 | 43/43 | 0.01 cm | 3.3 cm / 0.12 cm / 0.60 deg | 9.0 deg |
| hex (P0) | 47/47 | 0.01 cm | 3.4 cm / 0.11 cm / 0.60 deg | 9.1 deg |
| hex_p1 | 47/47 | 0.01 cm | 3.4 cm / 0.11 cm / 0.60 deg | 9.1 deg |
| hex_p2 | 47/47 | 0.00 cm | 3.3 cm / 0.06 cm / 0.60 deg | 9.0 deg |
| payload | 43/43 | 0.06 cm | 3.4 cm / 0.07 cm / 0.60 deg | 9.1 deg |
| test-configs/octo | 51/51 | 0.01 cm | 3.4 cm / 0.11 cm / 0.60 deg | 9.1 deg |
| test-configs/coaxial (P1) | 51/51 | 0.01 cm | 3.4 cm / 0.11 cm / 0.60 deg | 9.1 deg |
| quad_i1 (I1 digital IMU) | 43/43 | 0.01 cm | 3.4 cm / 0.11 cm / 0.60 deg | 8.9 deg |
| quad_i2 (I2 device IMU) | 43/43 | 0.01 cm | 3.3 cm / 0.11 cm / 0.64 deg | 8.9 deg |
| quad_i2_acoustic | 43/43 | 0.01 cm | 3.3 cm / 0.11 cm / 0.64 deg | 8.9 deg |
| quad_i3 (I3 electromechanical IMU) | 43/43 | 0.01 cm | 3.4 cm / 0.11 cm / 0.60 deg | 8.8 deg |
| quad_i3_acoustic | 43/43 | 0.01 cm | 3.4 cm / 0.11 cm / 0.60 deg | 8.8 deg |
| legacy_quad_statistical | 43/43 | 0.01 cm | 3.3 cm / 0.11 cm / 0.76 deg | 9.0 deg |
| legacy_quad_device | 43/43 | 0.01 cm | 3.3 cm / 0.11 cm / 0.64 deg | 8.9 deg |
| legacy_quad_acoustic | 43/43 | 0.01 cm | 3.3 cm / 0.11 cm / 0.64 deg | 8.9 deg |

A P0..P2 flight takes 10..30 s of wall time.

- `quad_p3`, `hex_p3` export and simulate, but cannot take off: with
  `LPhase` 1 mH and 7 pole pairs the winding reactance at hover speed
  (p w L ~ 4 ohm against 0.2 ohm) caps six-step drive at ~371 rad/s at full
  duty (hover needs 606 / 495 rad/s): thrust/weight ~0.37 / ~0.56. The run
  ends with `insufficient thrust` at t ~ 3.4 s (run-failed).
- `test-configs/quad_p3_hover.toml` (one pole pair, 0.25 mH) flies: up to
  t = 30 s (takeoff, hover, north, yaw) all 29 checks in that span pass (hover
  altitude error 0.04 cm, waypoint error <= 3.5 cm, hover command 0.87).
  P3 FMUs simulate ~500..800x slower than real time (time in
  `evaluate_derivatives`: assertions and torn algebraic solves; the
  communication step makes no difference), so the full 49 s mission takes
  ~10 h and exceeded `TMO=25000`; give run_all a larger `TMO` for P3.
- `quad_p4` exports with Rumoca's `sample()` events (6058a2bb; `hex_p4` not
  tried yet); not flown: it uses the P3 motor parameters (no lift-off) and
  simulates at P3 speed or slower. The P3 results above are from a4dd197b.
- The sampled-IMU configs (I1..I3, acoustic, legacy_*) needed Rumoca
  e32964fc: the IMU redeclaration nested in the generated modifier
  `plant(sensors(redeclare model ImuModel = ...))` was dropped (the default
  IMU was instantiated) and `plant.sensors.imu.sampleTime` failed with
  `[EI007]`.
