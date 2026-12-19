# Rocket Quad Tailsitter — Final Version B

Version B is the retained small-rocket tailsitter model. It is a practical
engineering approximation rather than a high-fidelity CFD model.

## Model definition

- The four physical rotor links are moved to the visible propeller centres at
  the front of the wing-tip motor nacelles. The propeller animation, collision
  disc, and motor force therefore share one location.
- The 1.6 kg airframe uses a lumped inertia estimate for the 0.65 m body,
  wing-tip propulsion units, wings, and fins: `Ixx=0.046`, `Iyy=0.039`, and
  `Izz=0.023 kg m^2`.
- The original `0.4 m^2`, aspect-ratio `8.5` aircraft model is replaced by
  four low-aspect-ratio X-wing panel approximations. Each panel has its own
  aerodynamic frame and centre of pressure. The total equivalent area remains
  `0.12 m^2` (`4 x 0.03 m^2`), with mean chord `0.11 m` and effective aspect
  ratio `2.4` per panel.
- The launcher supplies conservative starting airspeed and transition values
  for the smaller, faster wing: stall/min/trim/max `12/15/20/30 m/s`, forward
  transition airspeed `17 m/s`, and transition duration `2 s`.
- The Oak-D Lite ROS interface remains `/camera/image`.
- Version B stores its PX4 parameters and logs under
  `.px4-sitl/rocket_quadtailsitter_b`, independently from the intercept run.

## Deliberate simplifications

- The four panels use separate aerodynamic frames but remain part of the one
  rigid `base_link`; this is a panel-force approximation, not CFD or flexible
  wing simulation.
- Visible trailing-edge surfaces remain fixed. PX4 airframe 4018 uses
  differential motor thrust (`VT_FW_DIFTHR_EN`) and allocates no aero servos.
- Propeller slipstream and lifting-body effects are still folded into the
  equivalent total area instead of being calculated explicitly.
- The four pressure centres use Gazebo's `<cp>` parameter. Whole-aircraft
  lateral and rate derivatives from the former one-surface model are not
  duplicated on every panel; passive moments now arise primarily from local
  panel lift/drag acting at those four pressure centres.

## Start

```bash
cd /home/ubuntu22/Autonomous-Intercept-Drone
./run_rocket_quadtailsitter_b.sh
```

After `Ready for takeoff!`:

```text
param set MIS_TAKEOFF_ALT 30
param set NAV_LOITER_RAD 60
commander takeoff
```

After reaching the takeoff altitude, enter:

```text
commander mode auto:loiter
commander transition
```

The tested steady fixed-wing loiter airspeed is about `23.6 m/s`. Keep at least
30 m altitude for transition tests because the approximate model can lose
altitude while accelerating.

## Four-panel smoke tests

The four-panel model was checked headlessly with the existing conservative
`FW_YR_P=0.05` setting:

- A `100 m` command produced an approximately `102.0 m` circle at `21.6 m/s`.
  Fixed-wing flight continued for about 87 seconds without a growing yaw
  oscillation or a motor reaching its lower limit.
- A `60 m` command produced an approximately `62.8 m` steady circle at about
  `22.7 m/s`. Fixed-wing flight continued for about 104 seconds. The yaw-rate
  error RMS decreased from about `4.44 deg/s` in the 20--30 second block to
  `3.20 deg/s` in the 60--70 second block; roll-rate error fell to about
  `0.06 deg/s`. Thrust allocation remained successful and no motor hit zero.

These are smoke-test results, not a complete retuning or a new minimum-turn-
radius claim. Start at `60 m` or larger before testing smaller radii.
