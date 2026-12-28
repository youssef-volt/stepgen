# stepgen

Plan a stepper move and print the step intervals a driver would be fed.

```bash
docker build -t stepgen .
docker run --rm stepgen --steps 10000 --vmax 2000 --accel 20000

go build -o stepgen ./cmd/stepgen
./stepgen --steps 10000 --vmax 2000 --accel 20000 --table 5
```

```
phases:      accel(100 steps) -> cruise(9800 steps) -> decel(100 steps)
peak:        2000.0 steps/s
analytic:    5100000 us
schedule:    5099996 us
error:       -4 us
RESULT steps=10000 peak_steps_per_s=2000.0 phases=3 analytic_us=5100000 schedule_us=5099996 error_us=-4 max_velocity_error=3.52 intervals=10000
```

Distances are steps, velocities steps per second, acceleration steps per second squared. `--json`
gives the plan and the whole interval array.

## Why this exists next to the rest

`modbus-poll` reads a device that already exists and the four ROS 2 repositories decide where a robot
should go. This one is the layer between a decision and a motor: given "move 10000 steps", what
intervals does the driver get, and what does it cost to express them as whole microseconds. It is the
arithmetic a CNC, a 3D printer or a pick-and-place axis runs on every move, and it is where a planner
that clips a trapezoid quietly loses steps.

## The arithmetic

A move has at most three phases. Ramping from `v0` to a peak and back down to `v1` at acceleration
`a` covers

```
d_accel = (peak² - v0²) / 2a        d_decel = (peak² - v1²) / 2a
```

If `d_accel + d_decel <= distance` the move reaches `vmax` and cruises the rest. If not, the ramps
meet below `vmax` and the peak solves to

```
peak = sqrt((2·a·distance + v0² + v1²) / 2)
```

That triangular case is the one that goes wrong when a planner instead clamps the trapezoid: the move
then covers less distance than it was asked for and nothing reports it. Here a move that cannot reach
`vmax` is triangular, and a move that cannot decelerate from `v0` to `v1` in the distance given is an
error that exits 2.

The time at which step *i* should fire comes from inverting each phase rather than integrating it
numerically, so the schedule can be checked against closed forms:

```
accel:  t = (-v0 + sqrt(v0² + 2·a·s)) / a
cruise: t = t_accel + (s - d_accel) / peak
decel:  t = t_accel + t_cruise + (peak - sqrt(peak² - 2·a·s_rel)) / a
```

## What the quantisation costs

A driver takes whole microseconds, so every interval is rounded. The tool reports the difference
between the profile's analytic duration and the schedule it emits rather than hiding it: on the
10000-step move above that is **-4 µs over 5.1 s**, which is one rounding per step cancelling rather
than accumulating. The worst velocity error away from the first and last step is **3.52 steps/s** on
a 2000 steps/s move, about 0.2%.

The first and last intervals are deliberately excluded from that velocity figure. The move starts and
ends at a standstill, so the velocity changes by a large fraction across those two steps, and
comparing one interval's average velocity against one midpoint velocity there measures the comparison
rather than the schedule.

## Build and test

```bash
go vet ./...
go test ./...
```

The tests check the trapezoid against closed forms (100 steps to ramp, 9800 to cruise, 5.1 s total), a
triangular move that cannot reach `vmax`, cruise-only and decel-only moves, the error cases, that
`TimeAtStep` is monotonic and lands on the duration at the last step, that cruise intervals are
exactly 500 µs, that the ramps are monotone, that a zero interval is never emitted, determinism, and
that the quantisation error stays under one microsecond per step. CI also runs the binary on four
moves and checks the JSON it prints.

## Limits

- **One move at a time.** No look-ahead across a queue of moves, so no corner rounding and no
  junction velocity: each move accelerates from its own `vstart` and stops at its own `vend`.
- **Trapezoidal only.** No jerk limit, no S-curve. A real machine with a flexible frame or a heavy
  gantry wants one, and adding it changes the phase arithmetic, not just the numbers.
- **No machine model.** No torque-speed curve, no step-loss, no resonance, no microstepping, no
  backlash. This plans steps; whether the motor follows them is a different question and the one that
  actually loses parts.
- **No hardware.** Nothing here drives a GPIO, a timer, a kernel module or a real-time loop. The
  intervals are a table; feeding them at the right time is the firmware's job.
- **Microsecond resolution.** Intervals are whole microseconds, so a move faster than 1 step/µs
  cannot be expressed and the generator clamps rather than emitting zero. At 2000 steps/s this is
  nowhere near the limit; at 2 MHz step rates it is.
- **Integer steps.** The distance is rounded to a whole number of steps before planning, so a move
  specified in millimetres has to be converted by the caller, with whatever leadscrew or belt
  constant that implies.

## Licence

MIT. See [LICENSE](LICENSE).
