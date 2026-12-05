# Drivetrain

Tune `Config` in `src/main.py`.

`wheel_circumference`, `loop_delta_time`, `max_rpm`, `max_turn_ips`, `slew_rate_rpm`, and `ff_kv` are filled in from the numbers below. `ff_kv` is 100 divided by `max_rpm`, so full speed guesses 100% power before any correction. A wrong wheel size or gear ratio makes that guess wrong.

## Wheels and gears

- `wheel_diameter` (3 in): measure across the rubber. Distance and every inches-per-second conversion use it.
- `gear_ratio` (0.5): motor turns per wheel turn, from the gears on the drivetrain. Separate from the cartridge. 0.5 means the wheel turns twice per motor turn.
- `drive_motor_gear_setting` (`RATIO_6_1`): The RPM the code reads back is scaled from this, so the wrong cartridge makes the speed controller chase a number the motor isn't actually doing.
- `drive_motor_break_type` (`COAST`): used when a side is told to stop. Coast rolls out. `BRAKE` stops shorter. `HOLD` tries to lock the wheel where it is.

## Driving

Axis 3, left stick up/down, is forward. The sign is flipped so up is forward. Axis 4, left stick left/right, is turn. Left wheels get forward minus turn. Right wheels get forward plus turn.

- `max_forward_speed_ips` (45): full forward stick, in inches per second. Set it under the robot's real top speed if you want headroom. Forward and turn together get scaled down so neither side is asked to go faster than this. Autonomous drive speed stops here too.
- `joystick_deadband` (5): percent, per axis. Under this, that axis is 0, so a stick that rests off-center doesn't creep.
- `precision_scale` (0.4): hold R1 and both forward and turn multiply by this.
- `turn_speed_scale` (0.6): full turn stick, as a fraction of full forward. That's 27 in/s.
- `turn_curvature_multiplier` (0.5): turn is multiplied by `1 - (forward stick / 100) * this`. Half stick forward keeps 75% of the turn. Full forward keeps half. Stops a full turn from tipping the robot or skidding the wheels at speed.
- `slew_to_full_sec` (0.25): seconds allowed to go from stopped to full speed. Slowing down uses the same limit. In a turn, both sides take the same fraction of the step, so the curve stays put while speed is changing.

## How often it runs

- `loop_ms` (10): milliseconds between passes. Driver control, autonomous, and the background thread all use it.

## PID

Each side aims at a wheel speed. Power starts as the `ff_kv` guess, then `ff_ks` to get the wheels moving, then a correction from how far off the RPM is.

- `ff_ks` (4): extra percent in the direction of travel. Smallest value that starts the wheels on the tile you play on. A target of 0 adds nothing, so this won't twitch the robot while it sits still. Wheels that only start once the stick is well up need a bit more.
- `pid_kp` (3): extra motor percent per RPM of error, right now. 5 RPM slow is 15% more power. Raise it when a side stays slow after the wheel size and gear ratio are right. Too high and that side's speed wobbles.
- `pid_kd` (0.2): percent per RPM-per-second of error change. Takes power off when the error is closing fast. A new stick position makes the error jump, so this kicks for that one loop.
- `pid_ki` (0.01): percent per RPM-second of error built up over time. For a side that stays a little slow and never quite catches up.
- `pid_integral_limit` (400): that buildup stops here, both directions. With the current `pid_ki`, the buildup can add at most 4% power. A stuck wheel would otherwise store error the whole time it's stuck and lurch when it frees.
- `max_output` (100): final percent clamp. Also the 100 in the `ff_kv` guess, so lowering it shrinks the guess and the clamp together.
- `output_deadband` (1): applied to the motor command, after the controller. This is separate from the stick deadband. Under this, the side stops instead of buzzing.

Set the wheel and gear ratio first, then `ff_ks`, then `pid_kp`, then `pid_kd`, then `pid_ki`.

## Staying straight

Turn stick centered: the code saves the heading and adds a small turn to stay on it. Moving the turn stick updates that heading, so the correction doesn't fight the turn.

- `heading_hold_min_ips` (5): while driving, no correction below this forward speed.
- `heading_hold_kp` (0.4): how hard it pulls, per degree off the saved heading.
- `heading_hold_kd` (0.8): eases off while the error is already shrinking. This is what keeps a straight drive from weaving.
- `heading_hold_to_ips` (0.2): turns that pull into inches per second. `kp` and `kd` stay invisible until this converts them. Drifts and barely comes back: raise it. Weaves while driving straight: lower it.
- `heading_hold_max_ips` (1): biggest nudge while you are driving. With the error holding steady, about 12° already hits this cap, so more `kp` only helps smaller errors. Autonomous ignores this cap and can command up to `max_turn_ips`.
- `heading_deadband` (2°): inside this, the correction is 0. `turn_to_heading` treats that 0 as arrived, then waits for the wheels to settle.

## Autonomous

- `drive_ips_per_inch` (8): inches per second for each inch still left. It slows down only because the remaining distance shrinks. Past about 5.6 inches of error (45 / 8) it is just full speed. Heading correction still runs during the drive.
- `drive_deadband` (0.5 in): forward command goes to 0 inside this. It stays there, still correcting heading, until the wheels settle or the timeout hits.
- `settle_rpm` (5): both sides under this count as settled. Checked only once the move is already inside its deadband, so crawling toward the target does not count as done.
- `move_timeout_ms` (4000): the move stops here even if it hasn't arrived. The next move starts from a stop.
