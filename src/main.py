# ---------------------------------------------------------------------------- #
# 	PROJECT:      Doherty Robotics 2026-2027                                   #
#   MODULE:       main.py                                                      #
#                                                                              #
# 	AUTHORS:      Jonathan                                                     #
#                                                                              #
# 	CREATED:      NOV 17 2026                                                  #
# 	MODIFIED:     DEC 05 2026                                                  #
# ---------------------------------------------------------------------------- #

from vex import *
import math

brain = Brain()
controller = Controller(PRIMARY)


def clamp(value, low, high):
    return max(low, min(value, high))


def wrap_degrees(angle):
    return (angle + 180.0) % 360.0 - 180.0


# Tuning (geometry and control)
class Config:
    # Measure these on the real robot. Bad values make speed control inaccurate.
    wheel_diameter = 3.0  # in
    wheel_circumference = wheel_diameter * math.pi
    gear_ratio = 0.5
    drive_motor_gear_setting = GearSetting.RATIO_6_1
    drive_motor_break_type = BrakeType.COAST

    # How often the control loops run.
    loop_ms = 10
    loop_delta_time = loop_ms / 1000.0

    # Top speed we map full stick to and can be lower than the robot's true max.
    max_forward_speed_ips = 45  # in/s
    max_rpm = (max_forward_speed_ips / wheel_circumference) * 60.0 * gear_ratio
    precision_scale = 0.4
    turn_curvature_multiplier = 0.5  # Less turn as forward stick approaches full
    turn_speed_scale = 0.6  # Turning uses this fraction of full forward speed
    max_turn_ips = max_forward_speed_ips * turn_speed_scale
    joystick_deadband = 5  # percent
    slew_to_full_sec = 0.25
    slew_rate_rpm = max_rpm / slew_to_full_sec

    # Keep these modest as feedforward should do most of the work.
    pid_kp = 3.0
    pid_ki = 0.01
    pid_kd = 0.2
    pid_integral_limit = 400.0  # Stops integral from growing forever when stuck
    max_output = 100.0  # percent
    ff_kv = max_output / max(1.0, max_rpm)
    ff_ks = 4.0  # Helps break static friction.
    output_deadband = 1.0  # percent

    # Heading hold. Used while the driver is not turning, and by autonomous.
    heading_hold_kp = 0.4
    heading_hold_kd = 0.8
    # Heading hold returns a correction, not a speed.
    # Raise it if the robot drifts and barely turns back.
    # Lower it if driving straight makes the robot weave.
    heading_hold_to_ips = 0.2
    heading_hold_min_ips = 5.0  # Driver hold stays off below this forward speed
    heading_hold_max_ips = 1.0  # Cap on that correction while the driver is moving
    heading_deadband = 2.0  # degrees

    # Autonomous
    drive_ips_per_inch = 8.0  # in/error
    drive_deadband = 0.5  # in
    settle_rpm = 5.0  # rpm
    move_timeout_ms = 4000


class VelocityController:
    def __init__(self, k_p, k_i, k_d, k_v, k_s, integral_limit):
        # * P: how hard to react to the speed being wrong right now.
        # Too small and the side stays slow. Too big and the speed wobbles.
        # Turn this up only after k_v already gets the speed close.
        self.k_p = k_p
        # * I: how hard to react to being wrong for a long time.
        # If the side is always a little slow, this slowly adds power until it catches up.
        # Keep it much smaller than k_p or the power keeps climbing and overshoots.
        self.k_i = k_i
        # * D: how hard to react when the gap is closing or opening quickly.
        # If we are rushing up to the speed we want, this takes power away
        # so we do not fly past it.
        self.k_d = k_d
        # Guess of motor percent for the speed we asked for, before P, I, or D.
        # k_v = 100 / top motor RPM, so asking for top speed guesses 100% power.
        # top motor RPM = (inches per second / wheel circumference in inches) * 60 * gear ratio.
        # Measure the wheel and the gear ratio. If either is wrong, every speed is wrong.
        self.k_v = k_v
        # Extra percent just to get the wheels moving. Wheels need a push to start,
        # then less to keep going. Use the smallest number that starts them.
        self.k_s = k_s
        # Cap on the running total that I uses. See update().
        self.integral_limit = integral_limit
        # Running total of "how wrong we have been." Starts at zero.
        self.integral = 0.0
        # The error from the previous loop, so D can see what changed.
        self.previous_error = 0.0

    def reset(self):
        # Forget the last match. If the old error stays, the first D calculation
        # thinks the speed just jumped.
        self.integral = 0.0
        self.previous_error = 0.0

    def update(self, target_rpm, measured_rpm, delta_time):
        # How many RPM we are off.
        # Positive: too slow, so we should add power.
        # Negative: too fast, so we should take power away.
        # Example: asked for 200 RPM, wheels are at 150, error is 50.
        error = target_rpm - measured_rpm

        # I remembers the error over time.
        # Each loop, add (how wrong we are) times (how long this loop was).
        # A short loop adds a little. A long loop adds more. That way a faster
        # loop does not make I grow faster just because it runs more often.
        # Then stop the total at the limit in both directions.
        # If a wheel is stuck, the total would otherwise grow the whole time
        # it is stuck, and the motor would jump hard the moment it gets free.
        # The total can still grow while power is already at 100%. The limit
        # is the only thing that stops it.
        self.integral = max(
            min(self.integral + error * delta_time, self.integral_limit),
            -self.integral_limit,
        )

        # D looks at how the error changed since last loop.
        # Change divided by seconds is "how fast the error is moving."
        # Closing in quickly makes this pull power back.
        # Asking for a new speed makes the error jump, so D reacts hard for that one loop.
        # If no time passed, skip it. Dividing by zero is not a useful answer.
        derivative = (
            (error - self.previous_error) / delta_time if delta_time > 0.0 else 0.0
        )

        # Save this error for the next loop's D.
        self.previous_error = error

        # P uses only this moment. I uses the history. D uses the change.
        # Add the three. With all three gains at 0, only the guess below runs,
        # and the speed should already be close. Then raise k_p a little,
        # then k_d, then a tiny k_i.
        pid = self.k_p * error + self.k_i * self.integral + self.k_d * derivative

        # The guess does not look at the real wheel speed.
        # It is the power we would send on flat ground if we were already
        # at the speed we asked for. P, I, and D fix what that guess gets wrong:
        # a weak battery, extra drag, or a heavier load.
        ff = self.k_v * target_rpm

        # Add the start-up push in the direction we want to go.
        # Forward target: add it. Reverse target: subtract it.
        # Target of zero: leave it off, or the motors keep twitching at a stop.
        if target_rpm != 0.0:
            ff += self.k_s * math.copysign(1.0, target_rpm)

        # Motor power is a percent from -100 to 100.
        # Add the correction to the guess, then keep the result inside that range.
        # 120 and 100 both mean "full forward" to the motor.
        return clamp(pid + ff, -Config.max_output, Config.max_output)


class Robot:
    def __init__(self):
        self.left_front = Motor(Ports.PORT19, Config.drive_motor_gear_setting, False)
        self.left_back = Motor(Ports.PORT20, Config.drive_motor_gear_setting, False)
        self.right_front = Motor(Ports.PORT12, Config.drive_motor_gear_setting, True)
        self.right_back = Motor(Ports.PORT11, Config.drive_motor_gear_setting, True)

        self.left = MotorGroup(self.left_front, self.left_back)
        self.right = MotorGroup(self.right_front, self.right_back)
        self.left.set_stopping(Config.drive_motor_break_type)
        self.right.set_stopping(Config.drive_motor_break_type)

        # One velocity controller per side of the drive
        self.left_velocity = VelocityController(
            Config.pid_kp,
            Config.pid_ki,
            Config.pid_kd,
            Config.ff_kv,
            Config.ff_ks,
            Config.pid_integral_limit,
        )
        self.right_velocity = VelocityController(
            Config.pid_kp,
            Config.pid_ki,
            Config.pid_kd,
            Config.ff_kv,
            Config.ff_ks,
            Config.pid_integral_limit,
        )

        # Last slewed speed command for each side
        self.left_rpm = 0.0
        self.right_rpm = 0.0

        # Heading we try to hold when the driver is not turning
        self.target_heading = 0.0
        self.heading_previous_error = 0.0

        self.inertial_sensor = Inertial(Ports.PORT2)

        # Background task (placeholder for later features like telemetry).
        Thread(self.update)

        # Tell the competition system which functions to run in each period.
        Competition(self.driver_control, self.autonomous)

    @property
    def delta_time(self):
        return self._dt

    def reset(self):
        self.last_ms = brain.timer.time(MSEC)
        self._dt = Config.loop_delta_time
        self.target_heading = self.inertial_sensor.heading()
        self.heading_previous_error = 0.0
        self.stop_driving()

    def tick(self):
        now = brain.timer.time(MSEC)
        elapsed = (now - self.last_ms) / 1000.0
        self.last_ms = now

        # 1 ms clock. A gap over 50 ms is a pause and not a control step.
        if elapsed < 0.001 or elapsed > 0.05:
            elapsed = Config.loop_delta_time

        self._dt = elapsed

        return now

    def driver_control(self):
        self.reset()

        while True:
            # Used at the end of the loop to keep timing close to loop_ms.
            loop_start = self.tick()

            forward = -controller.axis3.position()
            turn = controller.axis4.position()

            # Ignore tiny stick values from noise or an uncentered joystick.
            if abs(forward) < Config.joystick_deadband:
                forward = 0.0
            if abs(turn) < Config.joystick_deadband:
                turn = 0.0

            precision = (
                Config.precision_scale if controller.buttonR1.pressing() else 1.0
            )
            forward *= precision
            turn *= precision

            # At high forward speed, allow less turn. Full turn while flooring it
            # is easy to tip or scrub the wheels.
            turn *= 1.0 - (abs(forward) / 100.0) * Config.turn_curvature_multiplier

            forward_ips = (forward / 100.0) * Config.max_forward_speed_ips
            turn_ips = (turn / 100.0) * Config.max_turn_ips

            if turn != 0.0:
                # Driver is intentionally turning: update the "straight" target
                # to the new heading so hold does not yank us back.
                self.target_heading = self.inertial_sensor.heading()
            elif abs(forward_ips) > Config.heading_hold_min_ips:
                # Not turning: add a small correction to stay on target_heading.
                turn_ips = clamp(
                    self.heading_hold(),
                    -Config.heading_hold_max_ips,
                    Config.heading_hold_max_ips,
                )

            self.apply_drive(forward_ips, turn_ips)

            # Sleep for whatever time is left in this loop_ms window.
            # Steady timing matters for PID D terms and for slew.
            wait_ms = Config.loop_ms - (brain.timer.time(MSEC) - loop_start)
            if wait_ms > 0.0:
                wait(wait_ms, MSEC)

    def ips_to_rpm(self, ips):
        return (ips / Config.wheel_circumference) * 60.0 * Config.gear_ratio

    def apply_drive(self, forward_ips, turn_ips):
        fastest = abs(forward_ips) + abs(turn_ips)
        if fastest > Config.max_forward_speed_ips:
            scale = Config.max_forward_speed_ips / fastest
            forward_ips *= scale
            turn_ips *= scale

        # Arcade mix: left = forward - turn, right = forward + turn.
        # Then convert chassis in/s into motor RPM for the velocity controllers.
        left_target = self.ips_to_rpm(forward_ips - turn_ips)
        right_target = self.ips_to_rpm(forward_ips + turn_ips)

        # Slew both speed targets together, then track them.
        self.left_rpm, self.right_rpm = self.slew(
            self.left_rpm,
            self.right_rpm,
            left_target,
            right_target,
            Config.slew_rate_rpm * self.delta_time,
        )

        self.spin_side(
            self.left,
            self.left_velocity.update(
                self.left_rpm,
                self.average_rpm(self.left_front, self.left_back),
                self.delta_time,
            ),
        )
        self.spin_side(
            self.right,
            self.right_velocity.update(
                self.right_rpm,
                self.average_rpm(self.right_front, self.right_back),
                self.delta_time,
            ),
        )

    def heading_hold(self):
        # Degrees we are facing right now, 0 to 360, increasing clockwise.
        # delta_time is seconds since the last call.
        heading = self.inertial_sensor.heading()

        # How many degrees the short way around the circle.
        # A plain subtraction of 10 and 350 says we are 340 degrees off.
        # The robot only needs to turn 20. The wrap keeps the result
        # between -180 and 180. Positive means the saved direction is
        # clockwise from where we are facing now.
        error = wrap_degrees(self.target_heading - heading)
        if abs(error) < Config.heading_deadband:
            self.heading_previous_error = error
            return 0.0

        # D is how fast the degree error changed since last call.
        # Skip the divide when no time passed.
        derivative = (
            (error - self.heading_previous_error) / self.delta_time
            if self.delta_time > 0.0
            else 0.0
        )

        # Save this error for the next loop's D.
        self.heading_previous_error = error

        pid = Config.heading_hold_kp * error + Config.heading_hold_kd * derivative

        # Call it only while the turn stick is centered. While the
        # driver is turning, save target_heading from the sensor instead,
        # or this will steer back toward the old direction.
        return clamp(
            -pid * Config.heading_hold_to_ips,
            -Config.max_turn_ips,
            Config.max_turn_ips,
        )

    # Uses separate motors instead of motor group because it returns only the first motor's velocity rpm.
    def average_rpm(self, motor_a: Motor, motor_b: Motor):
        return (motor_a.velocity(RPM) + motor_b.velocity(RPM)) / 2.0

    # Step both wheel speeds toward their targets together. The faster side is
    # capped at max_delta; the other side takes the same fraction, so a curve
    # keeps its left/right ratio while speeding up or slowing down.
    def slew(
        self,
        current_left: float,
        current_right: float,
        target_left: float,
        target_right: float,
        max_delta: float,
    ):
        # How far we are from the speed we want (positive means too slow).
        delta_left = target_left - current_left
        delta_right = target_right - current_right

        # The bigger the gap, the faster we need to close it.
        biggest = max(abs(delta_left), abs(delta_right))

        # If the gap is small enough, we can get there in one step.
        if biggest <= max_delta:
            return target_left, target_right

        # Scale the change so the bigger gap closes faster.
        scale = max_delta / biggest

        # Return the new speeds, each side taking the same fraction of the change.
        # A curve keeps its left/right ratio while speeding up or slowing down.
        return (
            current_left + delta_left * scale,
            current_right + delta_right * scale,
        )

    def spin_side(self, side: MotorGroup, output: float):
        # Stop the side if the requested output is too small to matter.
        # Otherwise spin it in the direction requested.
        if abs(output) < Config.output_deadband:
            side.stop()
        else:
            side.spin(FORWARD, output, PERCENT)

    def stop_driving(self):
        self.left_rpm = 0.0
        self.right_rpm = 0.0
        self.left_velocity.reset()
        self.right_velocity.reset()
        self.left.stop()
        self.right.stop()

    def autonomous(self):
        print("Autonomous")

        self.reset()

        # Routine

        self.drive_distance(5)
        self.turn_to_heading(90)

    # Uses separate motors instead of motor group because it returns only the first motor's position degrees.
    def get_distance(self):
        motor_turns = (
            (
                self.left_front.position(DEGREES)
                + self.left_back.position(DEGREES)
                + self.right_front.position(DEGREES)
                + self.right_back.position(DEGREES)
            )
            / 4.0
            / 360.0
        )
        return motor_turns * Config.wheel_circumference / Config.gear_ratio

    def settled(self):
        return (
            abs(self.average_rpm(self.left_front, self.left_back)) < Config.settle_rpm
            and abs(self.average_rpm(self.right_front, self.right_back))
            < Config.settle_rpm
        )

    def drive_distance(self, distance: float, timeout=Config.move_timeout_ms):
        start_distance = self.get_distance()

        self.target_heading = self.inertial_sensor.heading()
        self.heading_previous_error = 0.0

        timer = Timer()

        while timer.time(MSEC) < timeout:
            # Used at the end of the loop to keep timing close to loop_ms.
            loop_start = self.tick()

            current_distance = self.get_distance()
            error = distance - (current_distance - start_distance)
            turn_ips = self.heading_hold()

            if abs(error) < Config.drive_deadband:
                self.apply_drive(0, turn_ips)

                if self.settled():
                    break
            else:
                forward_ips = clamp(
                    error * Config.drive_ips_per_inch,
                    -Config.max_forward_speed_ips,
                    Config.max_forward_speed_ips,
                )

                self.apply_drive(forward_ips, turn_ips)

            # Sleep for whatever time is left in this loop_ms window.
            wait_ms = Config.loop_ms - (brain.timer.time(MSEC) - loop_start)
            if wait_ms > 0.0:
                wait(wait_ms, MSEC)

        self.stop_driving()

    def turn_to_heading(self, heading: float, timeout=Config.move_timeout_ms):
        self.target_heading = heading
        self.heading_previous_error = wrap_degrees(
            heading - self.inertial_sensor.heading()
        )

        timer = Timer()

        while timer.time(MSEC) < timeout:
            # Used at the end of the loop to keep timing close to loop_ms.
            loop_start = self.tick()

            turn_ips = self.heading_hold()

            # Heading hold already returns 0 inside the deadband, so we don't need to check deadband here.
            if turn_ips == 0.0:
                self.apply_drive(0, 0)

                if self.settled():
                    break
            else:
                self.apply_drive(0, turn_ips)

            # Sleep for whatever time is left in this loop_ms window.
            wait_ms = Config.loop_ms - (brain.timer.time(MSEC) - loop_start)
            if wait_ms > 0.0:
                wait(wait_ms, MSEC)

        self.stop_driving()

    # Placeholder: background work (logging, screens, etc.) can go here later.
    def update(self):
        # Inertial must finish calibrating before we trust heading readings
        # ! Do not move the robot during this.
        print("Calibrating inertial...")
        self.inertial_sensor.calibrate()
        while self.inertial_sensor.is_calibrating():
            wait(Config.loop_ms, MSEC)
        print("Inertial ready!")

        while True:
            # Used at the end of the loop to keep timing close to loop_ms.
            loop_start = brain.timer.time(MSEC)

            # Sleep for whatever time is left in this loop_ms window.
            wait_ms = Config.loop_ms - (brain.timer.time(MSEC) - loop_start)
            if wait_ms > 0.0:
                wait(wait_ms, MSEC)


if __name__ == "__main__":
    Robot()
