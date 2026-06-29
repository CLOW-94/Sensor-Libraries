# stepper_uln2003.py
# Comprehensive MicroPython library for 28BYJ-48 stepper motor via ULN2003 driver board.
#
# Features:
# - Half-step and full-step sequences
# - Blocking and non-blocking motion
# - Speed control (steps/sec and RPM)
# - Acceleration / deceleration ramps (trapezoidal profile)
# - Position tracking (steps, degrees, revolutions)
# - move(), move_to(), rotate_degrees(), rotate_revs()
# - Optional homing with limit switch
# - Optional backlash compensation
# - Coil hold/release (torque vs heat)
# - Soft limits (optional)
# - Simple move queue (sequence of moves)
#
# Tested design assumptions:
# - MicroPython on ESP32-family supports machine.Pin and time.ticks_ms/ticks_us.
# - ULN2003 IN1..IN4 are driven by 3.3V GPIO (works fine in practice).
# - Motor is powered from 5V on ULN2003 VCC; share GND with ESP32.
#
# NOTE ABOUT STEPS/REV:
# Typical 28BYJ-48 is commonly quoted as 4096 steps/rev in half-step mode.
# Real units vary (often ~4076 or similar). Calibrate if you need precision.

from machine import Pin
import time

def _clamp(x, lo, hi):
    if x < lo:
        return lo
    if x > hi:
        return hi
    return x

class ULN2003Stepper:
    """
    High-level stepper controller for 28BYJ-48 + ULN2003.

    Non-blocking usage:
        motor.start_move(steps=2048, speed_sps=600, accel_sps2=1200)
        while motor.is_busy():
            motor.update()
            # do other work...

    Blocking usage:
        motor.move(2048, speed_sps=600, accel_sps2=1200)
    """

    # Half-step sequence (8 states) - smoother, common for 28BYJ-48
    _SEQ_HALF = (
        (1, 0, 0, 0),
        (1, 1, 0, 0),
        (0, 1, 0, 0),
        (0, 1, 1, 0),
        (0, 0, 1, 0),
        (0, 0, 1, 1),
        (0, 0, 0, 1),
        (1, 0, 0, 1),
    )

    # Full-step sequence (4 states) - a bit more torque, rougher motion
    _SEQ_FULL = (
        (1, 0, 0, 0),
        (0, 1, 0, 0),
        (0, 0, 1, 0),
        (0, 0, 0, 1),
    )

    def __init__(
        self,
        in1, in2, in3, in4,
        *,
        half_step=True,
        steps_per_rev=4096,
        invert_direction=False,
        hold=True,
        soft_min=None,
        soft_max=None,
        backlash_steps=0,
        debug=False
    ):
        """
        in1..in4: GPIO numbers connected to ULN2003 IN1..IN4.
        half_step: True = 8-state half-step (recommended), False = 4-state full-step.
        steps_per_rev: calibration constant for degrees/revs conversion.
        invert_direction: flips direction if your wiring makes it run opposite of expected.
        hold: True keeps coils energized at stop (holding torque, more heat).
              False releases coils at stop (cooler, no holding torque).
        soft_min/soft_max: optional soft limits in step units (position bounds).
        backlash_steps: optional compensation steps applied when direction changes (for geared lash).
        debug: print internal state changes (leave False for normal use).
        """
        self._pins = (
            Pin(in1, Pin.OUT),
            Pin(in2, Pin.OUT),
            Pin(in3, Pin.OUT),
            Pin(in4, Pin.OUT),
        )

        self._seq = self._SEQ_HALF if half_step else self._SEQ_FULL
        self._seq_len = len(self._seq)

        self.steps_per_rev = int(steps_per_rev)
        self.invert_direction = bool(invert_direction)
        self.hold = bool(hold)
        self.debug = bool(debug)

        self.soft_min = soft_min  # None or int
        self.soft_max = soft_max  # None or int

        self.backlash_steps = int(backlash_steps) if backlash_steps else 0
        self._last_dir = 0  # track direction sign for backlash comp

        # Motion state
        self._seq_idx = 0          # current index in coil sequence
        self.position = 0          # position in steps (signed)
        self._target = 0           # absolute target position (steps)
        self._remaining = 0        # remaining steps in current move (signed)
        self._busy = False

        # Profile state (non-blocking stepping)
        self._speed_sps = 0.0      # current speed (steps/sec)
        self._max_speed_sps = 0.0  # requested max speed (steps/sec)
        self._accel_sps2 = 0.0     # acceleration (steps/sec^2)
        self._step_interval_us = 0 # next step interval (microseconds)
        self._next_step_us = 0     # timestamp (ticks_us) for next step
        self._dir = 1              # +1 or -1

        # Queue (simple FIFO of planned moves)
        self._queue = []

        # Start with coils off (safe)
        self.release()

    # -----------------------------
    # Low-level coil control
    # -----------------------------

    def _write_coils(self, a, b, c, d):
        self._pins[0].value(a)
        self._pins[1].value(b)
        self._pins[2].value(c)
        self._pins[3].value(d)

    def _apply_seq(self):
        s = self._seq[self._seq_idx]
        self._write_coils(s[0], s[1], s[2], s[3])

    def release(self):
        """De-energize all coils (motor freewheel, lower heat)."""
        self._write_coils(0, 0, 0, 0)

    def hold_coils(self):
        """Energize coils at current sequence index (holding torque)."""
        self._apply_seq()

    # -----------------------------
    # Convenience conversions
    # -----------------------------

    def steps_for_degrees(self, degrees):
        return int((degrees * self.steps_per_rev) / 360.0)

    def degrees_for_steps(self, steps):
        return (steps * 360.0) / float(self.steps_per_rev)

    def steps_for_revs(self, revs):
        return int(revs * self.steps_per_rev)

    def rpm_to_sps(self, rpm):
        """Convert RPM (revolutions per minute) to steps per second."""
        return (float(rpm) * self.steps_per_rev) / 60.0

    def sps_to_rpm(self, sps):
        """Convert steps per second to RPM."""
        return (float(sps) * 60.0) / float(self.steps_per_rev)

    # -----------------------------
    # Soft limit handling
    # -----------------------------

    def _check_soft_limits(self, new_pos):
        if (self.soft_min is not None) and (new_pos < self.soft_min):
            return False
        if (self.soft_max is not None) and (new_pos > self.soft_max):
            return False
        return True

    # -----------------------------
    # Stepping primitive (one step)
    # -----------------------------

    def _step_once(self, direction):
        """
        Perform one (micro)step in given direction.
        direction: +1 or -1
        Updates position and sequence index.
        """
        if self.invert_direction:
            direction = -direction

        new_pos = self.position + direction
        if not self._check_soft_limits(new_pos):
            # Hit soft limit -> stop motion
            if self.debug:
                print("Soft limit reached at", new_pos)
            self.stop()
            return False

        self.position = new_pos

        # advance coil sequence index
        self._seq_idx = (self._seq_idx + direction) % self._seq_len
        self._apply_seq()
        return True

    # -----------------------------
    # Motion planning: trapezoidal speed profile
    # -----------------------------

    def _plan_profile(self, total_steps, max_speed_sps, accel_sps2):
        """
        Compute initial profile settings.
        Uses a simple trapezoidal profile:
          accelerate up to max_speed, cruise, then decelerate.
        If distance is too short, it becomes triangular (never reaches max).
        """
        total_steps = abs(int(total_steps))
        max_speed_sps = float(max_speed_sps)
        accel_sps2 = float(accel_sps2)

        # Safety clamps
        if max_speed_sps <= 0:
            max_speed_sps = 200.0
        if accel_sps2 <= 0:
            accel_sps2 = 400.0

        # Steps needed to accelerate from 0 to vmax: s = v^2 / (2a)
        steps_accel = int((max_speed_sps * max_speed_sps) / (2.0 * accel_sps2))

        # If we can't fit accel + decel, use triangular profile
        if 2 * steps_accel > total_steps:
            # solve vmax such that total_steps = 2*(v^2/(2a)) => v = sqrt(total_steps * a)
            vmax = (total_steps * accel_sps2) ** 0.5
            steps_accel = total_steps // 2
            steps_cruise = 0
        else:
            vmax = max_speed_sps
            steps_cruise = total_steps - 2 * steps_accel

        return vmax, accel_sps2, steps_accel, steps_cruise

    # -----------------------------
    # Public: status
    # -----------------------------

    def is_busy(self):
        return self._busy

    def queued_moves(self):
        return len(self._queue)

    # -----------------------------
    # Public: stop / emergency stop
    # -----------------------------

    def stop(self):
        """
        Stop motion immediately.
        If hold=True -> keep coils energized (holding torque).
        Else -> release coils.
        """
        self._busy = False
        self._remaining = 0
        self._speed_sps = 0.0
        self._max_speed_sps = 0.0
        self._accel_sps2 = 0.0
        self._step_interval_us = 0
        self._queue = []  # clear queue on stop

        if self.hold:
            self.hold_coils()
        else:
            self.release()

    # -----------------------------
    # Public: queueing
    # -----------------------------

    def queue_move(self, steps=None, target=None, degrees=None, revs=None,
                   speed_sps=500, accel_sps2=1000):
        """
        Add a move to the internal FIFO queue. The motor will execute queued moves
        one after another when you call update().

        Provide ONE of:
          - steps (relative move)
          - target (absolute position in steps)
          - degrees (relative degrees)
          - revs (relative revolutions)

        speed_sps: cruise speed in steps/sec
        accel_sps2: acceleration in steps/sec^2
        """
        if degrees is not None:
            steps = self.steps_for_degrees(degrees)
        elif revs is not None:
            steps = self.steps_for_revs(revs)

        self._queue.append({
            "steps": steps,
            "target": target,
            "speed_sps": float(speed_sps),
            "accel_sps2": float(accel_sps2),
        })

    # -----------------------------
    # Public: start a non-blocking move
    # -----------------------------

    def start_move(self, steps=None, target=None, *, speed_sps=500, accel_sps2=1000):
        """
        Start a move (non-blocking). Call update() repeatedly to execute.

        Provide either:
          - steps: relative steps (+/-)
          - target: absolute target position in steps
        """
        if self._busy:
            # If already moving, queue it instead
            self.queue_move(steps=steps, target=target, speed_sps=speed_sps, accel_sps2=accel_sps2)
            return

        if target is not None:
            steps = int(target) - int(self.position)
        elif steps is None:
            steps = 0
        else:
            steps = int(steps)

        if steps == 0:
            # Nothing to do
            if self.hold:
                self.hold_coils()
            else:
                self.release()
            return

        # Backlash compensation if direction changed
        dir_sign = 1 if steps > 0 else -1
        if self.backlash_steps and self._last_dir and (dir_sign != self._last_dir):
            # Take up lash by adding a small extra move in the new direction
            if self.debug:
                print("Backlash compensation:", self.backlash_steps, "steps")
            steps += (self.backlash_steps * dir_sign)
        self._last_dir = dir_sign

        self._dir = dir_sign
        self._remaining = steps
        self._target = self.position + steps

        self._max_speed_sps, self._accel_sps2, self._steps_accel, self._steps_cruise = \
            self._plan_profile(steps, speed_sps, accel_sps2)

        self._steps_done = 0
        self._total_steps = abs(int(steps))

        # Start from 0 speed; schedule first step immediately
        self._speed_sps = 0.0
        self._busy = True
        self._next_step_us = time.ticks_us()  # now

        if self.debug:
            print("Start move:", steps, "vmax:", self._max_speed_sps, "a:", self._accel_sps2,
                  "accel_steps:", self._steps_accel, "cruise_steps:", self._steps_cruise)

    # -----------------------------
    # Public: blocking moves (simple)
    # -----------------------------

    def move(self, steps, *, speed_sps=500, accel_sps2=1000):
        """Blocking relative move. Returns when done."""
        self.start_move(steps=steps, speed_sps=speed_sps, accel_sps2=accel_sps2)
        while self._busy:
            self.update()

    def move_to(self, target, *, speed_sps=500, accel_sps2=1000):
        """Blocking absolute move-to position in steps."""
        self.start_move(target=target, speed_sps=speed_sps, accel_sps2=accel_sps2)
        while self._busy:
            self.update()

    def rotate_degrees(self, degrees, *, speed_sps=500, accel_sps2=1000):
        """Blocking relative degrees."""
        self.move(self.steps_for_degrees(degrees), speed_sps=speed_sps, accel_sps2=accel_sps2)

    def rotate_revs(self, revs, *, speed_sps=500, accel_sps2=1000):
        """Blocking relative revolutions."""
        self.move(self.steps_for_revs(revs), speed_sps=speed_sps, accel_sps2=accel_sps2)

    # -----------------------------
    # Non-blocking engine: update()
    # -----------------------------

    def update(self):
        """
        Call frequently to advance motion (non-blocking).
        Also executes queued moves.
        """

        # If not busy, start next queued move if available
        if not self._busy:
            if self._queue:
                item = self._queue.pop(0)
                self.start_move(
                    steps=item.get("steps", None),
                    target=item.get("target", None),
                    speed_sps=item.get("speed_sps", 500),
                    accel_sps2=item.get("accel_sps2", 1000),
                )
            else:
                # idle
                return

        # Busy: check timing for next step
        now = time.ticks_us()
        if time.ticks_diff(now, self._next_step_us) < 0:
            # not time yet
            return

        # Determine how many steps remain to decide accel/cruise/decel
        steps_left = self._total_steps - self._steps_done

        # Decide target speed based on trapezoidal profile
        if self._steps_done < self._steps_accel:
            # accelerating
            # v = sqrt(2*a*s) style, but we implement incremental acceleration per step interval
            target_speed = self._max_speed_sps
            phase = "accel"
        elif self._steps_done < (self._steps_accel + self._steps_cruise):
            # cruising
            target_speed = self._max_speed_sps
            phase = "cruise"
        else:
            # decelerating: slow down so we stop at target
            # approximate required speed: v = sqrt(2*a*steps_left)
            target_speed = (2.0 * self._accel_sps2 * max(steps_left, 1)) ** 0.5
            if target_speed > self._max_speed_sps:
                target_speed = self._max_speed_sps
            phase = "decel"

        # Update current speed toward target speed
        # We increment speed by a small amount each step (discrete-time approximation)
        # dv per step depends on acceleration and dt, but dt depends on v. We'll use a stable clamp:
        # dv = a / v (since dt ~ 1/v for steps), guard v=0 with a small kick.
        if self._speed_sps < 1.0:
            self._speed_sps = 1.0  # kick to start

        # accelerate/decelerate
        if phase == "decel":
            # allow speed to fall down toward target_speed
            if self._speed_sps > target_speed:
                # approximate dv
                dv = self._accel_sps2 / self._speed_sps
                self._speed_sps = max(target_speed, self._speed_sps - dv)
        else:
            # accel/cruise: rise up toward max
            if self._speed_sps < target_speed:
                dv = self._accel_sps2 / self._speed_sps
                self._speed_sps = min(target_speed, self._speed_sps + dv)

        # Convert speed to step interval
        # interval_us = 1e6 / steps_per_second
        if self._speed_sps < 1.0:
            self._speed_sps = 1.0
        interval_us = int(1000000.0 / self._speed_sps)

        # Step once
        ok = self._step_once(self._dir)
        if not ok:
            # stop() already called if needed
            return

        # Update step counters
        self._steps_done += 1

        # Schedule next step
        self._next_step_us = time.ticks_add(now, interval_us)

        # Check completion
        if self._steps_done >= self._total_steps:
            self._busy = False
            if self.debug:
                print("Move complete. pos:", self.position)

            # At end of move: hold or release
            if self.hold:
                self.hold_coils()
            else:
                self.release()

    # -----------------------------
    # Homing (optional limit switch)
    # -----------------------------

    def home(self, switch_pin, *,
             direction=-1,
             speed_sps=300,
             accel_sps2=800,
             pull=Pin.PULL_UP,
             active_level=0,
             backoff_steps=50,
             set_position=0):
        """
        Blocking homing routine using a limit switch.
        switch_pin: GPIO number for the limit switch input
        direction: which direction to move to hit the switch (-1 or +1)
        pull: Pin.PULL_UP typically, depends on your wiring
        active_level: 0 if switch pulls to GND when pressed, 1 if pulls to VCC
        backoff_steps: after hitting switch, back off a bit to release it
        set_position: position value (steps) to assign after homing (usually 0)

        Wiring tip (common):
          - switch between GPIO and GND, enable PULL_UP, active_level=0
        """
        sw = Pin(switch_pin, Pin.IN, pull)

        def pressed():
            return sw.value() == active_level

        # If already pressed, back off first
        if pressed():
            self.move(backoff_steps * (-direction), speed_sps=speed_sps, accel_sps2=accel_sps2)

        # Move until pressed (safety: do it in chunks)
        # You can also set soft limits to avoid infinite travel.
        while not pressed():
            self.start_move(steps=200 * direction, speed_sps=speed_sps, accel_sps2=accel_sps2)
            while self.is_busy():
                self.update()
                if pressed():
                    self.stop()
                    break

        # Back off to release switch
        if backoff_steps:
            self.move(backoff_steps * (-direction), speed_sps=speed_sps, accel_sps2=accel_sps2)

        # Set position reference
        self.position = int(set_position)

        if self.debug:
            print("Homed. position set to", self.position)

    # -----------------------------
    # Utility helpers
    # -----------------------------

    def set_position(self, pos_steps):
        """Force-set current position without moving (e.g. after calibration)."""
        self.position = int(pos_steps)

    def get_position_degrees(self):
        """Current position as degrees (may exceed 360 if multiple revolutions)."""
        return self.degrees_for_steps(self.position)

    def get_position_revs(self):
        """Current position as revolutions."""
        return float(self.position) / float(self.steps_per_rev)