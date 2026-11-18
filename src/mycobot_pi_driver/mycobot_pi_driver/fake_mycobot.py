"""Stand-in for pymycobot.MyCobot280 so the driver can be tested without the arm.

Models what the lab tests showed about the real firmware (v7.2):
- every send_angles is its own move: all joints travel the straight joint-space line to the target
  together, with a trapezoidal speed profile that starts and ends at rest (no blending);
- the fastest joint cruises at about deg_per_speed deg/s per speed unit (measured: speed 6 ~ 3 deg/s);
- fresh mode 1: a new command replaces the current move, which restarts from rest where the arm is;
- fresh mode 0: commands queue up, with a short settling pause between them.
The acceleration and the settling pause are guesses, not measurements.
"""
import math
import threading
import time


class FakeMyCobot280:
    def __init__(self, start_angles=None, deg_per_speed=0.5, accel_dps2=40.0, settle_pause=0.3, gripper_start=100):
        self._angles = list(start_angles or [0.0] * 6)
        self._move = None  # (start angles, target angles, fastest joint distance, cruise speed, start time)
        self._queue = []
        self._fresh = 1
        self._deg_per_speed = deg_per_speed
        self._accel = accel_dps2
        self._settle_pause = settle_pause
        self._idle_since = time.monotonic()
        self._gripper = float(gripper_start)
        self._gripper_target = float(gripper_start)
        self._gripper_speed = 50
        self._lock = threading.Lock()
        self._running = True
        threading.Thread(target=self._loop, daemon=True).start()

    def _start(self, target, speed):
        dist = max(abs(b - a) for a, b in zip(self._angles, target))
        vmax = self._deg_per_speed * max(1, min(100, int(speed)))
        self._move = (list(self._angles), list(target), dist, vmax, time.monotonic())

    def _travelled(self, dist, vmax, t):
        """Distance covered by the fastest joint after t s of a rest-to-rest trapezoid; None when done."""
        a = self._accel
        t_acc = min(vmax / a, math.sqrt(dist / a))
        v = a * t_acc
        t_cruise = max(0.0, (dist - a * t_acc ** 2) / v) if v > 0 else 0.0
        total = 2 * t_acc + t_cruise
        if t >= total:
            return None
        if t < t_acc:
            return 0.5 * a * t * t
        if t < t_acc + t_cruise:
            return 0.5 * a * t_acc ** 2 + v * (t - t_acc)
        td = total - t
        return dist - 0.5 * a * td * td

    def _loop(self, dt=0.01):
        while self._running:
            with self._lock:
                now = time.monotonic()
                if self._move is not None:
                    start, target, dist, vmax, t0 = self._move
                    d = self._travelled(dist, vmax, now - t0) if dist > 1e-6 else None
                    if d is None:
                        self._angles = list(target)
                        self._move = None
                        self._idle_since = now
                    else:
                        s = d / dist
                        self._angles = [a + s * (b - a) for a, b in zip(start, target)]
                elif self._queue and now - self._idle_since >= self._settle_pause:
                    self._start(*self._queue.pop(0))
                gstep = 200.0 * self._gripper_speed / 100.0 * dt
                gerr = self._gripper_target - self._gripper
                self._gripper += max(-gstep, min(gstep, gerr))
            time.sleep(dt)

    # --- subset of the pymycobot API used by the driver ---
    def set_fresh_mode(self, mode):
        with self._lock:
            self._fresh = int(mode)
        return 1

    def get_fresh_mode(self):
        return self._fresh

    def is_power_on(self):
        return 1

    def power_on(self):
        return 1

    def get_angles(self):
        with self._lock:
            return [round(a, 2) for a in self._angles]

    def send_angles(self, angles, speed, _async=False):
        with self._lock:
            if self._fresh:
                self._queue = []
                self._start(angles, speed)  # restarts from rest where the arm is now
            else:
                self._queue.append((list(angles), speed))

    def clear_queue(self):
        with self._lock:
            self._queue = []
        return 1

    def stop(self):
        with self._lock:
            self._queue = []
            self._move = None

    def set_gripper_value(self, value, speed, gripper_type=None):
        with self._lock:
            self._gripper_target = float(value)
            self._gripper_speed = max(1, min(100, int(speed)))
        return 1

    def get_gripper_value(self, gripper_type=None):
        with self._lock:
            return int(round(self._gripper))

    def is_gripper_moving(self):
        with self._lock:
            return int(abs(self._gripper_target - self._gripper) > 0.5)

    def close(self):
        self._running = False
