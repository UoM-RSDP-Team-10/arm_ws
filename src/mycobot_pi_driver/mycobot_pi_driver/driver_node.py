"""ROS 2 driver for the myCobot 280 Pi + adaptive gripper, built on pymycobot.

It offers the same interfaces as the simulated ros2_controllers, so MoveIt and the
pick-and-place node do not change between sim and hardware:

  /arm_controller/follow_joint_trajectory      control_msgs/action/FollowJointTrajectory
  /gripper_action_controller/gripper_cmd       control_msgs/action/GripperCommand
  /joint_states                                sensor_msgs/msg/JointState (measured)

Trajectories are streamed to the firmware with send_angles() in fresh mode (latest command
wins), sampled at `command_rate` Hz, then the driver waits until the measured joints are
within `goal_tolerance_deg` of the last point.

connection:
  serial  run on the Pi, talks to /dev/ttyAMA0 (default)
  socket  run on the laptop, talks to pymycobot's socket server on the Pi
  fake    no hardware, simulated arm (for testing the real-hardware launch path)
"""
import math
import threading
import time

import rclpy
from control_msgs.action import FollowJointTrajectory, GripperCommand
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState

ARM_JOINTS = ["joint2_to_joint1", "joint3_to_joint2", "joint4_to_joint3",
              "joint5_to_joint4", "joint6_to_joint5", "joint6output_to_joint6"]
GRIPPER_JOINT = "gripper_controller"


def interpolate(points, t):
    """Linear interpolation of trajectory positions at time t (s); clamps to the ends."""
    if t <= points[0][0]:
        return list(points[0][1])
    for (t0, q0), (t1, q1) in zip(points, points[1:]):
        if t <= t1:
            s = (t - t0) / (t1 - t0) if t1 > t0 else 1.0
            return [a + s * (b - a) for a, b in zip(q0, q1)]
    return list(points[-1][1])


def stream_speed_for(q_a, q_b, dt, gain, lo, hi):
    """pymycobot speed (1-100) that covers the step q_a -> q_b in about dt seconds.

    A fixed speed makes the servos reach each streamed target early and wait for the next one,
    which looks like stop and go on slow trajectories. Scaling the speed with the trajectory's own
    speed keeps them moving. `gain` is speed units per deg/s of the fastest joint.
    """
    fastest = max(abs(b - a) for a, b in zip(q_a, q_b)) / dt
    # Round down: an arm slightly slower than the plan keeps moving, a faster one arrives early and waits.
    return int(min(hi, max(lo, math.floor(gain * math.degrees(fastest)))))


def keypoints(points, tol, max_dt):
    """Indices of the points worth sending as separate commands (corners and queue modes).

    Keeps the corners of the joint-space path (Ramer-Douglas-Peucker: a point is dropped when it is
    within `tol` rad of the straight line between its neighbours, which is how the firmware moves
    between two commands) plus a point at least every `max_dt` s (0: no limit), always the first
    and last.
    """
    keep = {0, len(points) - 1}
    stack = [(0, len(points) - 1)]
    while stack:
        i, j = stack.pop()
        a, b = points[i][1], points[j][1]
        chord = [y - x for x, y in zip(a, b)]
        norm2 = sum(c * c for c in chord)
        worst, worst_k = 0.0, None
        for k in range(i + 1, j):
            p = points[k][1]
            s = sum((x - y) * c for x, y, c in zip(p, a, chord)) / norm2 if norm2 > 0 else 0.0
            s = min(1.0, max(0.0, s))
            dev = max(abs(x - (y + s * c)) for x, y, c in zip(p, a, chord))
            if dev > worst:
                worst, worst_k = dev, k
        if worst_k is not None and worst > tol:
            keep.add(worst_k)
            stack += [(i, worst_k), (worst_k, j)]
    idx, last = [], None
    for k in range(len(points)):
        if k in keep or (max_dt > 0 and points[k][0] - points[last][0] >= max_dt):
            idx.append(k)
            last = k
    return idx


class MyCobotDriver(Node):
    def __init__(self):
        super().__init__("mycobot_driver")
        p = self.declare_parameter
        # speeds may arrive as 6 or 6.0 (yaml vs command line): accept both
        num = lambda name, default: float(p(name, default, ParameterDescriptor(dynamic_typing=True)).value)
        self.connection = p("connection", "serial").value
        self.port = p("port", "/dev/ttyAMA0").value
        self.baud = p("baud", 1000000).value
        self.host = p("host", "10.3.14.59").value
        self.socket_port = p("socket_port", 9000).value
        self.state_rate = num("state_rate", 10.0)
        self.command_rate = num("command_rate", 10.0)
        self.stream_speed = num("stream_speed", 15)
        self.final_speed = num("final_speed", 5)
        self.speed_gain = num("speed_gain", 0.2)
        self.min_stream_speed = num("min_stream_speed", 1)
        self.motion_mode = p("motion_mode", "stream").value  # stream | corners | queue
        self.monitor_motion = p("monitor_motion", False).value  # also read the arm while it moves (measurements)
        self.segment_tolerance = math.radians(num("segment_tolerance_deg", 3.0))
        self.segment_max = num("segment_max", 0.0)
        self.segment_lead = num("segment_lead", 0.0)
        self.goal_tolerance = math.radians(p("goal_tolerance_deg", 3.0).value)
        self.still_tolerance = math.radians(num("still_tolerance_deg", 0.3))
        self.start_tolerance = math.radians(p("start_tolerance_deg", 10.0).value)
        self.settle_timeout = p("settle_timeout", 4.0).value
        self.max_joint_velocity = p("max_joint_velocity", 1.5).value
        self.lower = [math.radians(v) for v in p("lower_limits_deg", [-165.0, -135.0, -150.0, -145.0, -155.0, -175.0]).value]
        self.upper = [math.radians(v) for v in p("upper_limits_deg", [165.0, 135.0, 150.0, 145.0, 160.0, 175.0]).value]
        # firmware angle = model angle + offset; use to correct a zero offset measured in the lab
        self.offsets = [math.radians(v) for v in p("joint_offsets_deg", [0.0] * 6).value]
        self.gripper_closed = p("gripper_closed_position", -0.74).value
        self.gripper_open = p("gripper_open_position", 0.15).value
        self.gripper_type = p("gripper_type", 1).value  # 1 = adaptive gripper
        self.gripper_speed = p("gripper_speed", 80).value
        self.gripper_timeout = p("gripper_timeout", 3.0).value
        self.dry_run = p("dry_run", False).value

        self.lock = threading.Lock()  # one serial transaction at a time
        self.mc = self._connect()
        self.q = None  # last measured arm joints (model convention, rad)
        self.q_cmd = None  # commanded arm joints, published instead of readings while a trajectory runs
        self.gripper_q = self.gripper_open
        self.active = False
        self._state_count = 0

        cb = ReentrantCallbackGroup()
        self.js_pub = self.create_publisher(JointState, "joint_states", 10)
        self.create_timer(1.0 / self.state_rate, self._publish_state, callback_group=cb)
        self.arm_server = ActionServer(
            self, FollowJointTrajectory, "arm_controller/follow_joint_trajectory",
            execute_callback=self._execute_trajectory, goal_callback=self._accept_one,
            cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=cb)
        self.gripper_server = ActionServer(
            self, GripperCommand, "gripper_action_controller/gripper_cmd",
            execute_callback=self._execute_gripper, goal_callback=self._accept_one,
            cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=cb)
        mode = " (DRY RUN: commands are logged, not sent)" if self.dry_run else ""
        self.get_logger().info(f"myCobot driver ready, connection={self.connection}{mode}")

    # ---------- hardware access ----------
    def _connect(self):
        if self.connection == "fake":
            from mycobot_pi_driver.fake_mycobot import FakeMyCobot280
            mc = FakeMyCobot280(start_angles=[0.0, -30.0, -60.0, 0.0, 0.0, 0.0])
        elif self.connection == "socket":
            from pymycobot import MyCobot280Socket
            mc = MyCobot280Socket(self.host, self.socket_port)
        else:
            from pymycobot import MyCobot280
            mc = MyCobot280(self.port, self.baud)
        time.sleep(0.1)
        if mc.is_power_on() == 0:
            self.get_logger().warn("servos were powered off, powering on")
            mc.power_on()
            time.sleep(0.5)
        mc.set_fresh_mode(0 if self.motion_mode == "queue" else 1)  # 0: run commands in order
        time.sleep(0.05)
        for name in ("get_system_version", "get_fresh_mode", "check_async_or_sync"):
            fn = getattr(mc, name, None)
            if fn is not None:
                try:
                    self.get_logger().info(f"firmware {name}: {fn()}")
                except Exception as e:
                    self.get_logger().warn(f"firmware {name} failed: {e!r}")
        return mc

    def _query(self, fn, *args):
        """Call a pymycobot function that waits for a reply.

        The firmware also answers every send_angles, which the streaming loop sends without
        waiting. Those answers pile up in the serial buffer and a later query reads one of them
        instead of its own reply (and fails, or returns old angles), so drop them first.
        """
        with self.lock:
            port = getattr(self.mc, "_serial_port", None)
            if port is not None:
                port.reset_input_buffer()
            return fn(*args)

    def _read_joints(self):
        """Measured arm joints in the model convention, or None if the read failed."""
        angles = self._query(self.mc.get_angles)
        if not isinstance(angles, list) or len(angles) != 6 or not all(isinstance(a, (int, float)) for a in angles):
            return None
        return [math.radians(a) - o for a, o in zip(angles, self.offsets)]

    def _read_gripper(self):
        v = self._query(self.mc.get_gripper_value, self.gripper_type)
        if not isinstance(v, (int, float)) or not 0 <= v <= 100:
            return None
        return self.gripper_closed + (self.gripper_open - self.gripper_closed) * v / 100.0

    def _send_joints(self, q, speed):
        degrees = [round(math.degrees(a + o), 2) for a, o in zip(q, self.offsets)]
        if self.dry_run:
            self.get_logger().info(f"[dry run] send_angles({degrees}, {speed})", throttle_duration_sec=0.5)
            return
        with self.lock:
            try:
                self.mc.send_angles(degrees, int(speed), _async=True)  # pymycobot >= 4: don't wait for a reply
            except TypeError:
                self.mc.send_angles(degrees, int(speed))  # pymycobot 3.x has no _async

    def _stop(self):
        self._query(self.mc.stop)
        if self.motion_mode == "queue" and hasattr(self.mc, "clear_queue"):
            self._query(self.mc.clear_queue)

    # ---------- state ----------
    def _publish_state(self):
        # Reading the angles while the arm moves competes with the motion commands on the servo bus
        # and makes the motion stutter, so during a motion publish the commanded position instead;
        # the execute loops read the arm themselves when it matters.
        if not self.active or self.connection == "fake" or self.monitor_motion:
            if not self.lock.acquire(blocking=False):
                return  # serial busy with a command; skip this cycle
            self.lock.release()
            q = self._read_joints()
            if q is not None:
                self.q = q
        self._state_count += 1
        if self._state_count % 5 == 0 and not self.active:
            g = self._read_gripper()
            if g is not None:
                self.gripper_q = g
        if self.q is None:
            self.get_logger().warn("no joint reading from the arm yet", throttle_duration_sec=2.0)
            return
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ARM_JOINTS + [GRIPPER_JOINT]
        msg.position = list(self.q_cmd if self.q_cmd is not None else self.q) + [self.gripper_q]
        self.js_pub.publish(msg)

    # ---------- actions ----------
    def _accept_one(self, _goal):
        if self.active:
            self.get_logger().error("rejecting goal: another motion is still running")
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _check_trajectory(self, traj):
        if sorted(traj.joint_names) != sorted(ARM_JOINTS):
            return f"expected joints {ARM_JOINTS}, got {list(traj.joint_names)}"
        if not traj.points:
            return "trajectory has no points"
        order = [list(traj.joint_names).index(n) for n in ARM_JOINTS]
        pts = []
        for pt in traj.points:
            t = pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9
            q = [pt.positions[i] for i in order]
            for j, (v, lo, hi) in enumerate(zip(q, self.lower, self.upper)):
                if not lo - 1e-3 <= v <= hi + 1e-3:
                    return f"{ARM_JOINTS[j]} = {math.degrees(v):.1f} deg is outside [{math.degrees(lo):.0f}, {math.degrees(hi):.0f}]"
            pts.append((t, q))
        for (t0, q0), (t1, q1) in zip(pts, pts[1:]):
            if t1 < t0:
                return "time_from_start is not increasing"
            if t1 > t0:
                vmax = max(abs(b - a) for a, b in zip(q0, q1)) / (t1 - t0)
                if vmax > self.max_joint_velocity:
                    return f"joint velocity {vmax:.2f} rad/s exceeds max_joint_velocity {self.max_joint_velocity}"
        return pts

    def _execute_trajectory(self, goal_handle):
        result = FollowJointTrajectory.Result()
        self.active = True
        try:
            pts = self._check_trajectory(goal_handle.request.trajectory)
            if isinstance(pts, str):
                self.get_logger().error(f"trajectory rejected: {pts}")
                result.error_code = FollowJointTrajectory.Result.INVALID_GOAL
                result.error_string = pts
                goal_handle.abort()
                return result
            q_now = self._read_joints() or self.q
            if q_now is None:
                result.error_code = FollowJointTrajectory.Result.INVALID_GOAL
                result.error_string = "no joint reading from the arm"
                goal_handle.abort()
                return result
            dev = max(abs(a - b) for a, b in zip(pts[0][1], q_now))
            if dev > self.start_tolerance:
                msg = f"trajectory starts {math.degrees(dev):.1f} deg away from the arm's position"
                self.get_logger().error(msg)
                result.error_code = FollowJointTrajectory.Result.INVALID_GOAL
                result.error_string = msg
                goal_handle.abort()
                return result

            duration = pts[-1][0]
            self.get_logger().info(f"executing trajectory: {len(pts)} points, {duration:.2f} s")
            feedback = FollowJointTrajectory.Feedback()
            feedback.joint_names = ARM_JOINTS
            period = 1.0 / self.command_rate
            # The firmware does not blend commands: each send_angles is a move that ends at rest.
            # corners/queue send one command per straight stretch of the joint-space path instead
            # of streaming, so a straight move is a single smooth firmware move.
            segmented = self.motion_mode in ("corners", "queue")
            if segmented:
                keys = [pts[k] for k in keypoints(pts, self.segment_tolerance, self.segment_max)]
                self.get_logger().info(f"{self.motion_mode} mode: {len(keys) - 1} command(s)")
                if self.motion_mode == "queue" and hasattr(self.mc, "clear_queue"):
                    self._query(self.mc.clear_queue)
                next_key = 1
            t_start = time.monotonic()
            while True:
                if goal_handle.is_cancel_requested:
                    self._stop()
                    self.get_logger().warn("trajectory cancelled, arm stopped")
                    goal_handle.canceled()
                    return result
                t = time.monotonic() - t_start
                q_des = interpolate(pts, t)
                if self.connection != "fake" and not self.monitor_motion:
                    self.q_cmd = q_des
                if segmented:
                    # Send each command when the previous segment is due to end (minus segment_lead).
                    while next_key < len(keys) and t >= keys[next_key - 1][0] - self.segment_lead:
                        (t0, q0), (t1, q1) = keys[next_key - 1], keys[next_key]
                        self._send_joints(q1, stream_speed_for(q0, q1, max(t1 - t0, 1e-3), self.speed_gain,
                                                               self.min_stream_speed, self.stream_speed))
                        next_key += 1
                else:
                    q_ahead = interpolate(pts, t + period)  # aim one step ahead so the servos never wait
                    self._send_joints(q_ahead, stream_speed_for(q_des, q_ahead, period, self.speed_gain,
                                                                self.min_stream_speed, self.stream_speed))
                feedback.desired.positions = q_des
                if self.q is not None:
                    feedback.actual.positions = list(self.q)
                    feedback.error.positions = [d - a for d, a in zip(q_des, self.q)]
                goal_handle.publish_feedback(feedback)
                if t >= duration:
                    break
                time.sleep(max(0.0, period - ((time.monotonic() - t_start) - t)))

            # Settle on the final point.
            q_goal = pts[-1][1]
            if not segmented:  # otherwise the goal is already the last command sent
                self._send_joints(q_goal, self.final_speed)
            t_end = time.monotonic() + self.settle_timeout
            err = q_prev = None
            while time.monotonic() < t_end:
                if goal_handle.is_cancel_requested:
                    self._stop()
                    goal_handle.canceled()
                    return result
                q = self._read_joints()
                if q is not None:
                    self.q, self.q_cmd = q, None
                    err = max(abs(a - b) for a, b in zip(q, q_goal))
                    # Done once close to the goal AND no longer moving: reporting success while the
                    # arm still creeps in lets the next step (e.g. attaching the object) start early.
                    still = q_prev is not None and max(abs(a - b) for a, b in zip(q, q_prev)) <= self.still_tolerance
                    q_prev = q
                    if (err <= self.goal_tolerance and still) or self.dry_run:
                        goal_handle.succeed()
                        result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
                        return result
                time.sleep(0.25)  # sparse reads: frequent ones slow the arm down
            msg = (f"arm did not reach the goal within {self.settle_timeout:.1f} s "
                   f"(max error {math.degrees(err):.1f} deg)" if err is not None else "no joint reading while settling")
            self.get_logger().error(msg)
            result.error_code = FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED
            result.error_string = msg
            goal_handle.abort()
            return result
        except Exception as e:  # never leave the action hanging on a serial error
            self.get_logger().error(f"trajectory execution failed: {e!r}")
            try:
                self._stop()
            except Exception:
                pass
            result.error_code = FollowJointTrajectory.Result.INVALID_GOAL
            result.error_string = repr(e)
            goal_handle.abort()
            return result
        finally:
            self.q_cmd = None
            self.active = False

    def _execute_gripper(self, goal_handle):
        result = GripperCommand.Result()
        self.active = True
        try:
            target = goal_handle.request.command.position
            span = self.gripper_open - self.gripper_closed
            value = int(round(100.0 * (target - self.gripper_closed) / span))
            value = max(0, min(100, value))
            self.get_logger().info(f"gripper -> {target:+.3f} rad (value {value})")
            if self.dry_run:
                self.get_logger().info(f"[dry run] set_gripper_value({value}, {self.gripper_speed})")
            else:
                self._query(self.mc.set_gripper_value, value, int(self.gripper_speed), self.gripper_type)
            t_end = time.monotonic() + self.gripper_timeout
            time.sleep(0.3)
            while time.monotonic() < t_end and not self.dry_run:
                moving = self._query(self.mc.is_gripper_moving)
                if moving == 0:
                    break
                time.sleep(0.1)
            g = self._read_gripper()
            if g is not None:
                self.gripper_q = g
            result.position = self.gripper_q
            result.reached_goal = abs(self.gripper_q - target) <= 0.05 * span
            # The adaptive gripper stops on the object: not reaching a closing target is a grasp.
            result.stalled = not result.reached_goal
            goal_handle.succeed()
            return result
        except Exception as e:
            self.get_logger().error(f"gripper command failed: {e!r}")
            goal_handle.abort()
            return result
        finally:
            self.active = False


def main():
    rclpy.init()
    node = MyCobotDriver()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node._stop()
        except Exception:
            pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
