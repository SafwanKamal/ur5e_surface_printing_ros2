#!/usr/bin/env python3

"""Pulse and volume APIs sharing one exclusive serial backend."""

import json
import math
import queue
import time

import rclpy
import serial

from rclpy.action import (
    ActionServer,
    CancelResponse,
    GoalResponse,
)
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import (
    ExternalShutdownException,
    MultiThreadedExecutor,
)
from rclpy.node import Node

from std_msgs.msg import Empty, String
from std_srvs.srv import Trigger

from syringe_interfaces.action import (
    DispenseVolume,
    MovePlunger,
    CyclePlunger,
)
from syringe_interfaces.srv import (
    SetExtrusion,
    StartCyclicExtrusion,
    SetFlow,
    ForceControl,
)

from .timing import MegaClock
from .cycles import V4, V5, V6, V7, MANUAL_LIMIT_S, cycle_command
from .calibration import Calibration
from .serial_backend import SerialBackend
from .motion_profile import move_duration


class SyringeSerialNode(Node):
    def __init__(self):
        super().__init__("syringe_serial_node")

        defaults = {
            "port": "/dev/ttyACM0",
            "baud_rate": 115200,
            "startup_timeout_sec": 5.0,
            "ack_timeout_sec": 1.0,
            "move_timeout_margin_sec": 3.0,
            "heartbeat_period_sec": 0.2,
            "maximum_step_rate_hz": 5000.0,
            "pulses_per_ml": 555.555556,
            "pulses_per_mm": 203.006329,
            "extrusion_direction": -1,
        }

        for name, value in defaults.items():
            self.declare_parameter(name, value)

        def parameter(name):
            return self.get_parameter(name).value

        self.cal = Calibration(
            pulses_per_ml=float(parameter("pulses_per_ml")),
            extrusion_direction=int(
                parameter("extrusion_direction")
            ),
            maximum_step_rate_hz=float(
                parameter("maximum_step_rate_hz")
            ),
        )

        self.margin = float(
            parameter("move_timeout_margin_sec")
        )

        for name in (
            "startup_timeout_sec",
            "ack_timeout_sec",
            "move_timeout_margin_sec",
            "heartbeat_period_sec",
            "pulses_per_mm",
        ):
            value = float(parameter(name))

            if not math.isfinite(value) or value <= 0:
                raise ValueError(
                    f"{name} must be finite and positive"
                )

        if float(parameter("heartbeat_period_sec")) > 0.5:
            raise ValueError(
                "heartbeat_period_sec must be <= 0.5 "
                "for the 1.5-second watchdog"
            )

        self.group = ReentrantCallbackGroup()
        self.mega_clock = MegaClock(int(parameter("baud_rate")))
        self.last_sample = None
        self.lost_records = 0
        self.lines = queue.Queue(maxsize=1000)

        self.publisher = self.create_publisher(
            String,
            "syringe/status",
            10,
        )

        port = serial.Serial(
            str(parameter("port")),
            int(parameter("baud_rate")),
            timeout=0.05,
            write_timeout=0.5,
        )

        try:
            deadline = (
                time.monotonic()
                + float(parameter("startup_timeout_sec"))
            )

            pending = bytearray()
            ready = False
            protocol = None

            while time.monotonic() < deadline and not ready:
                pending.extend(port.read(256))

                while b"\n" in pending:
                    line, _, pending = pending.partition(b"\n")

                    if line.strip() in (b"READY SYRINGE_DEMO_V1",
                                        b"READY SYRINGE_STEPPER_RAMP_ENABLE_V3",
                                        f"READY {V4}".encode(), f"READY {V5}".encode(),
                                        f"READY {V6}".encode(), f"READY {V7}".encode(),
                                        f"READY {V7}_1".encode()):
                        protocol = line.strip().decode().split()[1]
                        if protocol == V7 + "_1":
                            protocol = V7  # same V7 commands and interlocks
                        ready = True

                if len(pending) > 4096:
                    raise RuntimeError(
                        "Invalid startup serial data"
                    )

            if not ready:
                raise RuntimeError(
                    "Arduino did not send a supported READY banner; "
                    "close Serial Monitor/other controllers, check USB, "
                    "then reset the Mega while this launch is waiting. "
                    "Supported firmware: stepper V7, V6, V5, V4, V3 and DEMO_V1"
                )

            if protocol == V7 and self.cal.extrusion_direction != -1:
                raise ValueError("V7 requires extrusion_direction -1")
            self.backend = SerialBackend(
                port,
                float(parameter("ack_timeout_sec")),
                float(parameter("heartbeat_period_sec")),
                self._status,
                protocol=protocol,
            )

            if not self.backend.stop():
                raise RuntimeError(
                    "Startup STOP was not acknowledged"
                )

            if not self.backend.restore_watchdog():
                raise RuntimeError("Could not restore the firmware host watchdog")

        except Exception:
            if hasattr(self, "backend"):
                self.backend.close()
            else:
                port.close()

            raise

        self.records = self.create_publisher(String, "syringe/record", 500)
        self.instrument_services = [
            self.create_service(Trigger, "syringe/" + name, self._instrument(command),
                                callback_group=self.group)
            for name, command in (("seek_top", "TOP"), ("seek_bottom", "BOTTOM"), ("tare", "TARE"),
                                  ("clear_travel", "CLEARTRAVEL"))
        ]
        self.force_service = self.create_service(
            ForceControl, "syringe/force", self._force, callback_group=self.group)
        self.timer = self.create_timer(
            0.05,
            self._publish,
        )

        self.health_timer = self.create_timer(
            0.25,
            self._health,
        )

        self.keepalive = self.create_subscription(
            Empty,
            "syringe/flow_keepalive",
            lambda message: self.backend.renew(),
            10,
        )

        self.stop_srv = self.create_service(
            Trigger,
            "syringe/stop",
            self._stop,
            callback_group=self.group,
        )

        self.pulse_srv = self.create_service(
            SetExtrusion,
            "syringe/set_extrusion",
            self._extrusion,
            callback_group=self.group,
        )

        self.cyclic_srv = self.create_service(
            StartCyclicExtrusion, "syringe/start_cyclic_extrusion",
            self._cyclic, callback_group=self.group,
        )

        self.flow_srv = self.create_service(
            SetFlow,
            "syringe/set_flow",
            self._flow,
            callback_group=self.group,
        )

        self.actions = []

        for action_type, name in (
            (MovePlunger, "move_plunger"),
            (DispenseVolume, "dispense_volume"),
            (CyclePlunger, "cycle_plunger"),
        ):
            self.actions.append(
                ActionServer(
                    self,
                    action_type,
                    "syringe/" + name,
                    execute_callback=(
                        lambda handle, v=action_type:
                        self._execute(handle, v)
                    ),
                    goal_callback=(
                        lambda goal, v=action_type:
                        self._goal(goal, v)
                    ),
                    cancel_callback=(
                        lambda handle:
                        CancelResponse.ACCEPT
                    ),
                    callback_group=self.group,
                )
            )

        self.get_logger().info(
            "Syringe controller is ready "
            f"({protocol}; direct MOVE steps Hz; pulse and volume APIs)"
        )

    def _instrument(self, command):
        def run(request, response):
            response.success, response.message = self.backend.instrument(command, 140)
            self._status("RESULT " + response.message)
            return response
        return run

    def _force(self, request, response):
        mn, hz, ms = request.millinewtons, request.max_hz, request.duration_ms
        if not 0 < mn < 40000 or (not request.calibrate and
                not (1 <= hz <= self.cal.maximum_step_rate_hz and 1 <= ms <= 1000000)):
            response.success, response.message = False, "Invalid force, duration or rate"
        else:
            command = f"CAL {mn}" if request.calibrate else f"PRESS {mn} {hz} {ms}"
            response.success, response.message = self.backend.instrument(command, ms / 1000 + 3)
        self._status("RESULT " + response.message)
        return response

    def _status(self, line):
        try:
            clock = self.get_clock()
            self.lines.put_nowait((time.time_ns(), line, time.monotonic_ns(),
                                   clock.now().nanoseconds, not clock.ros_time_is_active))
        except queue.Full:
            self.lost_records += 1

    def _publish(self):
        if self.lost_records:
            lost, self.lost_records = self.lost_records, 0
            self.records.publish(String(data=json.dumps([time.time_ns(), f"RECORDS_LOST {lost}", dict(monotonic_ns=time.monotonic_ns(), ros_time_ns=self.get_clock().now().nanoseconds)])))
        for _ in range(100):
            try:
                stamp, line, mono, ros, system_rate = self.lines.get_nowait()
            except queue.Empty:
                break

            meta = dict(monotonic_ns=mono, ros_time_ns=ros)
            if line.startswith("READY "):
                self.mega_clock.reset()
                self.last_sample = None
            if line.startswith("U"):
                try:
                    line, timing = self.mega_clock.decode(line, mono, ros, system_rate)
                    meta.update(timing)
                except ValueError as exc:
                    self.last_sample = None
                    line = "TELEMETRY_ERROR " + str(exc)
            if line.startswith("S "):
                try:
                    parts = line.split()
                    flags = int(parts[7])
                    self.last_sample = (mono, flags, int(parts[3]), int(parts[4]), int(parts[6]))
                except (ValueError, IndexError):
                    self.last_sample = None
            if line != "PONG":
                self.records.publish(String(data=json.dumps([stamp, line, meta])))
            if line.startswith(("S ", "TX ")):
                continue
            self.publisher.publish(
                String(data=line)
            )

    def _health(self):
        state = self.backend.snapshot()

        if state["fault"]:
            value = "FAULT " + state["fault"]
        elif state["moving"]:
            value = "MOVING"
        else:
            value = "IDLE"

        self.publisher.publish(
            String(data="STATE " + value)
        )

    def _stop(self, request, response):
        response.success = self.backend.stop()

        response.message = (
            "STOP acknowledged"
            if response.success
            else (
                "STOP unconfirmed; firmware watchdog is "
                "fallback; relaunch required"
            )
        )

        fault = self.backend.snapshot()["fault"]

        if fault:
            response.message += (
                "; fault remains latched: " + fault
            )

        if self.backend.protocol == V7:
            sample = self.last_sample
            if not sample or time.monotonic_ns()-sample[0] > 500_000_000:
                response.message += "; V7 unavailable: stale telemetry"
            else:
                _, flags, depth, span, mn = sample
                if flags not in (52, 56, 60) or not 0 < depth < span or mn >= 40000:
                    response.message += "; V7 unavailable: check tare, references, force and free travel"
        return response

    def _cyclic(self, request, response):
        try:
            if self.backend.protocol not in (V5, V6, V7):
                raise ValueError("Cyclic printing requires Mega V5 or newer firmware")
            a, b = request.push_steps, request.retract_steps
            if not (1 <= a <= 500000 and 1 <= b <= 500000 and
                    1 <= request.timeout_ms <= 3600000 and 1 <= request.step_rate_hz <= 5000):
                raise ValueError("Invalid cyclic print steps, timeout or frequency")
            rate = self.cal.rate(request.step_rate_hz)
            if request.check_only:
                response.success, response.message = True, "Cyclic settings accepted"
            else:
                push = self.cal.extrusion_direction * a
                response.success, response.message = self._leased_start(
                    f"CYCLE_RUN {push} {b} {request.timeout_ms} {rate}", True)
        except ValueError as error:
            response.success, response.message = False, str(error)
        return response

    def _start_flow(self, direction, rate, leased=True):
        if direction not in (-1, 1):
            return False, "direction must be -1 or +1"

        return self._leased_start(f"START {direction} {rate}", leased)

    def _leased_start(self, command, leased):
        owner = ("flow", object())

        lease = 2.0 if leased else None

        if not self.backend.reserve(owner, lease_sec=lease):
            return (
                False,
                "Controller busy or faulted; stop current "
                "motion or relaunch after fault; "
                + str(self.backend.snapshot()["fault"] or "reservation unavailable"),
            )

        success = self.backend.start(command, owner)

        if not success:
            self.backend.release(owner)

        return (
            success,
            "Flow started"
            if success
            else "Flow start failed or was stopped",
        )

    def _extrusion(self, request, response):
        if not request.enabled:
            return self._stop(request, response)

        try:
            rate = self.cal.rate(request.step_rate_hz)

            response.success, response.message = (
                self._start_flow(
                    request.direction,
                    rate,
                )
            )

        except ValueError as error:
            response.success = False
            response.message = str(error)

        return response

    def _flow(self, request, response):
        if not request.enabled:
            return self._stop(request, response)

        try:
            rate, effective = self.cal.flow(
                request.flow_ml_per_min
            )

            direction = (
                -self.cal.extrusion_direction
                if request.retract
                else self.cal.extrusion_direction
            )

            response.success, response.message = (
                self._start_flow(
                    direction,
                    rate,
                    leased=True,
                )
            )

            if response.success:
                response.effective_flow_ml_per_min = effective
                response.step_rate_hz = float(rate)

        except ValueError as error:
            response.success = False
            response.message = str(error)

        return response

    def _convert(self, goal, kind):
        if kind is CyclePlunger:
            return cycle_command(goal, self.cal, self.backend.protocol)
        if kind is DispenseVolume:
            steps = self.cal.volume(goal.volume_ml)

            rate, effective = self.cal.flow(
                goal.flow_ml_per_min
            )

        else:
            steps = goal.steps

            if steps == 0 or abs(steps) > 2147483647:
                raise ValueError(
                    "steps must be nonzero and within "
                    "+/-2147483647"
                )

            rate = self.cal.rate(goal.step_rate_hz)

            effective = (
                rate * 60.0 / self.cal.pulses_per_ml
            )

        duration = move_duration(steps, rate)
        limit = 100 if kind is DispenseVolume or self.backend.protocol == "SYRINGE_DEMO_V1" else MANUAL_LIMIT_S
        if duration > limit:
            raise ValueError(f"Move exceeds the {limit}-second run-time limit")
        return f"MOVE {steps} {rate}", steps, duration, effective

    def _goal(self, goal, kind):
        try:
            self._convert(goal, kind)

        except ValueError as error:
            self.get_logger().warning(str(error))
            return GoalResponse.REJECT

        # Reserve before the execute callback is scheduled.
        if self.backend.reserve("action"):
            return GoalResponse.ACCEPT

        return GoalResponse.REJECT

    def _execute(self, handle, kind):
        volume = kind is DispenseVolume
        result = kind.Result()

        command, steps, duration, effective = self._convert(
            handle.request,
            kind,
        )

        if volume:
            result.commanded_steps = steps
            result.effective_flow_ml_per_min = effective

        success = False
        canceled = False
        message = "Movement failed"
        count = 0

        try:
            if handle.is_cancel_requested:
                confirmed = self.backend.stop()
                canceled = confirmed

                message = (
                    "Canceled before movement"
                    if confirmed
                    else "Cancel STOP unconfirmed"
                )

            elif not self.backend.start(
                command,
                "action",
            ):
                message = (
                    self.backend.snapshot()["fault"] or self.backend.rejection
                    or "Movement stopped before starting"
                )

            else:
                deadline = (
                    time.monotonic()
                    + duration
                    + self.margin
                )

                while rclpy.ok():
                    state = self.backend.snapshot()

                    count = (
                        state["completed"]
                        if state["done"]
                        else state["progress"]
                    )

                    if handle.is_cancel_requested:
                        confirmed = self.backend.stop()
                        canceled = confirmed

                        message = (
                            "Movement canceled; STOP acknowledged"
                            if confirmed
                            else "Cancel STOP unconfirmed"
                        )
                        break

                    if state["fault"]:
                        self.backend.stop()
                        message = state["fault"]
                        break

                    if (
                        state["stopped"]
                        or state["stop_requested"]
                    ):
                        confirmed = self.backend.stop()

                        message = (
                            "Movement stopped"
                            if confirmed
                            else "STOP unconfirmed"
                        )
                        break

                    if state["done"]:
                        success = count == abs(steps)

                        message = (
                            "Movement completed"
                            if success
                            else "DONE count differs from command"
                        )

                        if not success:
                            self.backend.fail(message)
                            self.backend.stop()

                        break

                    if time.monotonic() > deadline:
                        self.backend.fail(
                            "Movement timed out; relaunch required"
                        )

                        self.backend.stop()
                        message = "Movement timed out"
                        break

                    feedback = kind.Feedback()
                    feedback.steps_completed = count

                    if volume:
                        sign = (
                            1.0
                            if handle.request.volume_ml > 0
                            else -1.0
                        )

                        feedback.estimated_volume_ml = (
                            sign
                            * count
                            / self.cal.pulses_per_ml
                        )

                        feedback.effective_flow_ml_per_min = (
                            effective
                        )

                    handle.publish_feedback(feedback)

                    time.sleep(0.05)

                else:
                    self.backend.stop()
                    message = "ROS shutdown"

            state = self.backend.snapshot()

            count = (
                state["completed"]
                if state["done"]
                else state["progress"]
            )

            result.success = success
            result.message = message
            result.steps_completed = count

            if volume:
                sign = (
                    1.0
                    if handle.request.volume_ml > 0
                    else -1.0
                )

                result.estimated_volume_ml = (
                    sign
                    * count
                    / self.cal.pulses_per_ml
                )

            if canceled:
                handle.canceled()
            elif success:
                handle.succeed()
            else:
                handle.abort()

            return result

        except Exception:
            self.backend.fail(
                "Action exception; relaunch required"
            )

            self.backend.stop()
            raise

        finally:
            self.backend.release("action")

    def destroy_node(self):
        if hasattr(self, "backend"):
            self.backend.close()

        for action in getattr(self, "actions", []):
            action.destroy()

        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)

    node = None
    executor = MultiThreadedExecutor(num_threads=4)

    try:
        node = SyringeSerialNode()
        executor.add_node(node)
        executor.spin()

    except (KeyboardInterrupt, ExternalShutdownException):
        pass

    finally:
        # Stop before waiting for a long-running action to finish.
        if node is not None:
            node.backend.stop()

        executor.shutdown()

        if node is not None:
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
