"""Serial transport with exclusive motion ownership and heartbeat."""

import threading
import time

from .cycles import V4, V5, V6, V7, MANUAL_LIMIT_S

STEPPER_PROTOCOLS = ("SYRINGE_STEPPER_RAMP_ENABLE_V3", V4, V5, V6, V7)


class SerialBackend:
    def __init__(
        self,
        port,
        ack_timeout=1.0,
        heartbeat_period=0.2,
        status=None,
        protocol="SYRINGE_DEMO_V1",
    ):
        self.port = port
        self.ack_timeout = ack_timeout
        self.heartbeat_period = heartbeat_period
        self.status = status or (lambda line: None)
        self.protocol = protocol
        self.motion_limit = MANUAL_LIMIT_S + 10 if protocol in STEPPER_PROTOCOLS else 110
        self.feedback_timeout = 20.0 if protocol in STEPPER_PROTOCOLS else 1.0

        self.cv = threading.Condition(threading.RLock())
        self.command_lock = threading.Lock()
        self.write_lock = threading.Lock()
        self.shutdown = threading.Event()

        self.owner = None
        self.stops_pending = 0

        self.moving = False
        self.stop_requested = False
        self.fault = ""

        self.expected_ack = None
        self.acked = False
        self.rejection = ""

        self.done = False
        self.stopped = False

        self.progress = 0
        self.completed = 0

        self.lease_deadline = None
        self.last_rx = time.monotonic()
        self.motion_started = None

        self.reader = threading.Thread(
            target=self._read,
            daemon=True,
        )

        self.heartbeat = threading.Thread(
            target=self._heartbeat,
            daemon=True,
        )

        self.reader.start()
        self.heartbeat.start()

    def fail(self, message):
        with self.cv:
            self.fault = self.fault or message

            # Stop PINGs so the firmware watchdog remains a fallback.
            self.moving = False

            self.cv.notify_all()

    def reserve(self, owner, lease_sec=None):
        with self.cv:
            if (
                self.owner is not None
                or self.stops_pending
                or self.fault
                or self.shutdown.is_set()
            ):
                return False

            self.owner = owner
            self.lease_sec = lease_sec

            self.lease_deadline = (
                None
                if lease_sec is None
                else time.monotonic() + lease_sec
            )

            self.stop_requested = False

            self.done = False
            self.stopped = False

            self.progress = 0
            self.completed = 0

            return True

    def release(self, owner):
        with self.cv:
            if self.owner == owner:
                self.owner = None

    def snapshot(self):
        with self.cv:
            return {
                "fault": self.fault,
                "done": self.done,
                "stopped": self.stopped,
                "stop_requested": self.stop_requested,
                "progress": self.progress,
                "completed": self.completed,
                "moving": self.moving,
            }

    def _write(self, command):
        try:
            payload = (command + "\n").encode("ascii")

            with self.write_lock:
                if command != "PING":
                    self.status("TX " + command)
                written = self.port.write(payload)

                if written != len(payload):
                    raise OSError("Incomplete serial write")

            return True

        except (OSError, ValueError) as error:
            self.fail(f"Serial write failed: {error}")
            return False

    def _ack(
        self,
        command,
        expected,
        ignore_fault=False,
    ):
        with self.cv:
            self.rejection = ""
            self.expected_ack = expected
            self.acked = False

        if not self._write(command):
            return False

        deadline = time.monotonic() + self.ack_timeout

        with self.cv:
            while not self.acked and not self.rejection:
                if self.shutdown.is_set():
                    break

                if self.fault and not ignore_fault:
                    break

                remaining = deadline - time.monotonic()

                if remaining <= 0:
                    break

                self.cv.wait(remaining)

            success = self.acked
            self.expected_ack = None

            return success

    def restore_watchdog(self):
        """Restore testing overrides before exposing ROS motion APIs."""
        with self.command_lock:
            with self.cv:
                if self.owner is not None or self.moving or self.fault:
                    return False
            if self.protocol in STEPPER_PROTOCOLS:
                # V3–V7 have fixed watchdogs and no WATCHDOG command.
                return True
            for command in ("WATCHDOG TIMEOUT 1500", "WATCHDOG ON"):
                if not self._ack(command, "WATCHDOG"):
                    self.fail("Watchdog setup unconfirmed; relaunch required")
                    self._stop_locked()
                    return False
            return True

    def start(self, command, owner):
        with self.command_lock:
            with self.cv:
                if (
                    self.owner != owner
                    or self.stop_requested
                    or self.fault
                ):
                    return False

                self.feedback_timeout = (1.5 if command.startswith(("CYCLE ", "CYCLE_RUN ", "TOP", "BOTTOM", "PRESS ")) else
                                         20.0 if self.protocol in STEPPER_PROTOCOLS else 1.0)
                self.moving = True
                self.last_rx = time.monotonic()
                self.motion_started = time.monotonic()

            expected = command.split()[0]

            if self._ack(command, expected):
                with self.cv:
                    faulted = bool(self.fault)

                    accepted = (
                        not faulted
                        and not self.stop_requested
                    )

                if faulted:
                    self._stop_locked()

                return accepted

            if self.rejection:
                with self.cv:
                    self.moving = False
                return False

            # A missing ACK does not prove that motion never started.
            self.fail(
                "Start failed or acknowledgment timed out; "
                "relaunch required"
            )

            self._stop_locked()

            return False

    def instrument(self, command, timeout):
        """Reserve through switch contact or PI completion. STOP remains independent."""
        if self.protocol != V7:
            return False, "Requires Mega V7"
        owner = ("instrument", object())
        if not self.reserve(owner):
            return False, self.snapshot()["fault"] or "Pump busy"
        try:
            if not self.start(command, owner):
                return False, self.rejection or self.snapshot()["fault"] or "Stopped"
            if command.split()[0] in ("TARE", "CAL", "CLEARTRAVEL"):
                with self.cv:
                    self.moving = False
                return True, command + " completed"
            with self.cv:
                self.cv.wait_for(lambda: self.done or self.stopped or self.fault or
                                 self.shutdown.is_set(), timeout=timeout)
                if self.done and not self.fault and not self.stop_requested:
                    return True, command + " completed"
                if self.stopped or self.fault:
                    return False, self.fault or "Stopped"
            self.stop(owner)
            return False, "Instrument timeout or shutdown"
        finally:
            self.release(owner)

    def renew(self):
        with self.cv:
            if (
                self.owner is not None
                and self.lease_deadline is not None
            ):
                self.lease_deadline = (
                    time.monotonic() + self.lease_sec
                )

    def stop(self, owner=None):
        with self.cv:
            if owner is not None and self.owner != owner:
                return True

            # Also blocks accepted actions that have not started yet.
            self.stop_requested = True
            self.stops_pending += 1

        try:
            with self.command_lock:
                return self._stop_locked()

        finally:
            with self.cv:
                self.stops_pending -= 1

    def _stop_locked(self):
        # V3–V7 STOP for ordinary motion means ramp-down (ACK STOPPING). ESTOP is its immediate stop.
        command = "ESTOP" if self.protocol in STEPPER_PROTOCOLS else "STOP"
        acknowledged = self._ack(
            command,
            command,
            ignore_fault=True,
        )

        with self.cv:
            self.moving = False

            if acknowledged:
                self.stopped = True

                if (
                    isinstance(self.owner, tuple)
                    and self.owner[0] == "flow"
                ):
                    self.owner = None

            else:
                self.fault = (
                    self.fault
                    or "STOP unconfirmed; relaunch required"
                )

            self.cv.notify_all()

        return acknowledged

    def _line(self, line):
        self.last_rx = time.monotonic()
        self.status(line)

        fields = line.split()

        if not fields:
            return

        with self.cv:
            kind = fields[0]

            if kind == "REJECT" and self.protocol == V7 and self.expected_ack:
                self.rejection = line
            elif kind == "ACK" and len(fields) >= 2:
                if fields[1] == self.expected_ack:
                    self.acked = True

            elif (
                kind in ("PROGRESS", "DONE")
                and len(fields) >= 2
            ):
                try:
                    count = abs(int(fields[1]))

                    if count > 2147483647:
                        raise ValueError()

                except ValueError:
                    self.fail(f"Invalid firmware step count in {line!r}")
                    return

                if kind == "PROGRESS":
                    self.progress = count

                else:
                    self.completed = count
                    self.done = True
                    self.moving = False

            elif kind == "STOPPED":
                self.stopped = True
                self.moving = False

            elif kind in ("FAULT", "ERROR", "READY"):
                self.fail(
                    f"Firmware fault/reset: {line}"
                )

            self.cv.notify_all()

    def _read(self):
        pending = bytearray()

        try:
            while not self.shutdown.is_set():
                # Do not hold a complete frame for the 50 ms serial timeout.
                data = self.port.read(min(256, getattr(self.port, "in_waiting", 0) or 1))

                if not data:
                    continue

                pending.extend(data)

                while b"\n" in pending:
                    line, _, pending = pending.partition(b"\n")

                    decoded = line.decode(
                        "ascii",
                        errors="replace",
                    ).strip()

                    self._line(decoded)

                if len(pending) > 4096:
                    self.fail(
                        "Serial line exceeds 4096 bytes"
                    )
                    return

        except (OSError, ValueError) as error:
            if not self.shutdown.is_set():
                self.fail(
                    f"Serial read failed: {error}"
                )

    def _heartbeat(self):
        while not self.shutdown.wait(self.heartbeat_period):
            with self.cv:
                active = self.moving and not self.fault
                leased_flow = (
                    isinstance(self.owner, tuple)
                    and self.owner[0] == "flow"
                    and self.lease_deadline is not None
                )

                expired_owner = (
                    self.owner
                    if (
                        self.lease_deadline is not None
                        and time.monotonic() > self.lease_deadline
                    )
                    else None
                )

            if expired_owner is not None:
                self.status("LEASE_EXPIRED")
                self.stop(expired_owner)

            elif active:
                if time.monotonic() - self.last_rx > self.feedback_timeout:
                    self.fail("Firmware feedback lost; relaunch required")
                    self.stop()
                # Leased flow is bounded by renewable keepalives and the print
                # executor's configured duration, rather than the manual motion timeout.
                elif not leased_flow and time.monotonic() - self.motion_started >= self.motion_limit:
                    self.fail("Host maximum run time exceeded")
                    self.stop()
                else:
                    self._write("PING")

    def close(self):
        self.stop()
        self.shutdown.set()

        self.reader.join(timeout=1.0)
        self.heartbeat.join(timeout=1.0)

        self.port.close()


def await_ready(port, timeout, warn):
    """Retry once on an already streaming, idle Mega. Require a real banner."""
    import re
    banners = {('READY ' + name).encode(): name
               for name in ('SYRINGE_DEMO_V1', *STEPPER_PROTOCOLS)}
    banners[f'READY {V7}_1'.encode()] = V7
    start = time.monotonic()
    deadline = start + timeout
    pending = bytearray()
    retried = False
    idle = 0
    while time.monotonic() < deadline:
        pending.extend(port.read(256))
        while b'\n' in pending:
            line, _, pending = pending.partition(b'\n')
            line = bytes(line.strip())
            if line in banners:
                return banners[line]
            # V7.1 byte 47 is the motion mode. Never infer protocol from
            # samples or pulse DTR on an unknown device or during motion.
            if re.fullmatch(rb'U[0-9A-F]{55}(?:[0-9A-F]{4})?', line) and line[47:48] == b'0':
                idle += 1
            else:
                idle = 0
        if len(pending) > 4096:
            raise RuntimeError("Invalid startup serial data")
        if not retried and idle >= 3 and time.monotonic() - start >= min(2., timeout/3):
            warn("Idle V7.1 stream without READY. Retrying once with Mega DTR reset.")
            retried = True
            port.dtr = False
            try:
                time.sleep(.5)
                port.reset_input_buffer()
                pending.clear()
            finally:
                port.dtr = True
    raise RuntimeError("Missing supported READY banner. Close other serial clients and "
                       "press Mega RESET once during startup with the drive powered off.")
