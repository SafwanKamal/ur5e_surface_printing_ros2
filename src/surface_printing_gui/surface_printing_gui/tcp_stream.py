"""Optional, zero-wait transform sampling at the syringe measurement timestamp."""
import math
from collections import deque

ORIENTATION = ('tcp_qx', 'tcp_qy', 'tcp_qz', 'tcp_qw', 'tcp_roll_deg',
               'tcp_pitch_deg', 'tcp_yaw_deg', 'needle_tilt_deg')
TCP_FIELDS = ('tcp_ros_ns', 'tcp_skew_ms', 'tcp_x_mm', 'tcp_y_mm', 'tcp_z_mm',
              'tcp_vx_mm_s', 'tcp_vy_mm_s', 'tcp_vz_mm_s', 'tcp_speed_mm_s',
              'tcp_window_ms') + ORIENTATION


def orientation(q):
    """World-from-probe_tcp, fixed XYZ roll/pitch/yaw. Needle follows TCP +Z."""
    if q is None:
        return {}
    norm = math.hypot(q.x, q.y, q.z, q.w)
    if not math.isfinite(norm) or norm < 1e-9:
        return {}
    x, y, z, w = (v / norm for v in (q.x, q.y, q.z, q.w))
    sin_pitch = 2*(w*y - z*x)
    if abs(sin_pitch) >= 1 - 1e-12:
        # At gimbal lock choose roll zero and resolve the remaining rotation.
        roll = 0.
        pitch = math.copysign(math.pi/2, sin_pitch)
        yaw = math.atan2(2*(w*z - x*y), 1 - 2*(x*x + z*z))
    else:
        roll = math.atan2(2*(w*x + y*z), 1 - 2*(x*x + y*y))
        pitch = math.asin(sin_pitch)
        yaw = math.atan2(2*(w*z + x*y), 1 - 2*(y*y + z*z))
    tilt = math.acos(max(-1., min(1., 2*(x*x + y*y) - 1)))
    return dict(zip(ORIENTATION, (x, y, z, w, *map(math.degrees, (roll, pitch, yaw, tilt))),
                    strict=True))


class TcpSamples:
    def __init__(self):
        self.history = deque(maxlen=100)

    def update(self, target, stamp, xyz):
        if (not stamp or not target or abs(stamp-target) > 100_000_000
                or not all(math.isfinite(v) for v in xyz)):
            self.history.clear()
            return {}
        if self.history and (stamp < self.history[-1][0] or stamp-self.history[-1][0] > 200_000_000):
            self.history.clear()
        if not self.history or self.history[-1][0] != stamp:
            self.history.append((stamp, xyz))
        while len(self.history) > 1 and stamp-self.history[1][0] >= 200_000_000:
            self.history.popleft()
        data = dict(zip(TCP_FIELDS, (stamp, (stamp-target)/1e6, *xyz)))
        then, old = self.history[0]
        dt = (stamp-then)/1e9
        if .1 <= dt <= .4:
            velocity = [(v-u)/dt for u, v in zip(old, xyz)]
            data.update(zip(TCP_FIELDS[5:10], (*velocity, math.hypot(*velocity), dt*1000)))
        return data


class RobotFeed:
    def __init__(self, node):
        from tf2_ros import Buffer, TransformListener, TransformException
        from rclpy.time import Time
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, node, spin_thread=False)
        self.Time = Time
        self.unavailable = TransformException
        self.samples = TcpSamples()

    def sample(self, target):
        if not target:
            return {}
        for stamp in (target, 0):
            try:
                tf = self.buffer.lookup_transform('world', 'probe_tcp', self.Time(nanoseconds=stamp))
            except self.unavailable:
                continue
            when = tf.header.stamp
            pos = tf.transform.translation
            data = self.samples.update(target, when.sec*10**9+when.nanosec,
                                       (pos.x*1000, pos.y*1000, pos.z*1000))
            if data:
                data.update(orientation(getattr(tf.transform, 'rotation', None)))
            return data
        self.samples.history.clear()
        return {}
