"""Decode V7.1 STEP counts and map micros() to the local monotonic clock."""
from collections import deque
import re

MASK = (1 << 32) - 1


def signed(value, bits):
    return value - (1 << bits) if value >> (bits - 1) else value


class MegaClock:
    def __init__(self, baud=115200):
        self.baud = baud
        self.reset()

    def reset(self):
        self.previous = None
        self.offsets = deque()
        self.us = self.pulses = 0
        self.last_estimate = None

    def decode(self, frame, mono, ros, system_rate=True):
        if not re.fullmatch(r'U[0-9A-F]{55}(?:[0-9A-F]{4})?', frame):
            raise ValueError('Malformed V7.1 frame')
        fields = [int(frame[a:b], 16) for a, b in
                  ((1, 9), (9, 17), (17, 25), (25, 29), (29, 33),
                   (33, 37), (37, 45), (45, 47), (47, 48))]
        tick, count, raw, depth, span, adc, mn, flags, mode = fields
        if mode > 7 or flags > 63:
            raise ValueError('Invalid telemetry flags')
        rise = int(frame[48:56], 16)
        if len(frame) == 60:
            depth = signed(depth | int(frame[56:58], 16) << 16, 24)
            span |= int(frame[58:], 16) << 16
        else:
            depth = signed(depth, 16)
        rate = window = ''
        if self.previous is not None:
            t0, c0, m0, old_rise, old_mode = self.previous
            dt = (tick - t0) & MASK
            dc = (count - c0) & MASK
            # A reset or an ambiguous gap must not be treated as a 71-minute wrap.
            if mono-m0 >= MASK*1000 or abs(dt*1000-(mono-m0)) > 2_000_000_000 or dc > dt/200 + 2:
                self.reset()
            elif not dt:
                raise ValueError('Duplicate Mega tick')
            else:
                self.us += dt
                self.pulses += dc
                rate = window = round(dc * 1e6 / dt, 4)
                # Between adjacent active packets, use actual rising-edge
                # intervals to avoid 20 Hz quantization on a 50 ms window.
                edge_dt = (rise-old_rise) & MASK
                if (dc and mode == old_mode and mode and edge_dt and
                        ((t0-old_rise) & MASK) <= dt and ((tick-rise) & MASK) <= dt):
                    rate = round(dc * 1e6 / edge_dt, 4)
        if self.previous is None:
            self.us, self.pulses = tick, count
        self.previous = tick, count, mono, rise, mode
        # A lower envelope rejects positive USB and scheduling delays. Residual
        # one-way delay is unknown. Bound age so oscillator drift is tracked.
        offset = mono - round((len(frame)+2)*10*1e9/self.baud) - self.us * 1000
        while self.offsets and self.offsets[-1][1] >= offset:
            self.offsets.pop()
        self.offsets.append((mono, offset))
        while self.offsets[0][0] < mono - 30_000_000_000:
            self.offsets.popleft()
        estimate = self.us * 1000 + self.offsets[0][1]
        if self.last_estimate is not None:
            estimate = max(self.last_estimate, estimate)
        self.last_estimate = estimate
        meta = dict(mega_us=self.us, mega_raw_us=tick, pulse_count=self.pulses,
                    pulse_hz=rate, pulse_window_hz=window, last_rise_us=rise,
                    mega_offset_ns=estimate-self.us*1000,
                    sample_monotonic_ns=estimate, sample_ros_ns=ros-(mono-estimate)
                    if system_rate and ros else '', estimated_delay_ms=round((mono-estimate)/1e6, 4))
        line = f'S {self.us//1000} {signed(raw,32)} {depth} {span} {signed(adc,16)} {signed(mn,32)} {flags} {mode}'
        return line, meta
