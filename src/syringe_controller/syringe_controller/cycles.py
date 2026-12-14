"""Finite direct-rate pump cycles, independent of ROS and serial I/O."""

V4 = "SYRINGE_STEPPER_RAMP_ENABLE_V4"
V5 = "SYRINGE_STEPPER_RAMP_ENABLE_V5"


def cycle_profile(push, retract, cycles, rate):
    """Return gross pulses and seconds using the Mega's integer half-period."""
    if any(type(v) is not int or v <= 0 for v in (push, retract, cycles, rate)):
        raise ValueError("Both leg lengths, cycles and Hz must be positive integers")
    if rate > 5000:
        raise ValueError("Pulse rate exceeds 5000 Hz")
    total = (push + retract) * cycles
    half_us = (500000 + rate - 1) // rate
    if total * half_us > 50000000:
        raise ValueError("Cycle train exceeds 100 seconds")
    return total, total * half_us / 500000


def cycle_command(goal, calibration, protocol):
    if protocol not in (V4, V5):
        raise ValueError("Push/retract cycles require V4 or V5 firmware")
    total, duration = cycle_profile(goal.push_steps, goal.retract_steps,
                                    goal.cycles, goal.step_rate_hz)
    rate = calibration.rate(goal.step_rate_hz)
    push = calibration.extrusion_direction * goal.push_steps
    return (f"CYCLE {push} {goal.retract_steps} {goal.cycles} {rate}",
            total, duration, None)
