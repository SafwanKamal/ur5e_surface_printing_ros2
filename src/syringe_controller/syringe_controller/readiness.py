"""Explain V7 start conditions without commanding hardware or changing a latch."""


def blockers(sample, now_ns):
    """Return common issues and direction-specific issues in the same order."""
    if sample is None:
        return ['No V7 sample. Check USB and the syringe controller.']
    stamp, flags, depth, span, mn = sample
    if now_ns-stamp > 500_000_000:
        return [f'Last V7 sample is {(now_ns-stamp)/1e9:.2f} s old (max 0.50 s). Check USB.']
    reasons = []
    top, bottom, marked_top, marked_bottom, tared, sensor = (
        bool(flags & bit) for bit in (1, 2, 4, 8, 16, 32))
    if not sensor:
        reasons.append('A0 force signal invalid. Check sensor wiring and power.')
    if not tared:
        reasons.append('Force zero missing. Use Zero force with the plunger unloaded.')
    elif sensor and mn >= 40000:
        reasons.append(f'Plunge: force {mn/1000:.3f} N reaches the 40 N cutoff. Inspect the load.')
    if span <= 0:
        needed = 'bottom D11' if marked_top else 'top D12' if marked_bottom else 'both endpoints'
        reasons.append(f'No travel span. Mark {needed} with the syringe uncoupled.')
    elif not (marked_top or marked_bottom):
        reasons.append(f'Span saved ({span} steps). Reference either switch before printing.')
    elif not 0 <= depth <= span:
        reasons.append(f'Depth {depth} outside 0–{span} steps. Check the reference.')
    else:
        if depth == span:
            reasons.append(f'Plunge: at bottom mark ({depth}/{span} steps). Retract first.')
        if depth == 0:
            reasons.append(f'Retract: at top mark (0/{span} steps). Plunge first.')
    if top and bottom:
        reasons.append('Both D12 and D11 active. Inspect switch wiring.')
    elif bottom:
        reasons.append('Plunge: bottom switch D11 active. Check the switch and retract.')
    elif top:
        reasons.append('Retract: top switch D12 active. Check the switch and plunge.')
    if flags & ~63:
        reasons.append(f'Unrecognized firmware flags {flags}. Check firmware version.')
    return reasons
