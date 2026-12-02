# Engine RPM from in-cylinder pressure, for when the crank sensor (CKP) isn't working.
# Used by DAQ.py (live, on the last second of LabJack data) and analyze_run.py (per analysis window).
#
# Each cylinder makes one compression peak per 4-stroke cycle (2 crank revolutions), so
#   RPM = 120 / (time between peaks of the same cylinder)
# Every cylinder gives its own estimate; the median of them is returned.

import numpy as np
from scipy.signal import find_peaks

MAX_RPM = 17000                  # fastest engine speed looked for (sets the minimum peak spacing)
MAX_CYL_SPREAD = 0.15            # cylinders disagreeing by more than this (fraction) = unreliable window
IN_PHASE_TOL = 0.10              # peaks closer than this fraction of a cycle count as "at the same time"
IN_PHASE_FRAC = 0.80             # if this many peaks line up on EVERY channel pair, it is common-mode noise
MAX_INTERVAL_SCATTER = 0.20      # a channel's peak spacing must be regular: median |interval - median| / median
                                 # below this (real cycles are evenly spaced; start-up jolts and noise are not)


def rpm_from_pressure(sig, fs, min_prominence):
    """sig: 2-D array (samples x channels) of cylinder pressure, any units (volts or kPa).
    fs: samples per second. min_prominence: smallest compression bump to count, in sig's units.
    Returns (rpm, number_of_cylinders_used), or (nan, 0) if no trustworthy RPM was found."""
    sig = np.asarray(sig, dtype=float)
    if sig.ndim == 1:
        sig = sig[:, None]
    min_dist = max(1, int(fs * 120.0 / MAX_RPM * 0.7))   # 70 % of the shortest cycle we accept

    rpms, peak_lists = [], []
    for c in range(sig.shape[1]):
        x = sig[:, c]
        span = np.percentile(x, 99) - np.median(x)
        if span < 2 * min_prominence:          # no compression on this channel (dead, or engine stopped)
            continue
        pk, _ = find_peaks(x, distance=min_dist, prominence=max(min_prominence, 0.3 * span))
        if len(pk) < 3:                        # need at least 2 intervals
            continue
        iv = np.diff(pk)
        med = np.median(iv)
        if np.median(np.abs(iv - med)) / med > MAX_INTERVAL_SCATTER:   # irregular bumps, not engine cycles
            continue
        rpms.append(120.0 * fs / med)
        peak_lists.append(pk)
    if not rpms:
        return float("nan"), 0
    rpm = float(np.median(rpms))

    # The cylinders must roughly agree on the speed.
    if len(rpms) >= 2 and (max(rpms) - min(rpms)) / rpm > MAX_CYL_SPREAD:
        return float("nan"), 0

    # Real cylinders peak at different times (180 deg apart on an inline-4). Mains hum from a ground
    # problem makes "peaks" on every channel at the same instant (and would read as ~7200 rpm),
    # so reject windows where every pair of channels peaks together.
    if len(peak_lists) >= 2:
        tol = IN_PHASE_TOL * fs * 120.0 / rpm
        fracs = []
        for i in range(len(peak_lists)):
            for j in range(i + 1, len(peak_lists)):
                a, b = peak_lists[i], peak_lists[j]
                k = np.clip(np.searchsorted(b, a), 1, len(b) - 1)
                nearest = np.minimum(np.abs(a - b[k - 1]), np.abs(a - b[k]))
                fracs.append(np.mean(nearest < tol))
        if min(fracs) > IN_PHASE_FRAC:
            return float("nan"), 0

    return rpm, len(rpms)
