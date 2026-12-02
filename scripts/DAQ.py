# LJM DAQ: LabJack T7 stream logger that runs in a background thread
#
# Output (in outdir):
#   lj.bin     float32 volts, interleaved by scan: np.fromfile(...).reshape(-1, n_channels)
#   meta.json  channels, requested/actual scan rate, start times, scan count, skipped scans, errors
#
# Live values for the GUI (updated ~10x per second while streaming):
#   last_scan  average of each channel over the newest ~0.1 s block (for the live readout)
#   health     dict of statistics on the last HEALTH_WINDOW_S of RAW AIN data (for the Health panel),
#              including "rpm": engine speed from the cylinder pressure peaks (None when not turning)

import json
import os
import threading
import time
from collections import deque

import numpy as np
from labjack import ljm

from pressure_rpm import rpm_from_pressure   # engine RPM from the cylinder pressure peaks (pressure_rpm.py)

FS = 15000  # Hz per channel, subject to change
# AIN0-3: pressure sensors (volts). FIO_STATE: FIO0-7 as one 8-bit value; bit 0 = FIO0 = crank tooth signal.
LJ_NAMES = ["AIN0", "AIN1", "AIN2", "AIN3", "FIO_STATE"]

HEALTH_WINDOW_S = 1.0   # statistics are computed over this much of the newest raw data
HP_WINDOW_S = 0.05      # high-pass for the common-mode check: subtract a 50 ms moving average, which removes
                        # slow pressure changes (throttle transients) but keeps 60 Hz hum and intake pulses
SKIPPED = -9999.0       # LJM fills skipped scans (device buffer overflow) with this value
RPM_MIN_PROMINENCE_V = 0.06   # smallest compression bump counted for pressure RPM (~20 kPa on the 0.5-4.5 V sensors)


class LJLogger:
    def __init__(self, names=LJ_NAMES, fs=FS):
        self.names = list(names)
        self.fs = fs
        self.ain_idx = [i for i, nm in enumerate(self.names) if nm.startswith("AIN")]   # columns used by health
        self._stop = threading.Event()
        self._thread = None
        self.last_scan = None
        self.health = None
        self.info = {}

    @property
    def running(self):
        return self._thread is not None and self._thread.is_alive()

    def start(self, outdir, minutes=None, meta=None):
        """Start streaming in a background thread. minutes=None -> run until stop()."""
        if self.running:
            raise RuntimeError("LabJack logger is already running")
        os.makedirs(outdir, exist_ok=True)
        self._stop.clear()
        self.last_scan = None
        self.health = None
        self.info = {
            "channels": self.names,
            "requested_fs": self.fs,
            "dtype": "float32",
            "layout": "interleaved by scan: [scan][channel], volts",
            "scans": 0,
            "skipped_scans": 0,
            "errors": [],
            "retries": [],
        }
        if meta:
            self.info.update(meta)
        self._thread = threading.Thread(
            target=self._run, args=(outdir, minutes), daemon=True, name="labjack_logger"
        )  # daemon thread will not stop the program from exiting
        self._thread.start()

    def stop(self, timeout=5.0):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout)

    def lj_cleanup(self, h):
        for fn in (lambda: ljm.eStreamStop(h), lambda: ljm.eWriteName(h, "LUA_RUN", 0)):
            try:
                fn()
            except Exception:
                pass

    def _health(self, a, skipped, dev_backlog, ljm_backlog):
        """Statistics on raw AIN data a (rows = scans, columns = AIN channels). Returns a plain dict
        (built fresh each time, so the GUI thread never sees a half-updated one)."""
        a = a.astype(np.float64)
        h = {
            "t": time.time(), "n": len(a), "fs": self.fs,
            "names": [self.names[i] for i in self.ain_idx],
            "min": a.min(axis=0).tolist(), "max": a.max(axis=0).tolist(), "std": a.std(axis=0).tolist(),
            "skipped": skipped, "dev_backlog": dev_backlog, "ljm_backlog": ljm_backlog,
            "ac_std": None, "corr": None,
        }
        # engine RPM from the compression peaks (None if the engine is stopped or the signal is untrustworthy)
        rpm, n_cyl = rpm_from_pressure(a, self.fs, RPM_MIN_PROMINENCE_V)
        h["rpm"] = rpm if rpm == rpm else None
        h["rpm_cyl"] = n_cyl
        w = max(1, int(self.fs * HP_WINDOW_S))
        if len(a) > 2 * w:
            # trailing moving average via cumulative sum, then subtract it = high-passed signal
            cs = np.cumsum(np.vstack([np.zeros((1, a.shape[1])), a]), axis=0)
            resid = a[w - 1:] - (cs[w:] - cs[:-w]) / w
            h["ac_std"] = resid.std(axis=0).tolist()
            with np.errstate(invalid="ignore", divide="ignore"):   # a constant channel gives NaN correlations
                h["corr"] = np.nan_to_num(np.corrcoef(resid.T)).tolist()
        return h

    def _run(self, outdir, minutes):
        h = None
        done = 0
        skipped = 0
        try:
            h = ljm.openS("T7", "ANY", "ANY")
            try:
                ljm.eStreamStop(h)      # clear a stream left running by a crashed/killed run
            except Exception:
                pass
            n = len(self.names)
            ljm.eWriteNames(
                h, 5,
                ["AIN_ALL_RANGE", "STREAM_SETTLING_US", "STREAM_RESOLUTION_INDEX",
                 "STREAM_TRIGGER_INDEX", "STREAM_CLOCK_SOURCE"],
                [10.0, 0, 0, 0, 0],
            )
            addrs = ljm.namesToAddresses(n, self.names)[0]

            try:
                ljm.eWriteName(h, "FIO_DIRECTION", 0)   # make sure FIO lines (the crank signal on FIO0) are inputs
            except Exception as e:
                self.info["retries"].append(f"could not set FIO direction: {e}")

            try:
                ljm.eStreamStop(h)  # make sure there's no old stream
            except Exception:
                pass

            scans_per_read = max(1, self.fs // 10)  # read ~10 times per second
            total = None if minutes is None else int(self.fs * 60 * minutes)
            # rolling window of the newest raw AIN blocks for the health statistics
            recent = deque(maxlen=max(1, round(HEALTH_WINDOW_S * self.fs / scans_per_read)))

            with open(os.path.join(outdir, "lj.bin"), "wb") as f:
                started = False
                for attempt in range(3):
                    try:
                        self.info["lj_t0_before"] = time.time()
                        actual = ljm.eStreamStart(h, scans_per_read, n, addrs, self.fs)
                        self.info["lj_t0"] = time.time()  # stream is running by now
                        self.info["actual_fs"] = actual
                        started = True
                        break
                    except Exception as e:
                        self.info["retries"].append(f"stream start failed (try {attempt + 1}): {e}")
                        try:
                            ljm.eStreamStop(h)
                        except Exception:
                            pass
                        time.sleep(0.5)
                if not started:
                    raise RuntimeError("LabJack stream failed to start after 3 tries")

                while not self._stop.is_set() and (total is None or done < total):
                    data, dev_backlog, ljm_backlog = ljm.eStreamRead(h)
                    arr = np.asarray(data, dtype=np.float32)
                    arr.tofile(f)               # written ONCE (it used to be written twice)
                    done += scans_per_read

                    scans = arr.reshape(-1, n)
                    bad = (scans == SKIPPED).any(axis=1)    # skipped scans: keep them in the file, leave out of stats
                    skipped += int(bad.sum())
                    good = scans[~bad]
                    if len(good):
                        self.last_scan = good.mean(axis=0)   # average of the last ~0.1 s (live readout)
                        recent.append(good[:, self.ain_idx])
                        self.health = self._health(np.concatenate(recent), skipped, dev_backlog, ljm_backlog)
                f.flush()
        except Exception as e:
            self.info["errors"].append(f"LJ failed: {e}")
        finally:
            self.info["scans"] = done
            self.info["skipped_scans"] = skipped
            if h is not None:
                self.lj_cleanup(h)
                try:
                    ljm.close(h)
                except Exception:
                    pass
            try:
                with open(os.path.join(outdir, "meta.json"), "w") as mf:
                    json.dump(self.info, mf, indent=2, default=str)
            except Exception:
                pass
