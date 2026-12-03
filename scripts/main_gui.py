# main graphical user interface using python (tkinter)
# authors: Riley Pogue
# last edited: 11/16/2026 (run folders, throttle control, auto sweep)
#
# What this program does:
#   - finds the ESP32 over USB serial and sends it commands (SPEED, THROTTLE, START, STOP, MARK)
#   - while recording, reads the ESP32's CSV lines ("time,type,value") into <run folder>/esp.csv
#   - at the same time, streams the LabJack T7 (LJLogger in DAQ.py) into <run folder>/lj.bin + meta.json
#   - optional auto sweep: holds each RPM setpoint with a slow controller on the servo angle,
#     moves the throttle plate, waits until both are settled, then records a "dwell" window
#   - "Analyze a run..." runs analyze_run.py on a finished run folder in the background
#
# Everything runs on the tkinter main thread using self.after(...) timers (no busy loops),
# so every periodic function below re-schedules itself at the end.

import customtkinter as ctk                    # nicer-looking tkinter widgets
import serial                                  # pyserial: talk to the ESP32
from serial.tools import list_ports            # list available COM / tty ports
import os
import csv
import subprocess                              # run analyze_run.py as a separate process
import sys
import threading                               # wait for the analysis process without freezing the window
import time
from collections import deque                  # short rolling histories (RPM readings, LabJack scans)
import numpy as np                             # statistics for the live health checks
from tkinter import filedialog                 # folder pickers for analysis
from pathvalidate import validate_filename, ValidationError   # check the run name is a legal folder name
from datetime import datetime
from zoneinfo import ZoneInfo
from DAQ import LJLogger                       # our LabJack streaming class (DAQ.py)
from map_sensor import volts_to_map_kpa        # MAP sensor calibration, shared with analyze_run.py
try:
    from labjack import ljm                    # only used for the quick "is a LabJack plugged in?" check
except ImportError:
    ljm = None                                 # check is skipped if the library isn't importable

BAUD_RATE = 115200                             # must match Serial.begin() in the ESP32 firmware
ESP_VIDS = {0x10C4, 0x1A86, 0x0403, 0x303A}   # USB vendor IDs: CP210x, CH340/CH343, FTDI, Espressif native USB
DATA_DIR = "../data"                           # run folders are created in here (relative to where the script is started)

# ---- sweep / RPM-hold tuning (adjust on the bench) ----
RPM_TOL = 40            # rpm band that counts as "at speed"
THR_TOL = 0.02          # throttle plate band (0..1) that counts as "at position"
SETTLE_S = 1.5          # must stay inside both bands this long before the dwell starts
STEP_TIMEOUT_S = 60     # give up settling after this long (step is flagged settled=0)
TICK_MS = 250           # sweep / RPM-hold update period
RPM_KI = 0.01           # servo degrees per (rpm error * second). Lower if RPM oscillates, raise if too slow.
RPM_SLEW = 10.0         # max servo degrees per second
ANGLE_MAX = 180.0       # LOWER THIS to the highest servo angle that is safe for the engine/dyno
RPM_ABORT_MARGIN = 1.25 # abort the sweep if RPM exceeds 125% of the highest setpoint
NO_RPM_ABORT_S = 5.0    # abort the sweep if RPM is missing OR 0 for this long (CKP unplugged, engine stalled)

# ---- CKP signal health check (live readout) ----
# The ESP32 prints "RPM,0" every 100 ms when no teeth arrive, and a floating/noisy input
# produces nonsense RPM values, so "an RPM line arrived" does NOT mean the signal is good.
CKP_WINDOW_S = 1.0          # judge the signal on the RPM readings from the last second
RPM_MAX_PLAUSIBLE = 16000   # CBR600RR redline is ~15k; anything above this is noise
RPM_MAX_SPREAD = 0.20       # (max - min) / median above this within the window = jumping around = noise
RPM_AGREE = 0.05            # crank-sensor RPM and pressure RPM (from DAQ.py) should agree within 5 %

# ---- MAP sensor live check ----
MAP_V_MIN, MAP_V_MAX = 1.371, 81.6   # sensor volts outside this = unplugged, unpowered or wrong divider ratio
MAP_AMB_TOL_KPA = 5.0             # engine stopped: MAP should read ambient (BMP280) within this

# ---- LabJack watchdog ----
LJ_REQUIRED = False     # False: record ESP32 data even if the LabJack is missing or stops (it only warns).
                        # True: refuse to start / stop the recording if the LabJack is missing or stops streaming.
LJ_START_GRACE_S = 3.0  # time allowed after START for the LabJack stream to deliver its first scans
LJ_STALL_S = 2.0        # no new LabJack scan for this long while recording = stream died
LJ_CHECK_MS = 500       # how often the watchdog runs while recording

# ---- live health checks (Health panel, only while recording) ----
# Analog checks use daq.health: statistics that DAQ.py computes on the last 1 s of RAW 15 kHz data
# (min, max, std, and the high-passed "ac_std" / "corr" with slow pressure changes removed).
AIN_MIN_SPAN_S = 0.5     # need at least this much LabJack data before judging
AIN_LOW_V = 0.3          # transducer outputs 0.5-4.5 V: below this = unplugged / unpowered / open wire
AIN_HIGH_V = 4.7         # above this = shorted to supply or ground offset
AIN_FROZEN_STD = 0.0001  # V. std below this (less than one ADC count) = channel not changing at all = dead
AIN_COMMON_STD = 0.05    # V. a channel counts as "swinging" if its high-passed signal has std above this
AIN_COMMON_CORR = 0.95   # swinging channels that all correlate above this = common-mode (ground) noise
# (the high-pass removes slow changes, so a MAP rise that moves every runner together during a
#  throttle change is not mistaken for ground noise; real intake pulses differ runner to runner)

THR_MAX_DUTY = 0.35      # MUST match MAX_DUTY in the ESP32 firmware
PLATE_ERR_TOL = 0.05     # plate "stuck": |target - pos| above this (5 %) ...
PLATE_STUCK_S = 1.0      # ... for longer than this
PLATE_BIND_S = 2.0       # plate "binding": |cmd| at THR_MAX_DUTY for longer than this
ENGINE_SAT_S = 3.0       # "engine not responding": servo at ANGLE_MAX and RPM below target for longer than this

# ---- layout / look ----
SWEEP_TOP_GAP = 90   # empty space above the "Auto sweep" section: raise to push it farther down the page
FONT_SIZE = 18       # text size everywhere (customtkinter default is 13). Changes text only, not widget sizes.
UI_SCALE = 1.25   # scales text AND widget sizes together: 1.0 = original, 1.5 = much bigger

ctk.set_appearance_mode("Dark")
ctk.set_widget_scaling(UI_SCALE)
ctk.set_default_color_theme("blue")

# ---- school colors ----
ACCENT = "#D2492A"        # Colorado red
ACCENT_HOVER = "#B03B20"  # darker red for hover
DARK_BLUE = "#21314D"
SILVER = "#81848A"
WHITE = "#FFFFFF"
HEADER_BG = "#17233A"     # darker shade of the school blue
PANEL_BG = "#2B3F63"      # lighter shade of the school blue
FIELD_BG = "#17233A"
MUTED = SILVER

# button color sets: (background, hover, text)
START_FG, START_HOVER, START_TEXT = ACCENT, ACCENT_HOVER, WHITE
STOP_FG, STOP_HOVER, STOP_TEXT = WHITE, "#D9DCE1", DARK_BLUE
ANALYZE_FG, ANALYZE_HOVER = SILVER, "#6B6E74"   # analyze button: school silver, darker on hover

# default widget colors (applied to every widget created after this point)
# customtkinter colors are [light mode, dark mode] pairs, so we give the same color twice
_theme = ctk.ThemeManager.theme
_theme["CTkButton"].update(fg_color=[ACCENT, ACCENT], hover_color=[ACCENT_HOVER, ACCENT_HOVER],
                           text_color=[WHITE, WHITE])
_theme["CTkEntry"].update(fg_color=[FIELD_BG, FIELD_BG], border_color=[SILVER, SILVER],
                          text_color=[WHITE, WHITE], placeholder_text_color=[SILVER, SILVER])
_theme["CTkSwitch"].update(progress_color=[ACCENT, ACCENT], button_color=[WHITE, WHITE],
                           button_hover_color=[SILVER, SILVER], fg_color=[SILVER, SILVER],
                           text_color=[WHITE, WHITE])
_theme["CTkLabel"].update(text_color=[WHITE, WHITE])
if "CTkFont" in _theme:
    _theme["CTkFont"]["size"] = FONT_SIZE   # default font for every widget that does not set its own

# LUT values for pressure transducer: voltage vs kPa
# 0.5 V = 0 kPa, 4.5 V = 1379 kPa (200 psi), linear in between. Not used in this file yet
# (analyze_run.py does the conversion); could be used with numpy.interp for a live kPa readout.
PRESSURE_VOLTAGES = [0.5, 0.629, 0.758, 0.887, 1.016, 1.145, 1.274, 1.403, 1.532, 1.661, 1.790, 1.919, 2.048, 2.177, 2.306, 2.435, 2.564, 2.693, 2.822, 2.951, 3.080, 3.209, 3.338, 3.467, 3.596, 3.725, 3.854, 3.983, 4.112, 4.241, 4.370, 4.50]
PRESSURE_VALUES = [0.0, 44.5, 89.0, 133.5, 177.9, 222.4, 266.9, 311.4, 355.9, 400.4, 444.8, 489.3, 533.8, 578.3, 622.8, 667.3, 711.7, 756.2, 800.7, 845.2, 889.7, 934.2, 978.6, 1023.1, 1067.6, 1112.1, 1156.6, 1201.1, 1245.5, 1290.0, 1334.5, 1379.0]

# text shown for each RPM_FLAG code the ESP32 can send (see update_live).
# NOTE: the current firmware does not send RPM_FLAG or RPM_REJECTS lines yet, so the
# warning in update_live never appears until the firmware is updated to emit them.
RPM_FLAG_TEXT = {1: "Uneven teeth / noise", 2 : "over-spped / noise"}


def parse_list(text):
    """'1500,2000,2500' or '1000:3000:500' (start:stop:step, inclusive) -> list of floats."""
    out = []
    for part in text.replace(" ", "").split(","):   # remove spaces, then split on commas
        if not part:                                 # skip empty pieces like "1000,,2000"
            continue
        if ":" in part:                              # range form start:stop:step
            a, b, s = (float(x) for x in part.split(":"))
            if s <= 0:
                raise ValueError("range step must be > 0")
            v = a
            while v <= b + 1e-9:                     # small tolerance so float rounding doesn't drop the last point
                out.append(v)
                v += s
        else:                                        # single number
            out.append(float(part))
    return out


def open_esp32(baud=115200, probe_s=4.0):
    """Find the ESP32 on any serial port (/dev/ttyUSB*, COM*, ...). Opening the port resets the
    ESP32, so we look for the "# READY" line its firmware prints at boot. Returns an open Serial or None."""
    # try ports whose USB chip looks like an ESP32 first (False sorts before True)
    ports = sorted(list_ports.comports(), key=lambda p: p.vid not in ESP_VIDS)  # likely ESP32s first
    fallback = None
    for p in ports:
        try:
            s = serial.Serial(p.device, baud, timeout=0.2, write_timeout=1)
        except (serial.SerialException, OSError):    # port busy or not openable: try the next one
            continue
        # read lines for up to probe_s seconds, waiting for the firmware's boot message
        t0 = time.time()
        while time.time() - t0 < probe_s:
            if s.readline().decode("utf-8", errors="replace").startswith("# READY"):
                s.timeout = 1
                return s
        s.close()
        # remember the first ESP-looking port in case no board prints READY
        if fallback is None and p.vid in ESP_VIDS:
            fallback = p.device
    if fallback:                       # board did not announce itself (e.g. no auto-reset): trust the USB chip ID
        try:
            s = serial.Serial(fallback, baud, timeout=1, write_timeout=1)
            time.sleep(2.5)            # let the ESP32 finish resetting
            return s
        except (serial.SerialException, OSError):
            pass
    return None


def labjack_present():
    """Quick check that a LabJack T7 can be opened. Returns (ok, message).
    Opens and immediately closes the device, so only call it while NOT streaming."""
    if ljm is None:
        return True, "LabJack check skipped (labjack-ljm not importable)"
    try:
        h = ljm.openS("T7", "ANY", "ANY")
        serial_no = ljm.getHandleInfo(h)[2]   # (deviceType, connectionType, serialNumber, ...)
        ljm.close(h)
        return True, f"LabJack T7 connected (SN {serial_no})"
    except Exception as e:                     # ljm.LJMError when nothing is found / device busy
        return False, f"LabJack not found: {e}"


class App(ctk.CTk):
    def __init__(self):
        super().__init__() # call __init__ method from original CTkinter class

        self.geometry("1000x780")
        self.title("Flowbench")
        self.configure(fg_color=DARK_BLUE)

        # ---- program state ----
        self.is_running = False     # True while recording (between START and STOP)
        self.ser = None             # open serial connection to the ESP32
        self.job = None             # id of the scheduled poll_serial timer (so it can be cancelled)
        self.csv = None             # open esp.csv file while recording
        self.writer = None          # csv.writer for esp.csv
        self.run_name = None        # name typed in the "Run name" box
        self.run_dir = None         # folder for the current/last run
        self.angle = 0.0            # last servo angle we commanded
        self.latest = {}            # newest value per log type from the ESP32
        self.latest_t = {}          # PC time each of those arrived
        self.rpm_hist = deque(maxlen=500)   # (pc_time, rpm) for recent RPM lines, for the CKP health check
        self.plate_bad_since = None         # health check timers: when each condition first became true
        self.plate_bind_since = None
        self.engine_sat_since = None
        self.sweep = None           # dict with the sweep's state while a sweep runs, else None
        self.sweep_job = None       # id of the scheduled sweep_tick timer
        self.steps_file = None      # open steps.csv (one row per sweep step)
        self.steps_writer = None
        self.tare_dir = None        # last tare folder picked, offered again next time
        self.analysis = None        # background analysis in progress
        self.daq_job = None         # id of the scheduled check_daq watchdog timer
        self.lj_start_t = 0.0       # PC time the LabJack stream was started
        self.lj_prev_scan = None    # last LabJack scan the watchdog saw (to detect a frozen stream)
        self.lj_scan_t = 0.0        # PC time that scan last changed

        self.daq = LJLogger(fs=15000)   # LabJack streamer, 15 kHz scan rate

        self.protocol("WM_DELETE_WINDOW", self.on_close)   # clicking X runs on_close (stops motor, closes files)
        self.grid_columnconfigure(0, weight=1)
        self.grid_rowconfigure(1, weight=1)                 # body row stretches with the window

        # ================= header =================
        header = ctk.CTkFrame(self, height=80, corner_radius=0, fg_color=HEADER_BG)
        header.grid(row=0, column=0, sticky="ew")
        ctk.CTkFrame(header, height=4, corner_radius=0, fg_color=ACCENT).pack(side="bottom", fill="x")  # red accent line
        ctk.CTkLabel(header, text="Flowbench", font=ctk.CTkFont(size=FONT_SIZE + 14, weight="bold"),).pack(side="left", padx=(30, 12), pady=20)
        # ctk.CTkLabel(header, text="Super Suck Time!!", text_color=MUTED,).pack(side="left", pady=(8, 0))

        # ================= body: two equal-width panels =================
        body = ctk.CTkFrame(self, fg_color="transparent")
        body.grid(row=1, column=0, sticky="nsew", padx=30, pady=30)
        body.grid_columnconfigure((0, 1), weight=1, uniform="panels")   # uniform = both columns same width
        body.grid_rowconfigure(0, weight=1)

        # ---------- left panel: manual controls + sweep ----------
        # scrollable, so nothing is cut off on a short screen when the UI is scaled up
        # (falls back to a plain frame on old customtkinter versions without CTkScrollableFrame)
        left = getattr(ctk, "CTkScrollableFrame", ctk.CTkFrame)(body, corner_radius=16, fg_color=PANEL_BG)
        left.grid(row=0, column=0, sticky="nsew", padx=(0, 10))

        # manual servo angle (Predator throttle -> engine speed). Enter key or Send button.
        self.entry = ctk.CTkEntry(left, height=45, corner_radius=10, placeholder_text="Servo angle 0-180 (manual)")
        self.entry.pack(fill="x", padx=24, pady=(16, 10))
        self.entry.bind("<Return>", lambda event: self.send_value())
        ctk.CTkButton(left, text="Send", width=100, height=36, command=self.send_value).pack(anchor="e", padx=24)

        # manual Bosch throttle plate position, 0-100 %
        self.thr_entry = ctk.CTkEntry(left, height=45, corner_radius=10, placeholder_text="Throttle plate 0-100 % (manual)")
        self.thr_entry.pack(fill="x", padx=24, pady=(14, 10))
        self.thr_entry.bind("<Return>", lambda event: self.send_throttle())
        ctk.CTkButton(left, text="Send", width=100, height=36, command=self.send_throttle).pack(anchor="e", padx=24)

        # status / error text for the manual controls (also shows '#' lines from the ESP32)
        self.feedback = ctk.CTkLabel(left, text="", text_color=MUTED, wraplength=380, justify="left")
        self.feedback.pack(anchor="w", padx=24, pady=(12, 0))

        # auto sweep settings (only used if the switch is on when START is pressed)
        ctk.CTkLabel(left, text="Auto sweep", font=ctk.CTkFont(size=FONT_SIZE + 4, weight="bold")).pack(anchor="w", padx=24, pady=(SWEEP_TOP_GAP, 4))
        self.sweep_switch = ctk.CTkSwitch(left, text="Run sweep when START is pressed",
                                          switch_width=72, switch_height=36)   # default is 36 x 18
        self.sweep_switch.pack(anchor="w", padx=24, pady=(4, 12))
        self.rpm_list_entry = ctk.CTkEntry(left, height=36, corner_radius=10,
                                           placeholder_text="RPM setpoints: 1500,2000 or 1000:3000:500")
        self.rpm_list_entry.pack(fill="x", padx=24, pady=(0, 6))
        self.thr_list_entry = ctk.CTkEntry(left, height=36, corner_radius=10,
                                           placeholder_text="Throttle %: 10,20,40,60,100 (blank = cable/manual)")
        self.thr_list_entry.pack(fill="x", padx=24, pady=(0, 6))
        self.dwell_entry = ctk.CTkEntry(left, height=36, corner_radius=10, placeholder_text="Dwell seconds per point (default 5)")
        self.dwell_entry.pack(fill="x", padx=24, pady=(0, 6))
        self.sweep_status = ctk.CTkLabel(left, text="", text_color=MUTED, wraplength=380, justify="left")
        self.sweep_status.pack(anchor="w", padx=24, pady=(6, 0))

        # ---------- right panel: file name + start/stop ----------
        right = ctk.CTkFrame(body, corner_radius=16, fg_color=PANEL_BG)
        right.grid(row=0, column=1, sticky="nsew", padx=(10, 0))

        # run name -> folder name (checked by send_name)
        self.name_entry = ctk.CTkEntry(right, height=45, corner_radius=10, placeholder_text="Run name (a folder is made per run)")
        self.name_entry.pack(fill="x", padx=24, pady=(16, 10))
        self.name_entry.bind("<Return>", lambda event: self.send_name())
        ctk.CTkButton(right, text="Send", width=100, height=36, command=self.send_name).pack(anchor="e", padx=24)
        self.name_feedback = ctk.CTkLabel(right, text="", text_color=MUTED, wraplength=380, justify="left")
        self.name_feedback.pack(anchor="w", padx=24, pady=(12, 0))

        # live readout of what the ESP32 is sending (only streams while recording)
        self.live_label = ctk.CTkLabel(right, text="", text_color=MUTED, justify="left", anchor="w")
        self.live_label.pack(anchor="w", padx=24, pady=(12, 0))

        # CKP signal health line (OK / no RPM / warning), filled in by update_live
        self.signal_label = ctk.CTkLabel(right, text="", justify="left", anchor="w")
        self.signal_label.pack(anchor="w", padx=24, pady=(6, 0))

        # LabJack status line: checked at startup / Reconnect, then by the watchdog while recording.
        # Separate from self.feedback so ESP32 '#' messages can't overwrite a LabJack error.
        self.lj_label = ctk.CTkLabel(right, text="LabJack: not checked yet", text_color=MUTED,
                                     wraplength=380, justify="left", anchor="w")
        self.lj_label.pack(anchor="w", padx=24, pady=(6, 0))

        # Health panel: ground noise, sensor range, frozen channels, throttle plate, engine response
        self.health_label = ctk.CTkLabel(right, text="", wraplength=380, justify="left", anchor="w")
        self.health_label.pack(anchor="w", padx=24, pady=(6, 0))

        # outlined button: re-run the port search (e.g. after unplugging the ESP32) and re-check the LabJack
        ctk.CTkButton(right, text="Reconnect ESP32 / LabJack", height=36, fg_color="transparent", border_width=2,
                      border_color=SILVER, hover_color=FIELD_BG, command=self.connect_serial).pack(fill="x", padx=24, pady=(10, 0))

        self.analyze_button = ctk.CTkButton(right, text="Analyze a run...", height=50, fg_color=ANALYZE_FG,
                                            hover_color=ANALYZE_HOVER, text_color=WHITE,
                                            font=ctk.CTkFont(size=FONT_SIZE + 2, weight="bold"), command=self.analyze_run)
        self.analyze_button.pack(fill="x", padx=24, pady=(6, 14))

        # one button that flips between START and STOP (toggle_state)
        self.toggle_button = ctk.CTkButton(right, width=300, height=50, fg_color=START_FG, hover_color=START_HOVER, text="START",
                                           font=ctk.CTkFont(size=FONT_SIZE + 4, weight="bold"), command=self.toggle_state)
        self.toggle_button.pack(expand=True, fill="x", padx=24)

        self.toggle_button.configure(state="disabled")   # enabled once the ESP32 is found
        # F11 toggles fullscreen, Escape leaves it
        self.bind("<F11>", lambda e: self.attributes("-fullscreen", not self.attributes("-fullscreen")))
        self.bind("<Escape>", lambda e: self.attributes("-fullscreen", False))

        # start the repeating timers
        self.poll_status()   # every 100 ms: show '#' messages while idle
        self.update_live()   # every 500 ms: refresh the live readout
        self.after(200, self.maximize)
        self.after(500, self.connect_serial)   # after the window is up, so the port search doesn't freeze an empty screen

    def maximize(self):
        """Maximize the window; the right call depends on the operating system."""
        try:
            if sys.platform.startswith("win"):
                self.state("zoomed")                 # Windows
            else:
                self.attributes("-zoomed", True)     # Linux (X11)
        except Exception:
            self.attributes("-fullscreen", True)     # fallback, e.g. some Wayland setups

    def connect_serial(self):
        """(Re)connect to the ESP32. Blocks the window for a few seconds while ports are probed."""
        if self.is_running:      # never swap ports in the middle of a recording
            return
        if self.ser:             # close any old connection first
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None
        self.toggle_button.configure(state="disabled")
        self.feedback.configure(text="Searching for ESP32...", text_color=MUTED)
        self.update_idletasks()  # draw the message now, before the blocking search starts
        self.ser = open_esp32(BAUD_RATE)
        if self.ser:
            self.feedback.configure(text=f"ESP32 connected on {self.ser.port}", text_color=MUTED)
            self.toggle_button.configure(state="normal")
        else:
            self.feedback.configure(text="ESP32 not found - plug it in and press Reconnect", text_color="#ff5c5c")
        self.check_labjack()

    def check_labjack(self):
        """Update the LabJack status line. Returns True if a LabJack was found.
        Skipped while recording, because the stream already has the device open."""
        if self.is_running:
            return True
        ok, msg = labjack_present()
        self.lj_label.configure(text=msg, text_color=MUTED if ok else "#ff5c5c")
        return ok

    def update_live(self):
        """Twice a second, show the newest values received. '--' means nothing arrived recently."""
        if not self.is_running:
            self.live_label.configure(text="Live readings appear here while recording", text_color=MUTED)
            self.signal_label.configure(text="")
            self.health_label.configure(text="")
        else:
            # format one value, or '--' if it is older than max_age seconds
            def show(key, max_age, fmt):
                v = self.fresh(key, max_age)
                return "--" if v is None else fmt.format(v)
            pos = self.fresh("pos", 1.0)      # throttle plate position 0..1 (only sent while throttle control is on)
            lines = [
                "RPM (crank sensor):  " + show("RPM", 1.5, "{:.0f}"),
                "RPM (pressure):  " + ("--" if self.pressure_rpm() is None else f"{self.pressure_rpm():.0f}"),
                "Throttle plate:  " + ("--" if pos is None else f"{pos * 100:.0f} %"),
                "MAP:  " + ("--" if self.fresh("map_v", 1.0) is None
                            else f"{float(volts_to_map_kpa(self.fresh('map_v', 1.0))):.1f} kPa"
                                 f"  ({self.fresh('map_v', 1.0):.3f} V)"),   # raw sensor volts, for calibrating
                "Ambient temp:  " + show("amb_T", 12.0, "{:.1f} C"),       # ESP sends ambient every 10 s,
                "Ambient pressure:  " + show("amb_P", 12.0, "{:.2f} kPa"), # so allow 12 s before showing '--'
            ]
            # newest single LabJack scan (raw volts, AIN0-AIN3)
            ls = self.daq.last_scan
            if ls is not None:
                lines += [f"AIN{i}:  {ls[i]:.3f} V" for i in range(4)]
            # turn the readout orange if the ambient sensor stopped reporting
            missing = self.fresh("amb_T", 12.0) is None or self.fresh("amb_P", 12.0) is None
            self.live_label.configure(text="\n".join(lines), text_color="#ffb347" if missing else WHITE)

            # CKP signal health, in priority order:
            #   1. warning flag sent by the ESP32 (future firmware)
            #   2. no RPM lines at all            -> ESP32 not logging
            #   3. only zeros                     -> no teeth arriving (unplugged / engine stopped)
            #   4. impossible or jumping values   -> noise
            #   5. otherwise                      -> OK
            text, color = self.ckp_status()
            self.signal_label.configure(text=text, text_color=color)

            # Health panel: every problem found, worst color wins
            now = time.time()
            issues = (self.analog_health(now) + self.rpm_agreement(now) + self.map_health()
                      + self.throttle_health(now) + self.engine_health(now))
            if not issues:
                h = self.daq.health
                if not self.daq.running:     # recording without the LabJack
                    self.health_label.configure(text="Health: OK (pressure checks off - no LabJack)",
                                                text_color=MUTED)
                else:
                    waiting = h is None or h["n"] < AIN_MIN_SPAN_S * h["fs"]
                    self.health_label.configure(text="Health: waiting for LabJack data..." if waiting
                                                else "Health: all checks OK",
                                                text_color=MUTED if waiting else "#7CCB7C")
            else:
                color = "#ff5c5c" if any(sev == "red" for sev, _ in issues) else "#ffb347"
                self.health_label.configure(text="\n".join("⚠ " + msg for _, msg in issues), text_color=color)
        self.after(500, self.update_live)   # run again in 500 ms

    # ---------------- live health checks ----------------
    # Each check returns a list of (severity, message), severity "red" or "orange". Empty list = OK.

    def analog_health(self, now):
        """Ground/common-mode noise, out-of-range, frozen and skipped-scan checks, from the statistics
        DAQ.py computes on the last second of raw AIN data (daq.health)."""
        h = self.daq.health
        # nothing yet, or stale (a frozen stream is reported by the check_daq watchdog instead)
        if h is None or now - h["t"] > 1.0 or h["n"] < AIN_MIN_SPAN_S * h["fs"]:
            return []
        names = h["names"]
        mins, maxs, std = np.array(h["min"]), np.array(h["max"]), np.array(h["std"])
        issues = []

        # 1. all swinging channels moving together = common-mode noise = grounding problem
        if h["ac_std"] is not None:
            swinging = np.where(np.array(h["ac_std"]) > AIN_COMMON_STD)[0]
            if len(swinging) >= 2:
                c = np.array(h["corr"])[np.ix_(swinging, swinging)]
                pair_corr = c[~np.eye(len(swinging), dtype=bool)]
                if pair_corr.min() > AIN_COMMON_CORR:
                    pp = (maxs - mins)[swinging].max()
                    issues.append(("red", f"Ground / common-mode noise: {', '.join(names[i] for i in swinging)} "
                                          f"moving together ({pp:.2f} V p-p). Check LabJack GND to sensor GND."))

        for i, nm in enumerate(names):
            # 2. out of the transducer's 0.5-4.5 V output range
            if mins[i] < AIN_LOW_V:
                issues.append(("red", f"{nm} too low ({mins[i]:.2f} V): unplugged, unpowered or open wire"))
            elif maxs[i] > AIN_HIGH_V:
                issues.append(("red", f"{nm} too high ({maxs[i]:.2f} V): short to supply or ground offset"))
            # 3. no change at all = dead channel (real sensors always show some noise)
            if std[i] < AIN_FROZEN_STD:
                issues.append(("orange", f"{nm} frozen at {mins[i]:.3f} V: dead or disconnected channel"))

        # 4. LabJack dropped data (device buffer overflowed: USB or PC too slow)
        if h["skipped"]:
            issues.append(("orange", f"LabJack skipped {h['skipped']} scans this run (data gaps in lj.bin)"))
        return issues

    def throttle_health(self, now):
        """Plate stuck / binding. Needs pos, target and cmd from the ESP32, which only come while
        the throttle is calibrated and under control; otherwise the checks reset and stay quiet."""
        pos, target, cmd = self.fresh("pos", 1.0), self.fresh("target", 1.0), self.fresh("cmd", 1.0)
        if pos is None or target is None or cmd is None:
            self.plate_bad_since = self.plate_bind_since = None
            return []
        issues = []
        # remember when each condition started; clear the timer as soon as it stops being true
        if abs(target - pos) > PLATE_ERR_TOL:
            self.plate_bad_since = self.plate_bad_since or now
        else:
            self.plate_bad_since = None
        if abs(cmd) >= THR_MAX_DUTY - 0.005:
            self.plate_bind_since = self.plate_bind_since or now
        else:
            self.plate_bind_since = None

        # binding is the more specific diagnosis, so report it instead of "stuck" when both are true
        if self.plate_bind_since and now - self.plate_bind_since > PLATE_BIND_S:
            issues.append(("red", f"Throttle plate binding: motor at max drive for {now - self.plate_bind_since:.0f} s "
                                  f"(pos {pos * 100:.0f} %, target {target * 100:.0f} %)"))
        elif self.plate_bad_since and now - self.plate_bad_since > PLATE_STUCK_S:
            issues.append(("red", f"Throttle plate stuck: pos {pos * 100:.0f} % vs target {target * 100:.0f} % "
                                  f"for {now - self.plate_bad_since:.0f} s"))
        return issues

    def pressure_rpm(self):
        """Engine RPM that DAQ.py computed from the cylinder pressure peaks (last ~1 s), or None
        (no LabJack, engine stopped, or the pressure signal isn't trustworthy)."""
        h = self.daq.health
        if h is None or time.time() - h["t"] > 1.0:
            return None
        return h.get("rpm")

    def rpm_agreement(self, now):
        """Compare the two independent RPM sources. Only judged when the pressure RPM exists,
        i.e. the engine is definitely turning."""
        rp = self.pressure_rpm()
        if rp is None:
            return []
        recent = [r for t, r in self.rpm_hist if t >= now - CKP_WINDOW_S]
        if not recent:
            return []                                  # ESP not logging: shown by the CKP status line
        ckp = sorted(recent)[len(recent) // 2]         # median crank-sensor RPM over the last second
        if ckp == 0:
            return [("orange", f"Engine turning ({rp:.0f} RPM from pressure) but crank sensor reads 0")]
        if abs(ckp - rp) > RPM_AGREE * rp:
            return [("orange", f"Crank sensor {ckp:.0f} RPM vs pressure {rp:.0f} RPM disagree "
                               f"(> {RPM_AGREE * 100:.0f} %)")]
        return []

    def map_health(self):
        """MAP sensor sanity: voltage in range, and reads ambient when the engine is stopped.
        Quiet if the firmware isn't sending map_v (older firmware)."""
        v = self.fresh("map_v", 1.0)
        if v is None:
            return []
        if not MAP_V_MIN <= v <= MAP_V_MAX:
            return [("red", f"MAP sensor at {v:.2f} V: out of range (unplugged, unpowered or wrong divider)")]
        amb = self.fresh("amb_P", 12.0)
        recent = [r for t, r in self.rpm_hist if t >= time.time() - CKP_WINDOW_S]
        stopped = self.pressure_rpm() is None and (not recent or max(recent) == 0)
        if amb is not None and stopped:
            m = float(volts_to_map_kpa(v))
            if abs(m - amb) > MAP_AMB_TOL_KPA:
                return [("orange", f"Engine stopped but MAP reads {m:.1f} kPa vs ambient {amb:.1f} kPa: "
                                   f"check MAP_CAL in map_sensor.py and MAP_DIV in the firmware")]
        return []

    def engine_health(self, now):
        """During a sweep: servo opened all the way (ANGLE_MAX) but RPM still below target."""
        s = self.sweep
        rpm = self.fresh("RPM", 1.5)
        if s is None or rpm is None or s["i"] < 0:
            self.engine_sat_since = None
            return []
        rpm_target = s["steps"][s["i"]][0]
        if s["angle"] >= ANGLE_MAX - 0.5 and rpm < rpm_target - RPM_TOL:
            self.engine_sat_since = self.engine_sat_since or now
        else:
            self.engine_sat_since = None
        if self.engine_sat_since and now - self.engine_sat_since > ENGINE_SAT_S:
            return [("orange", f"Engine not responding: servo at max ({ANGLE_MAX:g} deg) but RPM {rpm:.0f} "
                               f"< target {rpm_target:.0f}")]
        return []

    def ckp_status(self):
        """Judge the crank signal from the last CKP_WINDOW_S seconds of RPM readings. Returns (text, color)."""
        flag = self.fresh("RPM_FLAG", 2.0)
        if flag is not None:
            rejrate = self.fresh("RPM_REJECTS", 2.0)
            reason = RPM_FLAG_TEXT.get(int(flag), f"code {int(flag)}")
            extra = "" if rejrate is None else f"  ({rejrate:.0f}/s)"
            return f"⚠ CKP signal: {reason}{extra}", "#ff5c5c"

        cutoff = time.time() - CKP_WINDOW_S
        recent = [r for t, r in self.rpm_hist if t >= cutoff]
        if not recent:
            return "CKP signal: no RPM data from ESP32", MUTED
        nonzero = sorted(r for r in recent if r > 0)
        if not nonzero:
            return "CKP signal: none (0 RPM - sensor unplugged or crank stopped)", "#ffb347"
        if len(nonzero) < len(recent):
            return "⚠ CKP signal: dropping out (mix of 0 and nonzero RPM)", "#ff5c5c"
        if nonzero[-1] > RPM_MAX_PLAUSIBLE:
            return f"⚠ CKP signal: noise ({nonzero[-1]:.0f} RPM is impossible)", "#ff5c5c"
        median = nonzero[len(nonzero) // 2]
        spread = (nonzero[-1] - nonzero[0]) / median
        if len(nonzero) >= 3 and spread > RPM_MAX_SPREAD:
            return f"⚠ CKP signal: noisy (RPM {nonzero[0]:.0f}-{nonzero[-1]:.0f} within {CKP_WINDOW_S:g} s)", "#ff5c5c"
        return f"CKP signal: OK ({median:.0f} RPM)", "#7CCB7C"

    # ---------------- serial helpers ----------------
    def send(self, text):
        """Send one command line to the ESP32. Returns False if not connected or the write failed."""
        try:
            self.ser.write((text + "\n").encode())
            return True
        except (serial.SerialException, AttributeError, OSError) as e:   # AttributeError: self.ser is None
            print(f"Send failed ({text}): {e}")
            return False

    def fresh(self, key, max_age):
        """Newest logged value of this type if it arrived within max_age seconds, else None."""
        t = self.latest_t.get(key)
        if t is None or time.time() - t > max_age:
            return None
        return self.latest[key]

    def poll_status(self):
        """While not recording, show '#' status lines from the ESP32 (calibration results, errors)."""
        # skip while recording (poll_serial reads the port then) and while finish_recording
        # is still draining the last lines into esp.csv (self.csv not closed yet)
        if self.ser and not self.is_running and self.csv is None:
            try:
                while self.ser.in_waiting > 0:
                    line = self.ser.readline().decode("utf-8", errors="replace").strip()
                    if line.startswith("#"):
                        print(line)
                        self.feedback.configure(text=line[1:].strip(), text_color=MUTED)
            except (serial.SerialException, OSError):
                pass
        self.after(100, self.poll_status)

    def drain_serial(self):
        """Read every line waiting on the serial port.
        '#' lines are status messages; 'time,type,value' lines are data (written to esp.csv
        and stored in self.latest for the live readout and the sweep controller)."""
        while self.ser.in_waiting > 0:
            line = self.ser.readline().decode("utf-8", errors="replace").strip()
            if line.startswith("#"):
                print(line)
                self.feedback.configure(text=line[1:].strip(), text_color=MUTED)
                # a throttle fault on the ESP32 means the plate is no longer controlled: stop the sweep
                if "FAULT" in line and self.sweep is not None:
                    self.stop_sweep("Aborted: throttle fault", stop_recording=True)
                continue
            parts = line.split(",")
            if len(parts) == 3:              # ignore partial / garbled lines
                if self.writer:
                    self.writer.writerow(parts)
                try:
                    now = time.time()
                    self.latest[parts[1]] = float(parts[2])   # e.g. latest["RPM"] = 1800.0
                    self.latest_t[parts[1]] = now
                    if parts[1] == "RPM":
                        self.rpm_hist.append((now, float(parts[2])))
                except ValueError:
                    pass
        if self.csv:
            self.csv.flush()                 # so data is on disk even if the program crashes

    def poll_serial(self):
        """Every 50 ms while recording: read the ESP32. If the port dies, stop everything safely."""
        if not self.is_running:
            return
        try:
            self.drain_serial()
        except (serial.SerialException, OSError) as e:
            print(f"Serial read failed: {e}")
            self.stop_sweep("Aborted: serial lost")
            self.is_running = False
            self.end_recording()
            self.reset_button()
            return

        self.job = self.after(50, self.poll_serial) # run again in 50 ms

    # ---------------- start / stop ----------------
    def toggle_state(self):
        """START/STOP button handler (also called by stop_sweep to end a recording)."""
        self.is_running = not self.is_running
        if self.is_running:
            self.toggle_button.configure(text="STOP", fg_color=STOP_FG, hover_color=STOP_HOVER, text_color=STOP_TEXT)
            self.start_recording()
        else:
            self.toggle_button.configure(text="START", fg_color=START_FG, hover_color=START_HOVER, text_color=START_TEXT)
            self.end_recording()

    def start_recording(self):
        """Make the run folder, tell the ESP32 to START, open esp.csv, start the LabJack, and
        optionally start the sweep."""
        if not self.ser:
            self.feedback.configure(text="ESP32 not connected", text_color="#ff5c5c")
            self.reset_button()
            return

        cfg = None
        if self.sweep_switch.get():          # validate sweep settings before touching anything
            try:
                cfg = self.read_sweep_settings()
            except ValueError as e:
                self.sweep_status.configure(text=f"Sweep settings: {e}", text_color="#ff5c5c")
                self.reset_button()
                return

        # check the LabJack BEFORE sending START, so a missing LabJack is caught immediately
        # (is_running is already True here, so call labjack_present() directly)
        lj_ok, msg = labjack_present()
        self.lj_label.configure(text=msg, text_color=MUTED if lj_ok else "#ff5c5c")
        if not lj_ok:
            if LJ_REQUIRED:
                self.feedback.configure(text="Not started: LabJack not found (plug it in, press Reconnect)",
                                        text_color="#ff5c5c")
                self.reset_button()
                return
            self.lj_label.configure(text="LabJack not found - recording ESP32 data only (no lj.bin)",
                                    text_color="#ffb347")

        # run folder: <DATA_DIR>/<run name>_<month-day_hour-min-sec>
        stamp = datetime.now(ZoneInfo("America/Denver")).strftime("%m-%d_%H-%M-%S")
        self.run_dir = os.path.join(DATA_DIR, f"{self.run_name or 'run'}_{stamp}")
        os.makedirs(self.run_dir, exist_ok=True)
        self.latest.clear()                  # forget values from the previous run
        self.latest_t.clear()
        self.rpm_hist.clear()
        self.plate_bad_since = self.plate_bind_since = self.engine_sat_since = None

        try:
            self.ser.reset_input_buffer()    # throw away anything old sitting in the serial buffer
            t_sent = time.time()             # PC time START was sent (stored in meta.json to line up ESP and LabJack data)
            self.ser.write(b"START\n")
        except (serial.SerialException, AttributeError, OSError) as e:
            print(f"ERROR: Could not write to the ESP32: {e}")
            self.reset_button()
            return

        self.csv = open(os.path.join(self.run_dir, "esp.csv"), mode='w', newline='', encoding='utf-8')
        self.writer = csv.writer(self.csv)
        self.writer.writerow(["esp_us_time", "type", "value"])

        if self.daq_job:
            self.after_cancel(self.daq_job)
            self.daq_job = None
        if lj_ok:
            # LabJack streams in its own thread until daq.stop(); minutes=None = no time limit
            self.daq.start(outdir=self.run_dir, minutes=None,
                           meta={"pc_start_sent": t_sent, "run_name": self.run_name, "sweep": cfg})
            # start the LabJack watchdog (runs every LJ_CHECK_MS for the whole recording)
            self.lj_start_t = time.time()
            self.lj_prev_scan = None
            self.lj_scan_t = self.lj_start_t
            self.daq_job = self.after(LJ_CHECK_MS, self.check_daq)
        else:
            # no LabJack: don't start the stream (it would only fail) and clear the previous run's
            # status, so old errors and stale AIN values aren't shown for this run
            self.daq.info = {}
            self.daq.health = None
            self.daq.last_scan = None

        # fresh start: replace whatever the left-side message line said before (old errors included)
        self.feedback.configure(text=f"Recording to {os.path.basename(self.run_dir)}", text_color=MUTED)
        print("run folder: ", self.run_dir)
        self.poll_serial()                   # start the 50 ms serial read loop
        if cfg:
            self.begin_sweep(cfg)

    def check_daq(self):
        """LabJack watchdog, every LJ_CHECK_MS while recording. Catches:
          - an error reported by LJLogger (e.g. device not found, stream error)
          - the stream thread no longer running
          - no new scans for LJ_STALL_S (e.g. USB unplugged mid-run)
        With LJ_REQUIRED the recording is stopped; otherwise it only warns."""
        self.daq_job = None
        if not self.is_running:
            return
        now = time.time()
        problem = None

        errs = self.daq.info.get("errors")
        if errs:
            problem = f"LabJack error: {errs[-1]}"
        else:
            # has a new scan arrived since the last check? (LJLogger replaces last_scan with each new read)
            scan = self.daq.last_scan
            if scan is not None and scan is not self.lj_prev_scan:
                self.lj_prev_scan = scan
                self.lj_scan_t = now
            if now - self.lj_start_t > LJ_START_GRACE_S:      # give the stream time to start first
                if not self.daq.running:
                    problem = "LabJack stream stopped"
                elif self.lj_prev_scan is None:
                    problem = "LabJack started but sent no data"
                elif now - self.lj_scan_t > LJ_STALL_S:
                    problem = f"LabJack stream frozen (no new data for {now - self.lj_scan_t:.1f} s)"

        if problem is None:
            self.lj_label.configure(text="LabJack: streaming", text_color="#7CCB7C")
        elif LJ_REQUIRED:
            self.lj_label.configure(text=f"{problem} - recording stopped", text_color="#ff5c5c")
            self.stop_sweep("Aborted: LabJack problem")
            self.toggle_state()                               # same as pressing STOP
            self.lj_label.configure(text=f"{problem} - recording stopped", text_color="#ff5c5c")
            return
        else:
            self.lj_label.configure(text=f"{problem} (still recording ESP32 data)", text_color="#ffb347")

        self.daq_job = self.after(LJ_CHECK_MS, self.check_daq)

    def end_recording(self):
        """Stop the sweep, tell the ESP32 to STOP, stop the LabJack. Files close in finish_recording."""
        if self.job:                         # stop the serial read loop
            self.after_cancel(self.job)
            self.job = None
        if self.daq_job:                     # stop the LabJack watchdog
            self.after_cancel(self.daq_job)
            self.daq_job = None
        self.stop_sweep("Sweep stopped")     # also returns servo (and throttle, if used) to 0
        self.send("STOP")
        self.toggle_button.configure(state="disabled")   # until finish_recording is done
        self.after(200, self.finish_recording)           # give the ESP32 200 ms to send its last lines
        self.daq.stop()
        errs = self.daq.info.get("errors")
        if errs:
            # LabJack problems go on the LabJack status line (rewritten by the next START),
            # not the left-side message line, so they don't linger after a later run works
            self.lj_label.configure(text=f"LabJack error last run: {errs[-1]}", text_color="#ff5c5c")

    def finish_recording(self):
        """Read the last ESP32 lines into esp.csv and close it."""
        if self.csv:
            try:
                self.drain_serial()
            except (serial.SerialException, AttributeError, OSError):
                pass
            self.csv.close()
            self.csv = None
            self.writer = None
            self.name_feedback.configure(text=f"Saved to {self.run_dir}")
        self.toggle_button.configure(state="normal")

    # ---------------- sweep ----------------
    # How a sweep works:
    #   steps = every (rpm, throttle) pair. For each step:
    #     "settle" phase: move the throttle plate, adjust the servo until RPM and plate position
    #                     stay inside RPM_TOL / THR_TOL for SETTLE_S seconds (or STEP_TIMEOUT_S passes)
    #     "dwell" phase:  send "MARK n" so the data can be cut later, hold for dwell_s seconds,
    #                     then send "MARK 0" and go to the next step
    #   Each step also gets a row in steps.csv. sweep_tick runs every TICK_MS and does all of this.

    def read_sweep_settings(self):
        """Read and check the sweep boxes. Raises ValueError with a readable message if something is wrong."""
        rpms = parse_list(self.rpm_list_entry.get())
        if not rpms:
            raise ValueError("enter at least one RPM setpoint")
        if min(rpms) <= 0:
            raise ValueError("RPM setpoints must be > 0")
        thr_txt = self.thr_list_entry.get().strip()
        thrs = parse_list(thr_txt) if thr_txt else [None]   # None = don't command the plate (cable/manual)
        if any(t is not None and not 0 <= t <= 100 for t in thrs):
            raise ValueError("throttle must be 0-100 %")
        dwell_txt = self.dwell_entry.get().strip()
        dwell = float(dwell_txt) if dwell_txt else 5.0
        if dwell <= 0:
            raise ValueError("dwell must be > 0")
        return {"rpms": rpms, "throttles": thrs, "dwell_s": dwell}

    def begin_sweep(self, cfg):
        """Build the step list, open steps.csv, and start the sweep_tick timer."""
        steps = []
        for i, rpm in enumerate(cfg["rpms"]):
            thrs = cfg["throttles"] if i % 2 == 0 else cfg["throttles"][::-1]  # serpentine: less plate travel
            for thr in thrs:
                steps.append((rpm, thr))
        self.steps_file = open(os.path.join(self.run_dir, "steps.csv"), "w", newline="")
        self.steps_writer = csv.writer(self.steps_file)
        self.steps_writer.writerow(["step", "rpm_target", "throttle_pct", "settled", "pc_time_mark", "rpm_at_mark", "pos_at_mark"])
        self.sweep = {
            "cfg": cfg, "steps": steps, "i": -1, "phase": "settle",   # i = -1 so next_step() moves to step 0
            "angle": self.angle, "last_tick": time.time(),           # start the RPM controller from the current servo angle
            "abort_rpm": max(cfg["rpms"]) * RPM_ABORT_MARGIN,
        }
        self.next_step()
        self.sweep_job = self.after(TICK_MS, self.sweep_tick)

    def next_step(self):
        """Move to the next step. Returns False (and ends the sweep + recording) when all steps are done."""
        s = self.sweep
        s["i"] += 1
        if s["i"] >= len(s["steps"]):
            self.stop_sweep("Sweep complete", stop_recording=True)
            return False
        rpm, thr = s["steps"][s["i"]]
        s["phase"] = "settle"
        s["t_step"] = time.time()            # when this step started (for timeouts)
        s["t_ok"] = None                     # when RPM/plate first came inside the bands
        if thr is not None:
            self.send(f"THROTTLE {thr:g}")
        thr_txt = "manual" if thr is None else f"{thr:g} %"
        self.sweep_status.configure(text=f"Step {s['i'] + 1}/{len(s['steps'])}: {rpm:g} RPM, throttle {thr_txt} - settling",
                                    text_color=MUTED)
        return True

    def set_angle(self, angle):
        """Command the Predator throttle servo and remember the angle."""
        self.angle = angle
        self.send(f"SPEED {angle:.1f}")

    def sweep_tick(self):
        """Runs every TICK_MS during a sweep: safety checks, RPM hold, and the settle/dwell state machine."""
        s = self.sweep
        if s is None or not self.is_running:
            return
        now = time.time()
        dt = now - s["last_tick"]            # actual time since the last tick (timers are not exact)
        s["last_tick"] = now
        rpm_target, thr = s["steps"][s["i"]]
        rpm = self.fresh("RPM", 1.5)         # None if no RPM line in the last 1.5 s

        # safety checks
        if rpm is not None and rpm > s["abort_rpm"]:
            self.stop_sweep(f"Aborted: RPM {rpm:.0f} above limit", stop_recording=True)
            return
        # missing OR zero RPM: without this, a stopped/unplugged CKP (ESP sends "RPM,0") would make the
        # RPM controller keep opening the servo toward ANGLE_MAX. Timer restarts whenever RPM is > 0.
        if rpm is not None and rpm > 0:
            s["t_rpm_ok"] = now
        if now - s.get("t_rpm_ok", s["t_step"]) > NO_RPM_ABORT_S:
            why = "no RPM data from ESP32" if rpm is None else "RPM stuck at 0 (CKP signal lost?)"
            self.stop_sweep(f"Aborted: {why}", stop_recording=True)
            return
        pos = self.fresh("pos", 1.0)
        if thr is not None and pos is None and now - s["t_step"] > 5:
            self.stop_sweep("Aborted: no throttle position feedback (calibrate the throttle first)", stop_recording=True)
            return

        # RPM hold: slow integral controller on servo angle
        # angle change = RPM_KI * error * dt, limited to RPM_SLEW deg/s, angle kept in 0..ANGLE_MAX
        if rpm is not None:
            err = rpm_target - rpm
            step = max(-RPM_SLEW * dt, min(RPM_SLEW * dt, RPM_KI * err * dt))
            s["angle"] = max(0.0, min(ANGLE_MAX, s["angle"] + step))
            self.set_angle(s["angle"])

        if s["phase"] == "settle":
            # in_band = RPM (and plate, if commanded) are close enough to their targets right now
            in_band = rpm is not None and abs(rpm_target - rpm) <= RPM_TOL
            if thr is not None:
                in_band = in_band and pos is not None and abs(thr / 100.0 - pos) <= THR_TOL
            if in_band:
                if s["t_ok"] is None:
                    s["t_ok"] = now          # just entered the band: start the settle timer
                ok = (now - s["t_ok"]) >= SETTLE_S
            else:
                s["t_ok"] = None             # left the band: settle timer starts over
                ok = False
            # settled, or gave up waiting: start the dwell either way (settled=0 is written to steps.csv)
            if ok or (now - s["t_step"]) > STEP_TIMEOUT_S:
                s["phase"] = "dwell"
                s["t_dwell_end"] = now + s["cfg"]["dwell_s"]
                self.send(f"MARK {s['i'] + 1}")   # ESP32 logs a MARK line with its own timestamp
                self.steps_writer.writerow([s["i"] + 1, rpm_target, "" if thr is None else thr, int(ok),
                                            f"{now:.3f}", "" if rpm is None else f"{rpm:.0f}",
                                            "" if pos is None else f"{pos:.3f}"])
                self.steps_file.flush()
                self.sweep_status.configure(
                    text=f"Step {s['i'] + 1}/{len(s['steps'])}: recording dwell" + ("" if ok else " (did NOT settle)"),
                    text_color=MUTED if ok else "#ffb347")
        elif s["phase"] == "dwell":
            if now >= s["t_dwell_end"]:
                self.send("MARK 0")          # MARK 0 = end of this step's dwell window
                if not self.next_step():
                    return                   # sweep finished, don't reschedule

        self.sweep_job = self.after(TICK_MS, self.sweep_tick)

    def stop_sweep(self, message, stop_recording=False):
        """End the sweep (if one is running): cancel the timer, close steps.csv, return servo/throttle to 0.
        Safe to call when no sweep is running. stop_recording=True also presses STOP."""
        had = self.sweep is not None
        uses_thr = had and any(t is not None for _, t in self.sweep["steps"])
        if self.sweep_job:
            self.after_cancel(self.sweep_job)
            self.sweep_job = None
        self.sweep = None
        if self.steps_file:
            self.steps_file.close()
            self.steps_file = None
        if had:
            self.send("SPEED 0")
            self.angle = 0.0
            if uses_thr:
                self.send("THROTTLE 0")
            self.sweep_status.configure(text=message)
        if stop_recording and self.is_running:
            self.toggle_state()              # same as pressing STOP

    # ---------------- analysis ----------------
    def analyze_run(self):
        """Pick a run folder (and optionally a tare folder), run analyze_run.py on it, then open the VE graph."""
        if self.is_running or self.csv is not None:
            self.name_feedback.configure(text="Stop recording before analyzing", text_color="#ff5c5c")
            return
        if self.analysis is not None:        # one analysis at a time
            return
        data_dir = os.path.abspath(DATA_DIR)
        start = data_dir if os.path.isdir(data_dir) else os.getcwd()
        run = filedialog.askdirectory(parent=self, title="Pick the RUN folder to analyze", initialdir=start)
        if not run:                          # user pressed Cancel
            return
        if not os.path.exists(os.path.join(run, "lj.bin")):
            self.name_feedback.configure(text="That is not a run folder (no lj.bin inside)", text_color="#ff5c5c")
            return
        # tare = a run with the engine off, used to zero the pressure sensors
        tare = filedialog.askdirectory(parent=self, title="Pick the TARE folder (Cancel = analyze without a tare)",
                                       initialdir=self.tare_dir or os.path.dirname(run))
        if tare and not os.path.exists(os.path.join(tare, "lj.bin")):
            self.name_feedback.configure(text="That tare folder has no lj.bin inside", text_color="#ff5c5c")
            return
        script = os.path.join(os.path.dirname(os.path.abspath(__file__)), "analyze_run.py")
        cmd = [sys.executable, script, run]  # same Python interpreter that is running this GUI
        if tare:
            self.tare_dir = tare
            cmd += ["--tare", tare]

        job = {"run": run, "tare": bool(tare), "result": None}

        def work():   # separate process + thread, so the window stays responsive
            try:
                job["result"] = subprocess.run(cmd, capture_output=True, text=True)
            except Exception as e:
                job["result"] = e

        self.analysis = job
        self.analyze_button.configure(state="disabled")
        self.name_feedback.configure(text=f"Analyzing {os.path.basename(run)}...", text_color=MUTED)
        threading.Thread(target=work, daemon=True).start()
        self.after(300, self.check_analysis)  # check back on the main thread (tkinter isn't thread-safe)

    def check_analysis(self):
        """Every 300 ms until the analysis finishes, then report the result and open the heatmap."""
        job = self.analysis
        if job is None:
            return
        res = job["result"]
        if res is None:                      # still running
            self.after(300, self.check_analysis)
            return
        self.analysis = None
        self.analyze_button.configure(state="normal")
        if isinstance(res, Exception):       # the process could not even start
            self.name_feedback.configure(text=f"Could not start analysis: {res}", text_color="#ff5c5c")
            return
        print(res.stdout)
        if res.returncode != 0:              # script crashed: show its last error line
            print(res.stderr)
            lines = [ln for ln in (res.stderr or res.stdout).strip().splitlines() if ln.strip()]
            self.name_feedback.configure(text="Analysis failed: " + (lines[-1] if lines else "unknown error"),
                                         text_color="#ff5c5c")
            return
        note = "" if job["tare"] else " (no tare: expect a zero-offset error)"
        self.name_feedback.configure(text=f"Analysis saved in {job['run']}{note}", text_color=MUTED)
        self.open_file(os.path.join(job["run"], "ve_heatmap.png"))

    def open_file(self, path):
        """Open a file in the computer's default viewer."""
        if not os.path.exists(path):
            return
        try:
            if sys.platform.startswith("win"):
                os.startfile(path)
            elif sys.platform == "darwin":
                subprocess.Popen(["open", path])
            else:
                subprocess.Popen(["xdg-open", path])
        except Exception as e:
            print(f"Could not open {path}: {e}")

    # ---------------- manual controls ----------------
    def send_name(self):
        """Check the run name is a legal folder name and use it for the next run folders."""
        text = os.path.splitext(self.name_entry.get().strip())[0]   # drop any extension like ".csv"
        try:
            validate_filename(text)
        except ValidationError as e:
            self.name_feedback.configure(text=f"{text} is not a valid name: {e}", text_color="#ff5c5c")
            return
        self.run_name = text
        self.name_feedback.configure(text=f"Runs will be saved in {DATA_DIR}/{text}_<time>/", text_color=MUTED)

    def send_value(self):
        """Manual servo angle (whole degrees, 0-180). Blocked during a sweep."""
        if self.sweep is not None:
            self.feedback.configure(text="Sweep is running - stop it first", text_color="#ff5c5c")
            return
        text = self.entry.get().strip()
        try:
            value = int(text)
        except ValueError:
            self.feedback.configure(text="Please enter whole number... ", text_color="#ff5c5c")
            return
        if not 0 <= value <= 180:
            self.feedback.configure(text="Number should be between 0 and 180", text_color="#ff5c5c")
            return
        if not self.send(f"SPEED {value}"):
            self.feedback.configure(text="Did not send speed, ESP32 not connected", text_color="#ff5c5c")
            return
        self.angle = float(value)            # so a sweep started later begins from this angle
        self.feedback.configure(text=f"Servo angle: {value}", text_color=MUTED)
        self.entry.delete(0, "end") # clear text entry box

    def send_throttle(self):
        """Manual throttle plate position (0-100 %). Blocked during a sweep.
        The ESP32 replies with '# ERR ...' if the throttle is not calibrated or is faulted."""
        if self.sweep is not None:
            self.feedback.configure(text="Sweep is running - stop it first", text_color="#ff5c5c")
            return
        text = self.thr_entry.get().strip()
        try:
            value = float(text)
        except ValueError:
            self.feedback.configure(text="Please enter a number 0-100", text_color="#ff5c5c")
            return
        if not 0 <= value <= 100:
            self.feedback.configure(text="Throttle should be between 0 and 100 %", text_color="#ff5c5c")
            return
        if not self.send(f"THROTTLE {value:g}"):
            self.feedback.configure(text="Did not send throttle, ESP32 not connected", text_color="#ff5c5c")
            return
        self.feedback.configure(text=f"Throttle: {value:g} %", text_color=MUTED)
        self.thr_entry.delete(0, "end")

    def on_close(self):
        """Window closed: put the servo back to 0, stop the ESP32 and LabJack, close files."""
        try:
            self.stop_sweep("")
            if self.ser and self.ser.is_open:
                self.ser.write(b"SPEED 0\n") # return throttle to 0
                if self.is_running:
                    self.ser.write(b"STOP\n")
                self.ser.close()
        except (serial.SerialException, AttributeError, OSError):
            pass
        finally:                             # runs even if the serial part failed
            if self.job:
                self.after_cancel(self.job)
            if self.daq_job:
                self.after_cancel(self.daq_job)
            if self.daq.running:
                self.daq.stop()
            if self.csv:
                self.csv.close()
            self.destroy()

    def reset_button(self):
        """Put the START/STOP button back to START (used when starting fails or the serial link drops)."""
        self.is_running = False
        self.toggle_button.configure(text="START", state="normal", fg_color=START_FG, hover_color=START_HOVER, text_color=START_TEXT)


if __name__ == "__main__":
    app = App()
    try:
        app.mainloop()
    except KeyboardInterrupt:          # Ctrl+C in the terminal: shut down the same way as closing the window
        app.on_close()
