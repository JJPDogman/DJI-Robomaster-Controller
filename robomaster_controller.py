#!/usr/bin/env python3
"""
RoboMaster EP Controller
========================
Wireless Xbox-controller driving + arm/gripper control, live camera feed,
live telemetry, and a GUI for mapping controller buttons to hobby servos
plugged into the robot's PWM ports.

Install:   pip install robomaster opencv-python pillow pygame
Run:       python robomaster_controller.py

Default controls
----------------
Left stick        drive / strafe
Right stick X     rotate
Right stick Y     arm up / down
RT / LT           arm extend / retract
A (hold)          gripper open
B (hold)          gripper close
X                 recenter arm
Y                 toggle slow (precision) mode
Start             toggle EMERGENCY STOP
Everything else (LB, RB, LS, RS, Back, D-pad) can be mapped to servos in the GUI.

Choosing your input
-------------------
Use the "Input" dropdown at the top to pick a connected controller or the Keyboard.
Only the selected input drives the robot. The "Input Setup" tab has step-by-step
wizards that calibrate ANY controller layout (not just Xbox) and rebind keyboard keys.
Your choices are saved in robomaster_config.json.

Default keyboard layout (click the video area first so the window has focus):
W / S            drive forward / back      A / D   strafe left / right
Q / E            rotate left / right
I / K            arm up / down             L / J   arm out / in
Z (hold)         gripper open              X (hold) gripper close
C                recenter arm              F       toggle slow mode
Esc              toggle EMERGENCY STOP
1 2 3 4 5        servo buttons LB RB LS RS Back
6 7 8 9          servo buttons D-pad Up / Down / Left / Right
"""

import json
import os
import platform
import queue
import sys
import threading
import time
from dataclasses import dataclass, asdict

import tkinter as tk
from tkinter import ttk, messagebox, filedialog

import cv2
from PIL import Image, ImageTk

os.environ.setdefault("SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS", "1")  # work when window unfocused
os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")
import pygame

try:
    from robomaster import robot, camera as rm_camera, conn as rm_conn, action as rm_action
    SDK_ERROR = None
except Exception as exc:  # GUI still opens so you can test the controller
    robot = None
    rm_camera = None
    rm_conn = None
    rm_action = None
    SDK_ERROR = repr(exc)

# When bundled into an exe, keep the settings file next to the exe (portable),
# not in the temporary folder PyInstaller unpacks to.
if getattr(sys, "frozen", False):
    _APP_DIR = os.path.dirname(os.path.abspath(sys.executable))
else:
    _APP_DIR = os.path.dirname(os.path.abspath(__file__))
CONFIG_PATH = os.path.join(_APP_DIR, "robomaster_config.json")
ERROR_LOG_PATH = os.path.join(_APP_DIR, "robomaster_error.log")

# ---- crash reporting ------------------------------------------------------------
# A windowed exe has no console, so an unhandled error would otherwise just vanish (or kill the
# window). Everything unexpected is written to robomaster_error.log next to the exe.
import traceback

_crash_hook = None          # set by App: shows the error in the log box / a dialog


def write_error_log(where, exc_type, exc, tb):
    text = "".join(traceback.format_exception(exc_type, exc, tb))
    try:
        with open(ERROR_LOG_PATH, "a", encoding="utf-8") as f:
            f.write("---- %s  (%s)\n%s\n" % (time.strftime("%Y-%m-%d %H:%M:%S"), where, text))
    except Exception:
        pass
    if _crash_hook is not None:
        try:
            _crash_hook(where, exc_type, exc, text)
        except Exception:
            pass


def install_crash_logging():
    def _sys_hook(t, v, tb):
        write_error_log("main thread", t, v, tb)

    def _thread_hook(args):
        write_error_log("thread " + str(getattr(args.thread, "name", "?")),
                        args.exc_type, args.exc_value, args.exc_traceback)

    sys.excepthook = _sys_hook
    if hasattr(threading, "excepthook"):
        threading.excepthook = _thread_hook
    try:                                    # hard crashes (native code) leave a trace too
        import faulthandler
        global _fault_file
        _fault_file = open(os.path.join(_APP_DIR, "robomaster_fault.log"), "a")
        faulthandler.enable(file=_fault_file)
    except Exception:
        pass


# ---- servo outputs ----------------------------------------------------------------
# "servo" = the robot's 3 servo ports (SDK: servo.moveto, angle -180..180, 0 = centre)
# "pwm"   = the 6-pin PWM header on the chassis (SDK: chassis.set_pwm_value, duty in whole %)
IFACE_LABELS = {"servo": "Servo port (1-3)", "pwm": "PWM port (1-6)"}
IFACE_FROM_LABEL = {v: k for k, v in IFACE_LABELS.items()}
IFACE_RANGE = {"servo": (-180.0, 180.0), "pwm": (0.0, 180.0)}
IFACE_CENTER = {"servo": 0.0, "pwm": 90.0}
IFACE_PORTS = {"servo": 3, "pwm": 6}


def binding_iface(b):
    i = b.get("iface")
    return i if i in IFACE_LABELS else "pwm"      # bindings from older versions used the PWM header

RESERVED_BUTTONS = {"A", "B", "X", "Y", "Start"}
BINDABLE_BUTTONS = ["LB", "RB", "LS", "RS", "Back", "DPad Up", "DPad Down", "DPad Left", "DPad Right"]
SERVO_MODES = ["Toggle A/B", "Hold -> B (release -> A)", "Sweep toward B (hold)", "Sweep toward A (hold)"]
RESOLUTIONS = ["360p", "540p", "720p"]

# ---- input system -------------------------------------------------------------
# Everything is expressed in "Xbox terms": 4 stick axes, 2 triggers, 14 buttons.
# A calibrated controller layout / keyboard layout just says which physical input
# (or key) stands in for each of these.
KEYBOARD_LABEL = "Keyboard"
NOT_CONNECTED = " (not connected)"
STICK_NAMES = ["LX", "LY", "RX", "RY"]
BUTTON_NAMES = ["A", "B", "X", "Y", "LB", "RB", "Back", "Start", "LS", "RS",
                "DPad Up", "DPad Down", "DPad Left", "DPad Right"]

# Default keyboard layout: control -> Tk key name (lower-case).
# "LY-" means "stick pushed up/forward", "LY+" "pushed down/back", etc.
DEFAULT_KEYMAP = {
    "LY-": "w", "LY+": "s", "LX-": "a", "LX+": "d", "RX-": "q", "RX+": "e",
    "RY-": "i", "RY+": "k", "RT": "l", "LT": "j",
    "A": "z", "B": "x", "X": "c", "Y": "f", "Start": "escape",
    "LB": "1", "RB": "2", "LS": "3", "RS": "4", "Back": "5",
    "DPad Up": "6", "DPad Down": "7", "DPad Left": "8", "DPad Right": "9",
}

# Keyboard wizard steps: (control id, what it does)
KEYBOARD_STEPS = [
    ("LY-", "DRIVE FORWARD"), ("LY+", "DRIVE BACKWARD"),
    ("LX-", "STRAFE LEFT"), ("LX+", "STRAFE RIGHT"),
    ("RX-", "ROTATE LEFT (counter-clockwise)"), ("RX+", "ROTATE RIGHT (clockwise)"),
    ("RY-", "ARM UP"), ("RY+", "ARM DOWN"),
    ("RT", "ARM OUT (extend)"), ("LT", "ARM IN (retract)"),
    ("A", "GRIPPER OPEN (hold)"), ("B", "GRIPPER CLOSE (hold)"),
    ("X", "RECENTER ARM"), ("Y", "SLOW MODE on/off"), ("Start", "EMERGENCY STOP on/off"),
    ("LB", "servo button LB"), ("RB", "servo button RB"), ("LS", "servo button LS"),
    ("RS", "servo button RS"), ("Back", "servo button Back"),
    ("DPad Up", "servo button D-pad Up"), ("DPad Down", "servo button D-pad Down"),
    ("DPad Left", "servo button D-pad Left"), ("DPad Right", "servo button D-pad Right"),
]
KEY_LABELS = dict(KEYBOARD_STEPS)

# Controller wizard steps: (control, kind, prompt, what it does)
#   kind: stick = analog axis, trigger = axis or button, button = button only,
#         dpad = hat / button / axis, roll = timed range measurement
CONTROLLER_STEPS = [
    ("LX", "stick", "Push the LEFT stick all the way to the RIGHT and hold it there.",
     "Left stick right = strafe right"),
    ("LY", "stick", "Push the LEFT stick all the way DOWN and hold it there.",
     "Left stick down = drive backward"),
    ("RX", "stick", "Push the RIGHT stick all the way to the RIGHT and hold it there.",
     "Right stick right = rotate clockwise"),
    ("RY", "stick", "Push the RIGHT stick all the way DOWN and hold it there.",
     "Right stick down = arm down"),
    ("*", "roll", "Now roll BOTH sticks slowly around their outer edge, round and round.",
     "This measures how far each stick really travels"),
    ("RT", "trigger", "Squeeze the RIGHT trigger (RT) all the way in and hold it.", "RT = arm out"),
    ("LT", "trigger", "Squeeze the LEFT trigger (LT) all the way in and hold it.", "LT = arm in"),
    ("A", "button", "Press and hold the A button (bottom face button).", "A = gripper open"),
    ("B", "button", "Press and hold the B button (right face button).", "B = gripper close"),
    ("X", "button", "Press and hold the X button (left face button).", "X = recenter arm"),
    ("Y", "button", "Press and hold the Y button (top face button).", "Y = slow mode"),
    ("LB", "button", "Press and hold the LEFT bumper (LB, above the left trigger).", "LB = free for a servo"),
    ("RB", "button", "Press and hold the RIGHT bumper (RB, above the right trigger).", "RB = free for a servo"),
    ("Back", "button", "Press and hold the BACK / VIEW button (small, left of centre).", "Back = free for a servo"),
    ("Start", "button", "Press and hold the START / MENU button (small, right of centre).", "Start = emergency stop"),
    ("LS", "button", "Click the LEFT stick straight down, like a button.", "LS = free for a servo"),
    ("RS", "button", "Click the RIGHT stick straight down, like a button.", "RS = free for a servo"),
    ("DPad Up", "dpad", "Press and hold D-pad UP.", "D-pad up = free for a servo"),
    ("DPad Down", "dpad", "Press and hold D-pad DOWN.", "D-pad down = free for a servo"),
    ("DPad Left", "dpad", "Press and hold D-pad LEFT.", "D-pad left = free for a servo"),
    ("DPad Right", "dpad", "Press and hold D-pad RIGHT.", "D-pad right = free for a servo"),
]

DEFAULT_CFG = {
    "conn_type": "ap",          # ap = PC joined to robot's own wifi, sta = both on a router, rndis = USB
    "sn": "",                   # only needed for sta mode with several robots
    "resolution": "360p",
    "max_speed": 1.0,           # m/s
    "max_rot": 120.0,           # deg/s
    "slow_factor": 0.35,
    "arm_speed": 60.0,          # mm/s
    "grip_power": 50,           # 1-100
    "input": {
        "source": None,                     # "Keyboard" or a controller's name you picked by hand
        "explicit": False,                  # False = follow the controllers automatically
        "keyboard": dict(DEFAULT_KEYMAP),
        "pads": {},                         # controller name -> calibrated layout
    },
    "auto": {"mode": "python", "code": None, "blocks": [], "invert_turn": False},
    "bindings": [
        {"name": "Servo 1 up", "iface": "servo", "port": 1, "button": "RB", "mode": SERVO_MODES[2],
         "angle_a": -90, "angle_b": 90, "speed": 90, "min_us": 500, "max_us": 2500},
        {"name": "Servo 1 down", "iface": "servo", "port": 1, "button": "LB", "mode": SERVO_MODES[3],
         "angle_a": -90, "angle_b": 90, "speed": 90, "min_us": 500, "max_us": 2500},
    ],
}


def load_config():
    cfg = json.loads(json.dumps(DEFAULT_CFG))
    try:
        with open(CONFIG_PATH, "r", encoding="utf-8") as f:
            cfg.update(json.load(f))
    except Exception:
        pass
    inp = cfg.get("input")
    if not isinstance(inp, dict):
        inp = {}
    keymap = dict(DEFAULT_KEYMAP)
    keymap.update(inp.get("keyboard") or {})
    # "explicit" = you picked the input yourself. Older settings files have no such flag, so a
    # "Keyboard" saved by an earlier version (when it was only a fallback) is not treated as a choice.
    cfg["input"] = {"source": inp.get("source"), "explicit": bool(inp.get("explicit")), "keyboard": keymap,
                    "pads": inp.get("pads") if isinstance(inp.get("pads"), dict) else {}}
    auto = cfg.get("auto") if isinstance(cfg.get("auto"), dict) else {}
    cfg["auto"] = {"mode": auto.get("mode") if auto.get("mode") in ("python", "blocks") else "python",
                   "code": auto.get("code") if isinstance(auto.get("code"), str) else None,
                   "blocks": [b for b in auto.get("blocks", []) if isinstance(b, dict) and b.get("type") in BLOCK_SPECS],
                   "invert_turn": bool(auto.get("invert_turn"))}
    cfg["bindings"] = [b for b in (sanitize_binding(x) for x in cfg.get("bindings") or []) if b]
    return cfg


def sanitize_binding(b):
    """Fill in anything missing / malformed in a saved binding so later code can trust it."""
    if not isinstance(b, dict):
        return None
    try:
        iface = binding_iface(b)
        lo, hi = IFACE_RANGE[iface]
        out = {
            "name": str(b.get("name") or "Servo"),
            "iface": iface,
            "port": min(IFACE_PORTS[iface], max(1, int(b.get("port", 1)))),
            "button": b.get("button") if b.get("button") in BINDABLE_BUTTONS else "LB",
            "mode": b.get("mode") if b.get("mode") in SERVO_MODES else SERVO_MODES[0],
            "angle_a": min(hi, max(lo, float(b.get("angle_a", IFACE_CENTER[iface])))),
            "angle_b": min(hi, max(lo, float(b.get("angle_b", IFACE_CENTER[iface])))),
            "speed": max(1.0, float(b.get("speed", 90))),
            "min_us": int(b.get("min_us", 500)),
            "max_us": int(b.get("max_us", 2500)),
        }
        return out
    except (TypeError, ValueError):
        return None


def deadzone(v, d=0.12):
    if abs(v) < d:
        return 0.0
    return (abs(v) - d) / (1 - d) * (1 if v > 0 else -1)


# --------------------------------------------------------------------------- #
# Gamepad
# --------------------------------------------------------------------------- #
if platform.system() == "Linux":
    BTN_MAP = {"A": 0, "B": 1, "X": 2, "Y": 3, "LB": 4, "RB": 5, "Back": 6, "Start": 7, "LS": 9, "RS": 10}
    AXIS_MAP = {"LX": 0, "LY": 1, "LT": 2, "RX": 3, "RY": 4, "RT": 5}
else:  # Windows / XInput via SDL2
    BTN_MAP = {"A": 0, "B": 1, "X": 2, "Y": 3, "LB": 4, "RB": 5, "Back": 6, "Start": 7, "LS": 8, "RS": 9}
    AXIS_MAP = {"LX": 0, "LY": 1, "RX": 2, "RY": 3, "LT": 4, "RT": 5}


def default_pad_mapping():
    """Standard Xbox-style layout, used until you run the calibration wizard.

    A layout maps each control to a physical input:
      stick : {"type": "stick", "index", "center", "min", "max", "invert"}
      axis  : {"type": "axis", "index", "rest", "pressed"}       (triggers, or buttons on an axis)
      button: {"type": "button", "index"}
      hat   : {"type": "hat", "index", "dir": [x, y]}            (D-pad)
    """
    m = {}
    for n in STICK_NAMES:
        m[n] = {"type": "stick", "index": AXIS_MAP[n], "center": 0.0, "min": -1.0, "max": 1.0, "invert": False}
    for n in ("LT", "RT"):
        m[n] = {"type": "axis", "index": AXIS_MAP[n], "rest": -1.0, "pressed": 1.0, "auto_rest": True}
    for n, i in BTN_MAP.items():
        m[n] = {"type": "button", "index": i}
    for n, d in (("DPad Up", (0, 1)), ("DPad Down", (0, -1)), ("DPad Left", (-1, 0)), ("DPad Right", (1, 0))):
        m[n] = {"type": "hat", "index": 0, "dir": list(d)}
    return m


class Gamepad:
    """Tracks every connected controller and reads the selected one through a layout."""

    def __init__(self):
        pygame.display.init()
        pygame.joystick.init()
        self.devices = {}               # instance id -> Joystick (kept alive here)
        self.js = None                  # the selected controller (None = none selected / unplugged)
        self.name = "No controller"
        self.mapping = default_pad_mapping()
        self.axes = {k: 0.0 for k in AXIS_MAP}
        self.buttons = set()
        self.changed = False            # set when controllers are plugged in / unplugged
        self._seen = {}
        self.scan()

    @staticmethod
    def _iid(js):
        try:
            return js.get_instance_id()
        except Exception:
            return js.get_id()

    def scan(self):
        """(Re)detect connected controllers."""
        found = {}
        for i in range(pygame.joystick.get_count()):
            try:
                j = pygame.joystick.Joystick(i)
                found[self._iid(j)] = j
            except Exception:
                pass
        self.devices = found
        if self.js is not None and self._iid(self.js) not in found:
            self.js, self.name = None, "No controller"
        self.changed = True

    def labels(self):
        """[(label, instance id)] for the dropdown; identical names get '#2', '#3'..."""
        out, count = [], {}
        for iid, j in self.devices.items():
            nm = j.get_name()
            count[nm] = count.get(nm, 0) + 1
            out.append((nm if count[nm] == 1 else "%s #%d" % (nm, count[nm]), iid))
        return out

    def select(self, iid):
        """Use the controller with this instance id (None = no controller)."""
        self.js = self.devices.get(iid) if iid is not None else None
        self.name = self.js.get_name() if self.js is not None else "No controller"
        self._seen = {}
        self.axes = {k: 0.0 for k in AXIS_MAP}
        self.buttons = set()

    def poll(self):
        for e in pygame.event.get():
            if e.type == pygame.JOYDEVICEADDED:
                try:
                    j = pygame.joystick.Joystick(e.device_index)
                    self.devices[self._iid(j)] = j
                    self.changed = True
                except Exception:
                    pass
            elif e.type == pygame.JOYDEVICEREMOVED:
                self.devices.pop(e.instance_id, None)
                self.changed = True
                if self.js is not None and self._iid(self.js) == e.instance_id:
                    self.js, self.name = None, "No controller"
        self.read()

    def raw(self):
        """Unmapped hardware state of the selected controller, or None."""
        js = self.js
        if js is None:
            return None
        try:
            return {"axes": [js.get_axis(i) for i in range(js.get_numaxes())],
                    "buttons": [bool(js.get_button(i)) for i in range(js.get_numbuttons())],
                    "hats": [tuple(js.get_hat(i)) for i in range(js.get_numhats())]}
        except Exception:
            return None

    def read(self):
        """Translate the raw hardware state into Xbox-style axes + buttons."""
        raw = self.raw()
        axes = {k: 0.0 for k in AXIS_MAP}
        buttons = set()
        if raw is not None:
            m = self.mapping
            for n in STICK_NAMES:
                if n in m:
                    axes[n] = self._stick(m[n], raw["axes"])
            for n in ("LT", "RT"):
                if n in m:
                    axes[n] = self._trigger(n, m[n], raw)
            for n in BUTTON_NAMES:
                e = m.get(n)
                if e is not None and self._pressed(n, e, raw):
                    buttons.add(n)
        self.axes, self.buttons = axes, buttons

    @staticmethod
    def _stick(e, ax):
        i = e.get("index", -1)
        if not 0 <= i < len(ax):
            return 0.0
        c = e.get("center", 0.0)
        hi = max(e.get("max", 1.0) - c, 1e-3)
        lo = max(c - e.get("min", -1.0), 1e-3)
        d = ax[i] - c
        v = d / hi if d >= 0 else d / lo
        v = max(-1.0, min(1.0, v))
        return -v if e.get("invert") else v

    def _axis01(self, key, e, ax):
        """0..1 value of an axis-type input, scaled between its rest and pressed values."""
        i = e.get("index", -1)
        if not 0 <= i < len(ax):
            return 0.0
        v = ax[i]
        if e.get("auto_rest"):          # some drivers report 0 until a trigger is first touched
            if v < -0.9:
                self._seen[key] = True
            if not self._seen.get(key):
                return 0.0
        rest, pressed = e.get("rest", 0.0), e.get("pressed", 1.0)
        span = pressed - rest
        if abs(span) < 1e-3:
            return 0.0
        return max(0.0, min(1.0, (v - rest) / span))

    def _trigger(self, name, e, raw):
        t = e.get("type")
        if t == "button":
            i = e.get("index", -1)
            return 1.0 if 0 <= i < len(raw["buttons"]) and raw["buttons"][i] else 0.0
        if t == "axis":
            return self._axis01(name, e, raw["axes"])
        return 0.0

    def _pressed(self, name, e, raw):
        t = e.get("type")
        i = e.get("index", -1)
        if t == "button":
            return 0 <= i < len(raw["buttons"]) and raw["buttons"][i]
        if t == "hat":
            if not 0 <= i < len(raw["hats"]):
                return False
            hx, hy = raw["hats"][i]
            dx, dy = e.get("dir", [0, 0])
            return (dx != 0 and hx == dx) or (dy != 0 and hy == dy)
        if t == "axis":
            return self._axis01(name, e, raw["axes"]) > 0.5
        return False


# --------------------------------------------------------------------------- #
# Setup wizards (record which physical input is which control)
# --------------------------------------------------------------------------- #
class ControllerWizard:
    """Walks through every control and records which physical input it is, plus the
    resting position and true travel of the sticks, so any layout works."""
    kind = "controller"
    ROLL_SECS = 5.0
    SETTLE_MIN = 2.5            # seconds you get to wiggle everything before the rest position is read

    def __init__(self, name, current_mapping):
        self.name = name
        self.mapping = json.loads(json.dumps(current_mapping))
        self.steps = CONTROLLER_STEPS
        self.i = -1             # -1 = measuring the resting position
        self.state = "rest"     # rest -> wait -> hold -> (next step) ... roll
        self.t0 = time.time()
        self.t_roll = 0.0
        self.hist = []
        self.rest = []
        self.cand = None        # (type, index, extra) currently being held
        self.ext = 0.0
        self.used = {}          # identity -> control name (stops one input being used twice)
        self.mm = {}
        self.msg = ""
        self.done = False

    # ---- helpers
    @staticmethod
    def _ident(kind, cand):
        typ, idx, extra = cand
        if typ == "axis":
            return ("axis", idx) if kind == "stick" else ("axis", idx, extra)
        if typ == "button":
            return ("button", idx)
        return ("hat", idx, tuple(extra))

    def _conflict(self, ident):
        for u, owner in self.used.items():
            if u == ident:
                return owner
            if u[0] == "axis" and ident[0] == "axis" and u[1] == ident[1] and (len(u) == 2 or len(ident) == 2):
                return owner
        return None

    def _stable(self):
        if any(any(h["buttons"]) for h in self.hist):
            return False
        for i in range(len(self.hist[0]["axes"])):
            vals = [h["axes"][i] for h in self.hist if i < len(h["axes"])]
            if vals and max(vals) - min(vals) > 0.06:
                return False
        return True

    def _find(self, raw, kind):
        """Look for the input the user is operating. Returns (candidate, blocked_by)."""
        axis_c, btn_c, hat_c = [], [], []
        if kind in ("stick", "trigger", "dpad"):
            for i, v in enumerate(raw["axes"]):
                if i < len(self.rest):
                    d = v - self.rest[i]
                    if abs(d) > 0.5:
                        axis_c.append((abs(d), ("axis", i, 1 if d > 0 else -1)))
        if kind in ("trigger", "button", "dpad"):
            btn_c = [(1.0, ("button", i, 0)) for i, p in enumerate(raw["buttons"]) if p]
        if kind == "dpad":
            hat_c = [(1.0, ("hat", h, (x, y))) for h, (x, y) in enumerate(raw["hats"]) if (x == 0) != (y == 0)]
        order = {"stick": [axis_c], "trigger": [axis_c, btn_c], "button": [btn_c],
                 "dpad": [hat_c, btn_c, axis_c]}[kind]
        blocked = None
        for group in order:
            for _, cand in sorted(group, key=lambda t: -t[0]):
                owner = self._conflict(self._ident(kind, cand))
                if owner is None:
                    return cand, None
                blocked = owner
        return None, blocked

    def _track(self, raw):
        """Follow the held input; True once it has been released."""
        typ, idx, _ = self.cand
        if typ == "axis":
            if idx >= len(raw["axes"]):
                return True
            v = raw["axes"][idx]
            if abs(v - self.rest[idx]) > abs(self.ext - self.rest[idx]):
                self.ext = v
            return abs(v - self.rest[idx]) < 0.3
        if typ == "button":
            return not (idx < len(raw["buttons"]) and raw["buttons"][idx])
        h = raw["hats"][idx] if idx < len(raw["hats"]) else (0, 0)
        return tuple(h) == (0, 0)

    def _advance(self):
        self.i += 1
        self.msg = ""
        self.cand = None
        if self.i >= len(self.steps):
            self.done = True
        elif self.steps[self.i][1] == "roll":
            self.state, self.t_roll, self.mm = "roll", time.time(), {}
        else:
            self.state = "wait"

    def _finish_step(self):
        name, kind = self.steps[self.i][0], self.steps[self.i][1]
        typ, idx, extra = self.cand
        self.used = {k: v for k, v in self.used.items() if v != name}    # redoing a step frees its old input
        self.used[self._ident(kind, self.cand)] = name
        if typ == "axis" and kind == "stick":
            entry = {"type": "stick", "index": idx, "center": self.rest[idx],
                     "min": -1.0, "max": 1.0, "invert": extra < 0}
        elif typ == "axis":
            entry = {"type": "axis", "index": idx, "rest": self.rest[idx], "pressed": self.ext}
        elif typ == "button":
            entry = {"type": "button", "index": idx}
        else:
            entry = {"type": "hat", "index": idx, "dir": list(extra)}
        self.mapping[name] = entry
        self._advance()

    # ---- driven by the app
    def tick(self, raw):
        if raw is None:
            self.msg = "Can't see the controller - is it still connected?"
            return
        now = time.time()
        if self.state == "rest":
            self.msg = ""
            self.hist.append({"axes": list(raw["axes"]), "buttons": list(raw["buttons"])})   # copy, not alias
            del self.hist[:-30]
            if now - self.t0 >= self.SETTLE_MIN and len(self.hist) >= 30 and self._stable():
                self.rest = list(raw["axes"])
                self.i, self.state = 0, "wait"
            return
        if self.done:
            return
        kind = self.steps[self.i][1]
        if self.state == "wait":
            cand, blocked = self._find(raw, kind)
            if cand is not None:
                self.cand = cand
                self.ext = self.rest[cand[1]] if cand[0] == "axis" else 0.0
                self.state, self.msg = "hold", "Got it - now let go."
            elif blocked:
                self.msg = "That input is already used for %s. Use a different one (or press Skip)." % blocked
            else:
                self.msg = ""
        elif self.state == "hold":
            if self._track(raw):
                self._finish_step()
        elif self.state == "roll":
            for n in STICK_NAMES:
                e = self.mapping.get(n)
                if e and e.get("type") == "stick" and e["index"] < len(raw["axes"]):
                    v = raw["axes"][e["index"]]
                    lo, hi = self.mm.get(n, (v, v))
                    self.mm[n] = (min(lo, v), max(hi, v))
            if now - self.t_roll >= self.ROLL_SECS:
                bad = []
                for n, (lo, hi) in self.mm.items():
                    e = self.mapping[n]
                    c = e["center"]
                    if hi - c > 0.2 and c - lo > 0.2:
                        e["min"] = c + (lo - c) * 0.97      # tiny margin so a full push reads 100%
                        e["max"] = c + (hi - c) * 0.97
                    else:
                        bad.append(n)
                self._advance()
                if bad:
                    self.msg = "Couldn't measure the full range of " + ", ".join(bad) + " - used the standard range."

    def skip(self):
        if self.state == "rest":
            if self.hist:
                self.rest = list(self.hist[-1]["axes"])
                self.i, self.state = 0, "wait"
            return
        if not self.done:
            self._advance()

    def back(self):
        if self.state == "rest" or self.i <= 0:
            return
        self.i -= 1
        self.cand, self.msg = None, ""
        if self.steps[self.i][1] == "roll":
            self.state, self.t_roll, self.mm = "roll", time.time(), {}
        else:
            self.state = "wait"

    def view(self):
        """(title, prompt, status text, progress 0..1) for the wizard panel."""
        total = len(self.steps)
        if self.state == "rest":
            left = max(0.0, self.SETTLE_MIN - (time.time() - self.t0))
            status = self.msg or ("Measuring the resting position... %s" % ("%.0fs" % left if left > 0.5 else "hold still"))
            return ("Getting ready",
                    "Wiggle both sticks and squeeze both triggers once, then let go of everything and keep still.",
                    status, 0.0)
        step = self.steps[min(self.i, total - 1)]
        title = "Step %d of %d" % (self.i + 1, total)
        if self.state == "roll":
            left = max(0.0, self.ROLL_SECS - (time.time() - self.t_roll))
            status = "%s\nKeep rolling... %.0fs left" % (step[3], left)
        else:
            status = step[3] + ("\n" + self.msg if self.msg else "\nWaiting for you...")
        return title, step[2], status, self.i / float(total)


class KeyboardWizard:
    """Asks for a key for each control, one at a time."""
    kind = "keyboard"

    def __init__(self, current_map):
        self.old = dict(current_map)
        self.new = {}
        self.steps = KEYBOARD_STEPS
        self.i = 0
        self.msg = ""
        self.done = False

    def on_key(self, key):
        """key = lower-case Tk key name of the key just pressed."""
        if self.done or not key:
            return
        sid = self.steps[self.i][0]
        for other, k in self.new.items():
            if k == key and other != sid:
                self.msg = "'%s' is already used for %s. Press a different key." % (key, KEY_LABELS.get(other, other))
                return
        self.new[sid] = key
        self.skip()

    def skip(self):
        self.msg = ""
        self.i += 1
        if self.i >= len(self.steps):
            self.done = True

    def back(self):
        if self.i > 0 and not self.done:
            self.i -= 1
            self.new.pop(self.steps[self.i][0], None)
            self.msg = ""

    def result(self):
        """New layout; controls you skipped keep their old key unless it is now taken."""
        out = dict(self.new)
        taken = set(out.values())
        for sid, _ in self.steps:
            if sid not in out:
                k = self.old.get(sid)
                if k and k not in taken:
                    out[sid] = k
                    taken.add(k)
        return out

    def view(self):
        total = len(self.steps)
        sid, label = self.steps[self.i]
        cur = self.old.get(sid)
        status = "Currently: %s" % (cur if cur else "(none)")
        status += "\n" + (self.msg if self.msg else "Waiting for a key press...")
        return "Step %d of %d" % (self.i + 1, total), "Press the key for: " + label, status, self.i / float(total)


# --------------------------------------------------------------------------- #
# Servo (PWM port) manager
# --------------------------------------------------------------------------- #
class ServoManager:
    PWM_FREQ = 50  # Hz, standard hobby servo (PWM header only)

    def __init__(self, app):
        self.app = app
        self.angle = {}             # (iface, port) -> current logical angle
        self.toggled = {}
        self.freq_ready = set()

    @property
    def bindings(self):
        return self.app.cfg["bindings"]

    def reset_state(self):
        self.toggled.clear()

    @staticmethod
    def _key(b):
        return (binding_iface(b), int(b["port"]))

    def get_angle(self, b):
        key = self._key(b)
        if key not in self.angle:
            lo, hi = sorted((float(b["angle_a"]), float(b["angle_b"])))
            self.angle[key] = min(hi, max(lo, IFACE_CENTER[key[0]]))
        return self.angle[key]

    def on_connect(self):
        """Forget what we think the servos are doing. Nothing is moved until you press a button,
        so a servo is never yanked to a position just because the app connected."""
        self.freq_ready.clear()
        self.angle.clear()
        self.toggled.clear()

    def set_angle(self, b, angle):
        lo, hi = IFACE_RANGE[binding_iface(b)]
        angle = max(lo, min(hi, float(angle)))
        self.angle[self._key(b)] = angle
        self.output(binding_iface(b), int(b["port"]), angle, b["min_us"], b["max_us"])

    def output(self, iface, port, angle, min_us=500, max_us=2500):
        """Queue an output. A background thread sends it, so a slow reply never freezes the window."""
        if self.app.ep is None or not self.app.connected:
            return
        if iface == "servo":
            with self.app.cmd_lock:
                self.app.servo_pending[int(port)] = int(round(angle))   # newest value per port wins
        else:
            pulse = min_us + (angle / 180.0) * (max_us - min_us)
            # The SDK takes whole percent only (and ignores 0), so ~11 positions at 50 Hz.
            duty = int(round(pulse / (1_000_000 / self.PWM_FREQ) * 100.0))
            duty = max(1, min(100, duty))
            with self.app.cmd_lock:
                self.app.pwm_pending[int(port)] = duty

    def press(self, button):
        for i, b in enumerate(self.bindings):
            if b["button"] != button:
                continue
            if b["mode"] == SERVO_MODES[0]:
                self.toggled[i] = not self.toggled.get(i, False)
                self.set_angle(b, b["angle_b"] if self.toggled[i] else b["angle_a"])
            elif b["mode"] == SERVO_MODES[1]:
                self.set_angle(b, b["angle_b"])

    def release(self, button):
        for b in self.bindings:
            if b["button"] == button and b["mode"] == SERVO_MODES[1]:
                self.set_angle(b, b["angle_a"])

    def tick(self, dt, held):
        for b in self.bindings:
            if b["button"] not in held:
                continue
            lo, hi = sorted((float(b["angle_a"]), float(b["angle_b"])))
            cur = self.get_angle(b)
            if b["mode"] == SERVO_MODES[2]:
                new = min(hi, cur + b["speed"] * dt)
            elif b["mode"] == SERVO_MODES[3]:
                new = max(lo, cur - b["speed"] * dt)
            else:
                continue
            if abs(new - cur) > 0.05:
                self.set_angle(b, new)


# --------------------------------------------------------------------------- #
# Autonomous programs: API, block definitions, code generator
# --------------------------------------------------------------------------- #
class StopProgram(BaseException):
    """Raised inside a running program when you press Stop (BaseException so a program's own
    `except Exception:` can't swallow it)."""


class AutoAPI:
    """Everything a program can call. Distances are in metres, angles in degrees, time in seconds."""

    def __init__(self, app, ep, stop_event, invert_turn=False):
        self.app, self.ep, self._stop, self.invert_turn = app, ep, stop_event, invert_turn

    # ---- helpers
    def _chk(self):
        if self._stop.is_set():
            raise StopProgram()

    def _act(self, label, start, timeout):
        self._chk()
        res = self.app._do_action(self.ep, label, start, timeout, abort=self._stop.is_set)
        self._chk()
        if res != "ok":
            self.app.log(f"{label}: {res} (program continues)")
        return res == "ok"

    @staticmethod
    def _num(v, name):
        try:
            return float(v)
        except (TypeError, ValueError):
            raise ValueError(f"{name} must be a number, got {v!r}")

    # ---- driving by exact distance / angle
    def move(self, forward=0.0, right=0.0, speed=0.5):
        """Drive forward/right by exact distances (metres; negative = backward/left). Waits until done."""
        x, y = self._num(forward, "forward"), self._num(right, "right")
        if abs(x) > 5 or abs(y) > 5:
            raise ValueError("The robot can move at most 5 m per move command - use several.")
        spd = min(2.0, max(0.5, self._num(speed, "speed")))
        dist = (x * x + y * y) ** 0.5
        if dist < 0.005:
            return True
        return self._act("Move", lambda: self.ep.chassis.move(x=x, y=y, z=0, xy_speed=spd), dist / spd + 4.0)

    def forward(self, metres, speed=0.5):
        return self.move(forward=metres, speed=speed)

    def backward(self, metres, speed=0.5):
        return self.move(forward=-self._num(metres, "metres"), speed=speed)

    def right(self, metres, speed=0.5):
        return self.move(right=metres, speed=speed)

    def left(self, metres, speed=0.5):
        return self.move(right=-self._num(metres, "metres"), speed=speed)

    def turn_left(self, degrees, speed=60):
        return self.turn(-self._num(degrees, "degrees"), speed)

    def turn_right(self, degrees, speed=60):
        return self.turn(degrees, speed)

    def turn(self, degrees, speed=60):
        """Rotate on the spot by exact degrees. Positive = clockwise (right)."""
        deg = self._num(degrees, "degrees")
        if abs(deg) > 1800:
            raise ValueError("At most 1800 degrees per turn command.")
        if abs(deg) < 0.1:
            return True
        spd = min(540.0, max(10.0, self._num(speed, "speed")))
        # Assumed SDK convention: positive z = counter-clockwise, so "right" is negative.
        # The "Invert turns" checkbox flips it if your robot turns the other way.
        z = deg if self.invert_turn else -deg
        return self._act("Turn", lambda: self.ep.chassis.move(x=0, y=0, z=z, z_speed=spd), abs(deg) / spd + 4.0)

    def drive(self, x=0.0, y=0.0, z=0.0, seconds=1.0):
        """Drive at a speed (m/s, m/s, deg/s) for a number of seconds, then stop."""
        self._chk()
        end = time.time() + self._num(seconds, "seconds")
        try:
            while time.time() < end:
                self._chk()
                self.ep.chassis.drive_speed(x=x, y=y, z=z, timeout=0.3)
                time.sleep(0.05)
        finally:
            self.stop()

    def stop(self):
        try:
            self.ep.chassis.drive_speed(x=0, y=0, z=0)
        except Exception:
            pass

    # ---- arm and gripper
    def arm_move(self, x_mm=0, y_mm=0):
        """Move the arm by x (forward) / y (up) millimetres from where it is."""
        x, y = int(round(self._num(x_mm, "x_mm"))), int(round(self._num(y_mm, "y_mm")))
        return self._act("Arm", lambda: self.ep.robotic_arm.move(x=x, y=y), 5.0)

    def arm_to(self, x_mm, y_mm):
        """Move the arm to an absolute position (mm)."""
        x, y = int(round(self._num(x_mm, "x_mm"))), int(round(self._num(y_mm, "y_mm")))
        return self._act("Arm", lambda: self.ep.robotic_arm.moveto(x=x, y=y), 6.0)

    def arm_center(self):
        return self._act("Arm recenter", self.ep.robotic_arm.recenter, 6.0)

    def gripper_open(self, seconds=1.5, power=50):
        self._grip("open", seconds, power)

    def gripper_close(self, seconds=1.5, power=50):
        self._grip("close", seconds, power)

    def _grip(self, what, seconds, power):
        self._chk()
        p = int(min(100, max(1, self._num(power, "power"))))
        try:
            (self.ep.gripper.open if what == "open" else self.ep.gripper.close)(power=p)
            self.wait(seconds)
        finally:
            try:
                self.ep.gripper.pause()
            except Exception:
                pass

    def servo(self, port, angle, output="servo"):
        """Servo port 1-3 (angle -180..180, 0 = centre) or output="pwm" for PWM header 1-6 (angle 0..180)."""
        port, angle = int(self._num(port, "port")), self._num(angle, "angle")
        iface = "pwm" if str(output).lower().startswith("pwm") else "servo"
        if not 1 <= port <= IFACE_PORTS[iface]:
            raise ValueError(f"{iface} port must be 1-{IFACE_PORTS[iface]}")
        lo, hi = IFACE_RANGE[iface]
        angle = max(lo, min(hi, angle))
        if iface == "servo":
            return self._act(f"Servo port {port}", lambda: self.ep.servo.moveto(index=port, angle=int(round(angle))), 3.0)
        duty = int(round((500 + angle / 180.0 * 2000) / 20000.0 * 100.0))
        self._chk()
        self.ep.chassis.set_pwm_freq(**{f"pwm{port}": ServoManager.PWM_FREQ})
        return bool(self.ep.chassis.set_pwm_value(**{f"pwm{port}": max(1, min(100, duty))}))

    # ---- misc
    def wait(self, seconds):
        end = time.time() + self._num(seconds, "seconds")
        while True:
            self._chk()
            left = end - time.time()
            if left <= 0:
                return
            time.sleep(min(0.05, left))

    def running(self):
        return not self._stop.is_set()

    def battery(self):
        with self.app.tlock:
            v = self.app.telemetry.get("battery")
        return v

    def namespace(self, out):
        names = ["move", "forward", "backward", "left", "right", "turn", "turn_left", "turn_right", "drive",
                 "stop", "arm_move", "arm_to", "arm_center", "gripper_open", "gripper_close", "servo",
                 "wait", "running", "battery"]
        ns = {n: getattr(self, n) for n in names}
        ns.update({"rm": self, "ep": self.ep, "time": time, "print": out, "__name__": "__program__"})
        import math
        ns["math"] = math
        return ns


# Block definitions: key -> (title, colour, [(param, kind, default, choices)])
BLOCK_SPECS = {
    "move":   ("Move",            "#2e7d32", [("dir", "choice", "forward", ["forward", "backward", "left", "right"]),
                                              ("dist", "num", 0.5, "metres"), ("speed", "num", 0.5, "m/s (0.5-2)")]),
    "turn":   ("Turn",            "#1565c0", [("dir", "choice", "right", ["left", "right"]),
                                              ("deg", "num", 90, "degrees"), ("speed", "num", 60, "deg/s (10-540)")]),
    "arm":    ("Arm move by",     "#ef6c00", [("x", "num", 0, "mm forward"), ("y", "num", 20, "mm up")]),
    "armto":  ("Arm go to",       "#ef6c00", [("x", "num", 100, "mm"), ("y", "num", 50, "mm")]),
    "armc":   ("Arm recenter",    "#ef6c00", []),
    "grip":   ("Gripper",         "#6a1b9a", [("what", "choice", "open", ["open", "close"]),
                                              ("secs", "num", 1.5, "seconds"), ("power", "num", 50, "% (1-100)")]),
    "servo":  ("Servo",           "#00838f", [("out", "choice", "servo", ["servo", "pwm"]), ("port", "num", 1, "port"),
                                              ("angle", "num", 0, "degrees")]),
    "wait":   ("Wait",            "#546e7a", [("secs", "num", 1.0, "seconds")]),
    "say":    ("Print message",   "#546e7a", [("text", "text", "Hello", "")]),
    "repeat": ("Repeat",          "#c62828", [("n", "num", 4, "times")]),
    "forever": ("Repeat until Stop", "#c62828", []),
    "end":    ("End repeat",      "#c62828", []),
}


def _n(v):
    try:
        f = float(v)
    except (TypeError, ValueError):
        raise ValueError(f"'{v}' is not a number")
    return repr(int(f)) if f == int(f) else repr(f)


def blocks_to_python(blocks):
    """Turn a block list into Python source (what actually runs). Raises ValueError with a readable message."""
    lines, depth = [], 0
    for i, b in enumerate(blocks, 1):
        t, p = b["type"], b.get("p", {})
        try:
            if t == "end":
                if depth == 0:
                    raise ValueError("'End repeat' without a Repeat")
                depth -= 1
                continue
            pad = "    " * depth
            if t == "move":
                lines.append(f"{pad}{p['dir']}({_n(p['dist'])}, speed={_n(p['speed'])})")
            elif t == "turn":
                lines.append(f"{pad}turn_{p['dir']}({_n(p['deg'])}, speed={_n(p['speed'])})")
            elif t == "arm":
                lines.append(f"{pad}arm_move({_n(p['x'])}, {_n(p['y'])})")
            elif t == "armto":
                lines.append(f"{pad}arm_to({_n(p['x'])}, {_n(p['y'])})")
            elif t == "armc":
                lines.append(f"{pad}arm_center()")
            elif t == "grip":
                lines.append(f"{pad}gripper_{p['what']}({_n(p['secs'])}, {_n(p['power'])})")
            elif t == "servo":
                lines.append(f"{pad}servo({_n(p['port'])}, {_n(p['angle'])}, {p['out']!r})")
            elif t == "wait":
                lines.append(f"{pad}wait({_n(p['secs'])})")
            elif t == "say":
                lines.append(f"{pad}print({str(p['text'])!r})")
            elif t == "repeat":
                lines.append(f"{pad}for _ in range(int({_n(p['n'])})):")
                lines.append(f"{pad}    pass")
                depth += 1
                continue
            elif t == "forever":
                lines.append(f"{pad}while running():")
                lines.append(f"{pad}    wait(0.01)")
                depth += 1
                continue
            else:
                raise ValueError(f"unknown block '{t}'")
        except KeyError as e:
            raise ValueError(f"block {i} ({t}) is missing {e}")
        except ValueError as e:
            raise ValueError(f"block {i} ({BLOCK_SPECS.get(t, (t,))[0]}): {e}")
    return "\n".join(lines) + ("\n" if lines else "")


PY_EXAMPLE = """# Autonomous program. Distances in metres, angles in degrees.
# Click "API reference" for everything you can call.

print("Battery:", battery())

# drive a 0.5 m square
for _ in range(4):
    forward(0.5)          # exact distance, waits until done
    turn_right(90)        # exact angle

arm_center()
gripper_open(1.5)
arm_move(80, 0)           # 80 mm forward
gripper_close(1.5)
arm_move(0, 40)           # 40 mm up
wait(1)
print("done")
"""

PY_REFERENCE = """DRIVING (waits until the move is finished)
  forward(m, speed=0.5)   backward(m)   left(m)   right(m)     metres, speed 0.5-2 m/s, max 5 m per call
  move(forward=0, right=0, speed=0.5)    diagonal: forward and sideways together
  turn_left(deg, speed=60)   turn_right(deg)   turn(deg)       degrees, speed 10-540 deg/s (turn: + = clockwise)
  drive(x, y, z, seconds)  speed-based drive for a time (m/s, m/s, deg/s)
  stop()

ARM / GRIPPER
  arm_move(x_mm, y_mm)    relative: x forward, y up
  arm_to(x_mm, y_mm)      absolute position        arm_center()
  gripper_open(seconds=1.5, power=50)   gripper_close(seconds=1.5, power=50)

SERVOS
  servo(port, angle)                 servo ports 1-3, angle -180..180 (0 = centre)
  servo(port, angle, "pwm")          PWM header 1-6, angle 0..180

OTHER
  wait(seconds)    print(...)    battery()    running()  (False after you press Stop)
  math, time       ep = the raw robomaster SDK robot (advanced)

Example loop that ends when you press Stop:
  while running():
      forward(0.3); backward(0.3)
Each move returns True if the robot confirmed it finished."""


# --------------------------------------------------------------------------- #
# Main application
# --------------------------------------------------------------------------- #
class App(tk.Tk):
    def __init__(self):
        super().__init__()
        global _crash_hook
        _crash_hook = self._on_crash
        install_crash_logging()
        self.title("RoboMaster Controller")
        self.geometry("1320x800")
        self.minsize(1100, 700)

        self.cfg = load_config()
        self.pad = Gamepad()
        self.servos = ServoManager(self)

        self.ep = None
        self.connected = False
        self.connecting = False
        self.cam_run = False
        self.estop = False
        self.slow = False
        self.learning = False
        self.prev_buttons = set()
        self.grip_state = None
        self.drive_was_nonzero = False
        self.cmd = {"vx": 0.0, "vy": 0.0, "wz": 0.0, "arm_dx": 0.0, "arm_dy": 0.0}
        self.keys = set()          # keyboard keys currently held
        self._key_jobs = {}        # pending key-release debounce timers
        self.input_axes = {k: 0.0 for k in AXIS_MAP}
        self.input_buttons = set()
        self.input_name = KEYBOARD_LABEL
        self.keymap = dict(self.cfg["input"]["keyboard"])   # control -> key name
        self.input_source = KEYBOARD_LABEL                  # "Keyboard" or a controller name
        self.input_explicit = False                         # True once you pick an input in the dropdown
        self._shown_label = KEYBOARD_LABEL                  # what the dropdown last showed
        self.input_mode = "keyboard"                        # "keyboard" or "pad"
        self.wizard = None                                  # running setup wizard, if any
        self._wiz_down = set()                              # keys held down during the keyboard wizard

        # --- robot command thread state. The window thread only writes the latest wishes here;
        #     one background thread talks to the robot, so a slow reply can never freeze the GUI.
        self.cmd_lock = threading.Lock()
        self.rq = queue.Queue()                 # one-shot jobs (gripper, recenter, ...)
        self.drive_target = (0.0, 0.0, 0.0)     # latest wanted x, y, z speed
        self.arm_rate = (0.0, 0.0)              # latest wanted arm speed, mm/s (x out, y up)
        self.pwm_pending = {}                   # PWM header port -> latest duty cycle (%)
        self.servo_pending = {}                 # servo port -> latest angle
        self.aq = queue.Queue()                 # one-shot arm jobs (recenter)
        self.action_lock = threading.RLock()    # arm / servo / chassis-move actions share one SDK slot
        self.auto_running = False               # an Auto-tab program is running (manual control paused)
        self.auto_stop = threading.Event()
        self.auto_thread = None
        self.worker_run = False
        self.last_result = {}                   # 'arm' / 'servo' -> last outcome (shown in Status)
        self._out_ok = set()                    # outputs that have been confirmed once

        self.telemetry = {}
        self.tlock = threading.Lock()
        self.frame = None
        self.new_frame = False
        self.frame_lock = threading.Lock()
        self._canvas_size = (640, 360)          # video area size, so frames are scaled off the GUI thread
        self._photo = None
        self.cam_fps = 0.0
        self.ui_q = queue.Queue()
        self._err_t = {}
        self._last = time.time()
        self._hz = 20.0
        self._arm_t = 0.0
        self._slow_n = 0
        self._connect_time = None

        self._build_ui()
        self._init_input_source()
        if SDK_ERROR:
            self.log(f"robomaster SDK import failed: {SDK_ERROR}")
            self.log("The GUI still runs so you can test the controller. pip install robomaster")

        self.protocol("WM_DELETE_WINDOW", self._on_close)
        self.bind("<KeyPress>", self._on_key_press)
        self.bind("<KeyRelease>", self._on_key_release)
        self.bind("<FocusOut>", self._on_focus_out)
        self.canvas.bind("<Button-1>", lambda e: self.focus_set())
        self._wire_focus(self)
        self.focus_set()
        self.after(50, self._control_tick)
        self.after(33, self._video_tick)
        self.after(100, self._slow_tick)

    # ----------------------------------------------------------------- UI --
    def _build_ui(self):
        top = ttk.Frame(self, padding=6)
        top.pack(fill="x")
        ttk.Label(top, text="Connection:").pack(side="left")
        self.conn_var = tk.StringVar(value=self.cfg["conn_type"])
        ttk.Combobox(top, textvariable=self.conn_var, values=["ap", "sta", "rndis"], width=7,
                     state="readonly").pack(side="left", padx=4)
        ttk.Label(top, text="Serial (sta, optional):").pack(side="left", padx=(8, 0))
        self.sn_var = tk.StringVar(value=self.cfg["sn"])
        ttk.Entry(top, textvariable=self.sn_var, width=14).pack(side="left", padx=4)
        ttk.Label(top, text="Video:").pack(side="left", padx=(8, 0))
        self.res_var = tk.StringVar(value=self.cfg["resolution"])
        ttk.Combobox(top, textvariable=self.res_var, values=RESOLUTIONS, width=6,
                     state="readonly").pack(side="left", padx=4)
        ttk.Label(top, text="Input:").pack(side="left", padx=(8, 0))
        self.input_var = tk.StringVar(value=KEYBOARD_LABEL)
        self.input_combo = ttk.Combobox(top, textvariable=self.input_var, values=[KEYBOARD_LABEL],
                                        width=24, state="readonly")
        self.input_combo.pack(side="left", padx=4)
        self.input_combo.bind("<<ComboboxSelected>>", self._on_input_selected)
        ttk.Button(top, text="Rescan", width=7, command=self._rescan_inputs).pack(side="left")
        self.btn_connect = ttk.Button(top, text="Connect", command=self.toggle_connect)
        self.btn_connect.pack(side="left", padx=8)
        self.btn_estop = tk.Button(top, text="E-STOP: OFF", width=12, command=self._toggle_estop,
                                   bg="#2e7d32", fg="white", relief="raised")
        self.btn_estop.pack(side="left", padx=4)
        self.status_var = tk.StringVar(value="Disconnected")
        ttk.Label(top, textvariable=self.status_var, font=("TkDefaultFont", 10, "bold")).pack(side="right")

        main = ttk.PanedWindow(self, orient="horizontal")
        main.pack(fill="both", expand=True, padx=6, pady=4)

        left = ttk.Frame(main)
        main.add(left, weight=3)
        self.canvas = tk.Canvas(left, bg="#111", highlightthickness=0)
        self.canvas.pack(fill="both", expand=True)
        self._canvas_img = self.canvas.create_image(0, 0, anchor="center")
        self._canvas_txt = self.canvas.create_text(10, 10, anchor="nw", fill="#aaa",
                                                   text="No video - connect to the robot")
        self.log_text = tk.Text(left, height=7, state="disabled", bg="#1b1b1b", fg="#ddd",
                                font=("Consolas", 9))
        self.log_text.pack(fill="x", pady=(6, 0))

        right = ttk.Notebook(main)
        main.add(right, weight=2)
        self._build_status_tab(right)
        self._build_controls_tab(right)
        self._build_servo_tab(right)
        self._build_auto_tab(right)
        self._build_input_tab(right)

    def _build_status_tab(self, nb):
        f = ttk.Frame(nb, padding=8)
        nb.add(f, text="Status")
        self.stat_vars = {}
        rows = ["Battery", "Attitude (yaw/pitch/roll)", "Position (x/y/z m)", "Velocity (m/s, deg/s)",
                "Wheel RPM", "Arm position (x/y)", "Gripper", "Camera FPS", "Control loop",
                "Drive command", "Arm command", "Last arm / servo result", "Mode", "Uptime", "Controller"]
        for i, name in enumerate(rows):
            ttk.Label(f, text=name + ":").grid(row=i, column=0, sticky="w", pady=1)
            v = tk.StringVar(value="-")
            ttk.Label(f, textvariable=v, width=34).grid(row=i, column=1, sticky="w", padx=8)
            self.stat_vars[name] = v

        pv = ttk.LabelFrame(f, text="Controller input", padding=6)
        pv.grid(row=len(rows), column=0, columnspan=2, sticky="we", pady=10)
        self.axis_bars = {}
        for i, name in enumerate(["LX", "LY", "RX", "RY", "LT", "RT"]):
            ttk.Label(pv, text=name, width=3).grid(row=i, column=0)
            pb = ttk.Progressbar(pv, maximum=100, length=220)
            pb.grid(row=i, column=1, padx=4, pady=1)
            self.axis_bars[name] = pb
        self.btn_label = tk.StringVar(value="Buttons: -")
        ttk.Label(pv, textvariable=self.btn_label).grid(row=6, column=0, columnspan=2, sticky="w", pady=(6, 0))

    def _slider(self, parent, row, text, key, lo, hi, fmt="{:.2f}"):
        ttk.Label(parent, text=text).grid(row=row, column=0, sticky="w", pady=4)
        val = tk.Label(parent, width=7, anchor="e")
        val.grid(row=row, column=2)

        def on_change(v, key=key, val=val):
            x = float(v)
            self.cfg[key] = int(x) if key == "grip_power" else x
            val.config(text=fmt.format(x))

        s = ttk.Scale(parent, from_=lo, to=hi, command=on_change)
        s.grid(row=row, column=1, sticky="we", padx=8)
        s.set(self.cfg[key])
        val.config(text=fmt.format(self.cfg[key]))
        parent.columnconfigure(1, weight=1)

    def _build_controls_tab(self, nb):
        f = ttk.Frame(nb, padding=10)
        nb.add(f, text="Controls")
        self._slider(f, 0, "Max drive speed (m/s)", "max_speed", 0.1, 3.0)
        self._slider(f, 1, "Max rotation (deg/s)", "max_rot", 20, 300, "{:.0f}")
        self._slider(f, 2, "Slow-mode factor", "slow_factor", 0.1, 1.0)
        self._slider(f, 3, "Arm speed (mm/s)", "arm_speed", 10, 120, "{:.0f}")
        self._slider(f, 4, "Gripper power", "grip_power", 10, 100, "{:.0f}")
        help_txt = (
            "Left stick: drive / strafe\n"
            "Right stick X: rotate     Right stick Y: arm up/down\n"
            "RT / LT: arm extend / retract\n"
            "A (hold): gripper open    B (hold): gripper close\n"
            "X: recenter arm           Y: toggle slow mode\n"
            "Start: emergency stop on/off\n\n"
            "LB, RB, LS, RS, Back and the D-pad are free for servo\n"
            "mappings (Servos tab).\n\n"
            "Pick your controller (or Keyboard) in the Input dropdown\n"
            "at the top. Different layout? Use the Input Setup tab to\n"
            "calibrate it, or to rebind keys, step by step.\n\n"
            "Default keyboard keys: W/S drive, A/D strafe, Q/E rotate,\n"
            "I/K arm up/down, L/J arm out/in, Z open, X close,\n"
            "C recenter, F slow, Esc e-stop. Servo buttons: 1 LB,\n"
            "2 RB, 3 LS, 4 RS, 5 Back, 6-9 D-pad up/down/left/right.\n"
            "Click the video area first so the window has focus."
        )
        ttk.Label(f, text=help_txt, justify="left").grid(row=5, column=0, columnspan=3, sticky="w", pady=14)
        ttk.Button(f, text="Save settings", command=self.save_config).grid(row=6, column=0, sticky="w")

    def _build_servo_tab(self, nb):
        f = ttk.Frame(nb, padding=8)
        nb.add(f, text="Servos")
        cols = ("name", "output", "port", "button", "mode", "A", "B")
        self.tree = ttk.Treeview(f, columns=cols, show="headings", height=7, selectmode="browse")
        for c, w in zip(cols, (100, 100, 40, 70, 150, 40, 40)):
            self.tree.heading(c, text=c.capitalize())
            self.tree.column(c, width=w, anchor="w")
        self.tree.pack(fill="x")
        self.tree.bind("<<TreeviewSelect>>", self._on_tree_select)

        ed = ttk.LabelFrame(f, text="Binding editor", padding=8)
        ed.pack(fill="x", pady=8)
        self.b_name = tk.StringVar(value="Servo")
        self.b_iface = tk.StringVar(value=IFACE_LABELS["servo"])
        self.b_port = tk.IntVar(value=1)
        self.b_btn = tk.StringVar(value="LB")
        self.b_mode = tk.StringVar(value=SERVO_MODES[0])
        self.b_a = tk.DoubleVar(value=-90)
        self.b_b = tk.DoubleVar(value=90)
        self.b_speed = tk.DoubleVar(value=90)
        self.b_min = tk.IntVar(value=500)
        self.b_max = tk.IntVar(value=2500)

        def row(r, label, widget):
            ttk.Label(ed, text=label).grid(row=r, column=0, sticky="w", pady=2)
            widget.grid(row=r, column=1, sticky="we", padx=6)

        row(0, "Name", ttk.Entry(ed, textvariable=self.b_name))
        cb_if = ttk.Combobox(ed, textvariable=self.b_iface, values=list(IFACE_LABELS.values()), state="readonly")
        row(1, "Output", cb_if)
        cb_if.bind("<<ComboboxSelected>>", lambda e: self._on_iface_change(), add="+")
        self.sp_port = ttk.Spinbox(ed, from_=1, to=3, textvariable=self.b_port, width=5)
        row(2, "Port number", self.sp_port)
        bf = ttk.Frame(ed)
        ttk.Combobox(bf, textvariable=self.b_btn, values=BINDABLE_BUTTONS, state="readonly",
                     width=12).pack(side="left")
        self.btn_learn = ttk.Button(bf, text="Learn", width=8, command=self._start_learn)
        self.btn_learn.pack(side="left", padx=6)
        row(3, "Button", bf)
        row(4, "Mode", ttk.Combobox(ed, textvariable=self.b_mode, values=SERVO_MODES, state="readonly"))
        self.sp_a = ttk.Spinbox(ed, from_=-180, to=180, textvariable=self.b_a, width=7)
        self.sp_b = ttk.Spinbox(ed, from_=-180, to=180, textvariable=self.b_b, width=7)
        row(5, "Angle A (deg)", self.sp_a)
        row(6, "Angle B (deg)", self.sp_b)
        row(7, "Sweep speed (deg/s)", ttk.Spinbox(ed, from_=5, to=360, textvariable=self.b_speed, width=7))
        self.pwm_rows = [
            (8, "Pulse min (us) - PWM only", ttk.Spinbox(ed, from_=300, to=1500, textvariable=self.b_min, width=7)),
            (9, "Pulse max (us) - PWM only", ttk.Spinbox(ed, from_=1500, to=3000, textvariable=self.b_max, width=7)),
        ]
        for r, lbl, w in self.pwm_rows:
            row(r, lbl, w)
        self.iface_hint = ttk.Label(ed, justify="left", wraplength=360, foreground="#666")
        self.iface_hint.grid(row=10, column=0, columnspan=2, sticky="w", pady=(6, 0))
        ed.columnconfigure(1, weight=1)

        bar = ttk.Frame(f)
        bar.pack(fill="x")
        ttk.Button(bar, text="Add", command=self._binding_add).pack(side="left")
        ttk.Button(bar, text="Update selected", command=self._binding_update).pack(side="left", padx=6)
        ttk.Button(bar, text="Delete", command=self._binding_delete).pack(side="left")

        test = ttk.LabelFrame(f, text="Manual test (uses the output + port above)", padding=8)
        test.pack(fill="x", pady=8)
        self.test_lbl = tk.Label(test, text="0", width=5)
        self.test_lbl.pack(side="right")
        self.test_scale = ttk.Scale(test, from_=-180, to=180, command=self._on_test_scale)
        self.test_scale.set(0)
        self.test_scale.pack(fill="x", side="left", expand=True)
        self._on_iface_change(reset=False)
        self._refresh_tree()

    # --------------------------------------------------- servo editor logic --
    def _iface(self):
        return IFACE_FROM_LABEL.get(self.b_iface.get(), "servo")

    def _on_iface_change(self, reset=True):
        iface = self._iface()
        lo, hi = IFACE_RANGE[iface]
        self.sp_port.config(to=IFACE_PORTS[iface])
        self.sp_a.config(from_=lo, to=hi)
        self.sp_b.config(from_=lo, to=hi)
        self.test_scale.config(from_=lo, to=hi)
        if reset:
            try:
                self.b_port.set(min(max(1, int(self.b_port.get())), IFACE_PORTS[iface]))
            except (tk.TclError, ValueError):
                self.b_port.set(1)
            c = IFACE_CENTER[iface]
            self.b_a.set(lo + (hi - lo) * 0.25 if iface == "servo" else 0)
            self.b_b.set(hi - (hi - lo) * 0.25 if iface == "servo" else 180)
            self.test_scale.set(c)
        for r, _lbl, w in self.pwm_rows:
            (w.grid if iface == "pwm" else w.grid_remove)()
        if iface == "servo":
            self.iface_hint.config(text="Servo ports 1-3 on the robot. Angle -180..180, 0 = centre. "
                                        "Use this if the servo is plugged into the 'servo' connectors.")
        else:
            self.iface_hint.config(text="The 6-pin PWM header on the chassis. Angle 0..180. The robot only "
                                        "accepts whole-percent duty cycles, so there are only about 11 distinct positions.")

    def _refresh_tree(self):
        self.tree.delete(*self.tree.get_children())
        for i, b in enumerate(self.cfg["bindings"]):
            self.tree.insert("", "end", iid=str(i), values=(
                b["name"], IFACE_LABELS[binding_iface(b)].split(" ")[0], b["port"], b["button"], b["mode"],
                b["angle_a"], b["angle_b"]))
        self.servos.reset_state()

    def _read_editor(self):
        try:
            iface = self._iface()
            b = {"name": self.b_name.get().strip() or "Servo", "iface": iface, "port": int(self.b_port.get()),
                 "button": self.b_btn.get(), "mode": self.b_mode.get(),
                 "angle_a": float(self.b_a.get()), "angle_b": float(self.b_b.get()),
                 "speed": float(self.b_speed.get()), "min_us": int(self.b_min.get()),
                 "max_us": int(self.b_max.get())}
        except (tk.TclError, ValueError):
            messagebox.showerror("Invalid value", "Please check the numeric fields.")
            return None
        lo, hi = IFACE_RANGE[iface]
        if not 1 <= b["port"] <= IFACE_PORTS[iface]:
            messagebox.showerror("Invalid port", f"{IFACE_LABELS[iface]} must be 1-{IFACE_PORTS[iface]}.")
            return None
        if not (lo <= b["angle_a"] <= hi and lo <= b["angle_b"] <= hi):
            messagebox.showerror("Invalid angle", f"Angles for this output must be between {lo:g} and {hi:g}.")
            return None
        if b["speed"] <= 0 or b["min_us"] >= b["max_us"]:
            messagebox.showerror("Invalid value", "Speed must be > 0 and pulse min < pulse max.")
            return None
        if b["button"] not in BINDABLE_BUTTONS:
            messagebox.showerror("Invalid button", "Pick a button (A, B, X, Y, Start are reserved).")
            return None
        return b

    def _binding_add(self):
        b = self._read_editor()
        if b:
            self.cfg["bindings"].append(b)
            self._refresh_tree()
            self.save_config()
            self.log(f"Added binding '{b['name']}': {b['button']} -> {IFACE_LABELS[b['iface']]} {b['port']}")

    def _binding_update(self):
        sel = self.tree.selection()
        b = self._read_editor()
        if sel and b:
            self.cfg["bindings"][int(sel[0])] = b
            self._refresh_tree()
            self.tree.selection_set(sel[0])
            self.save_config()

    def _binding_delete(self):
        sel = self.tree.selection()
        if sel:
            del self.cfg["bindings"][int(sel[0])]
            self._refresh_tree()
            self.save_config()

    def _on_tree_select(self, _evt=None):
        sel = self.tree.selection()
        if not sel:
            return
        b = self.cfg["bindings"][int(sel[0])]
        self.b_iface.set(IFACE_LABELS[binding_iface(b)])
        self._on_iface_change(reset=False)
        self.b_name.set(b["name"]); self.b_port.set(b["port"]); self.b_btn.set(b["button"])
        self.b_mode.set(b["mode"]); self.b_a.set(b["angle_a"]); self.b_b.set(b["angle_b"])
        self.b_speed.set(b["speed"]); self.b_min.set(b["min_us"]); self.b_max.set(b["max_us"])

    def _start_learn(self):
        self.learning = True
        self.btn_learn.config(text="Press...")
        self.after(8000, self._stop_learn)

    def _stop_learn(self):
        if self.learning:
            self.learning = False
        self.btn_learn.config(text="Learn")

    def _on_test_scale(self, v):
        angle = float(v)
        self.test_lbl.config(text=f"{angle:.0f}")
        if self.estop:
            return
        try:
            self.servos.output(self._iface(), int(self.b_port.get()), angle,
                               int(self.b_min.get()), int(self.b_max.get()))
        except (tk.TclError, ValueError):
            pass

    # ------------------------------------------------------------ Auto tab --
    def _build_auto_tab(self, nb):
        f = ttk.Frame(nb, padding=6)
        nb.add(f, text="Auto")
        a = self.cfg["auto"]
        self.auto_mode = tk.StringVar(value=a["mode"])
        self.auto_invert = tk.BooleanVar(value=a["invert_turn"])
        self.auto_status = tk.StringVar(value="Idle")
        self.blocks = a["blocks"]
        self.block_sel = None

        top = ttk.Frame(f)
        top.pack(fill="x")
        ttk.Label(top, text="Mode:").pack(side="left")
        ttk.Radiobutton(top, text="Python", variable=self.auto_mode, value="python",
                        command=self._auto_mode_changed).pack(side="left", padx=4)
        ttk.Radiobutton(top, text="Blocks", variable=self.auto_mode, value="blocks",
                        command=self._auto_mode_changed).pack(side="left", padx=4)
        ttk.Checkbutton(top, text="Invert turns", variable=self.auto_invert).pack(side="right")

        bar = ttk.Frame(f)
        bar.pack(fill="x", pady=4)
        self.btn_auto_run = ttk.Button(bar, text="\u25b6 Run", command=self._auto_run)
        self.btn_auto_run.pack(side="left")
        self.btn_auto_stop = ttk.Button(bar, text="\u25a0 Stop", command=self._auto_stop, state="disabled")
        self.btn_auto_stop.pack(side="left", padx=6)
        ttk.Label(bar, textvariable=self.auto_status).pack(side="left", padx=8)

        self.auto_out = tk.Text(f, height=7, state="disabled", bg="#1b1b1b", fg="#ddd", font=("Consolas", 9))
        self.auto_out.pack(side="bottom", fill="x", pady=(6, 0))
        body = ttk.Frame(f)
        body.pack(fill="both", expand=True)

        # ---- Python mode
        self.py_frame = ttk.Frame(body)
        tb = ttk.Frame(self.py_frame)
        tb.pack(fill="x", pady=(0, 3))
        ttk.Button(tb, text="Open...", command=self._py_open).pack(side="left")
        ttk.Button(tb, text="Save...", command=self._py_save).pack(side="left", padx=4)
        ttk.Button(tb, text="Example", command=self._py_example).pack(side="left")
        ttk.Button(tb, text="API reference", command=self._py_reference).pack(side="left", padx=4)
        ed = ttk.Frame(self.py_frame)
        ed.pack(fill="both", expand=True)
        self.py_text = tk.Text(ed, wrap="none", undo=True, font=("Consolas", 10), width=40, height=18)
        sb = ttk.Scrollbar(ed, command=self.py_text.yview)
        self.py_text.config(yscrollcommand=sb.set)
        sb.pack(side="right", fill="y")
        self.py_text.pack(side="left", fill="both", expand=True)
        self.py_text.insert("1.0", a["code"] if a["code"] is not None else PY_EXAMPLE)
        self.py_text.edit_reset()
        self.py_text.bind("<Tab>", lambda e: (self.py_text.insert("insert", "    "), "break")[1])

        # ---- Block mode
        self.bl_frame = ttk.Frame(body)
        pal = ttk.Frame(self.bl_frame)
        pal.pack(side="left", fill="y", padx=(0, 6))
        for key, (title, color, _params) in BLOCK_SPECS.items():
            if key == "end":
                continue
            tk.Button(pal, text="+ " + title, bg=color, fg="white", activebackground=color, activeforeground="white",
                      relief="flat", anchor="w", width=16,
                      command=lambda k=key: self._block_add(k)).pack(pady=1)
        right = ttk.Frame(self.bl_frame)
        right.pack(side="left", fill="both", expand=True)
        btb = ttk.Frame(right)
        btb.pack(fill="x", pady=(0, 3))
        ttk.Button(btb, text="Show as Python", command=self._blocks_to_editor).pack(side="left")
        ttk.Button(btb, text="Open...", command=self._blocks_open).pack(side="left", padx=4)
        ttk.Button(btb, text="Save...", command=self._blocks_save).pack(side="left")
        ttk.Button(btb, text="Clear", command=self._blocks_clear).pack(side="left", padx=4)
        cv_f = ttk.Frame(right)
        cv_f.pack(fill="both", expand=True)
        self.bl_canvas = tk.Canvas(cv_f, bg="#f4f4f4", highlightthickness=0, height=300)
        bsb = ttk.Scrollbar(cv_f, command=self.bl_canvas.yview)
        self.bl_canvas.config(yscrollcommand=bsb.set)
        bsb.pack(side="right", fill="y")
        self.bl_canvas.pack(side="left", fill="both", expand=True)
        self.bl_inner = tk.Frame(self.bl_canvas, bg="#f4f4f4")
        self.bl_canvas.create_window((0, 0), window=self.bl_inner, anchor="nw")
        self.bl_inner.bind("<Configure>", lambda e: self.bl_canvas.config(scrollregion=self.bl_canvas.bbox("all")))
        self._render_blocks()
        self._auto_mode_changed()
        self._auto_write("Auto programs drive the real robot. Keep the area clear; Stop or E-STOP halts a program.\n"
                         "Distances are in metres, angles in degrees.\n")

    def _auto_mode_changed(self):
        self.py_frame.pack_forget()
        self.bl_frame.pack_forget()
        (self.py_frame if self.auto_mode.get() == "python" else self.bl_frame).pack(fill="both", expand=True)

    # ---- Python helpers
    def _py_example(self):
        if self.py_text.get("1.0", "end").strip() and not messagebox.askyesno(
                "Replace code?", "Replace the code in the editor with the example?"):
            return
        self.py_text.delete("1.0", "end")
        self.py_text.insert("1.0", PY_EXAMPLE)

    def _py_reference(self):
        w = tk.Toplevel(self)
        w.title("Auto API reference")
        t = tk.Text(w, width=88, height=34, font=("Consolas", 10), wrap="none")
        t.insert("1.0", PY_REFERENCE)
        t.config(state="disabled")
        t.pack(fill="both", expand=True)

    def _py_open(self):
        path = filedialog.askopenfilename(filetypes=[("Python", "*.py"), ("All files", "*.*")])
        if path:
            with open(path, "r", encoding="utf-8") as fh:
                self.py_text.delete("1.0", "end")
                self.py_text.insert("1.0", fh.read())

    def _py_save(self):
        path = filedialog.asksaveasfilename(defaultextension=".py", filetypes=[("Python", "*.py")])
        if path:
            with open(path, "w", encoding="utf-8") as fh:
                fh.write(self.py_text.get("1.0", "end-1c") + "\n")

    # ---- block editor
    def _block_end_index(self, i):
        depth = 0
        for j in range(i, len(self.blocks)):
            t = self.blocks[j]["type"]
            if t in ("repeat", "forever"):
                depth += 1
            elif t == "end":
                depth -= 1
                if depth == 0:
                    return j
        return None

    def _block_add(self, key):
        spec = BLOCK_SPECS[key]
        blk = {"type": key, "p": {n: d for n, _k, d, _x in spec[2]}}
        idx = len(self.blocks) if self.block_sel is None else self.block_sel + 1
        new = [blk] + ([{"type": "end", "p": {}}] if key in ("repeat", "forever") else [])
        self.blocks[idx:idx] = new
        self.block_sel = idx
        self._render_blocks()

    def _block_delete(self, i):
        j = self._block_end_index(i) if self.blocks[i]["type"] in ("repeat", "forever") else None
        if j is not None:                     # deleting a Repeat also removes its End (and keeps the contents)
            del self.blocks[j]
        del self.blocks[i]
        self.block_sel = None
        self._render_blocks()

    def _block_move(self, i, d):
        j = i + d
        if 0 <= j < len(self.blocks):
            self.blocks[i], self.blocks[j] = self.blocks[j], self.blocks[i]
            self.block_sel = j
            self._render_blocks()

    def _block_select(self, i):
        self.block_sel = i
        self._render_blocks()

    def _render_blocks(self):
        for c in self.bl_inner.winfo_children():
            c.destroy()
        if not self.blocks:
            tk.Label(self.bl_inner, bg="#f4f4f4", fg="#777", justify="left",
                     text="Click blocks on the left to build a program.\nNew blocks go after the highlighted block.").pack(
                padx=10, pady=10)
        depth = 0
        for i, b in enumerate(self.blocks):
            title, color, params = BLOCK_SPECS[b["type"]]
            if b["type"] == "end":
                depth = max(0, depth - 1)
            sel = (i == self.block_sel)
            row = tk.Frame(self.bl_inner, bg=color, highlightthickness=3,
                           highlightbackground="#ffd600" if sel else color, highlightcolor="#ffd600")
            row.pack(fill="x", padx=(4 + depth * 22, 4), pady=1)
            lab = tk.Label(row, text=title, bg=color, fg="white", width=14, anchor="w", font=("Segoe UI", 9, "bold"))
            lab.pack(side="left", padx=4)
            for tgt in (row, lab):
                tgt.bind("<Button-1>", lambda e, i=i: self._block_select(i))
            for name, kind, _d, extra in params:
                var = tk.StringVar(value=str(b["p"].get(name, "")))
                var.trace_add("write", lambda *_a, b=b, n=name, v=var: b["p"].__setitem__(n, v.get()))
                if kind == "choice":
                    w = ttk.Combobox(row, textvariable=var, values=extra, state="readonly", width=9)
                elif kind == "text":
                    w = ttk.Entry(row, textvariable=var, width=22)
                else:
                    w = ttk.Spinbox(row, textvariable=var, from_=-5000, to=5000, increment=0.1 if "metres" in str(extra) else 1,
                                    width=7)
                w.pack(side="left", padx=2, pady=2)
                if kind == "num":
                    tk.Label(row, text=extra, bg=color, fg="white", font=("Segoe UI", 8)).pack(side="left")
            for txt, cmd in (("\u2715", lambda i=i: self._block_delete(i)),
                             ("\u25bc", lambda i=i: self._block_move(i, 1)),
                             ("\u25b2", lambda i=i: self._block_move(i, -1))):
                tk.Button(row, text=txt, command=cmd, relief="flat", bg=color, fg="white", activebackground=color,
                          width=2).pack(side="right")
            if b["type"] in ("repeat", "forever"):
                depth += 1

    def _blocks_clear(self):
        if self.blocks and messagebox.askyesno("Clear", "Remove all blocks?"):
            self.blocks.clear()
            self.block_sel = None
            self._render_blocks()

    def _blocks_to_editor(self):
        try:
            code = blocks_to_python(self.blocks)
        except ValueError as e:
            messagebox.showerror("Blocks", str(e))
            return
        if self.py_text.get("1.0", "end").strip() and not messagebox.askyesno(
                "Replace code?", "Put this program into the Python editor, replacing what is there?"):
            return
        self.py_text.delete("1.0", "end")
        self.py_text.insert("1.0", "# Generated from blocks\n" + code)
        self.auto_mode.set("python")
        self._auto_mode_changed()

    def _blocks_open(self):
        path = filedialog.askopenfilename(filetypes=[("Block program", "*.json"), ("All files", "*.*")])
        if not path:
            return
        try:
            with open(path, "r", encoding="utf-8") as fh:
                data = json.load(fh)
            good = [b for b in data if isinstance(b, dict) and b.get("type") in BLOCK_SPECS]
        except Exception as e:
            messagebox.showerror("Open", f"Could not read that file: {e}")
            return
        self.blocks[:] = [{"type": b["type"], "p": dict(b.get("p") or {})} for b in good]
        self.block_sel = None
        self._render_blocks()

    def _blocks_save(self):
        path = filedialog.asksaveasfilename(defaultextension=".json", filetypes=[("Block program", "*.json")])
        if path:
            with open(path, "w", encoding="utf-8") as fh:
                json.dump(self.blocks, fh, indent=2)

    # ---- running programs
    def _auto_write(self, text):
        self.auto_out.config(state="normal")
        self.auto_out.insert("end", text)
        self.auto_out.see("end")
        self.auto_out.config(state="disabled")

    def _auto_run(self):
        if self.auto_running:
            return
        if not (self.connected and self.ep is not None):
            messagebox.showinfo("Not connected", "Connect to the robot first (top of the window).")
            return
        if self.estop:
            messagebox.showinfo("E-STOP is on", "Turn E-STOP off before running a program.")
            return
        try:
            code = (self.py_text.get("1.0", "end") if self.auto_mode.get() == "python"
                    else blocks_to_python(self.blocks))
        except ValueError as e:
            messagebox.showerror("Blocks", str(e))
            return
        if not code.strip():
            self._auto_write("Nothing to run.\n")
            return
        try:
            compiled = compile(code, "<program>", "exec")
        except SyntaxError as e:
            self._auto_write(f"Syntax error on line {e.lineno}: {e.msg}\n")
            return
        ep = self.ep
        self.auto_stop.clear()
        self.auto_running = True
        self.btn_auto_run.config(state="disabled")
        self.btn_auto_stop.config(state="normal")
        self.auto_status.set("Running...")
        self._auto_write("--- run ---\n")
        api = AutoAPI(self, ep, self.auto_stop, self.auto_invert.get())

        def out(*a, sep=" ", end="\n", **_k):
            self.ui_q.put(("auto_out", sep.join(str(x) for x in a) + end))

        def work():
            result = "finished"
            try:
                try:
                    exec(compiled, api.namespace(out))
                except StopProgram:
                    result = "stopped"
                except SystemExit:
                    result = "finished"
                except BaseException as e:
                    line = None
                    for fr in traceback.extract_tb(e.__traceback__):
                        if fr.filename == "<program>":
                            line = fr.lineno
                    out(f"Error{' on line %d' % line if line else ''}: {type(e).__name__}: {e}")
                    result = "error"
            except BaseException:
                result = "stopped"
            for _ in range(3):                                   # clean up even if Stop lands twice
                try:
                    api.stop()
                    ep.gripper.pause()
                    break
                except BaseException:
                    pass
            self.ui_q.put(("auto_done", result))

        self.auto_thread = threading.Thread(target=work, daemon=True, name="program")
        self.auto_thread.start()

    def _auto_stop(self):
        if not self.auto_running:
            return
        self.auto_stop.set()
        self.auto_status.set("Stopping...")
        t = self.auto_thread

        def inject():                    # breaks out of tight loops that never call the robot
            if t is not None and t.is_alive() and self.auto_running:
                try:
                    import ctypes
                    ctypes.pythonapi.PyThreadState_SetAsyncExc(ctypes.c_ulong(t.ident), ctypes.py_object(StopProgram))
                except Exception:
                    pass
        self.after(500, inject)

    def _auto_finished(self, result):
        self.auto_running = False
        self.grip_state = None
        self.btn_auto_run.config(state="normal")
        self.btn_auto_stop.config(state="disabled")
        self.auto_status.set("Idle")
        self._auto_write(f"--- {result} ---\n")

    # -------------------------------------------------------------- logging --
    def log(self, msg):
        self.ui_q.put(("log", msg))

    def log_rate(self, key, msg, every=2.0):
        now = time.time()
        if now - self._err_t.get(key, 0) > every:
            self._err_t[key] = now
            self.log(msg)

    def _log_now(self, msg):
        self.log_text.config(state="normal")
        self.log_text.insert("end", time.strftime("%H:%M:%S ") + msg + "\n")
        self.log_text.see("end")
        self.log_text.config(state="disabled")

    def save_config(self):
        self.cfg["conn_type"] = self.conn_var.get()
        self.cfg["sn"] = self.sn_var.get().strip()
        self.cfg["resolution"] = self.res_var.get()
        # Only remember the input if you picked it by hand; otherwise keep following the controllers.
        self.cfg["input"]["explicit"] = bool(self.input_explicit)
        self.cfg["input"]["source"] = self.input_source if self.input_explicit else None
        self.cfg["input"]["keyboard"] = dict(self.keymap)
        try:
            self.cfg["auto"] = {"mode": self.auto_mode.get(), "code": self.py_text.get("1.0", "end-1c"),
                                "blocks": self.blocks, "invert_turn": bool(self.auto_invert.get())}
        except Exception:
            pass
        try:
            with open(CONFIG_PATH, "w", encoding="utf-8") as f:
                json.dump(self.cfg, f, indent=2)
        except Exception as e:
            self.log(f"Could not save config: {e!r}")

    # ----------------------------------------------------------- connection --
    def toggle_connect(self):
        if self.connected:
            self.disconnect()
        elif not self.connecting:
            if robot is None:
                messagebox.showerror("SDK missing", f"robomaster SDK not available:\n{SDK_ERROR}")
                return
            self.save_config()
            self.connecting = True
            self.btn_connect.config(state="disabled")
            self.status_var.set("Connecting...")
            threading.Thread(target=self._connect_worker,
                             args=(self.conn_var.get(), self.sn_var.get().strip(), self.res_var.get()),
                             daemon=True).start()

    def _connect_worker(self, conn_type, sn, res):
        ep = None
        try:
            ep = robot.Robot()
            # The SDK compares the connection type with `is` (object identity), so it must be
            # the SDK's own constant object - text from a dropdown is a different object and
            # makes the SDK fail with "proxy_addr referenced before assignment".
            sdk_conn = {"ap": rm_conn.CONNECTION_WIFI_AP, "sta": rm_conn.CONNECTION_WIFI_STA,
                        "rndis": rm_conn.CONNECTION_USB_RNDIS}[conn_type]
            kw = {"conn_type": sdk_conn}
            if sn:
                kw["sn"] = sn
            ep.initialize(**kw)
            res_const = {"360p": rm_camera.STREAM_360P, "540p": rm_camera.STREAM_540P,
                         "720p": rm_camera.STREAM_720P}[res]
            ep.camera.start_video_stream(display=False, resolution=res_const)
            self._subscribe(ep)
            with self.cmd_lock:
                self.drive_target = (0.0, 0.0, 0.0)
                self.arm_rate = (0.0, 0.0)
                self.pwm_pending = {}
                self.servo_pending = {}
            self.rq = queue.Queue()
            self.aq = queue.Queue()
            self.last_result = {}
            self._out_ok = set()
            self.ep = ep
            self.cam_run = True
            self.worker_run = True
            threading.Thread(target=self._cam_loop, args=(ep,), daemon=True).start()
            threading.Thread(target=self._robot_loop, args=(ep,), daemon=True, name="drive").start()
            threading.Thread(target=self._action_loop, args=(ep,), daemon=True, name="arm+servo").start()
            threading.Thread(target=self._pwm_loop, args=(ep,), daemon=True, name="pwm").start()
            self.ui_q.put(("connected", None))
        except Exception as e:
            self.log(f"Connect failed: {e!r}")
            if ep is not None:
                threading.Thread(target=self._close_worker, args=(ep,), daemon=True).start()
            self.ui_q.put(("connect_failed", None))

    def _subscribe(self, ep):
        def sub(key, fn, **kw):
            try:
                fn(callback=lambda info, *a, key=key: self._set_tel(key, info), **kw)
            except Exception as e:
                self.log(f"Subscribe '{key}' failed: {e!r}")

        sub("attitude", ep.chassis.sub_attitude, freq=5)
        sub("position", ep.chassis.sub_position, freq=5)
        sub("velocity", ep.chassis.sub_velocity, freq=5)
        sub("esc", ep.chassis.sub_esc, freq=5)
        sub("battery", ep.battery.sub_battery_info, freq=1)
        sub("arm", ep.robotic_arm.sub_position, freq=5)
        sub("gripper", ep.gripper.sub_status, freq=5)

    def _set_tel(self, key, info):
        with self.tlock:
            self.telemetry[key] = info

    # ----------------------------------------------------- robot command thread --
    def _submit(self, label, fn, *a, **kw):
        """Run a robot call on the robot thread (never on the GUI thread)."""
        self.rq.put(lambda: self._rcall(label, fn, *a, **kw))

    # Three background threads talk to the robot, so one slow reply can't stall the others:
    #   drive     - chassis speed + gripper + misc one-shot calls
    #   arm+servo - arm moves and servo-port moves. In the SDK these are "actions" that share one
    #               slot (a second one sent while the first is running makes the SDK raise an
    #               error while holding its lock = permanent deadlock), so they are strictly
    #               one at a time here.
    #   pwm       - the PWM header (plain calls, not actions)
    def _on_crash(self, where, exc_type, exc, text):
        self.log(f"UNEXPECTED ERROR in {where}: {exc!r}  (full details: {ERROR_LOG_PATH})")

    def report_callback_exception(self, exc_type, exc, tb):
        """Tk calls this when any button/menu/timer callback fails: log it and tell the user."""
        write_error_log("window", exc_type, exc, tb)
        try:
            messagebox.showerror("Unexpected error",
                                 f"{exc_type.__name__}: {exc}\n\nThe app is still running.\n"
                                 f"Details were saved to:\n{ERROR_LOG_PATH}")
        except Exception:
            pass

    def _wait_idle(self, ep, limit=1.5):
        """Wait for the SDK to have no action in flight; clear any that never finishes."""
        disp = getattr(ep, "action_dispatcher", None)
        if disp is None:
            return True
        end = time.time() + limit
        try:
            while disp.has_in_progress_actions:
                if time.time() >= end or self.ep is not ep or not self.worker_run:
                    break
                time.sleep(0.02)
            if not disp.has_in_progress_actions:
                return True
            exc_state = getattr(rm_action, "ACTION_EXCEPTION", "action_exception")
            for act in list(disp._in_progress.values()):          # abandon what never finished
                try:
                    act._changeto_state(exc_state)
                except Exception:
                    pass
            if disp.has_in_progress_actions:
                disp._in_progress.clear()
            self.log_rate("stuck", "Cleared an unfinished robot action (the robot never reported it done).", 10)
        except Exception:
            pass
        return True

    def _do_action(self, ep, label, start, timeout, abort=None):
        """Run one SDK action to completion (or timeout). Returns ok / rejected / failed / timeout / error
        (or "aborted" when `abort()` turns true - used by the Auto tab's Stop button)."""
        with self.action_lock:
            return self._do_action_locked(ep, label, start, timeout, abort)

    def _do_action_locked(self, ep, label, start, timeout, abort):
        self._wait_idle(ep)
        try:
            act = start()
        except Exception as e:
            self.log_rate(label + "-start", f"{label}: could not send: {e!r}", 5)
            return "error"
        try:
            if abort is None:
                done = act.wait_for_completed(timeout)
            else:
                end, done = time.time() + timeout, False
                while time.time() < end:
                    if act._event.wait(0.05) and act.is_completed:
                        done = True
                        break
                    if abort():
                        act._changeto_state(getattr(rm_action, "ACTION_EXCEPTION", "action_exception"))
                        return "aborted"
                if not done:
                    act._changeto_state(getattr(rm_action, "ACTION_EXCEPTION", "action_exception"))
        except Exception as e:
            self.log_rate(label + "-wait", f"{label}: {e!r}", 5)
            return "error"
        state = str(getattr(act, "state", ""))
        if not done:
            res = "timeout"
            self.log_rate(label + "-res", f"{label}: no 'done' reply from the robot within {timeout:g}s.", 10)
        elif "rejected" in state:
            res = "rejected"
            self.log_rate(label + "-res", f"{label}: the robot REJECTED the command (at its limit, or busy).", 5)
        elif getattr(act, "has_failed", False) or "failed" in state or "exception" in state:
            res = "failed"
            self.log_rate(label + "-res", f"{label}: FAILED ({getattr(act, 'failure_reason', '') or state}).", 5)
        else:
            res = "ok"
            if label not in self._out_ok:
                self._out_ok.add(label)
                self.log(f"{label}: the robot accepted the first command - it is working.")
        self.last_result[label.split()[0].lower()] = res
        return res

    def _action_loop(self, ep):
        last = time.time()
        acc_x = acc_y = 0.0
        while self.worker_run and self.ep is ep:
            t_loop = time.time()
            try:
                try:                                          # one-shot arm jobs (recenter)
                    while True:
                        self.aq.get_nowait()()
                except queue.Empty:
                    pass

                with self.cmd_lock:
                    servos, self.servo_pending = self.servo_pending, {}
                    rx, ry = self.arm_rate
                for port, ang in servos.items():
                    self._do_action(ep, f"Servo port {port}",
                                    lambda p=port, a=ang: ep.servo.moveto(index=p, angle=a), 0.8)

                # arm: integrate the wanted speed into whole-mm relative steps, one at a time
                now = time.time()
                dt = min(now - last, 1.0)
                last = now
                if abs(rx) < 1e-6 and abs(ry) < 1e-6:
                    acc_x = acc_y = 0.0
                else:
                    acc_x = max(-30.0, min(30.0, acc_x + rx * dt))
                    acc_y = max(-30.0, min(30.0, acc_y + ry * dt))
                    if abs(acc_x) >= 2.0 or abs(acc_y) >= 2.0:
                        mx, my = int(acc_x), int(acc_y)       # toward zero; the remainder carries over
                        acc_x -= mx
                        acc_y -= my
                        self._do_action(ep, "Arm", lambda: ep.robotic_arm.move(x=mx, y=my), 1.5)
            except Exception as e:
                write_error_log("arm/servo thread", type(e), e, e.__traceback__)
            time.sleep(max(0.0, 0.05 - (time.time() - t_loop)))

    def _pwm_loop(self, ep):
        while self.worker_run and self.ep is ep:
            with self.cmd_lock:
                pwm, self.pwm_pending = self.pwm_pending, {}
            for port, duty in pwm.items():
                label = f"PWM port {port}"
                try:
                    if port not in self.servos.freq_ready:
                        if ep.chassis.set_pwm_freq(**{f"pwm{port}": ServoManager.PWM_FREQ}) is False:
                            self.log_rate(label, f"{label}: the robot refused the frequency setting.", 5)
                        self.servos.freq_ready.add(port)
                    ok = ep.chassis.set_pwm_value(**{f"pwm{port}": duty})
                except Exception as e:
                    self.log_rate(label, f"{label} error: {e!r}", 5)
                    continue
                if ok is False:
                    self.log_rate(label, f"{label}: the robot refused the command (duty {duty}%).", 5)
                elif label not in self._out_ok:
                    self._out_ok.add(label)
                    self.log(f"{label}: command accepted by the robot (duty {duty}%).")
            time.sleep(0.05)

    def _robot_loop(self, ep):
        """Drive + gripper thread (about 20 times a second)."""
        sent_nonzero = False
        while self.worker_run and self.ep is ep:
            t_loop = time.time()

            # one-shot jobs, in order
            try:
                while True:
                    self.rq.get_nowait()()
            except queue.Empty:
                pass

            # drive: always send the newest wanted speed (and one final stop)
            with self.cmd_lock:
                x, y, z = self.drive_target
            nonzero = abs(x) + abs(y) + abs(z) > 1e-6
            if nonzero or sent_nonzero:
                self._rcall("drive", ep.chassis.drive_speed, x=x, y=y, z=z, timeout=0.3)
            sent_nonzero = nonzero

            time.sleep(max(0.0, 0.05 - (time.time() - t_loop)))

    def _cam_loop(self, ep):
        n, t0 = 0, time.time()
        while self.cam_run and self.ep is ep:
            try:
                img = ep.camera.read_cv2_image(strategy="newest", timeout=1.0)
            except Exception:
                time.sleep(0.05)
                continue
            if img is None:
                time.sleep(0.01)
                continue
            # Scale + colour-convert here, off the GUI thread, so the window only has to show it.
            try:
                h, w = img.shape[:2]
                cw, ch = self._canvas_size
                s = min(cw / w, ch / h)
                img = cv2.resize(img, (max(1, int(w * s)), max(1, int(h * s))))
                if self.estop:
                    cv2.putText(img, "E-STOP", (10, 36), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 255), 3)
                elif self.slow:
                    cv2.putText(img, "SLOW", (10, 36), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 200, 255), 2)
                img = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
            except Exception as e:
                self.log_rate("video", f"Video error: {e!r}")
                continue
            with self.frame_lock:
                self.frame = img
                self.new_frame = True
            n += 1
            if time.time() - t0 >= 1.0:
                self.cam_fps = n / (time.time() - t0)
                n, t0 = 0, time.time()

    def disconnect(self):
        self._auto_stop()
        ep = self.ep
        self.ep = None
        self.cam_run = False
        self.worker_run = False
        self.connected = False
        self.grip_state = None
        self.btn_connect.config(text="Connect")
        self.status_var.set("Disconnected")
        if ep is not None:
            threading.Thread(target=self._close_worker, args=(ep,), daemon=True).start()

    def _close_worker(self, ep):
        steps = [
            lambda: ep.chassis.drive_speed(x=0, y=0, z=0),
            lambda: ep.gripper.pause(),
            lambda: ep.chassis.unsub_attitude(), lambda: ep.chassis.unsub_position(),
            lambda: ep.chassis.unsub_velocity(), lambda: ep.chassis.unsub_esc(),
            lambda: ep.battery.unsub_battery_info(), lambda: ep.robotic_arm.unsub_position(),
            lambda: ep.gripper.unsub_status(),
            lambda: ep.camera.stop_video_stream(),
            lambda: ep.close(),
        ]
        for s in steps:
            try:
                s()
            except Exception:
                pass

    # ------------------------------------------------------------- control --
    # ---------------------------------------------------- keyboard fallback --
    def _wire_focus(self, widget):
        """Hand keyboard focus back to the window after editing a text box or
        picking from a dropdown, so the drive keys keep working."""
        for c in widget.winfo_children():
            # add="+" is essential: without it these binds REPLACE handlers set elsewhere
            # (that is what once stopped the Input dropdown from doing anything).
            if isinstance(c, tk.Entry):
                c.bind("<Return>", lambda e: self.focus_set(), add="+")
            if isinstance(c, ttk.Combobox):
                c.bind("<<ComboboxSelected>>", lambda e: self.after_idle(self.focus_set), add="+")
            self._wire_focus(c)

    def _typing_in_widget(self):
        """True while the user is typing in an editable text box (ignore drive keys)."""
        try:
            w = self.focus_get()
        except Exception:
            return False
        if isinstance(w, (tk.Entry, tk.Text, ttk.Entry)):       # includes spinboxes and the code editor
            try:
                return str(w.cget("state")) in ("normal", "")
            except tk.TclError:
                return True
        return False

    def _key_set(self):
        return set(self.keymap.values())

    def _on_key_press(self, e):
        k = e.keysym.lower()
        job = self._key_jobs.pop(k, None)
        if job is not None:
            self.after_cancel(job)
        if self._typing_in_widget():
            return
        w = self.wizard
        if w is not None:
            # Keyboard setup wizard: every key press is an answer (ignore auto-repeat).
            if w.kind == "keyboard" and k not in self._wiz_down:
                self._wiz_down.add(k)
                w.on_key(k)
            return
        if self.input_mode == "keyboard" and k in self._key_set():
            self.keys.add(k)

    def _on_key_release(self, e):
        k = e.keysym.lower()
        if k not in self.keys and k not in self._wiz_down:
            return
        # Debounce: X11 key auto-repeat sends release+press pairs while a key is held.
        job = self._key_jobs.pop(k, None)
        if job is not None:
            self.after_cancel(job)
        self._key_jobs[k] = self.after(40, lambda k=k: self._drop_key(k))

    def _drop_key(self, k):
        self._key_jobs.pop(k, None)
        self.keys.discard(k)
        self._wiz_down.discard(k)

    def _on_focus_out(self, _e):
        # If the whole app lost focus, release every key so the robot stops.
        def check():
            try:
                if self.focus_displayof() is None:
                    self.keys.clear()
            except Exception:
                self.keys.clear()
        self.after(20, check)

    def _keyboard_state(self):
        """Turn held keys into the same axes/buttons a gamepad would report."""
        km, held_keys = self.keymap, self.keys

        def held(cid):
            key = km.get(cid)
            return key is not None and key in held_keys

        def axis(pos, neg):
            return (1.0 if held(pos) else 0.0) - (1.0 if held(neg) else 0.0)

        ax = {name: 0.0 for name in AXIS_MAP}
        lx, ly = axis("LX+", "LX-"), axis("LY+", "LY-")   # LY is -1 when pushed up (forward)
        if lx and ly:
            # Keep diagonals from being 41% faster. The value is chosen so that after the
            # 0.12 stick deadzone is applied the combined speed is exactly the maximum.
            diag = 0.12 + (1 - 0.12) * 0.7071
            lx *= diag
            ly *= diag
        ax["LX"], ax["LY"] = lx, ly
        ax["RX"] = axis("RX+", "RX-")
        ax["RY"] = axis("RY+", "RY-")                      # RY- = stick up = arm up
        ax["RT"] = 1.0 if held("RT") else 0.0              # arm out
        ax["LT"] = 1.0 if held("LT") else 0.0              # arm in
        buttons = {n for n in BUTTON_NAMES if held(n)}
        return ax, buttons

    # --------------------------------------------------- input source / setup --
    def _pad_mapping_for(self, name):
        """Saved layout for this controller merged over the Xbox default."""
        m = default_pad_mapping()
        saved = self.cfg["input"]["pads"].get(name)
        if isinstance(saved, dict):
            m.update({k: v for k, v in saved.items() if isinstance(v, dict)})
        return m

    def _input_values(self):
        vals = [KEYBOARD_LABEL] + [lbl for lbl, _ in self.pad.labels()]
        if self.input_source not in vals:
            vals.append(self.input_source + NOT_CONNECTED)    # remembered, but unplugged
        return vals

    def _refresh_inputs(self):
        """Update the dropdown, and re-attach the chosen controller if it was just plugged in."""
        if self.input_mode == "pad" and self.pad.js is None:
            iid = dict(self.pad.labels()).get(self.input_source)
            if iid is not None:
                self.pad.select(iid)
                self.pad.mapping = self._pad_mapping_for(self.pad.name)
                self.log("Controller connected: " + self.pad.name)
        vals = self._input_values()
        self.input_combo.configure(values=vals)
        cur = self.input_source
        if self.input_mode == "pad" and self.pad.js is None:
            cur += NOT_CONNECTED
        self.input_var.set(cur)
        self._shown_label = cur

    def _apply_input_source(self, label):
        self.input_source = label
        self.keys.clear()
        self._wiz_down.clear()
        if label == KEYBOARD_LABEL:
            self.input_mode = "keyboard"
            self.pad.select(None)
        else:
            self.input_mode = "pad"
            iid = dict(self.pad.labels()).get(label)
            self.pad.select(iid)
            if iid is not None:
                self.pad.mapping = self._pad_mapping_for(self.pad.name)
        self._refresh_inputs()
        self._update_setup_info()

    def _init_input_source(self):
        """Use the choice you made by hand last time; if you never made one, follow the controllers."""
        inp = self.cfg["input"]
        self.input_explicit = bool(inp.get("explicit")) and bool(inp.get("source"))
        labels = [lbl for lbl, _ in self.pad.labels()]
        if self.input_explicit:
            src = inp["source"]
        else:
            src = labels[0] if labels else KEYBOARD_LABEL
        self._apply_input_source(src)

    def _auto_input(self):
        """Nothing chosen by hand yet: use the first controller when one is connected, else the keyboard."""
        if self.input_explicit or self.wizard is not None:
            return
        labels = [lbl for lbl, _ in self.pad.labels()]
        want = labels[0] if labels else KEYBOARD_LABEL
        attached = self.input_mode == "keyboard" or self.pad.js is not None
        if want != self.input_source or not attached:
            self._apply_input_source(want)
            self.log("Using " + ("the keyboard (no controller found)." if want == KEYBOARD_LABEL
                                 else "controller: " + want))

    def _on_input_selected(self, _e=None):
        label = self.input_var.get()
        if label.endswith(NOT_CONNECTED):
            label = label[:-len(NOT_CONNECTED)]
        if self.wizard is not None:
            self._cancel_wizard("Setup cancelled because the input was changed.")
        self.input_explicit = True                   # from now on, only you change it
        self._apply_input_source(label)
        self.save_config()
        self.after_idle(self.focus_set)

    def _check_dropdown(self):
        """Safety net: if the dropdown shows something other than what we last set, the user
        picked it - apply it even if the selection event was missed."""
        cur = self.input_var.get()
        if cur and cur != self._shown_label:
            self._on_input_selected()

    def _rescan_inputs(self):
        self.pad.poll()
        self.pad.scan()
        self.pad.changed = False
        self._refresh_inputs()
        n = len(self.pad.devices)
        self.log("Rescan: %d controller%s found." % (n, "" if n == 1 else "s"))

    # ---- setup wizards
    def _start_controller_wizard(self):
        if self.input_mode != "pad" or self.pad.js is None:
            messagebox.showinfo("Pick a controller",
                                "Choose a connected controller in the Input dropdown at the top first.")
            return
        self.keys.clear()
        self.wizard = ControllerWizard(self.pad.name, self.pad.mapping)
        self.wiz_result.set("")
        self.focus_set()
        self._update_wizard_ui()

    def _start_keyboard_wizard(self):
        self.keys.clear()
        self._wiz_down.clear()
        self.wizard = KeyboardWizard(self.keymap)
        self.wiz_result.set("")
        self.focus_set()                 # so the Space/Enter key can't click a button
        self._update_wizard_ui()

    def _cancel_wizard(self, msg="Setup cancelled - nothing was changed."):
        self.wizard = None
        self._wiz_down.clear()
        self.wiz_result.set(msg)
        self._update_wizard_ui()

    def _wizard_skip(self):
        if self.wizard is not None:
            self.wizard.skip()
            self.focus_set()

    def _wizard_back(self):
        if self.wizard is not None:
            self.wizard.back()
            self.focus_set()

    def _finish_wizard(self):
        w = self.wizard
        self.wizard = None
        self._wiz_down.clear()
        self.keys.clear()
        if w.kind == "controller":
            self.pad.mapping = w.mapping
            self.cfg["input"]["pads"][w.name] = json.loads(json.dumps(w.mapping))
            msg = "Saved the layout for '%s'. Move the controller and watch the Status tab to check it." % w.name
        else:
            self.keymap = w.result()
            self.cfg["input"]["keyboard"] = dict(self.keymap)
            msg = "Saved your new keyboard layout."
        self.save_config()
        self.wiz_result.set(msg)
        self.log(msg)
        self._update_setup_info()
        self._update_wizard_ui()

    def _reset_controller_layout(self):
        if self.input_mode != "pad" or self.pad.js is None:
            messagebox.showinfo("Pick a controller", "Choose a connected controller in the Input dropdown first.")
            return
        self.cfg["input"]["pads"].pop(self.pad.name, None)
        self.pad.mapping = default_pad_mapping()
        self.save_config()
        self.wiz_result.set("'%s' is back on the standard Xbox layout." % self.pad.name)
        self._update_setup_info()

    def _reset_keyboard_layout(self):
        self.keymap = dict(DEFAULT_KEYMAP)
        self.cfg["input"]["keyboard"] = dict(self.keymap)
        self.keys.clear()
        self.save_config()
        self.wiz_result.set("Keyboard keys are back to the defaults.")
        self._update_setup_info()

    def _keymap_text(self):
        km = self.keymap
        rows = []
        for sid, label in KEYBOARD_STEPS:
            key = km.get(sid)
            rows.append("%-34s %s" % (label.lower().capitalize(), key.upper() if key and len(key) == 1 else (key or "-")))
        half = (len(rows) + 1) // 2
        left, right = rows[:half], rows[half:]
        return "\n".join(l + ("    " + r if i < len(right) else "") for i, (l, r) in enumerate(
            zip(left, right + [""] * (len(left) - len(right)))))

    def _update_setup_info(self):
        if self.input_mode == "pad":
            if self.pad.js is not None:
                cal = self.pad.name in self.cfg["input"]["pads"]
                self.setup_info.set("Selected: %s\nLayout: %s" % (
                    self.pad.name, "calibrated by you" if cal else "standard Xbox layout (not calibrated)"))
            else:
                self.setup_info.set("Selected: %s\nNot connected right now." % self.input_source)
        else:
            self.setup_info.set("Selected: Keyboard\n(pick a controller in the Input dropdown to calibrate it)")
        self.keymap_lbl.config(text=self._keymap_text())

    def _update_wizard_ui(self):
        w = self.wizard
        if w is None:
            self.wiz_title.set("No setup running")
            self.wiz_prompt.set("Start a setup above. Robot control is paused while it runs.")
            self.wiz_status.set("")
            self.wiz_bar["value"] = 0
            for b in (self.wiz_skip, self.wiz_back, self.wiz_cancel):
                b.state(["disabled"])
            return
        title, prompt, status, frac = w.view()
        self.wiz_title.set(title)
        self.wiz_prompt.set(prompt)
        self.wiz_status.set(status)
        self.wiz_bar["value"] = frac * 100
        for b in (self.wiz_skip, self.wiz_back, self.wiz_cancel):
            b.state(["!disabled"])

    def _build_input_tab(self, nb):
        f = ttk.Frame(nb, padding=10)
        nb.add(f, text="Input Setup")
        self.setup_info = tk.StringVar(value="")
        self.wiz_result = tk.StringVar(value="")
        self.wiz_title = tk.StringVar(value="")
        self.wiz_prompt = tk.StringVar(value="")
        self.wiz_status = tk.StringVar(value="")
        self.raw_var = tk.StringVar(value="")

        ttk.Label(f, text="Use the Input dropdown at the top to choose what drives the robot.",
                  wraplength=380, justify="left").pack(anchor="w")
        ttk.Label(f, textvariable=self.setup_info, justify="left").pack(anchor="w", pady=(6, 4))

        row = ttk.Frame(f)
        row.pack(fill="x", pady=2)
        ttk.Button(row, text="Calibrate controller...", takefocus=False,
                   command=self._start_controller_wizard).pack(side="left")
        ttk.Button(row, text="Reset to Xbox layout", takefocus=False,
                   command=self._reset_controller_layout).pack(side="left", padx=6)
        row = ttk.Frame(f)
        row.pack(fill="x", pady=2)
        ttk.Button(row, text="Rebind keyboard...", takefocus=False,
                   command=self._start_keyboard_wizard).pack(side="left")
        ttk.Button(row, text="Reset keys to default", takefocus=False,
                   command=self._reset_keyboard_layout).pack(side="left", padx=6)

        box = ttk.LabelFrame(f, text="Setup wizard", padding=8)
        box.pack(fill="x", pady=8)
        ttk.Label(box, textvariable=self.wiz_title, font=("TkDefaultFont", 9, "bold")).pack(anchor="w")
        ttk.Label(box, textvariable=self.wiz_prompt, font=("TkDefaultFont", 11, "bold"),
                  wraplength=370, justify="left").pack(anchor="w", pady=(4, 2))
        ttk.Label(box, textvariable=self.wiz_status, wraplength=370, justify="left",
                  foreground="#555").pack(anchor="w", pady=(0, 4))
        self.wiz_bar = ttk.Progressbar(box, maximum=100)
        self.wiz_bar.pack(fill="x", pady=4)
        br = ttk.Frame(box)
        br.pack(fill="x")
        self.wiz_back = ttk.Button(br, text="Back", takefocus=False, command=self._wizard_back)
        self.wiz_back.pack(side="left")
        self.wiz_skip = ttk.Button(br, text="Skip", takefocus=False, command=self._wizard_skip)
        self.wiz_skip.pack(side="left", padx=6)
        self.wiz_cancel = ttk.Button(br, text="Cancel", takefocus=False,
                                     command=lambda: self._cancel_wizard())
        self.wiz_cancel.pack(side="left")
        ttk.Label(f, textvariable=self.wiz_result, wraplength=380, justify="left",
                  foreground="#1b6e2e").pack(anchor="w")

        ttk.Label(f, text="Current keyboard keys:", font=("TkDefaultFont", 9, "bold")).pack(anchor="w", pady=(10, 2))
        self.keymap_lbl = tk.Label(f, text="", justify="left", anchor="w", font=("Consolas", 8))
        self.keymap_lbl.pack(anchor="w")
        ttk.Label(f, text="Raw controller reading (what the hardware reports):",
                  font=("TkDefaultFont", 9, "bold")).pack(anchor="w", pady=(10, 2))
        ttk.Label(f, textvariable=self.raw_var, wraplength=380, justify="left",
                  font=("Consolas", 8)).pack(anchor="w")
        self._update_wizard_ui()

    # ------------------------------------------------------------- control --
    def _toggle_estop(self):
        self.estop = not self.estop
        if self.estop:
            self._auto_stop()
            self.btn_estop.config(text="E-STOP: ON", bg="#c62828")
            with self.cmd_lock:
                self.drive_target = (0.0, 0.0, 0.0)
                self.arm_rate = (0.0, 0.0)
                self.servo_pending = {}
            ep = self.ep
            if self.connected and ep is not None:
                # Own thread, so the stop goes out even if the robot thread is waiting on a reply.
                def _stop():
                    self._rcall("estop", ep.chassis.drive_speed, x=0, y=0, z=0)
                    self._rcall("estop", ep.gripper.pause)
                threading.Thread(target=_stop, daemon=True).start()
                self.grip_state = None
        else:
            self.btn_estop.config(text="E-STOP: OFF", bg="#2e7d32")

    def _rcall(self, label, fn, *a, **kw):
        try:
            return fn(*a, **kw)
        except Exception as e:
            self.log_rate(label, f"{label} error: {e!r}")

    def _control_tick(self):
        now = time.time()
        dt = max(1e-3, min(now - self._last, 0.2))
        self._last = now
        self._hz = 0.9 * self._hz + 0.1 * (1.0 / dt)
        try:
            self._control(now, dt)
        except Exception as e:
            self.log_rate("ctl", f"Control error: {e!r}")
        self.after(50, self._control_tick)

    def _control(self, now, dt):
        pad = self.pad
        pad.poll()
        if pad.changed:                             # a controller was plugged in / unplugged
            pad.changed = False
            self._auto_input()
            self._refresh_inputs()
            self._update_setup_info()

        if self.wizard is not None and self.wizard.done:
            self._finish_wizard()

        zero_ax = {k: 0.0 for k in AXIS_MAP}
        if self.wizard is not None:                 # robot control is paused during setup
            if self.wizard.kind == "controller":
                self.wizard.tick(pad.raw())
            ax, pressed = zero_ax, set()
        elif self.input_mode == "keyboard":
            ax, pressed = self._keyboard_state()
        elif pad.js is not None:
            ax, pressed = pad.axes, set(pad.buttons)
        else:                                       # chosen controller is unplugged: send nothing
            ax, pressed = zero_ax, set()
        if self.input_mode == "keyboard":
            self.input_name = KEYBOARD_LABEL
        else:
            self.input_name = pad.name if pad.js is not None else self.input_source + NOT_CONNECTED
        self.input_axes, self.input_buttons = ax, set(pressed)
        new = pressed - self.prev_buttons
        rel = self.prev_buttons - pressed
        self.prev_buttons = pressed
        live = self.connected and self.ep is not None
        scale = self.cfg["slow_factor"] if self.slow else 1.0

        if self.learning:
            cand = [b for b in sorted(new) if b in BINDABLE_BUTTONS]
            if cand:
                self.b_btn.set(cand[0])
                self._stop_learn()
            elif new & RESERVED_BUTTONS:
                self.log_rate("learn", "A/B/X/Y/Start are reserved for built-in controls.")
            new, rel = set(), set()

        if "Start" in new:
            self._toggle_estop()
        if "Y" in new:
            self.slow = not self.slow
        auto = self.auto_running
        if "X" in new and live and not self.estop and not auto:
            ep = self.ep
            self.aq.put(lambda ep=ep: self._do_action(ep, "Arm recenter", ep.robotic_arm.recenter, 4.0))

        # gripper
        want = None
        if not self.estop and not auto:
            if "A" in pressed:
                want = "open"
            elif "B" in pressed:
                want = "close"
        if live and want != self.grip_state:
            power = int(self.cfg["grip_power"])
            ep = self.ep
            if want == "open":
                self._submit("gripper", ep.gripper.open, power=power)
            elif want == "close":
                self._submit("gripper", ep.gripper.close, power=power)
            else:
                self._submit("gripper", ep.gripper.pause)
        self.grip_state = want

        # servos (servo ports / PWM header)
        if not self.estop and not auto:
            for b in new:
                self.servos.press(b)
            for b in rel:
                self.servos.release(b)
            self.servos.tick(dt, pressed)

        # chassis
        vx = -deadzone(ax["LY"]) * self.cfg["max_speed"] * scale
        vy = deadzone(ax["LX"]) * self.cfg["max_speed"] * scale
        wz = deadzone(ax["RX"]) * self.cfg["max_rot"] * scale
        if self.estop or auto:
            vx = vy = wz = 0.0
        self.cmd.update(vx=vx, vy=vy, wz=wz)

        # arm: wanted speed in mm/s (the robot thread turns it into safe small steps)
        rate_x = deadzone(ax["RT"] - ax["LT"], 0.1) * self.cfg["arm_speed"] * scale
        rate_y = -deadzone(ax["RY"]) * self.cfg["arm_speed"] * scale
        if self.estop or auto:
            rate_x = rate_y = 0.0
        self.cmd.update(arm_dx=rate_x * 0.2, arm_dy=rate_y * 0.2)     # shown as mm per 0.2 s

        # hand the newest wishes to the robot thread (it does the actual, possibly slow, sending)
        with self.cmd_lock:
            self.drive_target = (vx, vy, wz) if live else (0.0, 0.0, 0.0)
            self.arm_rate = (rate_x, rate_y) if live else (0.0, 0.0)

    # --------------------------------------------------------------- video --
    def _video_tick(self):
        frame = None
        with self.frame_lock:
            if self.new_frame and self.frame is not None:
                frame = self.frame
                self.new_frame = False
        if frame is not None:
            try:
                self._show_frame(frame)
            except Exception as e:
                self.log_rate("video", f"Video error: {e!r}")
        elif not self.connected:
            self.canvas.itemconfigure(self._canvas_txt, state="normal")
        self.after(33, self._video_tick)

    def _show_frame(self, frame):
        """frame is already scaled and RGB (done on the camera thread); just display it."""
        cw, ch = max(self.canvas.winfo_width(), 2), max(self.canvas.winfo_height(), 2)
        self._canvas_size = (cw, ch)
        pil = Image.fromarray(frame)
        photo = self._photo
        if photo is not None and photo.width() == pil.width and photo.height() == pil.height:
            photo.paste(pil)                      # reuse the image: no new allocation per frame
        else:
            photo = self._photo = ImageTk.PhotoImage(pil)
            self.canvas.itemconfigure(self._canvas_img, image=photo)
        self.canvas.coords(self._canvas_img, cw // 2, ch // 2)
        self.canvas.itemconfigure(self._canvas_txt, state="hidden")

    # ---------------------------------------------------------- slow / stats --
    def _slow_tick(self):
        try:
            while True:
                kind, payload = self.ui_q.get_nowait()
                if kind == "log":
                    self._log_now(payload)
                elif kind == "auto_out":
                    self._auto_write(payload)
                elif kind == "auto_done":
                    self._auto_finished(payload)
                elif kind == "connected":
                    self.connecting = False
                    self.connected = True
                    self._connect_time = time.time()
                    self.btn_connect.config(text="Disconnect", state="normal")
                    self.status_var.set("Connected")
                    self.servos.on_connect()
                    self._log_now("Connected.")
                elif kind == "connect_failed":
                    self.connecting = False
                    self.connected = False
                    self.btn_connect.config(text="Connect", state="normal")
                    self.status_var.set("Connect failed")
        except queue.Empty:
            pass

        # controller view (every tick)
        for name, bar in self.axis_bars.items():
            v = self.input_axes[name]
            bar["value"] = v * 100 if name in ("LT", "RT") else (v + 1) * 50
        self.btn_label.set("Buttons: " + (", ".join(sorted(self.input_buttons)) or "-"))

        self._check_dropdown()
        if self.wizard is not None:
            self._update_wizard_ui()
        raw = self.pad.raw() if self.input_mode == "pad" else None
        if raw is None:
            self.raw_var.set("(no controller selected)" if self.input_mode == "keyboard" else "(controller not connected)")
        else:
            ax = " ".join("%d:%+.2f" % (i, v) for i, v in enumerate(raw["axes"]))
            bt = ",".join(str(i) for i, p in enumerate(raw["buttons"]) if p) or "-"
            hat = ",".join("%d:%s" % (i, h) for i, h in enumerate(raw["hats"]) if h != (0, 0)) or "-"
            self.raw_var.set("axes  %s\nbuttons held  %s\nd-pad  %s" % (ax, bt, hat))

        self._slow_n += 1
        if self._slow_n % 3 == 0:
            self._update_stats()
        self.after(100, self._slow_tick)

    def _fmt(self, key, fmt):
        with self.tlock:
            info = self.telemetry.get(key)
        if info is None:
            return "-"
        try:
            return fmt(info)
        except Exception:
            return str(info)

    def _update_stats(self):
        sv = self.stat_vars
        sv["Battery"].set(self._fmt("battery", lambda i: f"{i} %" if isinstance(i, (int, float)) else str(i)))
        sv["Attitude (yaw/pitch/roll)"].set(self._fmt("attitude", lambda i: "{:.1f} / {:.1f} / {:.1f}".format(*i[:3])))
        sv["Position (x/y/z m)"].set(self._fmt("position", lambda i: "{:.2f} / {:.2f} / {:.2f}".format(*i[:3])))
        sv["Velocity (m/s, deg/s)"].set(self._fmt("velocity", lambda i: "{:.2f} / {:.2f} / {:.1f}".format(*i[:3])))
        sv["Wheel RPM"].set(self._fmt("esc", lambda i: " / ".join(str(int(x)) for x in i[0])))
        sv["Arm position (x/y)"].set(self._fmt("arm", lambda i: "{} / {}".format(*i[:2])))
        sv["Gripper"].set(self._fmt("gripper", str))
        sv["Camera FPS"].set(f"{self.cam_fps:.1f}" if self.connected else "-")
        sv["Control loop"].set(f"{self._hz:.0f} Hz")
        c = self.cmd
        sv["Drive command"].set(f"x {c['vx']:+.2f}  y {c['vy']:+.2f}  z {c['wz']:+.0f}")
        sv["Arm command"].set(f"dx {c['arm_dx']:+.1f}  dy {c['arm_dy']:+.1f} mm")
        lr = self.last_result
        sv["Last arm / servo result"].set(f"{lr.get('arm', '-')} / {lr.get('servo', '-')}" if self.connected else "-")
        sv["Mode"].set("E-STOP" if self.estop else ("SLOW" if self.slow else "NORMAL"))
        sv["Uptime"].set(f"{int(time.time() - self._connect_time)} s" if self.connected and self._connect_time else "-")
        sv["Controller"].set(self.input_name)

    # ---------------------------------------------------------------- close --
    def _on_close(self):
        self.save_config()
        self.auto_stop.set()
        if self.ep is not None:
            ep = self.ep
            self.ep = None
            self.cam_run = False
            self.connected = False
            self._close_worker(ep)
        self.destroy()


if __name__ == "__main__":
    App().mainloop()
