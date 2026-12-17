#!/usr/bin/env python3
"""
RoboMaster EP Controller
========================
Wireless Xbox-controller driving + arm/gripper control, live camera feed,
live telemetry, PWM servo mapping, and an Autonomous Coding tab
(Python + simple blocks, exact-distance moves, save/load scripts).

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
from tkinter import ttk, messagebox, simpledialog

import cv2
from PIL import Image, ImageTk

os.environ.setdefault("SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS", "1")  # work when window unfocused
os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")
import pygame

try:
    from robomaster import robot, camera as rm_camera, conn as rm_conn
    SDK_ERROR = None
except Exception as exc:  # GUI still opens so you can test the controller
    robot = None
    rm_camera = None
    rm_conn = None
    SDK_ERROR = repr(exc)

# When bundled into an exe, keep the settings file next to the exe (portable),
# not in the temporary folder PyInstaller unpacks to.
if getattr(sys, "frozen", False):
    _APP_DIR = os.path.dirname(os.path.abspath(sys.executable))
else:
    _APP_DIR = os.path.dirname(os.path.abspath(__file__))
CONFIG_PATH = os.path.join(_APP_DIR, "robomaster_config.json")
SCRIPTS_DIR = os.path.join(_APP_DIR, "scripts")
os.makedirs(SCRIPTS_DIR, exist_ok=True)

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
    "bindings": [
        {"name": "Servo 1 up", "port": 1, "button": "RB", "mode": SERVO_MODES[2],
         "angle_a": 0, "angle_b": 180, "speed": 90, "min_us": 500, "max_us": 2500},
        {"name": "Servo 1 down", "port": 1, "button": "LB", "mode": SERVO_MODES[3],
         "angle_a": 0, "angle_b": 180, "speed": 90, "min_us": 500, "max_us": 2500},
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
    return cfg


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
    PWM_FREQ = 50  # Hz, standard hobby servo

    def __init__(self, app):
        self.app = app
        self.angle = {}
        self.toggled = {}
        self.freq_ready = set()

    @property
    def bindings(self):
        return self.app.cfg["bindings"]

    def reset_state(self):
        self.toggled.clear()

    def get_angle(self, port):
        if port not in self.angle:
            first = next((b for b in self.bindings if b["port"] == port), None)
            self.angle[port] = float(first["angle_a"]) if first else 90.0
        return self.angle[port]

    def on_connect(self):
        self.freq_ready.clear()
        for port in sorted({b["port"] for b in self.bindings}):
            first = next(b for b in self.bindings if b["port"] == port)
            self.angle.pop(port, None)
            self.set_angle(port, float(first["angle_a"]), first)

    def set_angle(self, port, angle, b):
        angle = max(0.0, min(180.0, angle))
        self.angle[port] = angle
        self.output(port, angle, b["min_us"], b["max_us"])

    def output(self, port, angle, min_us, max_us):
        """Queue a PWM value. The robot thread sends it, so a slow reply never freezes the window."""
        if self.app.ep is None or not self.app.connected:
            return
        pulse = min_us + (angle / 180.0) * (max_us - min_us)
        duty = round(pulse / (1_000_000 / self.PWM_FREQ) * 100.0, 2)
        with self.app.cmd_lock:
            self.app.pwm_pending[port] = duty       # only the newest value per port matters

    def press(self, button):
        for i, b in enumerate(self.bindings):
            if b["button"] != button:
                continue
            if b["mode"] == SERVO_MODES[0]:
                self.toggled[i] = not self.toggled.get(i, False)
                self.set_angle(b["port"], b["angle_b"] if self.toggled[i] else b["angle_a"], b)
            elif b["mode"] == SERVO_MODES[1]:
                self.set_angle(b["port"], b["angle_b"], b)

    def release(self, button):
        for b in self.bindings:
            if b["button"] == button and b["mode"] == SERVO_MODES[1]:
                self.set_angle(b["port"], b["angle_a"], b)

    def tick(self, dt, held):
        for b in self.bindings:
            if b["button"] not in held:
                continue
            lo, hi = sorted((float(b["angle_a"]), float(b["angle_b"])))
            cur = self.get_angle(b["port"])
            if b["mode"] == SERVO_MODES[2]:
                new = min(hi, cur + b["speed"] * dt)
            elif b["mode"] == SERVO_MODES[3]:
                new = max(lo, cur - b["speed"] * dt)
            else:
                continue
            if abs(new - cur) > 0.05:
                self.set_angle(b["port"], new, b)


# --------------------------------------------------------------------------- #
# Main application
# --------------------------------------------------------------------------- #
class App(tk.Tk):
    def __init__(self):
        super().__init__()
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
        self.pwm_pending = {}                   # port -> latest duty cycle
        self.worker_run = False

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

        # --- autonomous coding ---
        self.auto_running = False
        self.auto_thread = None
        self.auto_stop_event = threading.Event()
        self.auto_trigger_button = tk.StringVar(value="RB")  # button that toggles autonomous
        self.current_script_name = tk.StringVar(value="")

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
        self._build_input_tab(right)
        self._build_coding_tab(right)

    def _build_status_tab(self, nb):
        f = ttk.Frame(nb, padding=8)
        nb.add(f, text="Status")
        self.stat_vars = {}
        rows = ["Battery", "Attitude (yaw/pitch/roll)", "Position (x/y/z m)", "Velocity (m/s, deg/s)",
                "Wheel RPM", "Arm position (x/y)", "Gripper", "Camera FPS", "Control loop",
                "Drive command", "Arm command", "Mode", "Uptime", "Controller"]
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
        nb.add(f, text="Servos (PWM)")
        cols = ("name", "port", "button", "mode", "A", "B")
        self.tree = ttk.Treeview(f, columns=cols, show="headings", height=7, selectmode="browse")
        for c, w in zip(cols, (110, 40, 80, 170, 40, 40)):
            self.tree.heading(c, text=c.capitalize())
            self.tree.column(c, width=w, anchor="w")
        self.tree.pack(fill="x")
        self.tree.bind("<<TreeviewSelect>>", self._on_tree_select)

        ed = ttk.LabelFrame(f, text="Binding editor", padding=8)
        ed.pack(fill="x", pady=8)
        self.b_name = tk.StringVar(value="Servo")
        self.b_port = tk.IntVar(value=1)
        self.b_btn = tk.StringVar(value="LB")
        self.b_mode = tk.StringVar(value=SERVO_MODES[0])
        self.b_a = tk.DoubleVar(value=0)
        self.b_b = tk.DoubleVar(value=90)
        self.b_speed = tk.DoubleVar(value=90)
        self.b_min = tk.IntVar(value=500)
        self.b_max = tk.IntVar(value=2500)

        def row(r, label, widget):
            ttk.Label(ed, text=label).grid(row=r, column=0, sticky="w", pady=2)
            widget.grid(row=r, column=1, sticky="we", padx=6)

        row(0, "Name", ttk.Entry(ed, textvariable=self.b_name))
        row(1, "PWM port (1-6)", ttk.Spinbox(ed, from_=1, to=6, textvariable=self.b_port, width=5))
        bf = ttk.Frame(ed)
        ttk.Combobox(bf, textvariable=self.b_btn, values=BINDABLE_BUTTONS, state="readonly",
                     width=12).pack(side="left")
        self.btn_learn = ttk.Button(bf, text="Learn", width=8, command=self._start_learn)
        self.btn_learn.pack(side="left", padx=6)
        row(2, "Button", bf)
        row(3, "Mode", ttk.Combobox(ed, textvariable=self.b_mode, values=SERVO_MODES, state="readonly"))
        row(4, "Angle A (deg)", ttk.Spinbox(ed, from_=0, to=180, textvariable=self.b_a, width=7))
        row(5, "Angle B (deg)", ttk.Spinbox(ed, from_=0, to=180, textvariable=self.b_b, width=7))
        row(6, "Sweep speed (deg/s)", ttk.Spinbox(ed, from_=5, to=360, textvariable=self.b_speed, width=7))
        row(7, "Pulse min (us)", ttk.Spinbox(ed, from_=300, to=1500, textvariable=self.b_min, width=7))
        row(8, "Pulse max (us)", ttk.Spinbox(ed, from_=1500, to=3000, textvariable=self.b_max, width=7))
        ed.columnconfigure(1, weight=1)

        bar = ttk.Frame(f)
        bar.pack(fill="x")
        ttk.Button(bar, text="Add", command=self._binding_add).pack(side="left")
        ttk.Button(bar, text="Update selected", command=self._binding_update).pack(side="left", padx=6)
        ttk.Button(bar, text="Delete", command=self._binding_delete).pack(side="left")

        test = ttk.LabelFrame(f, text="Manual test (uses port + pulse range above)", padding=8)
        test.pack(fill="x", pady=8)
        self.test_lbl = tk.Label(test, text="90", width=5)
        self.test_lbl.pack(side="right")
        self.test_scale = ttk.Scale(test, from_=0, to=180, command=self._on_test_scale)
        self.test_scale.set(90)
        self.test_scale.pack(fill="x", side="left", expand=True)
        self._refresh_tree()

    # --------------------------------------------------- servo editor logic --
    def _refresh_tree(self):
        self.tree.delete(*self.tree.get_children())
        for i, b in enumerate(self.cfg["bindings"]):
            self.tree.insert("", "end", iid=str(i), values=(
                b["name"], b["port"], b["button"], b["mode"], b["angle_a"], b["angle_b"]))
        self.servos.reset_state()

    def _read_editor(self):
        try:
            b = {"name": self.b_name.get().strip() or "Servo", "port": int(self.b_port.get()),
                 "button": self.b_btn.get(), "mode": self.b_mode.get(),
                 "angle_a": float(self.b_a.get()), "angle_b": float(self.b_b.get()),
                 "speed": float(self.b_speed.get()), "min_us": int(self.b_min.get()),
                 "max_us": int(self.b_max.get())}
        except (tk.TclError, ValueError):
            messagebox.showerror("Invalid value", "Please check the numeric fields.")
            return None
        if not 1 <= b["port"] <= 6:
            messagebox.showerror("Invalid port", "PWM port must be 1-6.")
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
        try:
            self.servos.output(int(self.b_port.get()), angle, int(self.b_min.get()), int(self.b_max.get()))
        except (tk.TclError, ValueError):
            pass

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
            self.rq = queue.Queue()
            self.ep = ep
            self.cam_run = True
            self.worker_run = True
            threading.Thread(target=self._cam_loop, args=(ep,), daemon=True).start()
            threading.Thread(target=self._robot_loop, args=(ep,), daemon=True).start()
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

    @staticmethod
    def _arm_busy(ep):
        """True while the SDK is still running an arm move.

        Sending a second arm move while one is running makes the SDK raise an error *while
        holding its internal lock* and never release it, which deadlocks everything that
        touches that lock afterwards. So we only ever send when the arm is idle.
        """
        disp = getattr(ep.robotic_arm, "_action_dispatcher", None) or getattr(ep, "action_dispatcher", None)
        try:
            if disp is not None:
                return bool(disp.has_in_progress_actions)
        except Exception:
            pass
        return None             # unknown (SDK internals changed): the caller falls back to timing

    def _arm_recenter(self, ep):
        end = time.time() + 2.0
        while self._arm_busy(ep) and time.time() < end and self.ep is ep:
            time.sleep(0.02)
        if self._arm_busy(ep):
            self.log_rate("arm", "Arm is still busy - recenter skipped.")
            return
        self._rcall("arm recenter", ep.robotic_arm.recenter)

    def _robot_loop(self, ep):
        """The only place that talks to the robot while connected (about 20 times a second)."""
        sent_nonzero = False
        last_arm = last_arm_sent = time.time()
        while self.worker_run and self.ep is ep:
            t_loop = time.time()

            # 1. one-shot jobs, in order
            try:
                while True:
                    self.rq.get_nowait()()
            except queue.Empty:
                pass

            # 2. PWM servo outputs (latest value per port)
            with self.cmd_lock:
                pwm, self.pwm_pending = self.pwm_pending, {}
            for port, duty in pwm.items():
                if port not in self.servos.freq_ready:
                    self._rcall("pwm", ep.chassis.set_pwm_freq, **{f"pwm{port}": ServoManager.PWM_FREQ})
                    self.servos.freq_ready.add(port)
                self._rcall("pwm", ep.chassis.set_pwm_value, **{f"pwm{port}": duty})

            # 3. drive: always send the newest wanted speed (and one final stop)
            with self.cmd_lock:
                x, y, z = self.drive_target
                rx, ry = self.arm_rate
            nonzero = abs(x) + abs(y) + abs(z) > 1e-6
            if nonzero or sent_nonzero:
                self._rcall("drive", ep.chassis.drive_speed, x=x, y=y, z=z, timeout=0.3)
            sent_nonzero = nonzero

            # 4. arm: small relative steps, only when the previous step has finished
            now = time.time()
            busy = self._arm_busy(ep)
            if busy is None:                          # can't ask the SDK: leave a safe gap between moves
                busy = (now - last_arm_sent) < 0.5
            if abs(rx) < 1e-6 and abs(ry) < 1e-6:
                last_arm = now
            elif not busy:
                dt = min(now - last_arm, 0.4)
                mx, my = int(round(rx * dt)), int(round(ry * dt))
                if abs(mx) >= 1 or abs(my) >= 1:
                    last_arm = last_arm_sent = now
                    self._rcall("arm", ep.robotic_arm.move, x=mx, y=my)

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
        if isinstance(w, tk.Entry):
            try:
                return str(w.cget("state")) == "normal"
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

    # ---------------------------------------------------------------- coding tab --
    def _build_coding_tab(self, nb):
        f = ttk.Frame(nb, padding=6)
        nb.add(f, text="Coding")

        # Top bar: script management + run controls
        top = ttk.Frame(f)
        top.pack(fill="x", pady=(0, 6))
        ttk.Label(top, text="Script:").pack(side="left")
        self.script_combo = ttk.Combobox(top, textvariable=self.current_script_name, width=20)
        self.script_combo.pack(side="left", padx=4)
        self.script_combo.bind("<<ComboboxSelected>>", self._load_selected_script)
        ttk.Button(top, text="New", command=self._new_script, width=6).pack(side="left", padx=2)
        ttk.Button(top, text="Save", command=self._save_script, width=6).pack(side="left", padx=2)
        ttk.Button(top, text="Delete", command=self._delete_script, width=7).pack(side="left", padx=2)
        ttk.Button(top, text="Refresh", command=self._refresh_scripts, width=7).pack(side="left", padx=2)

        ttk.Label(top, text="  Trigger btn:").pack(side="left", padx=(12, 0))
        ttk.Combobox(top, textvariable=self.auto_trigger_button, values=BINDABLE_BUTTONS,
                     width=10, state="readonly").pack(side="left", padx=4)

        self.btn_run = ttk.Button(top, text="Run", command=self._run_autonomous, width=6)
        self.btn_run.pack(side="right", padx=2)
        self.btn_stop = ttk.Button(top, text="Stop", command=self._stop_autonomous, width=6, state="disabled")
        self.btn_stop.pack(side="right", padx=2)
        self.auto_status = tk.StringVar(value="Idle")
        ttk.Label(top, textvariable=self.auto_status, font=("TkDefaultFont", 9, "bold")).pack(side="right", padx=8)

        # Notebook for Python vs Blocks
        self.code_nb = ttk.Notebook(f)
        self.code_nb.pack(fill="both", expand=True)

        # --- Python tab ---
        pyf = ttk.Frame(self.code_nb, padding=4)
        self.code_nb.add(pyf, text="Python")
        help_txt = ("Available functions (distances are in METERS):\n"
                    "  move(x=0, y=0, z=0)     # x = forward(+)/back(-) meters\n"
                    "                          # y = right(+)/left(-) meters (strafe)\n"
                    "                          # z = CCW(+)/CW(-) degrees\n"
                    "  drive(x=0, y=0, z=0, t=1)  # speed for t seconds then stop\n"
                    "  arm(x=0, y=0)           # relative arm mm (x out, y up)\n"
                    "  gripper_open(power=50) / gripper_close(power=50)\n"
                    "  wait(seconds)\n"
                    "  print(...) goes to the log\n"
                    "Use stop() or the Stop button / trigger button to halt.")
        ttk.Label(pyf, text=help_txt, justify="left", font=("Consolas", 8), foreground="#444").pack(anchor="w")
        self.code_text = tk.Text(pyf, wrap="none", font=("Consolas", 10), undo=True)
        self.code_text.pack(fill="both", expand=True, pady=4)
        self.code_text.insert("1.0", "# Example: square path (distances in meters)\n# x = forward(+)/back(-), y = right(+)/left(-), z = turn CCW(+)/CW(-) degrees\nmove(0.5)\nwait(0.2)\nmove(z=90)\nwait(0.2)\nmove(0.5)\nwait(0.2)\nmove(z=90)\n")

        # --- Blocks tab ---
        bf = ttk.Frame(self.code_nb, padding=4)
        self.code_nb.add(bf, text="Blocks")
        expl = ("Distances are in METERS.  x = forward(+) / back(-)   |   y = right(+) / left(-) strafe   |   z = turn CCW(+) / CW(-) degrees\n"
                "Example: x=0.5 goes forward half a meter, y=-0.3 strafes left, z=90 turns 90° left (counter-clockwise).")
        ttk.Label(bf, text=expl, justify="left", font=("TkDefaultFont", 8), foreground="#333", wraplength=500).pack(anchor="w", pady=(0, 4))

        # scrollable area for blocks
        self.blocks_canvas = tk.Canvas(bf, highlightthickness=0)
        scrollbar = ttk.Scrollbar(bf, orient="vertical", command=self.blocks_canvas.yview)
        self.blocks_inner = ttk.Frame(self.blocks_canvas)
        self.blocks_inner.bind("<Configure>", lambda e: self.blocks_canvas.configure(scrollregion=self.blocks_canvas.bbox("all")))
        self.blocks_canvas.create_window((0, 0), window=self.blocks_inner, anchor="nw")
        self.blocks_canvas.configure(yscrollcommand=scrollbar.set)
        self.blocks_canvas.pack(side="left", fill="both", expand=True)
        scrollbar.pack(side="right", fill="y")

        br = ttk.Frame(bf)
        br.pack(fill="x", pady=4)
        ttk.Button(br, text="Add Move", command=lambda: self._add_block("move")).pack(side="left", padx=2)
        ttk.Button(br, text="Add Wait", command=lambda: self._add_block("wait")).pack(side="left", padx=2)
        ttk.Button(br, text="Add Arm", command=lambda: self._add_block("arm")).pack(side="left", padx=2)
        ttk.Button(br, text="Add Gripper", command=lambda: self._add_block("grip")).pack(side="left", padx=2)
        ttk.Button(br, text="Clear All", command=self._clear_blocks).pack(side="left", padx=8)
        ttk.Button(br, text="Generate Python →", command=self._blocks_to_python).pack(side="right", padx=2)

        self.blocks = []          # list of dicts
        self.block_frames = []    # corresponding widget frames
        self._refresh_scripts()

    def _refresh_scripts(self):
        try:
            files = [f[:-3] for f in os.listdir(SCRIPTS_DIR) if f.endswith(".py")]
            files.sort()
            self.script_combo["values"] = files
        except Exception:
            self.script_combo["values"] = []

    def _new_script(self):
        name = tk.simpledialog.askstring("New script", "Script name (no .py):")
        if not name:
            return
        name = "".join(c for c in name if c.isalnum() or c in "_-")
        if not name:
            return
        self.current_script_name.set(name)
        self.code_text.delete("1.0", "end")
        self.code_text.insert("1.0", f"# {name}\n")
        self.blocks.clear()
        self._rebuild_block_widgets()

    def _save_script(self):
        name = self.current_script_name.get().strip()
        if not name:
            messagebox.showwarning("Save", "Give the script a name first (use New or type in the box).")
            return
        name = "".join(c for c in name if c.isalnum() or c in "_-")
        path = os.path.join(SCRIPTS_DIR, name + ".py")
        try:
            with open(path, "w", encoding="utf-8") as f:
                f.write(self.code_text.get("1.0", "end-1c"))
            self.log(f"Saved script: {name}.py")
            self._refresh_scripts()
            self.current_script_name.set(name)
        except Exception as e:
            messagebox.showerror("Save failed", str(e))

    def _load_selected_script(self, event=None):
        name = self.current_script_name.get()
        if not name:
            return
        path = os.path.join(SCRIPTS_DIR, name + ".py")
        if not os.path.exists(path):
            return
        try:
            with open(path, "r", encoding="utf-8") as f:
                code = f.read()
            self.code_text.delete("1.0", "end")
            self.code_text.insert("1.0", code)
            self.log(f"Loaded {name}.py")
        except Exception as e:
            messagebox.showerror("Load failed", str(e))

    def _delete_script(self):
        name = self.current_script_name.get().strip()
        if not name:
            return
        if not messagebox.askyesno("Delete", f"Delete script '{name}'?"):
            return
        path = os.path.join(SCRIPTS_DIR, name + ".py")
        try:
            if os.path.exists(path):
                os.remove(path)
            self.log(f"Deleted {name}.py")
            self.current_script_name.set("")
            self._refresh_scripts()
        except Exception as e:
            messagebox.showerror("Delete failed", str(e))

    # ----- interactive blocks -----
    def _add_block(self, kind):
        if kind == "move":
            b = {"type": "move", "x": tk.StringVar(value="0.5"), "y": tk.StringVar(value="0.0"), "z": tk.StringVar(value="0")}
        elif kind == "wait":
            b = {"type": "wait", "t": tk.StringVar(value="1.0")}
        elif kind == "arm":
            b = {"type": "arm", "x": tk.StringVar(value="0"), "y": tk.StringVar(value="20")}
        elif kind == "grip":
            b = {"type": "grip", "action": tk.StringVar(value="open")}
        else:
            return
        self.blocks.append(b)
        self._rebuild_block_widgets()

    def _remove_block(self, idx):
        if 0 <= idx < len(self.blocks):
            del self.blocks[idx]
            self._rebuild_block_widgets()

    def _clear_blocks(self):
        self.blocks.clear()
        self._rebuild_block_widgets()

    def _rebuild_block_widgets(self):
        for fr in self.block_frames:
            fr.destroy()
        self.block_frames.clear()
        for i, b in enumerate(self.blocks):
            fr = ttk.Frame(self.blocks_inner, padding=3, relief="groove", borderwidth=1)
            fr.pack(fill="x", pady=2, padx=2)
            self.block_frames.append(fr)
            ttk.Label(fr, text=f"{i+1}.", width=3).pack(side="left")
            if b["type"] == "move":
                ttk.Label(fr, text="Move  x(m):").pack(side="left")
                ttk.Entry(fr, textvariable=b["x"], width=6).pack(side="left", padx=2)
                ttk.Label(fr, text=" y(m):").pack(side="left")
                ttk.Entry(fr, textvariable=b["y"], width=6).pack(side="left", padx=2)
                ttk.Label(fr, text=" z(°):").pack(side="left")
                ttk.Entry(fr, textvariable=b["z"], width=6).pack(side="left", padx=2)
            elif b["type"] == "wait":
                ttk.Label(fr, text="Wait  seconds:").pack(side="left")
                ttk.Entry(fr, textvariable=b["t"], width=6).pack(side="left", padx=2)
            elif b["type"] == "arm":
                ttk.Label(fr, text="Arm  x(mm):").pack(side="left")
                ttk.Entry(fr, textvariable=b["x"], width=6).pack(side="left", padx=2)
                ttk.Label(fr, text=" y(mm):").pack(side="left")
                ttk.Entry(fr, textvariable=b["y"], width=6).pack(side="left", padx=2)
            elif b["type"] == "grip":
                ttk.Label(fr, text="Gripper:").pack(side="left")
                ttk.Combobox(fr, textvariable=b["action"], values=["open", "close"], width=8, state="readonly").pack(side="left", padx=2)
            ttk.Button(fr, text="✕", width=2, command=lambda idx=i: self._remove_block(idx)).pack(side="right")

    def _blocks_to_python(self):
        lines = ["# Generated from blocks\n# Distances in meters. x=forward(+)/back(-), y=right(+)/left(-), z=CCW(+)/CW(-) degrees"]
        for b in self.blocks:
            try:
                if b["type"] == "move":
                    x = float(b["x"].get() or 0)
                    y = float(b["y"].get() or 0)
                    z = float(b["z"].get() or 0)
                    lines.append(f"move(x={x}, y={y}, z={z})")
                elif b["type"] == "wait":
                    t = float(b["t"].get() or 1)
                    lines.append(f"wait({t})")
                elif b["type"] == "arm":
                    x = int(float(b["x"].get() or 0))
                    y = int(float(b["y"].get() or 0))
                    lines.append(f"arm(x={x}, y={y})")
                elif b["type"] == "grip":
                    act = b["action"].get()
                    if act == "open":
                        lines.append("gripper_open()")
                    else:
                        lines.append("gripper_close()")
            except Exception:
                continue
        code = "\n".join(lines) + "\n"
        self.code_text.delete("1.0", "end")
        self.code_text.insert("1.0", code)
        self.code_nb.select(0)  # switch to Python tab
        self.log("Generated Python from blocks")

    # ----- run / stop autonomous -----
    def _run_autonomous(self):
        if not self.connected or self.ep is None:
            messagebox.showwarning("Not connected", "Connect to the RoboMaster first.")
            return
        if self.auto_running:
            return
        code = self.code_text.get("1.0", "end-1c")
        if not code.strip():
            messagebox.showwarning("Empty", "No code to run.")
            return
        self.auto_stop_event.clear()
        self.auto_running = True
        self.auto_status.set("Running")
        self.btn_run.config(state="disabled")
        self.btn_stop.config(state="normal")
        self.auto_thread = threading.Thread(target=self._autonomous_worker, args=(code,), daemon=True)
        self.auto_thread.start()
        self.log("Autonomous started")

    def _stop_autonomous(self):
        if not self.auto_running:
            return
        self.auto_stop_event.set()
        self.auto_status.set("Stopping...")
        # also force a stop on the robot
        ep = self.ep
        if ep is not None:
            try:
                ep.chassis.drive_speed(x=0, y=0, z=0)
            except Exception:
                pass

    def _autonomous_worker(self, code):
        """Run user code in a restricted environment with robot helpers."""
        ep = self.ep
        stop = self.auto_stop_event

        def check_stop():
            if stop.is_set() or not self.auto_running:
                raise SystemExit("stopped")

        def move(x=0.0, y=0.0, z=0.0):
            check_stop()
            if ep is None:
                return
            # exact distance / angle
            try:
                ep.chassis.move(x=float(x), y=float(y), z=float(z), xy_speed=0.5, z_speed=45)
            except Exception as e:
                self.log(f"move error: {e}")

        def drive(x=0.0, y=0.0, z=0.0, t=1.0):
            check_stop()
            if ep is None:
                return
            try:
                ep.chassis.drive_speed(x=float(x), y=float(y), z=float(z))
                end = time.time() + float(t)
                while time.time() < end:
                    check_stop()
                    time.sleep(0.05)
                ep.chassis.drive_speed(x=0, y=0, z=0)
            except Exception as e:
                self.log(f"drive error: {e}")

        def arm(x=0, y=0):
            check_stop()
            if ep is None:
                return
            try:
                ep.robotic_arm.move(x=int(x), y=int(y))
            except Exception as e:
                self.log(f"arm error: {e}")

        def gripper_open(power=50):
            check_stop()
            if ep is None:
                return
            try:
                ep.gripper.open(power=int(power))
            except Exception:
                pass

        def gripper_close(power=50):
            check_stop()
            if ep is None:
                return
            try:
                ep.gripper.close(power=int(power))
            except Exception:
                pass

        def wait(seconds):
            end = time.time() + float(seconds)
            while time.time() < end:
                check_stop()
                time.sleep(0.05)

        def log_print(*a, **k):
            self.log(" ".join(str(x) for x in a))

        env = {
            "move": move, "drive": drive, "arm": arm,
            "gripper_open": gripper_open, "gripper_close": gripper_close,
            "wait": wait, "print": log_print,
            "stop": lambda: stop.set(),
        }
        try:
            exec(code, {"__builtins__": {}}, env)  # restricted builtins
        except SystemExit:
            self.log("Autonomous stopped by user")
        except Exception as e:
            self.log(f"Autonomous error: {e!r}")
        finally:
            # always stop the robot
            try:
                if ep is not None:
                    ep.chassis.drive_speed(x=0, y=0, z=0)
            except Exception:
                pass
            self.auto_running = False
            self.ui_q.put(("auto_done", None))

    def _on_auto_done(self):
        self.auto_status.set("Idle")
        self.btn_run.config(state="normal")
        self.btn_stop.config(state="disabled")
        self.auto_running = False

    # ------------------------------------------------------------- control --
    def _toggle_estop(self):
        self.estop = not self.estop
        if self.estop:
            self.btn_estop.config(text="E-STOP: ON", bg="#c62828")
            with self.cmd_lock:
                self.drive_target = (0.0, 0.0, 0.0)
                self.arm_rate = (0.0, 0.0)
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

        # Autonomous trigger button (toggle run/stop)
        trigger = self.auto_trigger_button.get()
        if trigger and trigger in new and live:
            if self.auto_running:
                self._stop_autonomous()
            else:
                self._run_autonomous()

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
        if "X" in new and live and not self.estop:
            ep = self.ep
            self.rq.put(lambda ep=ep: self._arm_recenter(ep))

        # gripper
        want = None
        if not self.estop:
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

        # servos on PWM ports
        for b in new:
            self.servos.press(b)
        for b in rel:
            self.servos.release(b)
        self.servos.tick(dt, pressed)

        # chassis
        vx = -deadzone(ax["LY"]) * self.cfg["max_speed"] * scale
        vy = deadzone(ax["LX"]) * self.cfg["max_speed"] * scale
        wz = deadzone(ax["RX"]) * self.cfg["max_rot"] * scale
        if self.estop or self.auto_running:
            vx = vy = wz = 0.0
        self.cmd.update(vx=vx, vy=vy, wz=wz)

        # arm: wanted speed in mm/s (the robot thread turns it into safe small steps)
        rate_x = deadzone(ax["RT"] - ax["LT"], 0.1) * self.cfg["arm_speed"] * scale
        rate_y = -deadzone(ax["RY"]) * self.cfg["arm_speed"] * scale
        if self.estop or self.auto_running:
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
                elif kind == "auto_done":
                    self._on_auto_done()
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
        sv["Mode"].set("AUTO" if self.auto_running else ("E-STOP" if self.estop else ("SLOW" if self.slow else "NORMAL")))
        sv["Uptime"].set(f"{int(time.time() - self._connect_time)} s" if self.connected and self._connect_time else "-")
        sv["Controller"].set(self.input_name)

    # ---------------------------------------------------------------- close --
    def _on_close(self):
        self.save_config()
        if self.ep is not None:
            ep = self.ep
            self.ep = None
            self.cam_run = False
            self.connected = False
            self._close_worker(ep)
        self.destroy()


if __name__ == "__main__":
    App().mainloop()
