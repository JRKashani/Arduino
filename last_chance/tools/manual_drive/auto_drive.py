"""Interactive loop for the auto_drive firmware: stages run on the robot, keys override."""
import time

from recorder import Recorder, show
from teleop import ARROWS, DriveState

SPEED_TRIM_STEP = 10
SPEED_TRIM_LIMIT = 40
NUDGE_STEER = 20      # positive = left
NUDGE_HOLD_S = 0.5    # longer than the keyboard's repeat delay, so holding a key stays on
STAGE_KEYS = "12345"
# Stage text lines worth showing live; serial.log keeps them all.
NOTABLE = ("STAGE ", "SAFETY STOP", "Front clear", "RECOVERY", "ENTRY ", "FUNNEL2 left",
           "FUNNEL2 corner", "FUNNEL2 funnel", "WALL3 wall", "WALL3 armed", "WALL3 sustained",
           "WADI4 first", "WADI4 no slope", "WADI4 flat", "WADI4 crossing", "LIGHT5 at", "LIGHT5 timed",
           "LIGHT5 turned")

HELP = """\
Stopped (manual):
  1 2 3       start that stage from here (1 continues to 2, and 2 to 3)
  W A S D     drive by hand, as in the manual logger
Stage running:
  Space       STOP the stage. Press its number to restart from where the robot is
  W / S       stage speed +10 / -10 (stays until you change it)
  A / D       hold to steer left / right; let go and the stage takes back over
  C           clear the speed change
Any time:
  M mark   N new run   H help   Q quit
Timed turns ignore W/A/S/D. Space still stops them."""


class AutoRecorder(Recorder):
    def __init__(self, link, session, fields, read_keys, out=print, clock=time.monotonic):
        super().__init__(link, session, fields, read_keys, out, clock)
        self.stage, self.trim_speed, self.nudge = 0, 0, 0
        self.nudge_until = 0.0

    # --- keys -------------------------------------------------------------
    def handle_key(self, key):
        key = ARROWS.get(key, key.lower() if len(key) == 1 else key)
        if key == " ":
            self.stop()
        elif key in tuple(STAGE_KEYS):
            self.start_stage(int(key))
        elif self.stage and key in ("w", "s", "a", "d", "c"):
            self.override(key)
        elif key == "g" or (len(key) == 1 and key.isdigit()):
            pass    # the stage safety stop has no off switch; 0, 4, 5 are not stages here
        elif key in ("h", "?"):
            self.message(HELP)
        else:
            super().handle_key(key)

    def start_stage(self, stage):
        if self.stage:
            self.message("Stage running. Press Space first.")
            return
        self.state = DriveState()
        self.link.send(f"START,{stage}")
        self.session.event("start_stage", run=self.run, stage=stage)

    def override(self, key):
        if key == "c":
            self.trim_speed = 0
        elif key in "ws":
            step = SPEED_TRIM_STEP if key == "w" else -SPEED_TRIM_STEP
            self.trim_speed = max(-SPEED_TRIM_LIMIT, min(SPEED_TRIM_LIMIT, self.trim_speed + step))
        else:
            self.nudge = NUDGE_STEER if key == "a" else -NUDGE_STEER
            self.nudge_until = self.clock() + NUDGE_HOLD_S
        self.session.event("override", key=key, trim_speed=self.trim_speed, nudge=self.nudge)
        self.beat()

    # --- serial -----------------------------------------------------------
    def handle_line(self, line):
        super().handle_line(line)
        if line.startswith("EVT,") and ",STAGE_" in line:
            self.on_stage(int(line.rsplit("_", 1)[1]))
        elif line.startswith(NOTABLE):
            self.session.event("stage_log", line=line)
            self.message("robot: " + line)

    def on_stage(self, stage):
        self.stage = self.segment = stage
        if not stage:
            self.state = DriveState()
            self.trim_speed = self.nudge = 0

    def on_reset(self):
        super().on_reset()
        self.on_stage(0)

    # --- timing -----------------------------------------------------------
    def steer_trim(self):
        if self.clock() >= self.nudge_until:
            self.nudge = 0
        return self.nudge

    def beat(self):
        if not self.stage:
            super().beat()
            return
        self.link.send(f"TRIM,{self.trim_speed},{self.steer_trim()}")
        self.next_beat = self.clock() + 0.15

    def status(self):
        mode = f"STAGE {self.stage}" if self.stage else "STOPPED"
        text = f"run {self.run} {mode} | trim {self.trim_speed:+d} {self.nudge:+d}"
        s = self.last
        if s:
            text += (f" | spd {s['speed']:4d} str {s['steer']:4d}{' TIMED' if s['timed'] else ''}"
                     f" | L {show(s['l_cm'], s['l_ok'])} R {show(s['r_cm'], s['r_ok'])}"
                     f" F {show(s['f_cm'], s['f_ok'])} D {show(s['d_cm'], s['d_ok'])}")
        return text
