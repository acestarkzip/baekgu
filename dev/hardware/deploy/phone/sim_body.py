"""Pretend smart-servo body for the Isaac Lab phone teleop (sim_teleop.py): no Isaac import, unit-tested.

Isaac gives joint torques but no servo temperature, so the temperatures here are MADE UP: every servo sits at ROOM_C and
one knee is heated by hand. Load is |joint torque| / stall, on the joint side (not through the knee linkage).
What happens next is the robot's own code: body_state.BodyState and supervisor.Supervisor.

    h   heat the right rear knee 1 C per second; again: let it cool
    j   jam the right rear thigh; again: free it
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from body_state import ID_OF, REST, BodyState  # noqa: E402

HOT, JAM = "rb_shin", "rb_thigh"
ROOM_C, TOP_C, RATE = 35.0, 62.0, 1.0      # C, C, C per second
STALL = 2.94                               # N.m, C018 at 12 V (datasheet)
RESET_S = 3.0


class SimBody:
    def __init__(self, joint_names):
        self.names = list(joint_names)
        self.state = BodyState(self.names)
        self.temp, self.heating, self.jam = ROOM_C, False, False
        self.hold = None                   # joint targets to use instead of the policy's (sitting)
        self.stop_t = None
        self.said = "GOOD"

    def key(self, k):
        """One typed line; returns the text to print, or None."""
        k = k.strip().lower()
        if k == "h":
            self.heating = not self.heating
            return f"[h] 오른쪽 뒤 무릎 {'가열 시작' if self.heating else '가열 끝, 식는 중'} ({self.temp:.0f}°C)"
        if k == "j":
            self.jam = not self.jam
            return "[j] 오른쪽 뒤 허벅지를 굳혔어요. 조이스틱을 밀어 보세요." if self.jam else "[j] 허벅지를 풀었어요."
        return None

    def update(self, now, dt, q, target, torque):
        """Before Supervisor.step(). All lists in joint_names order. Returns body_state.Care."""
        self.temp = min(TOP_C, self.temp + RATE * dt) if self.heating else max(ROOM_C, self.temp - RATE * dt)
        told = {ID_OF[n]: dict(temp=self.temp if n == HOT else ROOM_C, volt=12.0, load_pct=100.0 * abs(t) / STALL)
                for n, t in zip(self.names, torque)}
        return self.state.update(told, now, q=q, target=target)

    def after(self, now, sup, stopped):
        """After Supervisor.step(). Returns True when the simulation should be reset.
        A robot that sat down stays down after STOP. One that rested because of heat gets up once it has cooled."""
        if sup.sit_target is not None:
            self.hold = list(sup.sit_target)
        if not stopped:
            self.stop_t = None
            return False
        if self.stop_t is None:
            self.stop_t = now
        self.heating = False               # torque is off on the real robot, so nothing heats
        hot = self.state.care.level == REST and self.state.jammed is None
        return now - self.stop_t >= RESET_S and not hot

    def restart(self):
        self.state.clear_jam()
        self.jam, self.hold, self.stop_t = False, None, None

    def news(self):
        """One line when the care level changed, else None."""
        c = self.state.care
        if c.level == self.said:
            return None
        self.said = c.level
        return f"몸 상태 {c.level}: {c.note}"

    def snapshot(self):
        return dict(self.state.snapshot(), sim=True)
