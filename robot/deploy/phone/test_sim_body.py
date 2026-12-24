"""Offline tests of sim_body.py with the real supervisor. Run: python3 test_sim_body.py"""
from sim_body import HOT, JAM, ROOM_C, SimBody
from supervisor import CROUCH, RUN, SIT, STOP, Supervisor

# Isaac's order: by joint type, not by leg
NAMES = [f"{leg}_{part}" for part in ("shoulder", "thigh", "shin") for leg in ("lf", "rf", "lb", "rb")]
STANCE = [{"shoulder": 0.0, "thigh": 0.35, "shin": -0.52}[n.split("_")[1]] for n in NAMES]
DT = 0.02


class Loop:
    """sim_teleop's loop without Isaac: joints follow their targets at once, the jammed one stays and pushes."""
    def __init__(self):
        self.body, self.sup = SimBody(NAMES), Supervisor([], joint_names=NAMES)
        self.t, self.q, self.resets, self.state = 0.0, list(STANCE), 0, None

    def run(self, seconds, until=None):
        for k in range(round(seconds / DT)):
            self.t += DT
            tgt = list(self.body.hold or STANCE)
            jam = NAMES.index(JAM)
            if self.body.jam:
                tgt[jam] += 0.0 if self.body.hold else 0.2
            tau = [0.3] * 12
            stuck = self.q[jam]
            self.q = list(tgt)
            if self.body.jam:
                self.q[jam], tau[jam] = stuck, 2.0
            care = self.body.update(self.t, DT, self.q, tgt, tau)
            self.state, self.use, self.why = self.sup.step(
                now=self.t, sensor_time=self.t, roll=0.0, pitch=0.0, telemetry={}, q=self.q, target=tgt,
                phone_cmd=(0.3, 0.0, 0.0), phone_time=self.t, slow=care.slow, rest=care.rest)
            if self.body.after(self.t, self.sup, self.state == STOP):
                self.body.restart()
                self.sup.reset()
                self.resets += 1
            if until and self.state == until:
                return True
        return until is None


def test_heat_slows_sits_cools_and_gets_up():
    s = Loop()
    s.run(3)
    assert s.state == RUN and abs(s.use[0] - 0.3) < 1e-9
    s.body.key("h\n")
    s.run(16)                                              # about 51 C
    assert s.state == RUN and 0.15 < s.use[0] < 0.25, s.use
    assert s.run(10, SIT) and s.run(5, STOP) and "무릎" in s.why
    down = [CROUCH["knee" if n.endswith("shin") else n.split("_")[1]] for n in NAMES]
    assert max(abs(a - b) for a, b in zip(s.body.hold, down)) < 1e-6
    s.run(5)
    assert s.state == STOP and s.resets == 0               # still too hot: longer than the 3 s of other stops
    assert s.run(15, RUN) and s.resets == 1 and s.body.temp < 42.5 and s.body.hold is None
    s.run(10)
    assert s.body.temp == ROOM_C and s.resets == 1 and s.body.snapshot()["hottest"] in NAMES


def test_jam_is_noticed_named_and_freed_by_the_reset():
    s = Loop()
    s.run(3)
    s.body.key("j")
    assert s.run(1, SIT) and "허벅지" in s.why and s.body.state.jammed == JAM
    assert s.run(5, STOP) and s.run(5, RUN)
    assert s.resets == 1 and not s.body.jam
    s.run(5)
    assert s.state == RUN and s.resets == 1


def test_keys_and_screen():
    b = SimBody(NAMES)
    assert b.key("x") is None and "가열 시작" in b.key("H\n") and "식는" in b.key("h")
    assert b.snapshot()["sim"] is True and HOT in NAMES


if __name__ == "__main__":
    for name, f in list(globals().items()):
        if name.startswith("test_"):
            f()
            print("OK", name)
