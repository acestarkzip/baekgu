"""BAEKGU servo ID map: two buses, front (IDs 1-6) and rear (IDs 7-12).

Order per leg: shoulder (roll), thigh, shin (knee via linkage). Left = +y, front = +x,
matching simulation/yertle.urdf joint names.
"""
FRONT = {1: "lf_shoulder", 2: "lf_thigh", 3: "lf_shin", 4: "rf_shoulder", 5: "rf_thigh", 6: "rf_shin"}
REAR = {7: "lb_shoulder", 8: "lb_thigh", 9: "lb_shin", 10: "rb_shoulder", 11: "rb_thigh", 12: "rb_shin"}
BUSES = {"front": FRONT, "rear": REAR}
ALL = {**FRONT, **REAR}
