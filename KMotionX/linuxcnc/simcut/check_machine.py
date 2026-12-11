# Copyright (c) 2026 DynoMotion Incorporated.  SPDX-License-Identifier: MIT
"""make check-machine: the machine model (kmotion_machine.py) against references that are not its
own code.  numpy only; nothing of LinuxCNC is imported.

  1  each of LinuxCNC's seven kinematics modules with rotary joints (and sparm=identityfirst), at
     random poses, pins, tool lengths and both values of conventional-directions, against the
     verified formulas of tests/check_reference.py; the table of kinematics types
  2  machines described in the ini language give the machines of the modules they describe
  3  KMotionCNC's rule gives the tool direction of release 0.1.2
  4  numerics: results that must be exact are exact
  5  the sense of an axis, as fixed cases worked by hand (design 2.1)
  6  the model against a running LinuxCNC: status snapshots of the live probe, with the pins HAL had
  7  the comparisons can fail: twelve wrong models are each caught by 1, and each of 2, 3, 5, 6 is
     shown a wrong model that it must refuse

Random poses: every rotary non-zero, both signs, one case in four more than a turn away.
usage: check_machine.py [-v] [cases per module, default 400]     -v: every comparison, not only the worst
"""
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "tests"))

import check_reference as ref          # noqa: E402  (the formulas the model is compared with)
import kmotion_machine as km           # noqa: E402
from kmotion_machine import Axis, Machine, Stroke, X, Y, Z, TIP, SLIDES, UNKNOWN   # noqa: E402

ARGS = [a for a in sys.argv[1:] if a != "-v"]
VERBOSE = "-v" in sys.argv[1:]
N = int(ARGS[0]) if ARGS else 400
TOL = 1e-9          # lengths in the cases are of the order of 100: the right model stays near 1e-12
CAUGHT = 1e-3       # a wrong model is caught when a comparison is this far off
FAILS = []
RNG = None


def rnd(lo, hi, n=None):
    return RNG.uniform(lo, hi, n)


def rnd_angle():
    """5..175 degrees, either sign; one in four with whole turns added (a wrapped axis)."""
    a = rnd(5, 175) * (1 if RNG.random() < 0.5 else -1)
    if RNG.random() < 0.25:
        a += 360.0 * int(RNG.integers(-3, 4))
    return float(a)


class Rows:
    """The largest residual of every comparison of one part."""

    def __init__(self):
        self.rows = {}

    def add(self, name, err):
        err = float(np.max(np.abs(err))) if np.size(err) else 0.0
        self.rows[name] = max(self.rows.get(name, 0.0), err)

    def worst(self):
        return max(self.rows.values()) if self.rows else 0.0

    def show(self, title):
        bad = [k for k, v in self.rows.items() if not v <= TOL]
        print("  %-4s %-58s largest residual %.2e  (%d comparisons)" % ("FAIL" if bad else "ok", title, self.worst(), len(self.rows)))
        for name, err in self.rows.items():
            if VERBOSE or name in bad:
                print("         %-4s %-92s %.2e" % ("FAIL" if name in bad else "ok", name, err))
        FAILS.extend("%s: %s (%.3g)" % (title, k, self.rows[k]) for k in bad)
        return not bad


# ------------------------------------------------------------------------------- 1: the modules
def pins_trt(off):
    return lambda: {"x-rot-point": float(rnd(-80, 80)), "y-rot-point": float(rnd(-80, 80)), "z-rot-point": float(rnd(-80, 80)),
                    off: float(rnd(-40, 40)), "z-offset": float(rnd(-40, 40))}


def pins_tdr():
    return {"x-rot-point": float(rnd(-120, 120)), "y-rot-point": float(rnd(-120, 120)), "z-rot-point": float(rnd(-120, 120)),
            "z-offset": float(rnd(-40, 40))}


def pins_trsrn(piv, rax):
    def make():
        nu = [45.0, 50.0, 90.0, float(rnd(20, 89))][int(RNG.integers(0, 4))]
        return {piv: float(rnd(-80, 80)), "z-pivot": float(rnd(20, 200)), "x-offset": float(rnd(-30, 30)),
                "y-offset": float(rnd(-30, 30)), rax: float(rnd(-150, 150)), "z-rot-axis": float(rnd(-150, 150)), "nut-angle": nu}
    return make


# formulas(pins, con, angles, T, tool length, stroke values) -> the reference values:
#   d      tool direction in the work frame          d_m    the same in the machine frame
#   tip    the tip the tool really has, in the work frame, from T = slides - tool offset
#   prog   the programmed point of tip coordinates   tip_m  the tip in the machine frame
def f_xyzac(pins, con, ang, T, tl, sv):
    rp = [pins["x-rot-point"], pins["y-rot-point"], pins["z-rot-point"]]
    tip = ref.xyzac_tip_work(T, ang["A"], ang["C"], con, rp, pins["y-offset"], pins["z-offset"])
    return dict(d=ref.xyzac_tool_dir(ang["A"], ang["C"], con), tip=tip, prog=tip, tip_m=T, d_m=Z)


def f_xyzbc(pins, con, ang, T, tl, sv):
    rp = [pins["x-rot-point"], pins["y-rot-point"], pins["z-rot-point"]]
    tip = ref.xyzbc_tip_work(T, ang["B"], ang["C"], con, rp, pins["x-offset"], pins["z-offset"])
    return dict(d=ref.xyzbc_tool_dir(ang["B"], ang["C"], con), tip=tip, prog=tip, tip_m=T, d_m=Z)


def f_tdr(pins, con, ang, T, tl, sv):
    rp = [pins["x-rot-point"], pins["y-rot-point"], pins["z-rot-point"]]
    tip = ref.xyzab_tdr_tip_work(T, ang["A"], ang["B"], rp, pins["z-offset"])
    return dict(d=ref.xyzab_tdr_tool_dir(ang["A"], ang["B"]), tip=tip, prog=tip, tip_m=T, d_m=Z)


def f_5axis(pins, con, ang, T, tl, sv):
    b, c, P = ang["B"], ang["C"], pins["pivot-length"]
    tip = ref.fiveaxis_tip_work(T, b, c, P, tl, 0.0)             # the W joint has no motor
    d = ref.fiveaxis_tool_dir(b, c)
    return dict(d=d, tip=tip, prog=ref.fiveaxis_tip_work(T, b, c, P, tl, sv["W"]), tip_m=tip, d_m=d)


def f_max(pins, con, ang, T, tl, sv):
    b, c, P = ang["B"], ang["C"], pins["pivot-length"]
    dm = ref.Ry(con * b) @ Z
    D = P + tl
    return dict(d=ref.max_tool_dir(b, c, con), tip=ref.max_tip_work(T, b, c, con, P, tl, 0.0, 0.0, 0.0),   # nor have U, V, W
                prog=ref.max_tip_work(T, b, c, con, P, tl, sv["U"], sv["V"], sv["W"]), tip_m=T + D * Z - D * dm, d_m=dm)


def f_acb(pins, con, ang, T, tl, sv):
    a, b, c, nu = ang["A"], ang["B"], ang["C"], pins["nut-angle"]
    args = (pins["y-pivot"], pins["z-pivot"], pins["x-offset"], pins["y-offset"])
    tip = ref.xyzacb_tip_work(T, a, b, c, *args, pins["y-rot-axis"], pins["z-rot-axis"], nu, tl)
    n = np.array([0.0, math.sin(math.radians(nu)), math.cos(math.radians(nu))])
    return dict(d=ref.xyzacb_tool_dir(a, b, c, nu), tip=tip, prog=tip,
                tip_m=ref.xyzacb_tip_machine(T, b, c, *args, nu, tl), d_m=ref.Rz(c) @ ref.Raxis(n, b) @ Z)


def f_bca(pins, con, ang, T, tl, sv):
    a, b, c, nu = ang["A"], ang["B"], ang["C"], pins["nut-angle"]
    args = (pins["x-pivot"], pins["z-pivot"], pins["x-offset"], pins["y-offset"])
    tip = ref.xyzbca_tip_work(T, a, b, c, *args, pins["x-rot-axis"], pins["z-rot-axis"], nu, tl)
    n = np.array([math.sin(math.radians(nu)), 0.0, math.cos(math.radians(nu))])
    return dict(d=ref.xyzbca_tool_dir(a, b, c, nu), tip=tip, prog=tip,
                tip_m=ref.xyzbca_tip_machine(T, a, c, *args, nu, tl), d_m=ref.Rz(c) @ ref.Raxis(n, a) @ Z)


# module -> (rotary letters, stroke letters, pins, formulas, the kinematics types by their numbers:
# read from the modules' sources in the study; tests/kins compares them with the modules themselves)
SWITCH = {0: TIP, 1: SLIDES, 2: UNKNOWN}
FIRST = {0: SLIDES, 1: TIP, 2: UNKNOWN}
MODULES = {
    "xyzac-trt-kins": ("AC", "", pins_trt("y-offset"), f_xyzac, SWITCH, FIRST),
    "xyzbc-trt-kins": ("BC", "", pins_trt("x-offset"), f_xyzbc, SWITCH, FIRST),
    "xyzab_tdr_kins": ("AB", "", pins_tdr, f_tdr, {0: SLIDES, 1: TIP}, {0: SLIDES, 1: TIP}),
    "5axiskins": ("BC", "W", lambda: {"pivot-length": float(rnd(50, 400))}, f_5axis, SWITCH, FIRST),
    "maxkins": ("BC", "UVW", lambda: {"pivot-length": float(rnd(0.2, 300))}, f_max, {0: TIP}, {0: TIP}),
    "xyzacb_trsrn": ("ABC", "", pins_trsrn("y-pivot", "y-rot-axis"), f_acb, FIRST, FIRST),
    "xyzbca_trsrn": ("ABC", "", pins_trsrn("x-pivot", "x-rot-axis"), f_bca, FIRST, FIRST),
}


def module_rows(module, sparm="", cases=N, build=None):
    """The comparisons of part 1 for one module, as Rows.  build(pins, con, tool length): another
    machine than kmotion_machine's own (part 7 hands in wrong ones); the cases are the same."""
    global RNG
    RNG = np.random.default_rng(20261207)
    rotaries, strokes, make_pins, formulas, types, types_first = MODULES[module]
    prefix, names = km.MODULE_PINS[module]
    has_con = "conventional-directions" in names
    rows = Rows()
    for case in range(cases):
        pins = make_pins()
        con_pin = case % 2
        if has_con:
            pins["conventional-directions"] = con_pin
        con = ref.con_sign(con_pin)
        tl = float(rnd(5, 120))
        J = rnd(-200, 200, 3)
        T = J - tl * Z
        ang = {ch: rnd_angle() for ch in rotaries}
        sv = {ch: (float(rnd(-30, 30)) if case % 2 else 0.0) for ch in strokes}
        q = rnd(-150, 150, 3)
        if build is not None:
            m = build(pins, con, tl)
        else:
            # the pins by their bare names in even cases and by their HAL names in odd ones; the
            # sense through the pin or through the argument
            given = dict(pins) if case % 2 == 0 else {"%s.%s" % (prefix, k): v for k, v in pins.items()}
            if has_con and case % 4 >= 2:
                given.pop("conventional-directions", None)
                given.pop("%s.conventional-directions" % prefix, None)
                m = km.from_module(module, given, tool_length=tl, conventional_directions=bool(con_pin), sparm=sparm)
            else:
                m = km.from_module(module, given, tool_length=tl, sparm=sparm)
            rows.add("the kinematics types by their numbers", 0.0 if m.types == (types_first if "identityfirst" in sparm else types) else 1.0)
        f = formulas(pins, con, ang, T, tl, sv)
        rows.add("direction in the work frame", m.direction_work(ang) - f["d"])
        rows.add("tip in the work frame from slide coordinates", m.tip_from_slides(T, ang) - f["tip"])
        rows.add("tip in the work frame from tip coordinates%s" % (" (with %s words)" % " ".join(strokes) if strokes else ""),
                 m.tip_from_tip(f["prog"], ang, sv) - f["tip"])
        Rt, tt = m.table_frame(ang)
        rows.add("drawing transform: the tip in the work frame -> the tip in the machine frame", Rt @ f["tip"] + tt - f["tip_m"])
        M = m.work_to_machine(ang)
        rows.add("drawing transform: work point -> machine point -> work point (4x4 and its inverse)", (np.linalg.inv(M) @ (M @ np.r_[q, 1.0]))[:3] - q)
        rows.add("drawing transform: the 4x4 holds the rotation and the shift of table_frame()", np.r_[(M[:3, :3] - Rt).ravel(), M[:3, 3] - tt, M[3] - [0, 0, 0, 1]])
        rows.add("drawing transform: its rotation is a rotation (R R' = 1, det = 1)", np.r_[(Rt @ Rt.T - np.eye(3)).ravel(), np.linalg.det(Rt) - 1.0])
        rows.add("tool direction in the machine frame", m.direction_machine(ang) - f["d_m"])
        rows.add("tip in the machine frame from slide coordinates", m.tip_machine(T, ang) - f["tip_m"])
        rows.add("tip in the machine frame = the upright tool's tip + tool_shift()", T + m.tool_shift(ang) - f["tip_m"])
        rows.add("slide coordinates back from the tip (for a change of type)", m.slides_from_tip(f["tip"], ang) - T)
        rows.add("tip coordinates back from the tip", m.tipcoords_from_tip(f["tip"], ang, sv) - f["prog"])
        # the tool offset as a vector (the status's x y z) instead of a length
        o = np.array([0.0, 0.0, tl])
        rows.add("the tool offset given as a vector", m.tip_from_slides(J - o, ang, tool_offset=o) - f["tip"])
    return rows


def check_modules():
    print("1  LinuxCNC's modules against the verified formulas: %d random cases each, tolerance %.0e" % (N, TOL))
    module_rows("xyzac-trt-kins").show("xyzac-trt-kins (type 0 = tip coordinates)")
    module_rows("xyzac-trt-kins", sparm="identityfirst", cases=max(N // 4, 20)).show("xyzac-trt-kins sparm=identityfirst")
    module_rows("xyzbc-trt-kins").show("xyzbc-trt-kins")
    module_rows("xyzbc-trt-kins", sparm="identityfirst", cases=max(N // 4, 20)).show("xyzbc-trt-kins sparm=identityfirst")
    module_rows("xyzab_tdr_kins").show("xyzab_tdr_kins")
    module_rows("5axiskins").show("5axiskins (the W joint has no motor)")
    module_rows("5axiskins", sparm="identityfirst", cases=max(N // 4, 20)).show("5axiskins sparm=identityfirst")
    module_rows("maxkins").show("maxkins (nor have its U V W joints)")
    module_rows("xyzacb_trsrn").show("xyzacb_trsrn")
    module_rows("xyzbca_trsrn").show("xyzbca_trsrn")


# ------------------------------------------------------------------------------- 2, 3: described machines, KMotionCNC
class _Num(float):
    """A float that prints with every digit (what a user would type, to full precision)."""

    def __str__(self):
        return float.__repr__(self)


def trunnion(rp, o1, oz, con, order="A C", sign=True):
    """sim.xyzac-trt's table as a user of trivkins would describe it; the sense by the sign of the direction."""
    s = "-" if (con < 0 and sign) else ""
    return km.described({"ROTARY_TABLE": order, "ROTARY_A": "%sX %s %s %s" % (s, rp[0], _Num(rp[1] + o1), _Num(rp[2] + oz)),
                         "ROTARY_C": "%sZ %s %s %s" % (s, rp[0], rp[1], _Num(rp[2] + oz))})


def check_described(cases=N):
    global RNG
    RNG = np.random.default_rng(20261208)
    rows, rule, wrong = Rows(), Rows(), {"order": 0.0, "sense": 0.0, "rule": 0.0}
    for case in range(cases):
        tl = float(rnd(5, 120))
        T = rnd(-200, 200, 3) - tl * Z
        a, b, c = rnd_angle(), rnd_angle(), rnd_angle()
        rp = [_Num(v) for v in rnd(-80, 80, 3)]
        o1, oz = _Num(rnd(-40, 40)), _Num(rnd(-40, 40))
        for con in (-1.0, 1.0):
            s = "-" if con < 0 else ""
            want = ref.xyzac_tip_work(T, a, c, con, rp, o1, oz)
            m = trunnion(rp, o1, oz, con)
            rows.add("ROTARY_TABLE = A C with points, either sense (xyzac-trt-kins): tip from slide coordinates", m.tip_from_slides(T, {"A": a, "C": c}, tl) - want)
            rows.add("ROTARY_TABLE = A C (xyzac-trt-kins): direction", m.direction_work({"A": a, "C": c}) - ref.xyzac_tool_dir(a, c, con))
            wrong["order"] = max(wrong["order"], np.abs(trunnion(rp, o1, oz, con, order="C A").tip_from_slides(T, {"A": a, "C": c}, tl) - want).max())
            m = km.described({"ROTARY_TABLE": "B C", "ROTARY_B": "%sY %s %s %s" % (s, _Num(rp[0] + o1), rp[1], _Num(rp[2] + oz)),
                              "ROTARY_C": "%sZ %s %s %s" % (s, rp[0], rp[1], _Num(rp[2] + oz))})
            rows.add("ROTARY_TABLE = B C (xyzbc-trt-kins): tip from slide coordinates",
                     m.tip_from_slides(T, {"B": b, "C": c}, tl) - ref.xyzbc_tip_work(T, b, c, con, rp, o1, oz))
        wrong["sense"] = max(wrong["sense"], np.abs(trunnion(rp, o1, oz, -1.0, sign=False).tip_from_slides(T, {"A": a, "C": c}, tl)
                                                    - ref.xyzac_tip_work(T, a, c, -1.0, rp, o1, oz)).max())
        m = km.described({"ROTARY_TABLE": "B A", "ROTARY_B": "Y %s %s %s" % tuple(rp), "ROTARY_A": "X %s %s %s" % (rp[0], rp[1], _Num(rp[2] + oz))})
        rows.add("ROTARY_TABLE = B A (xyzab_tdr_kins): tip from slide coordinates", m.tip_from_slides(T, {"A": a, "B": b}, tl) - ref.xyzab_tdr_tip_work(T, a, b, rp, oz))
        rows.add("ROTARY_TABLE = B A (xyzab_tdr_kins): direction", m.direction_work({"A": a, "B": b}) - ref.xyzab_tdr_tool_dir(a, b))
        P = _Num(rnd(50, 400))
        m = km.described({"ROTARY_HEAD": "C B", "ROTARY_C": "Z 0 0 %s" % P, "ROTARY_B": "-Y 0 0 %s" % P})
        rows.add("ROTARY_HEAD = C B, ROTARY_B = -Y 0 0 pivot (5axiskins): tip from slide coordinates",
                 m.tip_from_slides(T, {"B": b, "C": c}, tl) - ref.fiveaxis_tip_work(T, b, c, P, tl, 0.0))
        rows.add("ROTARY_HEAD = C B (5axiskins): direction", m.direction_work({"B": b, "C": c}) - ref.fiveaxis_tool_dir(b, c))
        nu = float(rnd(20, 89))
        n = (_Num(0.0), _Num(math.sin(math.radians(nu))), _Num(math.cos(math.radians(nu))))
        ly, lz, dx, dy, ray, raz = (_Num(v) for v in rnd(-80, 80, 6))
        m = km.described({"ROTARY_TABLE": "A", "ROTARY_HEAD": "C B", "ROTARY_A": "X 0 %s %s" % (ray, raz),
                          "ROTARY_C": "Z %s %s %s" % (dx, _Num(dy + ly), lz), "ROTARY_B": "%s %s %s  0 %s %s" % (n + (ly, lz))})
        rows.add("ROTARY_TABLE = A, ROTARY_HEAD = C B, a slanted B by three numbers (xyzacb_trsrn): tip from slide coordinates",
                 m.tip_from_slides(T, {"A": a, "B": b, "C": c}, tl) - ref.xyzacb_tip_work(T, a, b, c, ly, lz, dx, dy, ray, raz, nu, tl))
        # one table on trivkins: the closed form  tip = p + R(u, angle)(T - p)
        p = np.array(rnd(-60, 60, 3))
        ptext = "%s %s %s" % tuple(_Num(v) for v in p)
        rows.add("ROTARY_TABLE = A, ROTARY_A = X x y z: tip = p + Rx(A)(T - p)",
                 km.described({"ROTARY_TABLE": "A", "ROTARY_A": "X " + ptext}).tip_from_slides(T, {"A": a}, tl) - (p + ref.Rx(a) @ (T - p)))
        rows.add("ROTARY_TABLE = B, ROTARY_B = Y x y z: tip = p + Ry(B)(T - p)",
                 km.described({"ROTARY_TABLE": "B", "ROTARY_B": "Y " + ptext}).tip_from_slides(T, {"B": b}, tl) - (p + ref.Ry(b) @ (T - p)))
        for text in (None, "X", "X ORIGIN"):
            rows.add("ROTARY_TABLE = A with no key, no point or the word ORIGIN: the axis passes through the work origin handed in",
                     km.described({"ROTARY_TABLE": "A", "ROTARY_A": text}, origin=p).tip_from_slides(T, {"A": a}, tl) - (p + ref.Rx(a) @ (T - p)))
        rows.add("ROTARY_TABLE = C, ROTARY_C = -Z (rotatekins' table): tip = Rz(-C) T",
                 km.described({"ROTARY_TABLE": "C", "ROTARY_C": "-Z"}).tip_from_slides(T, {"C": c}, tl) - ref.rotate_tip_work(T, c))
        m = km.described({"ROTARY_HEAD": "B", "ROTARY_B": "Y 0 0 %s" % P})
        rows.add("ROTARY_HEAD = B with a pivot length: tip = T + D z - D Ry(B) z, D = pivot + tool",
                 m.tip_from_slides(T, {"B": b}, tl) - (T + (P + tl) * Z - (P + tl) * (ref.Ry(b) @ Z)))
        # KMotionCNC's rule
        k = km.kmotioncnc()
        ang = {"A": a, "B": b, "C": c}
        released = ref.released_tool_direction(np.array([a]), np.array([b]), np.array([c]))[0]
        rule.add("direction = Rz(C) Ry(B) Rx(A) z", k.direction_work(ang) - ref.stock_tool_direction(a, b, c))
        rule.add("direction = tool_direction() of release 0.1.2 (float32: within 1e-6)", np.maximum(np.abs(k.direction_work(ang) - released) - 1e-6, 0.0))
        rule.add("tip = the previewed point; nothing turns the Stock", np.r_[k.tip_from_tip(T, ang) - T, (k.work_to_machine(ang) - np.eye(4)).ravel()])
        rule.add("the same machine as ROTARY_HEAD = C B A", km.described({"ROTARY_HEAD": "C B A"}).direction_work(ang) - k.direction_work(ang))
        wrong["rule"] = max(wrong["rule"], np.abs(km.described({"ROTARY_HEAD": "A B C"}).direction_work(ang) - released).max())
    print("2  machines described in the ini file against the modules' formulas: %d cases" % cases)
    rows.show("described machines")
    print("3  KMotionCNC's rule against release 0.1.2")
    rule.show("kmotioncnc()")
    return wrong


def check_parsing():
    """The description language itself: what it must refuse."""
    good = True
    for desc in ({"ROTARY_TABLE": "A A"}, {"ROTARY_TABLE": "A", "ROTARY_HEAD": "A"}, {"ROTARY_TABLE": "X"},
                 {"ROTARY_TABLE": "A", "ROTARY_A": "X 1 2"}, {"ROTARY_TABLE": "A", "ROTARY_A": "1 2"},
                 {"ROTARY_TABLE": "A", "ROTARY_A": "0 0 0"},
                 {"ROTARY_TABLE": "A", "ROTARY_A": "nan nan nan"}, {"ROTARY_TABLE": "A", "ROTARY_A": "X nan 0 0"},
                 {"ROTARY_TABLE": "A", "ROTARY_A": "X inf 0 0"}, {"ROTARY_TABLE": "A", "ROTARY_A": "X 1e999 0 0"},
                 {"ROTARY_HEAD": "B", "ROTARY_B": "0 -inf 0"}):
        try:
            km.described(desc)
            good = False
            FAILS.append("described(%r) is not refused" % desc)
        except ValueError:
            pass
    a = km.parse_axis("b", "0 3 4  1 2 3")
    good = good and np.array_equal(a.direction, [0.0, 0.6, 0.8]) and np.array_equal(a.point, [1.0, 2.0, 3.0]) and a.sense == 1.0 and a.letter == "B"
    a = km.parse_axis("C", "-z, 1, 2, 3")
    good = good and np.array_equal(a.direction, Z) and a.sense == -1.0
    a = km.parse_axis("A", "X 1e300 -2.5e-3 0")              # large and small, and finite: taken
    good = good and np.array_equal(a.point, [1e300, -2.5e-3, 0.0])
    print("  %-4s a letter named twice, a letter that is no rotary axis, a point of two numbers, a direction of\n"
          "       length 0 and a number that is not finite (nan, inf, 1e999) are refused; three numbers are made a\n"
          "       unit direction; commas and small letters are read"
          % ("ok" if good else "FAIL"))
    if not good:
        FAILS.append("the description language")


# ------------------------------------------------------------------------------- 4: numerics
def check_numerics():
    print("4  numerics (float64 throughout; exact where it must be exact)")
    global RNG
    RNG = np.random.default_rng(20261209)
    bad, count = [], [0]

    def row(text, good):
        count[0] += 1
        if VERBOSE or not good:
            print("         %-4s %s" % ("ok" if good else "FAIL", text))
        if not good:
            bad.append(text)
    pins = {"x-rot-point": 3.0, "y-rot-point": -4.0, "z-rot-point": 5.0, "y-offset": 20.0, "z-offset": 10.0, "x-offset": 7.0,
            "pivot-length": 250.0, "y-pivot": 30.0, "x-pivot": 30.0, "z-pivot": 150.0, "nut-angle": 50.0}
    zero = {ch: 0.0 for ch in "ABC"}
    turns = {ch: 360.0 * k for ch, k in zip("ABC", (1, -2, 3))}
    T = np.array([11.0, -22.0, 33.0])
    for name in km.MODULES:
        m = km.from_module(name, pins, tool_length=40.0)
        row("%-15s every rotary at 0: the direction (work and machine frame) is (0, 0, 1) to the bit" % name,
            np.array_equal(m.direction_work(zero), Z) and np.array_equal(m.direction_machine(zero), Z))
        row("%-15s every rotary whole turns away (360, -720, 1080): the same" % name,
            np.array_equal(m.direction_work(turns), Z) and np.array_equal(m.direction_machine(turns), Z))
        vertical = [a.letter for a in m.table + m.head if abs(a.direction[2]) == 1.0]
        if vertical:
            row("%-15s only %s turned (its axis is vertical), by 123.456: the direction is (0, 0, 1) to the bit" % (name, " ".join(vertical)),
                np.array_equal(m.direction_work({ch: (123.456 if ch in vertical else 0.0) for ch in "ABC"}), Z))
        row("%-15s every rotary at 0: the tip from slide coordinates is the point itself (1e-13)" % name,
            np.max(np.abs(m.tip_from_slides(T, zero) - T)) < 1e-13)
        inch = km.from_module(name, {k: (v if k == "nut-angle" else v / 25.4) for k, v in pins.items()}, tool_length=40.0 / 25.4)
        a = {"A": 33.0, "B": -47.0, "C": -71.0}
        row("%-15s scaled(1 / 25.4) is the machine built from the pins in inches (tips within 1e-13 inch)" % name,
            np.max(np.abs(m.scaled(1 / 25.4).tip_from_slides(T / 25.4, a) - inch.tip_from_slides(T / 25.4, a))) < 1e-13
            and np.max(np.abs(m.scaled(1 / 25.4).tip_from_slides(T / 25.4, a) - m.tip_from_slides(T, a) / 25.4)) < 1e-13)
    m = km.xyzac_trt(pins, conventional_directions=True)
    row("xyzac-trt-kins  A = 90 (conventional): the direction is (0, -1, 0) to the bit", np.array_equal(m.direction_work({"A": 90.0, "C": 0.0}), [0.0, -1.0, 0.0]))
    row("xyzac-trt-kins  A = -270: the same", np.array_equal(m.direction_work({"A": -270.0, "C": 0.0}), [0.0, -1.0, 0.0]))
    row("xyzac-trt-kins  C = 37.5 and C = 37.5 + 1000 turns: the same tip (1e-9)",
        np.max(np.abs(m.tip_from_slides([10, 20, 30], {"A": 12.0, "C": 37.5}) - m.tip_from_slides([10, 20, 30], {"A": 12.0, "C": 37.5 + 360000.0}))) < 1e-9)
    s, c = km.sincos_deg(np.array([0.0, 90.0, 180.0, 270.0, 360.0, -90.0, 720.0, -1e-20, 30.0]))
    row("sincos_deg: exact at 0, 90, 180, 270, 360, -90, 720, -1e-20; sin 30 = 0.5",
        np.array_equal(s[:8], [0, 1, 0, -1, 0, -1, 0, 0]) and np.array_equal(c[:8], [1, 0, -1, 0, 1, 0, 1, 1]) and abs(s[8] - 0.5) < 1e-15)
    m = km.from_module("xyzacb_trsrn", dict(pins, **{"y-rot-axis": -10.0, "z-rot-axis": 20.0}), tool_length=40.0)
    n = 50
    ang = {ch: rnd(-400, 400, n) for ch in "ABC"}
    P, tls = rnd(-100, 100, (n, 3)), rnd(5, 100, n)
    one = lambda fn, *more: np.array([fn(P[i], {ch: float(ang[ch][i]) for ch in "ABC"}, *[float(v[i]) for v in more]) for i in range(n)])   # noqa: E731
    row("n poses in one call = one pose per call, to the bit (tips, directions, slides back, the 4x4)",
        np.array_equal(m.tip_from_slides(P, ang, tls), one(m.tip_from_slides, tls))
        and np.array_equal(m.slides_from_tip(P, ang, tls), one(m.slides_from_tip, tls))
        and np.array_equal(m.direction_work(ang), np.array([m.direction_work({ch: float(ang[ch][i]) for ch in "ABC"}) for i in range(n)]))
        and np.array_equal(m.work_to_machine(ang), np.array([m.work_to_machine({ch: float(ang[ch][i]) for ch in "ABC"}) for i in range(n)])))
    print("  %-4s %d results that must be exact%s" % ("FAIL" if bad else "ok", count[0], ": %d are not" % len(bad) if bad else " are exact"))
    FAILS.extend("numerics: " + b for b in bad)


# ------------------------------------------------------------------------------- 5: the sense, by hand
def sense_cases(s):
    """The largest difference from the values worked by hand in design 2.1, for axes of sense s (+1: conventional)."""
    table = lambda letter: km.described({"ROTARY_TABLE": letter, "ROTARY_%s" % letter: ("" if s > 0 else "-") + "XYZ"["ABC".index(letter)]})   # noqa: E731
    head = lambda letter: km.described({"ROTARY_HEAD": letter, "ROTARY_%s" % letter: ("" if s > 0 else "-") + "XYZ"["ABC".index(letter)]})   # noqa: E731
    place = lambda m, letter, q: m.table_frame({letter: 90.0})[0] @ np.array(q, float)   # noqa: E731
    return max(
        np.abs(place(table("A"), "A", Y) - [0, 0, -1]).max(),       # an A table takes its +Y edge DOWN for A+
        np.abs(place(table("B"), "B", X) - [0, 0, 1]).max(),        # a B table takes its +X edge UP
        np.abs(place(table("C"), "C", X) - [0, -1, 0]).max(),       # a C table turns clockwise seen from above: +X goes to -Y
        np.abs(head("A").direction_machine({"A": 90.0}) - [0, -1, 0]).max(),     # an A head leans the spindle toward -Y
        np.abs(head("B").direction_machine({"B": 90.0}) - [1, 0, 0]).max(),      # a B head toward +X
        np.abs(table("A").direction_work({"A": 90.0}) - [0, -1, 0]).max())       # and seen from the work the tool then leans to -Y


def check_sense():
    err = sense_cases(+1.0)
    trt = km.xyzac_trt({}).table_frame({"A": 90.0})[0] @ Y             # LinuxCNC's trunnion with its default pin: the other way
    err = max(err, np.abs(trt - [0, 0, 1]).max())
    good = err == 0.0
    print("5  %-4s the sense of an axis: the +Y edge of a conventional A table goes down, the +X edge of a B table up, a C\n"
          "       table turns clockwise seen from above, an A head leans to -Y, a B head to +X; xyzac-trt-kins' default is reversed" % ("ok" if good else "FAIL"))
    if not good:
        FAILS.append("the sense of an axis (%.3g)" % err)


# ------------------------------------------------------------------------------- 6: a running LinuxCNC
def live_residual(name, sparm, twist=None):
    """The largest difference (machine units, mm) between what a running LinuxCNC showed and the
    model built from the pins HAL had; and how many snapshots stood under tip coordinates with a
    rotary not at zero.  twist(pins): a wrong reading of the pins (part 7)."""
    data = json.load(open(os.path.join(HERE, "tests", "data", name)))
    module = data["module"]
    letters = MODULES[module][0]
    worst, turned, count = 0.0, 0, {TIP: 0, SLIDES: 0, UNKNOWN: 0}
    for snap in data["snapshots"]:
        pins = dict(snap["pins"])
        if twist:
            twist(pins)
        m = km.from_module(module, pins, sparm=sparm)
        off = np.array(snap["tool_offset"], float)
        joints = np.array(snap["joints"], float)
        pose = np.array(snap["position"][:3], float)
        ang = {letters[0]: joints[3], letters[1]: joints[4]}
        kind = m.types.get(int(snap["kins_type"]), UNKNOWN)
        count[kind] += 1
        if kind == SLIDES:                                       # the pose is the joints
            worst = max(worst, np.abs(joints[:3] - pose).max())
        elif kind == TIP:                                        # pose less offset is the tip on the work, both ways
            worst = max(worst, np.abs(m.tip_from_slides(joints[:3] - off, ang, tool_offset=off) + off - pose).max(),
                        np.abs(m.slides_from_tip(pose - off, ang, tool_offset=off) + off - joints[:3]).max())
            turned += int(abs(joints[3]) + abs(joints[4]) > 0)
    return worst, turned, count


def check_live():
    print("6  the model against a running LinuxCNC (the live probe's status snapshots, pins as HAL had them)")
    for name, sparm in (("live-trt.json", "identityfirst"), ("live-tdr.json", "")):
        worst, turned, count = live_residual(name, sparm)
        good = worst <= 1e-9 and turned >= 5 and count[SLIDES] >= 5
        print("  %-4s %-14s %2d snapshots under slide coordinates, %2d under tip coordinates (%d with a rotary not at zero), "
              "%d under a type the model does not know: largest difference %.1e mm"
              % ("ok" if good else "FAIL", name, count[SLIDES], count[TIP], turned, count[UNKNOWN], worst))
        if not good:
            FAILS.append("%s (%.3g)" % (name, worst))


# ------------------------------------------------------------------------------- 7: the comparisons can fail
def wrong_models():
    """Twelve mistakes one could make in a chain, each a machine built by hand."""
    def ac(p, con, tl, sa=1.0, sc=1.0, swap=False, dy=True):
        xr, yr, zr, oy, oz = p["x-rot-point"], p["y-rot-point"], p["z-rot-point"], p["y-offset"], p["z-offset"]
        A = Axis("A", X, (xr, yr + (oy if dy else 0.0), zr + oz), sa * con)
        C = Axis("C", Z, (xr, yr, zr + oz), sc * con)
        return Machine("m", table=[C, A] if swap else [A, C], tool_length=tl)

    def tdr(p, con, tl):
        xr, yr, zr, oz = p["x-rot-point"], p["y-rot-point"], p["z-rot-point"], p["z-offset"]
        return Machine("m", table=[Axis("A", X, (xr, yr, zr + oz)), Axis("B", Y, (xr, yr, zr))], tool_length=tl)

    def five(p, con, tl, sb=-1.0, pivot=True, stroke=True):
        P = p["pivot-length"] if pivot else 0.0
        return Machine("m", head=[Axis("C", Z, (0, 0, P)), Axis("B", Y, (0, 0, P), sb)], strokes=[Stroke("W", Z, 1)] if stroke else [], tool_length=tl)

    def maxk(p, con, tl, u=-1, sc=1.0):
        return Machine("m", table=[Axis("C", Z, (0, 0, 0), sc)], head=[Axis("B", Y, (0, 0, p["pivot-length"]), con)],
                       strokes=[Stroke("W", Z, 1), Stroke("U", X, u), Stroke("V", Y, 0)], tool_length=tl)

    def acb(p, con, tl, swap=False, plane=False):
        ly, lz, dx, dy = p["y-pivot"], p["z-pivot"], p["x-offset"], p["y-offset"]
        s, c = math.sin(math.radians(p["nut-angle"])), math.cos(math.radians(p["nut-angle"]))
        C = Axis("C", Z, (dx, dy + ly, lz))
        B = Axis("B", (s, 0.0, c) if plane else (0.0, s, c), (0.0, ly, lz))
        return Machine("m", table=[Axis("A", X, (0.0, p["y-rot-axis"], p["z-rot-axis"]))], head=[B, C] if swap else [C, B], tool_length=tl)

    return [
        ("xyzac-trt-kins: the sense of A the other way", "xyzac-trt-kins", lambda p, con, tl: ac(p, con, tl, sa=-1.0)),
        ("xyzac-trt-kins: both senses the other way (the pin read upside down)", "xyzac-trt-kins", lambda p, con, tl: ac(p, con, tl, -1.0, -1.0)),
        ("xyzac-trt-kins: C on the bed and A on C", "xyzac-trt-kins", lambda p, con, tl: ac(p, con, tl, swap=True)),
        ("xyzac-trt-kins: the A axis without the y-offset", "xyzac-trt-kins", lambda p, con, tl: ac(p, con, tl, dy=False)),
        ("xyzab_tdr_kins: A on the bed and B on A (KMotionCNC's order)", "xyzab_tdr_kins", tdr),
        ("5axiskins: B right-handed", "5axiskins", lambda p, con, tl: five(p, con, tl, sb=1.0)),
        ("5axiskins: the pivot at the gauge point (no pivot length)", "5axiskins", lambda p, con, tl: five(p, con, tl, pivot=False)),
        ("5axiskins: the W word not counted", "5axiskins", lambda p, con, tl: five(p, con, tl, stroke=False)),
        ("maxkins: U turned with the head instead of against it", "maxkins", lambda p, con, tl: maxk(p, con, tl, u=1)),
        ("maxkins: the C table the other way", "maxkins", lambda p, con, tl: maxk(p, con, tl, sc=-1.0)),
        ("xyzacb_trsrn: B on the ram and C carrying the spindle", "xyzacb_trsrn", lambda p, con, tl: acb(p, con, tl, swap=True)),
        ("xyzacb_trsrn: the slanted axis in the X Z plane", "xyzacb_trsrn", lambda p, con, tl: acb(p, con, tl, plane=True)),
    ]


def check_mutations(wrong):
    print("7  the comparisons can fail: each wrong model must be far off (more than %g) in a comparison of part 1" % CAUGHT)
    caught = 0
    cases = min(N, 200)
    for name, module, build in wrong_models():
        rows = module_rows(module, cases=cases, build=build)
        where = max(rows.rows, key=rows.rows.get)
        hit = rows.worst() > CAUGHT
        caught += hit
        print("  %-6s %-70s %.1e in: %s" % ("caught" if hit else "MISSED", name, rows.worst(), where))
        if not hit:
            FAILS.append("not caught: " + name)
    print("  %d of 12 wrong models caught" % caught)
    twins = [
        ("part 2 refuses a trunnion described with C on the bed and A on C", wrong["order"]),
        ("part 2 refuses a reversed trunnion described without the minus signs", wrong["sense"]),
        ("part 3 refuses the head A, B, C in place of KMotionCNC's C, B, A", wrong["rule"]),
        ("part 5 refuses axes of the reversed sense", sense_cases(-1.0)),
        ("part 6 refuses xyzac-trt-kins read without sparm=identityfirst (tip and slide types swapped)", live_residual("live-trt.json", "")[0]),
        ("part 6 refuses xyzac-trt-kins with conventional-directions read as true",
         live_residual("live-trt.json", "identityfirst", lambda pins: pins.update({"xyzac-trt-kins.conventional-directions": True}))[0]),
        ("part 6 refuses xyzab_tdr_kins with its z-offset left out",
         live_residual("live-tdr.json", "", lambda pins: pins.update({"xyzab_tdr_kins.z-offset": 0.0}))[0]),
    ]
    for name, err in twins:
        hit = err > CAUGHT
        print("  %-6s %-92s %.1e" % ("caught" if hit else "MISSED", name, err))
        if not hit:
            FAILS.append("not caught: " + name)


def main():
    sys.stdout.reconfigure(line_buffering=True)
    check_modules()
    wrong = check_described()
    check_parsing()
    check_numerics()
    check_sense()
    check_live()
    check_mutations(wrong)
    if FAILS:
        print("\ncheck-machine FAILED (%d):" % len(FAILS))
        for f in FAILS:
            print("  " + f)
        return 1
    print("\ncheck-machine passed: every comparison within %.0e, every wrong model caught" % TOL)
    return 0


if __name__ == "__main__":
    sys.exit(main())
