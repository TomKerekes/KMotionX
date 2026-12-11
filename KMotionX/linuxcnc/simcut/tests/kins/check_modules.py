# Copyright (c) 2026 DynoMotion Incorporated.  SPDX-License-Identifier: MIT
"""make check-modules: the machine model (kmotion_machine.py) against LinuxCNC's own kinematics code.

build.sh compiles the modules with rotary joints UNCHANGED from a LinuxCNC source tree
(LINUXCNC_SRC, default ~/linuxcnc-master/src) against a stand-in HAL (src/fakehal.c); this file
loads each through ctypes and drives it through the entry points motion uses (src/api.c):
kinematicsForward, kinematicsInverse, kinematicsSwitch, kinematicsSetTool, the frames.  Nothing
of LinuxCNC runs, is imported or is changed.  Where there is no gcc or no source tree the check
says so and passes: it is not part of `make check` and not of the package.

Random poses: every rotary non-zero, both signs, one case in four more than a turn away; random
pins and tool lengths; conventional-directions both ways.  Compared, per module: the kinematics
types by their numbers; the pose under the identity type; the tool direction, the tip on the work
from slide and from tip coordinates, the slides back from a work point, and the transform the
Stock is drawn with, all against the module's forward and inverse under its tip type.  At the
end three wrong models, which the same comparisons must refuse.

usage: check_modules.py [cases per module, default 300]
"""
import ctypes
import os
import shutil
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "..")))
import kmotion_machine as km           # noqa: E402
from kmotion_machine import Axis, Machine, Stroke, X, Y, Z, TIP, SLIDES, UNKNOWN   # noqa: E402

N = int(sys.argv[1]) if len(sys.argv) > 1 else 300
TOL = 1e-9
CAUGHT = 1e-3
BUILD = os.path.join(HERE, "build")
POSE = "XYZABCUVW"
MAXJ = 16
FAILS = []
RNG = None


def rnd(lo, hi, n=None):
    return RNG.uniform(lo, hi, n)


def rnd_angle():
    a = rnd(5, 175) * (1 if RNG.random() < 0.5 else -1)
    if RNG.random() < 0.25:
        a += 360.0 * int(RNG.integers(-3, 4))
    return float(a)


class Real:
    """One instance of a compiled module, on a private copy of its shared object (a module keeps
    its state in statics, and sparm is read when it is loaded)."""
    count = 0

    def __init__(self, name, letters, sparm=""):
        Real.count += 1
        self.path = os.path.join(BUILD, "inst_%s_%d_%d.so" % (name, os.getpid(), Real.count))
        shutil.copyfile(os.path.join(BUILD, "lib_%s.so" % name), self.path)
        self.letters = letters
        self.lib = lib = ctypes.CDLL(self.path)
        dp = ctypes.POINTER(ctypes.c_double)
        lib.h_load.argtypes = [ctypes.c_char_p] * 3
        lib.h_settool.argtypes = [ctypes.c_double] * 3
        for f in (lib.h_forward, lib.h_inverse, lib.h_workframe, lib.h_toolframe):
            f.argtypes = [dp, dp]
        lib.fake_setp.argtypes = [ctypes.c_char_p, ctypes.c_double]
        rc = lib.h_load(b"", sparm.encode(), b"")
        if rc != 0:
            raise RuntimeError("%s: rtapi_app_main() returned %d" % (name, rc))
        self.flags = [lib.h_typeflags(k) for k in range(9)]          # -1 no such type; bit 1 identity, bit 2 the tip type
        self.identity = next((k for k, f in enumerate(self.flags) if f >= 0 and f & 1), None)
        self.tcp = next((k for k, f in enumerate(self.flags) if f >= 0 and f & 2), None)

    def setp(self, pin, v):
        if self.lib.fake_setp(pin.encode(), float(v)) != 0:
            raise KeyError("no pin %s" % pin)

    def switch(self, t):
        if t is not None:
            assert self.lib.h_switch(t) == 0

    def settool(self, tl, tx=0.0, ty=0.0):
        assert self.lib.h_settool(float(tx), float(ty), float(tl)) == 0

    def joints(self, values):
        j = np.zeros(MAXJ)
        for i, ch in enumerate(self.letters):
            j[i] = values.get(ch, 0.0)
        return j

    @staticmethod
    def _p(a):
        return a.ctypes.data_as(ctypes.POINTER(ctypes.c_double))

    def fwd(self, values):
        j, p = self.joints(values), np.zeros(9)
        assert self.lib.h_forward(self._p(j), self._p(p)) == 0
        return p

    def inv(self, pose_values, seed):
        p = np.array([pose_values.get(ch, 0.0) for ch in POSE], float)
        j = self.joints(seed)
        assert self.lib.h_inverse(self._p(p), self._p(j)) == 0
        return {ch: j[i] for i, ch in enumerate(self.letters)}

    def frame(self, which, values):
        j, m = self.joints(values), np.zeros(9)
        fn = self.lib.h_workframe if which == "work" else self.lib.h_toolframe
        return m.reshape(3, 3) if fn(self._p(j), self._p(m)) == 0 else None

    def close(self):
        try:
            os.unlink(self.path)
        except OSError:
            pass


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


# module -> (the module's joints in order, rotary letters, stroke letters, pins)
MODULES = {
    "xyzac-trt-kins": ("XYZAC", "AC", "", pins_trt("y-offset")),
    "xyzbc-trt-kins": ("XYZBC", "BC", "", pins_trt("x-offset")),
    "xyzab_tdr_kins": ("XYZAB", "AB", "", pins_tdr),
    "5axiskins": ("XYZBCW", "BC", "W", lambda: {"pivot-length": float(rnd(50, 400))}),
    "maxkins": ("XYZABCUVW", "BC", "UVW", lambda: {"pivot-length": float(rnd(0.2, 300))}),
    "xyzacb_trsrn": ("XYZABC", "ABC", "", pins_trsrn("y-pivot", "y-rot-axis")),
    "xyzbca_trsrn": ("XYZABC", "ABC", "", pins_trsrn("x-pivot", "x-rot-axis")),
}


def compare(module, sparm="", cases=N, build=None):
    """{comparison: largest residual} of the model against the compiled module.  build(pins, con,
    tool length): another machine than kmotion_machine's own (the wrong models at the end)."""
    global RNG
    RNG = np.random.default_rng(20261207)
    letters, rotaries, strokes, make_pins = MODULES[module]
    prefix, names = km.MODULE_PINS[module]
    has_con = "conventional-directions" in names
    real = Real(module, letters, sparm=sparm)
    rows = {}

    def add(name, err):
        rows[name] = max(rows.get(name, 0.0), float(np.max(np.abs(err))))
    try:
        if build is None:
            # the types by their numbers, read from the module itself: identity = slide
            # coordinates, the type it calls primary (TCP) = tip coordinates, any other = not known
            # (a module that cannot switch reports no flags: it has the one type 0, and the
            # comparisons below show what that type is)
            types = km.switch_types(module, sparm)
            want = {k: (SLIDES if f & 1 else TIP if f & 2 else UNKNOWN) for k, f in enumerate(real.flags) if f >= 0}
            add("the kinematics types by their numbers = the module's own flags", 0.0 if types == (want or {0: types.get(0)}) else 1.0)
        for case in range(cases):
            pins = make_pins()
            con_pin = case % 2
            if has_con:
                pins["conventional-directions"] = con_pin
            tl = float(rnd(5, 120))
            J = rnd(-200, 200, 3)
            T = J - tl * Z
            ang = {ch: rnd_angle() for ch in rotaries}
            sv = {ch: (float(rnd(-30, 30)) if case % 2 else 0.0) for ch in strokes}
            q = rnd(-150, 150, 3)
            o = np.array([float(rnd(-20, 20)), float(rnd(-20, 20)), tl])
            if build is not None:
                m = build(pins, 1.0 if con_pin else -1.0, tl)
            else:
                m = km.from_module(module, {"%s.%s" % (prefix, k): v for k, v in pins.items()}, tool_length=tl, sparm=sparm)
            for k, v in pins.items():
                real.setp("%s.%s" % (prefix, k), v)
            jv0 = dict(zip("XYZ", J), **ang)                      # the stroke joints at zero
            jv = dict(jv0, **sv)
            if real.identity is not None:
                real.switch(real.identity)
                real.settool(tl)
                p = real.fwd(jv)
                add("identity type: the pose is the joints (slide coordinates are the slides)",
                    np.array([p[POSE.index(ch)] - jv.get(ch, 0.0) for ch in letters]))
            real.switch(real.tcp)
            real.settool(0.0)
            p_short = real.fwd(jv0)[:3]
            real.settool(tl)
            p0 = real.fwd(jv0)
            tip = p0[:3] - tl * Z                                 # the tip on the work, by the module
            add("direction in the work frame = (the forward with tool length 0 less the forward with the tool) / length",
                m.direction_work(ang) - (p_short - tip) / tl)
            W, Tf = real.frame("work", jv0), real.frame("tool", jv0)
            Rt, _ = m.table_frame(ang)
            if W is not None and Tf is not None:
                add("direction in the work frame = 3rd column of kinematicsWorkFrame' kinematicsToolFrame", m.direction_work(ang) - (W.T @ Tf)[:, 2])
                add("tool direction in the machine frame = 3rd column of kinematicsToolFrame", m.direction_machine(ang) - Tf[:, 2])
                add("rotation of the drawing transform = kinematicsWorkFrame", Rt - W)
            add("tip from slide coordinates = the tip type's forward less the tool length", m.tip_from_slides(T, ang) - tip)
            p = real.fwd(jv)                                      # joints without a motor do not move the tip
            add("tip from tip coordinates%s = the same tip" % (" (the forward with the %s joints not zero)" % " ".join(strokes) if strokes else ""),
                m.tip_from_tip(p[:3] - tl * Z, ang, sv) - tip)
            jq = real.inv(dict(zip("XYZ", q + tl * Z), **ang), jv0)
            add("slide coordinates from a work point = the tip type's inverse less the tool length",
                m.slides_from_tip(q, ang) - (np.array([jq["X"], jq["Y"], jq["Z"]]) - tl * Z))
            # the drawing transform alone: head at zero, tables turned; the tool then stands
            # upright and the inverse gives the machine point its tip touches
            ang_t = {ch: (ang[ch] if ch in [a.letter for a in m.table] else 0.0) for ch in rotaries}
            jq = real.inv(dict(zip("XYZ", q + tl * Z), **ang_t), dict(jv0, **ang_t))
            add("drawing transform (head at zero): work point -> machine point = the tip type's inverse less the tool length",
                (m.work_to_machine(ang_t) @ np.r_[q, 1.0])[:3] - (np.array([jq["X"], jq["Y"], jq["Z"]]) - tl * Z))
            real.settool(tl, o[0], o[1])
            add("a tool offset with X and Y: tip from slide coordinates = the forward less the offset",
                m.tip_from_slides(J - o, ang, tool_offset=o) - (real.fwd(jv0)[:3] - o))
            real.settool(tl)
    finally:
        real.close()
    return rows


def rotate(cases=100):
    """rotatekins as the description ROTARY_TABLE = C, ROTARY_C = -Z."""
    global RNG
    RNG = np.random.default_rng(20261207)
    real = Real("rotatekins", "XYZABCUVW")
    m = km.described({"ROTARY_TABLE": "C", "ROTARY_C": "-Z"})
    worst = 0.0
    try:
        for _ in range(cases):
            T, c = rnd(-200, 200, 3), rnd_angle()
            worst = max(worst, np.abs(m.tip_from_slides(T, {"C": c}) - real.fwd(dict(zip("XYZ", T), C=c))[:3]).max())
    finally:
        real.close()
    return {"ROTARY_TABLE = C, ROTARY_C = -Z: tip from slide coordinates = the forward": worst}


def wrong_models():
    def ac(p, con, tl):                                           # the sense of A the other way
        xr, yr, zr, oy, oz = p["x-rot-point"], p["y-rot-point"], p["z-rot-point"], p["y-offset"], p["z-offset"]
        return Machine("m", table=[Axis("A", X, (xr, yr + oy, zr + oz), -con), Axis("C", Z, (xr, yr, zr + oz), con)], tool_length=tl)

    def tdr(p, con, tl):                                          # A on the bed and B on A
        xr, yr, zr, oz = p["x-rot-point"], p["y-rot-point"], p["z-rot-point"], p["z-offset"]
        return Machine("m", table=[Axis("A", X, (xr, yr, zr + oz)), Axis("B", Y, (xr, yr, zr))], tool_length=tl)

    def five(p, con, tl):                                         # B right-handed
        P = p["pivot-length"]
        return Machine("m", head=[Axis("C", Z, (0, 0, P)), Axis("B", Y, (0, 0, P), 1.0)], strokes=[Stroke("W", Z, 1)], tool_length=tl)
    return [("xyzac-trt-kins with the sense of A the other way", "xyzac-trt-kins", ac),
            ("xyzab_tdr_kins with A on the bed and B on A", "xyzab_tdr_kins", tdr),
            ("5axiskins with B right-handed", "5axiskins", five)]


def main():
    sys.stdout.reconfigure(line_buffering=True)
    built = subprocess.run(["bash", os.path.join(HERE, "build.sh")], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    print(built.stdout.rstrip())
    if built.returncode == 77:
        print("check-modules skipped: nothing to compare with here")
        return 0
    if built.returncode != 0:
        print("check-modules FAILED: build.sh returned %d" % built.returncode)
        return 1
    have = lambda name: os.path.exists(os.path.join(BUILD, "lib_%s.so" % name))   # noqa: E731
    print("the model against the compiled modules: %d random cases each, tolerance %.0e" % (N, TOL))
    runs = [(name, sparm) for name in MODULES for sparm in (("", "identityfirst") if name in ("xyzac-trt-kins", "xyzbc-trt-kins", "5axiskins") else ("",))]
    compared = 0
    for name, sparm in runs:
        title = name + (" sparm=" + sparm if sparm else "")
        if not have(name):
            print("  --   %-36s not built: not compared" % title)
            continue
        rows = compare(name, sparm, cases=N if not sparm else max(N // 4, 20))
        show(title, rows)
        compared += 1
    if have("rotatekins"):
        show("rotatekins, as a described table", rotate())
    print("the comparison can fail: each wrong model must be far off (more than %g)" % CAUGHT)
    for title, name, build in wrong_models():
        if not have(name):
            continue
        rows = compare(name, cases=min(N, 100), build=build)
        hit = max(rows.values()) > CAUGHT
        print("  %-6s %-48s %.1e in: %s" % ("caught" if hit else "MISSED", title, max(rows.values()), max(rows, key=rows.get)))
        if not hit:
            FAILS.append("not caught: " + title)
    for name in os.listdir(BUILD):                                # the private copies, should one be left
        if name.startswith("inst_"):
            os.unlink(os.path.join(BUILD, name))
    if FAILS:
        print("\ncheck-modules FAILED (%d):" % len(FAILS))
        for f in FAILS:
            print("  " + f)
        return 1
    print("\ncheck-modules passed: the model agrees with LinuxCNC's own code of %d module variants within %.0e" % (compared, TOL))
    return 0


def show(title, rows):
    bad = [k for k, v in rows.items() if not v <= TOL]
    print("  %-4s %-36s largest residual %.2e  (%d comparisons)" % ("FAIL" if bad else "ok", title, max(rows.values()), len(rows)))
    for k in bad:
        print("         FAIL %-100s %.2e" % (k, rows[k]))
    FAILS.extend("%s: %s (%.3g)" % (title, k, rows[k]) for k in bad)


if __name__ == "__main__":
    sys.exit(main())
