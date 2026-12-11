#!/usr/bin/env python3
# Copyright (c) 2026 DynoMotion Incorporated.  SPDX-License-Identifier: MIT
"""make check-domes: the dome demos of the head machines (demos/dome-holes-*.ngc) cut the part they say.

The programs are read as text here (a small reader of the words they use), not taken from
make_demos.py.  Their joints come from LinuxCNC's own kinematics modules, compiled unchanged into
tests/kins/build by make check-modules (5axiskins for sim.bridgemill, maxkins for sim.max5's
max5kins.ini; max5triv.ini is trivkins, whose joints are the words; xyzacb_trsrn and xyzbca_trsrn
for the nutating heads).  From the joints to the tool tip goes a chain written here from the
machines as LinuxCNC's sources describe them (5axiskins.c note 10 and its tool frame Rz(C) Ry(-B);
maxkins.c's tool frame Ry(con B) and work frame Rz(-C); the nutating samples' vismach models: C
about the vertical through the pivot, the nutating axis (0, sin nu, cos nu) resp. (sin nu, 0, cos nu)
through it, the table turning the work by minus its angle), not kmotion_machine.py.  The part is
the reference (design section 7): a sphere of radius 40 about (0, 0, -40) in the work frame,
finished to 40 degrees from its top with the tool normal to it, and eight holes 4 deep along the
normals 30 degrees from the top at 337.5, 292.5, .. 22.5 degrees round.

  1  every feed vertex: the tip on the sphere and the tool along its normal, or the tip at the
     bottom of a hole and the tool along its axis (1e-6 mm, 1e-7)
  2  the three programs of the B C heads cut the same part: their feed tips and directions in the
     work frame agree; so do the two of the nutating heads (another path: C turns less than a turn)
  3  the joints inside the ini files' joint limits and the [AXIS] box along every move, rapids too,
     and B inside the head's travel; how fast the joints go and how long a program takes, estimated
  4  the rapids keep clear of the dome, except along a hole's axis
  5  tests/data/head-records.npz: LinuxCNC master's own preview parse of each program (record_demos.py
     --heads, only while no LinuxCNC runs) read it to the end without an error, and its record has
     every feed end of the text
Every comparison has a twin that must fail: a wrong pivot length, B the other way round, the W
words left out, the limits or speeds just short of what is used, the clearance too large, the words
of B (of the nutating axis) with the other sign.
"""
import ctypes
import os
import re
import shutil
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SIMCUT = os.path.dirname(HERE)
DEMOS = os.path.join(SIMCUT, "demos")
BUILD = os.path.join(HERE, "kins", "build")
RECORDS = os.path.join(HERE, "data", "head-records.npz")
CONFIGS = os.path.expanduser("~/linuxcnc/configs")
SAMPLES = os.path.expanduser("~/linuxcnc-master/configs/sim/axis/vismach/5axis")

R, CENTRE, CAP, HOLE_AT, DEEP = 40.0, np.array([0.0, 0.0, -40.0]), 40.0, 30.0, 4.0
HOLES = [337.5 - 45.0 * j for j in range(8)]
TIP_TOL, DIR_TOL = 1e-6, 1e-7

# what LinuxCNC has in these configurations, and where it was read:
#   sim.bridgemill: 5axisgui.py sets 5axiskins.pivot-length to its pivot_len = 250 (a running sim showed
#   250, build2c/HEAD-PROBE.md); KINEMATICS = 5axiskins coordinates=xyzbcwy.
#   sim.max5: max5kins.hal sets maxkins.pivot-length to [MAX] B_PIVOT_LENGTH = 0 (max5_base.inc) and leaves
#   conventional-directions at its default, false.
PROGRAMS = {
    "dome-holes-5axis.ngc": dict(folder="sim.bridgemill", ini="5axis.ini", module="5axiskins", coordinates="xyzbcwy",
                                 joints="XYZBCWY", tip=True, machine="bridge", pins={"5axiskins.pivot-length": 250.0},
                                 pivot=250.0),
    "dome-holes-maxkins.ngc": dict(folder="sim.max5", ini="max5kins.ini", module="maxkins", coordinates="",
                                   joints="XYZABC", tip=True, machine="max",
                                   pins={"maxkins.pivot-length": 0.0, "maxkins.conventional-directions": 0.0}, pivot=0.0),
    "dome-holes-max5triv.ngc": dict(folder="sim.max5", ini="max5triv.ini", module=None, coordinates="",
                                    joints="XYZABC", tip=False, machine="max", pins={}, pivot=0.0),
    # sim.xyzacb-trsrn, sim.xyzbca-trsrn: the pyvcp panels' initval (xyzacb-trsrn.xml, pyvcp_embed_tab_tcp.xml);
    # pivot = z-pivot, at = (x-pivot, y-pivot) of the nutating axis from the nose, the table's axis through axis
    "dome-holes-xyzacb.ngc": dict(folder="sim.xyzacb-trsrn", ini="xyzacb-trsrn.ini", module="xyzacb_trsrn", coordinates="",
                                  joints="XYZABC", tip=True, machine="nut", tilt="B", table="A", nu=55.0, at=(0.0, 50.0),
                                  offsets=(0.0, 0.0), axis=(0.0, -1000.0, -2000.0), pivot=120.0, tool=50.0,
                                  pins={"xyzacb_trsrn_kins.nut-angle": 55.0, "xyzacb_trsrn_kins.y-pivot": 50.0,
                                        "xyzacb_trsrn_kins.z-pivot": 120.0, "xyzacb_trsrn_kins.x-offset": 0.0,
                                        "xyzacb_trsrn_kins.y-offset": 0.0, "xyzacb_trsrn_kins.y-rot-axis": -1000.0,
                                        "xyzacb_trsrn_kins.z-rot-axis": -2000.0}),
    "dome-holes-xyzbca.ngc": dict(folder="sim.xyzbca-trsrn", ini="xyzbca-trsrn.ini", module="xyzbca_trsrn", coordinates="",
                                  joints="XYZABC", tip=True, machine="nut", tilt="A", table="B", nu=55.0, at=(50.0, 0.0),
                                  offsets=(0.0, 0.0), axis=(1000.0, 0.0, -2000.0), pivot=120.0, tool=50.0,
                                  pins={"xyzbca_trsrn_kins.nut-angle": 55.0, "xyzbca_trsrn_kins.x-pivot": 50.0,
                                        "xyzbca_trsrn_kins.z-pivot": 120.0, "xyzbca_trsrn_kins.x-offset": 0.0,
                                        "xyzbca_trsrn_kins.y-offset": 0.0, "xyzbca_trsrn_kins.x-rot-axis": 1000.0,
                                        "xyzbca_trsrn_kins.z-rot-axis": -2000.0}),
}
NUT = "table-rotary_spindle-rotary-nutating/"
SAMPLE_OF = {"sim.bridgemill": "bridgemill", "sim.max5": "max5", "sim.xyzacb-trsrn": NUT + "xyzacb-trsrn_twp",
             "sim.xyzbca-trsrn": NUT + "xyzbca-trsrn_twp"}
TOOL_FALLBACK = {10: 10.0}       # tool 10's length, where the configuration's tool table is not here
WORLD = "XYZABCUVW"

FAILS = []


def report(what, good, detail=""):
    print("%-4s %s%s" % ("ok" if good else "FAIL", what, (": " + detail) if detail else ""))
    if not good:
        FAILS.append(what)


def twin(what, good_when_wrong, detail=""):
    """A twin must fail: good_when_wrong is the comparison's verdict on the wrong input."""
    report("twin: %s is caught" % what, not good_when_wrong, detail)


# ------------------------------------------------------------------------------- the configurations
def config_path(folder, name):
    for base in (os.path.join(CONFIGS, folder), os.path.join(SAMPLES, SAMPLE_OF[folder])):
        path = os.path.join(base, name)
        if os.path.exists(path):
            return path
    return None


def read_ini(path):
    """{section: {key: first value}}, with #INCLUDE files read in place."""
    out, section = {}, None

    def lines(p):
        for line in open(p):
            if line.strip().upper().startswith("#INCLUDE"):
                yield from lines(os.path.join(os.path.dirname(p), line.split(None, 1)[1].strip()))
            else:
                yield line
    for line in lines(path):
        line = line.split("#")[0].strip()
        m = re.match(r"\[(\w+)\]", line)
        if m:
            section = out.setdefault(m.group(1), {})
        elif "=" in line and section is not None:
            k, v = (t.strip() for t in line.split("=", 1))
            section.setdefault(k, v)
    return out


def tool_length(folder, ini, number, fallback=None):
    tbl = config_path(folder, ini["EMCIO"]["TOOL_TABLE"])
    if tbl:
        for line in open(tbl):
            v = {w[0].upper(): w[1:] for w in line.split(";")[0].split() if len(w) > 1}
            if v.get("T") == str(number):
                return float(v.get("Z", 0.0)), tbl
    return fallback or TOOL_FALLBACK[number], "not in %s: tool %d as the program's header says" % (tbl, number)


# ------------------------------------------------------------------------------- the programs' text
def read_program(path):
    """[(how, {letter: value}, line number, feed)] of every move once every letter has been worded,
    G54 and the tool number of G43."""
    words, g54, tool, motion, feed, moves = {}, {}, None, None, 0.0, []
    for number, raw in enumerate(open(path), 1):
        line = re.sub(r"\(.*?\)", "", raw.split(";")[0]).upper()
        tokens = [(l, float(v)) for l, v in re.findall(r"([A-Z])\s*([-+]?[0-9]*\.?[0-9]+)", line)]
        codes = [v for l, v in tokens if l == "G"]
        if 91 in codes or 20 in codes:
            raise ValueError("%s line %d: the reader takes G90 and millimetres only" % (path, number))
        if 10 in codes:
            g54 = {l: v for l, v in tokens if l in WORLD}
            continue
        if 43 in codes:
            tool = int(dict(tokens)["H"])
        for code in codes:
            if code in (0, 1):
                motion = int(code)
        moved = {l: v for l, v in tokens if l in WORLD}
        feed = dict(tokens).get("F", feed)
        if moved:
            words.update(moved)
            moves.append(("feed" if motion == 1 else "rapid", dict(words), number, feed))
    return moves, g54, tool


# ------------------------------------------------------------------------------- LinuxCNC's modules
class Module:
    """A kinematics module compiled by tests/kins/build.sh, on a private copy of its shared object."""
    count = 0

    def __init__(self, name, coordinates, joints, pins, tool):
        Module.count += 1
        self.path = os.path.join(BUILD, "dome_%s_%d_%d.so" % (name, os.getpid(), Module.count))
        shutil.copyfile(os.path.join(BUILD, "lib_%s.so" % name), self.path)
        self.joints_of = joints
        lib = self.lib = ctypes.CDLL(self.path)
        dp = ctypes.POINTER(ctypes.c_double)
        lib.h_load.argtypes = [ctypes.c_char_p] * 3
        lib.h_settool.argtypes = [ctypes.c_double] * 3
        lib.fake_setp.argtypes = [ctypes.c_char_p, ctypes.c_double]
        for f in (lib.h_forward, lib.h_inverse, lib.h_machineframe):
            f.argtypes = [dp, dp]
        if lib.h_load(coordinates.encode(), b"", b"") != 0:
            raise RuntimeError("%s did not load" % name)
        flags = [lib.h_typeflags(k) for k in range(9)]
        tcp = next((k for k, f in enumerate(flags) if f >= 0 and f & 2), None)
        if tcp is not None:
            assert lib.h_switch(tcp) == 0
        for pin, v in pins.items():
            assert lib.fake_setp(pin.encode(), float(v)) == 0, pin
        assert lib.h_settool(0.0, 0.0, float(tool)) == 0       # motion hands the tool offset to the module

    @staticmethod
    def _p(a):
        return a.ctypes.data_as(ctypes.POINTER(ctypes.c_double))

    def inverse(self, pose):
        """{joint number: value} for a pose {letter: value}."""
        p, j = np.array([pose.get(c, 0.0) for c in WORLD]), np.zeros(16)
        assert self.lib.h_inverse(self._p(p), self._p(j)) == 0
        return j[:len(self.joints_of)].copy()

    def machine_frame(self, joints):
        """The pose the [AXIS] box is read at (command.c box_ok), or None where the module has no machine frame."""
        j, p = np.zeros(16), np.zeros(9)
        j[:len(joints)] = joints
        return p if self.lib.h_machineframe(self._p(j), self._p(p)) == 0 else None

    def close(self):
        try:
            os.unlink(self.path)
        except OSError:
            pass


# ------------------------------------------------------------------------------- joints -> tip (written here)
def ry(deg):
    s, c = np.sin(np.radians(deg)), np.cos(np.radians(deg))
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def rz(deg):
    s, c = np.sin(np.radians(deg)), np.cos(np.radians(deg))
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


ZU = np.array([0.0, 0.0, 1.0])


def chain(machine, slides, b, c, pivot, tool, b_sign=-1.0):
    """The tool tip and the tool's direction (tip -> spindle) in the work frame, less G54, from the
    slides (the gauge point with the head at zero) and B, C.  The head's pivot stands pivot above
    the gauge point; the tip is pivot + tool from the pivot down the tool.
      bridge: no table; the head's tool frame is Rz(C) Ry(-B) (5axiskins.c, B left-handed)
      max:    the head's tool frame Ry(con B), con = -1 (maxkins.c, conventional-directions false);
              the table C turns the work about machine X0 Y0: a work point q stands at Rz(-C) q"""
    if machine == "bridge":
        d = rz(c) @ ry(b_sign * b) @ ZU
        return slides + pivot * ZU - (pivot + tool) * d, d
    d = ry(b_sign * b) @ ZU
    tip = slides + pivot * ZU - (pivot + tool) * d
    return rz(c) @ tip, rz(c) @ d


def turn(u, deg):
    """Right-handed turn by deg about the unit vector u (Rodrigues)."""
    u = np.asarray(u, dtype=float)
    s, c = np.sin(np.radians(deg)), np.cos(np.radians(deg))
    k = np.array([[0.0, -u[2], u[1]], [u[2], 0.0, -u[0]], [-u[1], u[0], 0.0]])
    return np.eye(3) + s * k + (1.0 - c) * (k @ k)


def nut_chain(spec, joints, tool, tilt_sign=1.0, pivot=None):
    """A nutating head (the samples' vismach models): the slides put the nose (gauge point) at X Y Z
    with the head at zero; C turns the head about the vertical through the nose + (x-offset + x-pivot,
    y-offset + y-pivot); under it the nutating axis turns the spindle about (0, sin nu, cos nu)
    (xyzacb) or (sin nu, 0, cos nu) (xyzbca) through the nose + (x-pivot, y-pivot, z-pivot); the table
    turns the work by minus its angle about X (A) or Y (B) through its axis point, so a point of the
    machine is at R(+angle) (p - axis) + axis in the work.  Returns the tip and the direction tip ->
    spindle in the work frame."""
    j = dict(zip(spec["joints"], joints))
    sn, cn = np.sin(np.radians(spec["nu"])), np.cos(np.radians(spec["nu"]))
    n = np.array([0.0, sn, cn]) if spec["tilt"] == "B" else np.array([sn, 0.0, cn])
    lx, ly = spec["at"]
    dx, dy = spec["offsets"]
    lz = spec["pivot"] if pivot is None else pivot
    q_n, q_c = np.array([lx, ly, lz]), np.array([dx + lx, dy + ly, 0.0])
    rn, rc = turn(n, tilt_sign * j[spec["tilt"]]), turn(ZU, j["C"])
    h = q_n + rn @ (-tool * ZU - q_n)
    h = q_c + rc @ (h - q_c)
    tip, d = np.array([j["X"], j["Y"], j["Z"]]) + h, rc @ rn @ ZU
    rt = turn(np.array([1.0, 0.0, 0.0]) if spec["table"] == "A" else np.array([0.0, 1.0, 0.0]), j[spec["table"]])
    axis = np.asarray(spec["axis"], dtype=float)
    return rt @ (tip - axis) + axis, rt @ d


# ------------------------------------------------------------------------------- one program
class Program:
    def __init__(self, name, spec):
        self.name, self.spec = name, spec
        self.path = os.path.join(DEMOS, name)
        self.ini_path = config_path(spec["folder"], spec["ini"])
        self.ini = read_ini(self.ini_path)
        self.moves, self.g54, self.tool = read_program(self.path)
        self.tl, self.tl_from = tool_length(spec["folder"], self.ini, self.tool, spec.get("tool"))
        self.module = Module(spec["module"], spec["coordinates"], spec["joints"], spec["pins"], self.tl) if spec["module"] else None

    def pose(self, words, w=True):
        """The pose motion is given: the words, G54 and the tool offset (G43) added."""
        p = {l: words.get(l, 0.0) + self.g54.get(l, 0.0) for l in WORLD}
        p["Z"] += self.tl
        if not w:
            p["W"] = 0.0
        return p

    def joints(self, words, w=True):
        p = self.pose(words, w)
        if self.module:
            return self.module.inverse(p)
        return np.array([p[l] for l in self.spec["joints"]])       # trivkins

    def tip(self, words, pivot=None, b_sign=-1.0, w=True):
        j = self.joints(words, w)
        letters = self.spec["joints"]
        if self.spec["machine"] == "nut":                         # b_sign -1 is the module's way here (as for the others)
            t, d = nut_chain(self.spec, j, self.tl, -b_sign, pivot)
            return t - np.array([self.g54.get(l, 0.0) for l in "XYZ"]), d
        slides = j[:3]
        b, c = j[letters.index("B")], j[letters.index("C")]
        t, d = chain(self.spec["machine"], slides, b, c, self.spec["pivot"] if pivot is None else pivot, self.tl, b_sign)
        return t - np.array([self.g54.get(l, 0.0) for l in "XYZ"]), d

    def feeds(self, **kw):
        """[((tip, direction), line, in the air)] of every feed move's end."""
        out, last = [], None
        for how, words, line, _ in self.moves:
            here = self.tip(words, **kw)
            if how == "feed":
                out.append((here, line, last is not None and min(np.linalg.norm(here[0] - CENTRE), np.linalg.norm(last - CENTRE)) > R + 1.0))
            last = here[0]
        return out

    def close(self):
        if self.module:
            self.module.close()


def classify(feeds):
    """(largest tip miss, largest direction miss, vertices in neither class, holes drilled, phi range).
    A feed whose tip ends more than 1 mm outside the sphere, from a point as far out, cuts nothing
    (the way over the top at the end and the turn upright there are feeds for their slow rates): it
    is left out."""
    tip_miss = dir_miss = 0.0
    lost, drilled, phis = [], [], []
    axes = [np.array([np.sin(np.radians(HOLE_AT)) * np.cos(np.radians(t)), np.sin(np.radians(HOLE_AT)) * np.sin(np.radians(t)),
                      np.cos(np.radians(HOLE_AT))]) for t in HOLES]
    for (t, d), line, air in feeds:
        if air:
            continue
        r = t - CENTRE
        dist = np.linalg.norm(r)
        if abs(dist - R) <= 1e-3:                                  # finishing
            tip_miss = max(tip_miss, abs(dist - R))
            dir_miss = max(dir_miss, float(np.abs(d - r / dist).max()))
            phis.append(np.degrees(np.arccos(np.clip(r[2] / dist, -1, 1))))
            continue
        k = int(np.argmin([np.linalg.norm(t - (CENTRE + (R - DEEP) * a)) for a in axes]))
        miss = float(np.linalg.norm(t - (CENTRE + (R - DEEP) * axes[k])))
        if miss <= 1e-3:
            tip_miss = max(tip_miss, miss)
            dir_miss = max(dir_miss, float(np.abs(d - axes[k]).max()))
            drilled.append(k)
        else:
            lost.append(line)
    return tip_miss, dir_miss, lost, drilled, (min(phis), max(phis)) if phis else (None, None)


def part_good(c):
    tip_miss, dir_miss, lost, drilled, (lo, hi) = c
    return (tip_miss <= TIP_TOL and dir_miss <= DIR_TOL and not lost and sorted(drilled) == list(range(8))
            and lo is not None and lo <= TIP_TOL and abs(hi - CAP) <= 1e-6)


def describe(c):
    tip_miss, dir_miss, lost, drilled, (lo, hi) = c
    return "tip %.2g mm, direction %.2g, %d vertices off the part%s, holes %s, phi %s to %s" % (
        tip_miss, dir_miss, len(lost), (" (lines %s ..)" % lost[:3]) if lost else "", sorted(drilled),
        "-" if lo is None else "%.6g" % lo, "-" if hi is None else "%.6g" % hi)


# ------------------------------------------------------------------------------- 3: along every move
def samples(prog, a, b, n=64):
    """The joints at n points along the move from words a to words b: a straight line of the words
    (the tip type interpolates the pose; trivkins the joints, which are the words)."""
    keys = sorted(set(a) | set(b))
    va, vb = np.array([a.get(k, 0.0) for k in keys]), np.array([b.get(k, 0.0) for k in keys])
    return [prog.joints(dict(zip(keys, va + t * (vb - va)))) for t in np.linspace(0.0, 1.0, n + 1)], keys, va, vb


def limits_of(prog):
    jl = {}
    for k, letter in enumerate(prog.spec["joints"]):
        s = prog.ini.get("JOINT_%d" % k, {})
        jl[k] = (float(s.get("MIN_LIMIT", "-1e99")), float(s.get("MAX_LIMIT", "1e99")), float(s.get("MAX_VELOCITY", "1e99")))
    box = {}
    for letter in WORLD:
        s = prog.ini.get("AXIS_" + letter)
        if s:
            box[letter] = (float(s.get("MIN_LIMIT", "-1e99")), float(s.get("MAX_LIMIT", "1e99")), float(s.get("MAX_VELOCITY", "1e99")))
    return jl, box


def sweep(prog):
    """(smallest room to a joint limit, its joint; smallest room in the box; largest joint speed / its
    limit, its joint; seconds at the least)"""
    jl, box = limits_of(prog)
    room, room_box, speed, seconds = (1e99, None), (1e99, None), (0.0, None), 0.0
    for (_, a, _, _), (how, b, line, feed) in zip(prog.moves, prog.moves[1:]):
        js, keys, va, vb = samples(prog, a, b)
        delta = dict(zip(keys, np.abs(vb - va)))
        t = max([delta.get(l, 0.0) / box[l][2] for l in box] + [0.0])
        if how == "feed":
            lin = np.linalg.norm([delta.get(l, 0.0) for l in "XYZ"])
            lin = lin if lin > 1e-9 else np.linalg.norm([delta.get(l, 0.0) for l in "UVW"])
            lin = lin if lin > 1e-9 else np.linalg.norm([delta.get(l, 0.0) for l in "ABC"])   # F in degrees a minute
            t = max(t, lin / (feed / 60.0))
        seconds += t
        js = np.array(js)
        for k, (lo, hi, vmax) in jl.items():
            r = min(js[:, k].min() - lo, hi - js[:, k].max())
            if r < room[0]:
                room = (r, "joint %d at line %d" % (k, line))
            if t > 0:
                v = float(np.abs(np.diff(js[:, k])).max() * (len(js) - 1) / t) / vmax
                if v > speed[0]:
                    speed = (v, "joint %d at line %d" % (k, line))
        for q in js:
            frame = prog.module.machine_frame(q) if prog.module else None
            pose = frame if frame is not None else np.array([prog.pose({l: 0.0 for l in WORLD}).get(l, 0.0) * 0 for l in WORLD])
            if frame is None:                                       # trivkins: the axes are the joints
                pose = np.zeros(9)
                for k, letter in enumerate(prog.spec["joints"]):
                    pose[WORLD.index(letter)] = q[k]
            for letter, (lo, hi, _) in box.items():
                v = pose[WORLD.index(letter)]
                r = min(v - lo, hi - v)
                if r < room_box[0]:
                    room_box = (r, "%s at line %d" % (letter, line))
    return room, room_box, speed, seconds


def clearance(prog, extra=1.0, ends_out=1.0):
    """The smallest distance from the sphere of R + extra of the tip along the rapids whose ends both
    lie outside the sphere of R + ends_out (the strokes into and out of a hole are along its axis
    and start inside)."""
    worst = (1e99, None)
    for (_, a, _, _), (how, b, line, _) in zip(prog.moves, prog.moves[1:]):
        if how != "rapid":
            continue
        ends = [np.linalg.norm(prog.tip(w)[0] - CENTRE) for w in (a, b)]
        if min(ends) < R + ends_out:
            continue
        keys = sorted(set(a) | set(b))
        va, vb = np.array([a.get(k, 0.0) for k in keys]), np.array([b.get(k, 0.0) for k in keys])
        for t in np.linspace(0.0, 1.0, 65):
            d = np.linalg.norm(prog.tip(dict(zip(keys, va + t * (vb - va))))[0] - CENTRE) - (R + extra)
            if d < worst[0]:
                worst = (d, line)
    return worst


# ------------------------------------------------------------------------------- 5: the preview's records
def record_check(prog, records, b_sign=1.0):
    """(the record's parse result and error, feed ends of the text not found in the record in order);
    b_sign: the words of B (of a nutating head's nutating axis) with this sign"""
    key = prog.name.replace(".ngc", "")
    letters = str(records[key + "/letters"])
    ap = records[key + "/axis_positions"].astype(np.float64)
    want = []
    for how, words, line, _ in prog.moves:
        if how == "feed":
            p = {l: words.get(l, 0.0) + prog.g54.get(l, 0.0) for l in WORLD}
            p[prog.spec.get("tilt", "B")] *= b_sign
            want.append(np.array([p[l] for l in letters]))
    # the record's linear units: millimetres here, inches in AXIS; the first feed end tells
    scale = np.array([1.0 if l in "ABC" else 1.0 for l in letters])
    if abs(ap[:, 2].min() * 25.4 - min(w[2] for w in want)) < 1e-2:
        scale = np.array([1.0 if l in "ABC" else 25.4 for l in letters])
    ap = ap * scale
    tol = np.array([1e-3 if l in "ABC" else 1e-3 for l in letters])
    missing, k = 0, 0
    for w in want:
        while k < len(ap) and np.any(np.abs(ap[k] - w) > tol):
            k += 1
        if k == len(ap):
            missing += 1
            k = 0
            continue
        k += 1
    return int(records[key + "/result"]), str(records[key + "/error"]), missing, len(want)


def main():
    if not all(os.path.exists(os.path.join(BUILD, "lib_%s.so" % m)) for m in ("5axiskins", "maxkins", "xyzacb_trsrn", "xyzbca_trsrn")):
        print("check-domes: LinuxCNC's compiled modules are not in %s: run make check-modules first" % BUILD)
        return 77
    progs = {}
    try:
        for name, spec in PROGRAMS.items():
            progs[name] = Program(name, spec)
            p = progs[name]
            print("%s: %d moves, G54 %s, tool %d of length %s (%s), ini %s" % (
                name, len(p.moves), p.g54, p.tool, p.tl, p.tl_from, p.ini_path))

        print("1  every feed vertex on the part, through LinuxCNC's compiled kinematics and the chain written here")
        for name, p in progs.items():
            c = classify(p.feeds())
            report("%s: the tip on the dome or at a hole's bottom, the tool along the normal or the axis" % name, part_good(c), describe(c))
            c = classify(p.feeds(pivot=p.spec["pivot"] + 10.0))
            twin("%s with the pivot 10 mm off" % name, part_good(c), describe(c))
            c = classify(p.feeds(b_sign=1.0))
            twin("%s with %s the other way round" % (name, p.spec.get("tilt", "B")), part_good(c), describe(c))
            if "W" in p.spec["joints"]:
                c = classify(p.feeds(w=False))
                twin("%s with the W words left out" % name, part_good(c), describe(c))

        print("2  the three programs of the B C heads cut the same part, and so do the two of the nutating heads")
        for first, name in (("dome-holes-5axis.ngc", "dome-holes-maxkins.ngc"), ("dome-holes-5axis.ngc", "dome-holes-max5triv.ngc"),
                            ("dome-holes-xyzacb.ngc", "dome-holes-xyzbca.ngc")):
            base = progs[first].feeds()
            spec = progs[name].spec
            flipped = "%s%s the other way round: " % (spec.get("tilt", "B"), " (the nutating axis)" if spec.get("machine") == "nut" else "")
            for label, other in (("", progs[name].feeds()), (flipped, progs[name].feeds(b_sign=1.0))):
                same = len(other) == len(base)
                tip = max(float(np.abs(a[0][0] - b[0][0]).max()) for a, b in zip(base, other)) if same else 1e99
                d = max(float(np.abs(a[0][1] - b[0][1]).max()) for a, b in zip(base, other)) if same else 1e99
                good = same and tip <= 2 * TIP_TOL and d <= 2 * DIR_TOL
                detail = "%d and %d feed vertices, tips %.2g mm, directions %.2g" % (len(base), len(other), tip, d)
                if label:
                    twin("%s%s against %s" % (label, name, first), good, detail)
                else:
                    report("%s: the tips and directions of %s, vertex by vertex" % (name, first), good, detail)

        print("3  joints and box along every move (64 points a move), speeds and time estimated")
        for name, p in progs.items():
            (room, rj), (room_box, rb), (speed, sj), seconds = sweep(p)
            report("%s: every joint inside its ini limits" % name, room >= 0, "least room %.3f (%s)" % (room, rj))
            report("%s: inside the [AXIS] box (the machine frame of command.c's box_ok)" % name, room_box >= 0,
                   "least room %.3f (%s)" % (room_box, rb))
            twin("%s: the limits %.3f nearer" % (name, room + 1e-3), room - (room + 1e-3) >= 0)
            report("%s: no joint faster than its MAX_VELOCITY at the planned speeds" % name, speed <= 1.0 + 1e-9,
                   "%.0f%% of the limit at most (%s); accelerations not estimated" % (100 * speed, sj))
            twin("%s: the joints' velocity limits at 99%% of what is used" % name, speed / 0.99 <= 1.0 + 1e-9 if speed > 0 else True)
            report("%s: runs in under three minutes at the planned speeds" % name, seconds < 180.0,
                   "%.0f s at least (no accelerations, no blending)" % seconds)

        print("4  the rapids keep clear of the dome")
        for name, p in progs.items():
            d, line = clearance(p)
            report("%s: the tip at least 1 mm outside the sphere along the rapids" % name, d >= 0, "%.3f mm to spare (line %s)" % (d, line))
            d6, line6 = clearance(p, extra=6.0)
            twin("%s: 6 mm asked for (the holes' approach points are 6 above the surface)" % name, d6 >= 0,
                 "%.3f (line %s)" % (d6, line6))

        print("5  LinuxCNC master's preview parse (tests/data/head-records.npz)")
        if not os.path.exists(RECORDS):
            report("tests/data/head-records.npz is there (demos/record_demos.py --heads)", False)
        else:
            import hashlib
            records = np.load(RECORDS)
            for name, p in progs.items():
                key = name.replace(".ngc", "")
                with open(p.path, "rb") as f:
                    sha = hashlib.sha256(f.read()).hexdigest()
                report("%s: the record is of the program as it is (sha256)" % name, str(records[key + "/sha256"]) == sha)
                result, error, missing, n = record_check(p, records)
                report("%s: the parse ran to the end without an error" % name, result in (0, 1, 2) and not error,
                       "gcode.parse %d %s, %d vertices of letters %s" % (result, error, len(records[key + "/kinds"]), records[key + "/letters"]))
                report("%s: every feed end of the text is in the record, in order" % name, missing == 0, "%d of %d missing" % (missing, n))
                _, _, missing, n = record_check(p, records, b_sign=-1.0)
                twin("%s: the words of %s with the other sign" % (name, p.spec.get("tilt", "B")), missing == 0, "%d of %d missing" % (missing, n))
    finally:
        for p in progs.values():
            p.close()
    print("check-domes: %s" % ("all passed" if not FAILS else "%d FAILED: %s" % (len(FAILS), "; ".join(FAILS))))
    return 1 if FAILS else 0


if __name__ == "__main__":
    sys.exit(main())
