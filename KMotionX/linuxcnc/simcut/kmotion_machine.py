# kmotion_machine.py : the Stock's model of a machine with rotary axes, and the numeric core of its poses
# Copyright (c) 2026 DynoMotion Incorporated.  SPDX-License-Identifier: MIT (see SimCut-LICENSE.txt
# beside SimCut.cpp)
"""What this module offers (numpy only: nothing of LinuxCNC, of the GUI or of the engine is imported):

  the model of a machine
    Machine(name, table=(), head=(), strokes=(), tool_length=0.0, types=None)   Axis   Stroke
    TIP, SLIDES, UNKNOWN                  what X Y Z of the preview and of the DRO are
    from_module(module, pins, ...)        the machine of a LinuxCNC kinematics module, from its HAL pins
    described(desc, origin=)              a machine from the ini keys ROTARY_TABLE, ROTARY_HEAD, ROTARY_A ...
    kmotioncnc()                          KMotionCNC's rule: the Stock of release 0.1.2
    parse_axis  switch_types  MODULES  MODULE_PINS  columns  sincos_deg  rot
    Machine methods, each for one pose or n poses (angles: {letter: degrees}):
      direction_work(angles)  direction_machine(angles)
      tip_from_tip(P, angles, strokes)       tipcoords_from_tip(tip, angles, strokes)
      tip_from_slides(P, angles, tool_offset=)   slides_from_tip(tip, angles, tool_offset=)
      tip_machine(P, angles, tool_offset=)   tool_shift(angles, tool_offset=)
      table_frame(angles) -> R, t            work_to_machine(angles) -> 4x4
      scaled(factor)  letters()  describe()  turns_work()  turns_tool()

  the poses of a program (arrays in, arrays out)
    record_nine(axis_positions, axis_letters)        the preview's record as (N, 9): X Y Z A B C U V W
    Plan(machine, modes=TIP, worded=None, piece=, angle=, letters="", start=, learned=, timeline=)
                                                     what a program is mapped with
    map_poses(plan, rec, flags, tools=None, lines=None, kinds=None) -> Poses
      Poses: status (n, 9), tips (n, 3) float32 and directions (n, 3) float32 or None for the engine,
             flags, vertex, follow (n, 3 + r), known; status_tips() is what the run is drawn from;
             switch, stretches, modes, numbers, first_pose(v) where the program changes its coordinates
    moves_of(rec, lines, kinds) -> first, frac       the renderer's own cut of a turning move
    piece_counts(machine, start, true, moving, piece, angle)

  a program that changes the kinematics type (design 4.3 to 4.5)
    timeline(machine, scan, rec, lines, kinds) -> Timeline    from kmotion_kinscan's scan of the text to a Plan
    resynchronise(machine, rec, modes, tools, worded, first, frac, kinds, start, at) -> true, start, known
                                                     the record as the machine will show it
    map_tail(plan, rec, flags, tools, lines, kinds, b, status=None) -> Poses    the vertices from b on, again
    move_numbers(rec, lines, kinds)                  the program move of every vertex
    Stretch  WHY_ARC  WHY_HIDDEN  WHY_OFFSET  WHY_RECORD  WHY_START  WHY_DOUBT    what is not cut, and why
    follow_space(status, letters)  follow_point(position, tool_offset, letters, scale)
    follow_difference(d)  lines_go_back(lines, lo, hi)                  following a run
    STOCK_PIECE  STOCK_ANGLE  MAX_PIECES  FOLLOW_WEIGHT  SIMPOSE_MOVE  SIMPOSE_RAPID  SIMPOSE_OFF  NINE

The model (design: dist/5axis/design/design-model.md, section 2).  ONE description serves every machine:

  table   the rotary axes that turn the WORK, from the one on the bed to the one that carries the work
  head    the rotary axes that turn the SPINDLE, from the one on the ram to the one that carries the spindle
  strokes words that move the tool along a direction the head carries without being a motor of
          their own (5axiskins' W, maxkins' U V W): they count only when X Y Z are tip coordinates

Each rotary axis has a letter, a unit direction, a point of its line and a sense.

Frames, units, signs
  machine frame M   fixed to the body that carries the first table axis; its X Y Z are the machine's
                    slides, counted the way LinuxCNC counts them: the three slides move the tool.
                    The slides J put the spindle's gauge point at J while the head stands at zero.
  work frame W      fixed to the work (to the last table axis). Equal to M while every rotary is at 0.
                    The block of stock is a box in W and the engine cuts in W.
  a table axis      direction and point in M with every rotary at zero.
  a head axis       direction in M, point RELATIVE TO THE GAUGE POINT, with every rotary at zero.
  sense +1          the conventional (ISO 841) sense: for a growing angle the TOOL turns right-handed
                    about the direction as seen from the WORK. A table therefore turns by -angle
                    itself, a head by +angle. Sense -1 is the other way round (LinuxCNC's trunnion
                    modules with conventional-directions = false, 5axiskins' B).
                    To tell on a machine: a conventional A table takes its +Y edge DOWN for A+, a
                    conventional B table its +X edge UP, a conventional C table turns clockwise seen
                    from above; a conventional A head leans the spindle toward -Y, a B head toward +X.
  angles            degrees, any size (a wrapped axis counts on past 360)
  lengths           one unit throughout (the pins': machine units); scaled() converts
  tool              an upright tool of length tl has its tip at J - (0, 0, tl); tl = tool offset Z
  P                 a point of the preview and of the DRO: position - tool offset.
                    slide coordinates: P = J - (0, 0, tl)      tip coordinates: P = tip in W
                    (less the strokes)

What the model answers:
  direction_work()     unit vector tip -> spindle in W
  direction_machine()  the same in M
  tip_from_tip()       the tip in W from P in tip coordinates
  tip_from_slides()    the tip in W from P in slide coordinates
  slides_from_tip()    the inverse of tip_from_slides (to carry a point across a change of type)
  tip_machine()        the tip in M from P in slide coordinates (to draw the tool at its tip)
  table_frame()        R, t with  x_M = R q + t  for a point q of W (to draw the Stock)
  work_to_machine()    the same as a 4x4 matrix

check_machine.py compares the model with the verified formulas of LinuxCNC's modules and with what a
running LinuxCNC showed, tests/kins/check_modules.py with the modules' own C code, check_poses.py the
poses.
"""
import collections
import copy
import math
import zlib

import numpy as np

TIP = "tip"          # X Y Z = the tool tip in the work frame
SLIDES = "slides"    # X Y Z = the machine's slides
UNKNOWN = "unknown"  # a type whose meaning the model does not know (a user's own, TOOL kinematics)

X = np.array([1.0, 0.0, 0.0])
Y = np.array([0.0, 1.0, 0.0])
Z = np.array([0.0, 0.0, 1.0])

UPRIGHT_EPS = 1e-9   # a direction this close to (0, 0, 1) IS (0, 0, 1): the engine cuts exact sweeps only then

_SIN90 = np.array([0.0, 1.0, 0.0, -1.0])
_COS90 = np.array([1.0, 0.0, -1.0, 0.0])


def sincos_deg(deg):
    """sin and cos of angles in degrees: exact at every multiple of 90 and for angles of any size."""
    a = np.asarray(deg, dtype=np.float64)
    r = np.remainder(a, 360.0)                    # exact in float64; 0 <= r <= 360
    q = np.rint(r / 90.0)
    exact = r == q * 90.0
    rad = np.radians(r)
    k = q.astype(np.int64) % 4
    return np.where(exact, _SIN90[k], np.sin(rad)), np.where(exact, _COS90[k], np.cos(rad))


def rot(u, deg):
    """Right-handed turns by deg about the unit vector u: (..., 3, 3).
    Written as uu' + cos (1 - uu') + sin [u]x, so that a vector along u comes back unchanged to the bit."""
    u = np.asarray(u, dtype=np.float64)
    s, c = sincos_deg(deg)
    uu = np.outer(u, u)
    k = np.array([[0.0, -u[2], u[1]], [u[2], 0.0, -u[0]], [-u[1], u[0], 0.0]])
    return uu + c[..., None, None] * (np.eye(3) - uu) + s[..., None, None] * k


def _unit(v):
    v = np.asarray(v, dtype=np.float64)
    n = math.sqrt(float(v @ v))
    if n == 0.0:
        raise ValueError("an axis direction of length 0")
    return v / n if n != 1.0 else v.copy()


class Axis:
    """One rotary axis: letter, unit direction, a point of its line, sense (+1 conventional, -1 reversed)."""

    def __init__(self, letter, direction, point=(0.0, 0.0, 0.0), sense=1.0):
        self.letter = letter.upper()
        self.direction = _unit(direction)
        self.point = np.array(point, dtype=np.float64)
        self.sense = 1.0 if sense >= 0 else -1.0

    def __repr__(self):
        return "Axis(%s about %s through %s, sense %+d)" % (
            self.letter, np.array2string(self.direction, precision=6), np.array2string(self.point, precision=6), self.sense)


class Stroke:
    """A word that moves the programmed point along a direction of the head without a motor of its
    own: tip = P + value * (R_table' * R_head^with * along).  with = +1: along turns with the head;
    -1: against it (maxkins' U, as its source writes it); 0: the head does not turn it."""

    def __init__(self, letter, along, with_head=1):
        self.letter = letter.upper()
        self.along = _unit(along)
        self.with_head = int(with_head)


class Machine:
    def __init__(self, name, table=(), head=(), strokes=(), tool_length=0.0, types=None, note=""):
        self.name = name
        self.table = list(table)          # bed -> work
        self.head = list(head)            # ram -> spindle
        self.strokes = list(strokes)
        self.tool_length = float(tool_length)
        self.types = dict(types or {})    # switchkins type number -> TIP / SLIDES / UNKNOWN
        self.note = note

    # ------------------------------------------------------------------ description
    def letters(self):
        return "".join(a.letter for a in self.table + self.head)

    def describe(self):
        out = ["%s" % self.name]
        for i, a in enumerate(self.table):
            out.append("  table %d (%s): %r" % (i + 1, "on the bed" if i == 0 else "on table %d" % i, a))
        for i, a in enumerate(self.head):
            out.append("  head %d (%s): %r" % (i + 1, "on the ram" if i == 0 else "on head %d" % i, a))
        for s in self.strokes:
            out.append("  stroke %s along %s, %s" % (s.letter, s.along, {1: "with the head", -1: "against the head", 0: "not turned"}[s.with_head]))
        return "\n".join(out)

    def scaled(self, factor):
        """The same machine with every length times factor (machine units -> inches)."""
        f = float(factor)
        return Machine(self.name,
                       [Axis(a.letter, a.direction, a.point * f, a.sense) for a in self.table],
                       [Axis(a.letter, a.direction, a.point * f, a.sense) for a in self.head],
                       [Stroke(s.letter, s.along, s.with_head) for s in self.strokes],
                       self.tool_length * f, self.types, self.note)

    def turns_work(self):
        return bool(self.table)

    def turns_tool(self):
        return bool(self.head)

    # ------------------------------------------------------------------ internals (n poses)
    @staticmethod
    def _angle(angles, letter, n):
        v = angles.get(letter) if angles else None
        if v is None:
            return np.zeros(n)
        return np.broadcast_to(np.asarray(v, dtype=np.float64), (n,))

    def _chain(self, axes, angles, n, way):
        """R (n,3,3), t (n,3) of  x -> A1(A2(...Ak(x))),  Ai x = p + R(u, way * sense * angle)(x - p)."""
        R = np.broadcast_to(np.eye(3), (n, 3, 3)).copy()
        t = np.zeros((n, 3))
        for a in axes:
            Rk = rot(a.direction, way * a.sense * self._angle(angles, a.letter, n))
            t = t + np.einsum("nij,nj->ni", R, a.point - Rk @ a.point)
            R = R @ Rk
        return R, t

    def _table(self, angles, n):
        return self._chain(self.table, angles, n, -1.0)        # a table turns the work by -sense * angle

    def _head(self, angles, n):
        return self._chain(self.head, angles, n, +1.0)

    def _tool(self, tool_length, tool_offset, n):
        """The tool offset of every pose, (n, 3): gauge point less controlled point with the head at
        zero.  tool_length: its Z alone (a number or n numbers); tool_offset: all three (3 or n x 3)."""
        if tool_offset is not None:
            return np.broadcast_to(np.asarray(tool_offset, dtype=np.float64).reshape(-1, 3), (n, 3))
        tl = self.tool_length if tool_length is None else tool_length
        o = np.zeros((n, 3))
        o[:, 2] = np.broadcast_to(np.asarray(tl, dtype=np.float64), (n,))
        return o

    @staticmethod
    def _snap(d):
        """A direction within UPRIGHT_EPS of (0, 0, 1) is made exactly (0, 0, 1)."""
        up = (np.abs(d[:, 0]) <= UPRIGHT_EPS) & (np.abs(d[:, 1]) <= UPRIGHT_EPS) & (d[:, 2] > 0)
        if up.any():
            d = d.copy()
            d[up] = Z
        return d

    @staticmethod
    def _points(P, n):
        P = np.asarray(P, dtype=np.float64)
        return np.broadcast_to(P.reshape(-1, 3), (n, 3))

    @staticmethod
    def _out(v, single):
        return v[0] if single else v

    def _prep(self, angles, *points):
        single = all(np.asarray(v).ndim == 0 for v in (angles or {}).values() if v is not None) and \
            all(np.asarray(p).ndim == 1 for p in points if p is not None)
        n = 1
        for v in (angles or {}).values():
            if v is not None and np.asarray(v).ndim == 1:
                n = max(n, np.asarray(v).shape[0])
        for p in points:
            if p is not None and np.asarray(p).ndim == 2:
                n = max(n, np.asarray(p).shape[0])
        return n, single

    # ------------------------------------------------------------------ what the model answers
    def table_frame(self, angles):
        """R (.., 3, 3) and t (.., 3):  a point q of the work frame stands at  R q + t  in the machine."""
        n, single = self._prep(angles)
        R, t = self._table(angles, n)
        return self._out(R, single), self._out(t, single)

    def work_to_machine(self, angles):
        """The same as a 4x4 matrix (column vectors), for the Stock's model matrix."""
        n, single = self._prep(angles)
        R, t = self._table(angles, n)
        M = np.zeros((n, 4, 4))
        M[:, :3, :3] = R
        M[:, :3, 3] = t
        M[:, 3, 3] = 1.0
        return self._out(M, single)

    def direction_machine(self, angles):
        """Unit vector tip -> spindle in the machine frame (how the tool stands in the machine)."""
        n, single = self._prep(angles)
        R, _ = self._head(angles, n)
        return self._out(self._snap(R[:, :, 2].copy()), single)

    def direction_work(self, angles):
        """Unit vector tip -> spindle in the work frame (what the engine cuts with)."""
        n, single = self._prep(angles)
        Rt, _ = self._table(angles, n)
        Rh, _ = self._head(angles, n)
        d = np.einsum("nji,nj->ni", Rt, Rh[:, :, 2])            # R_table' * R_head * z
        return self._out(self._snap(d), single)

    def tip_machine(self, P, angles, tool_length=None, tool_offset=None):
        """Slide coordinates: the tip in the machine frame.  P = slides - tool offset."""
        n, single = self._prep(angles, P)
        P = self._points(P, n)
        if not self.head:
            return self._out(P.copy(), single)                    # to the bit: nothing swings the tool
        o = self._tool(tool_length, tool_offset, n)
        Rh, th = self._head(angles, n)
        return self._out(P + o + th - np.einsum("nij,nj->ni", Rh, o), single)

    def tool_shift(self, angles, tool_length=None, tool_offset=None):
        """Slide coordinates: true tip less the tip of an upright tool, in the machine frame
        (zero on a machine whose head does not turn)."""
        n, single = self._prep(angles)
        if not self.head:
            return self._out(np.zeros((n, 3)), single)
        o = self._tool(tool_length, tool_offset, n)
        Rh, th = self._head(angles, n)
        return self._out(o + th - np.einsum("nij,nj->ni", Rh, o), single)

    def tip_from_slides(self, P, angles, tool_length=None, tool_offset=None):
        """Slide coordinates: the tip in the work frame."""
        n, single = self._prep(angles, P)
        P = self._points(P, n)
        tm = P
        if self.head:
            o = self._tool(tool_length, tool_offset, n)
            Rh, th = self._head(angles, n)
            tm = P + o + th - np.einsum("nij,nj->ni", Rh, o)
        if not self.table:
            return self._out(tm.copy(), single)
        Rt, tt = self._table(angles, n)
        return self._out(np.einsum("nji,nj->ni", Rt, tm - tt), single)

    def slides_from_tip(self, tip, angles, tool_length=None, tool_offset=None):
        """The inverse: P of slide coordinates (slides - tool offset) that puts the tip at tip (work frame)."""
        n, single = self._prep(angles, tip)
        tip = self._points(tip, n)
        tm = tip
        if self.table:
            Rt, tt = self._table(angles, n)
            tm = np.einsum("nij,nj->ni", Rt, tip) + tt
        if not self.head:
            return self._out(tm.copy(), single)
        o = self._tool(tool_length, tool_offset, n)
        Rh, th = self._head(angles, n)
        return self._out(tm - (o + th - np.einsum("nij,nj->ni", Rh, o)), single)

    def _stroke_sum(self, angles, strokes, n):
        total = np.zeros((n, 3))
        if not self.strokes or not strokes:
            return total
        Rt, _ = self._table(angles, n)
        Rh, _ = self._head(angles, n)
        for s in self.strokes:
            v = strokes.get(s.letter)
            if v is None:
                continue
            v = np.broadcast_to(np.asarray(v, dtype=np.float64), (n,))
            if s.with_head > 0:
                e = np.einsum("nij,j->ni", Rh, s.along)
            elif s.with_head < 0:
                e = np.einsum("nji,j->ni", Rh, s.along)
            else:
                e = np.broadcast_to(s.along, (n, 3))
            total = total + v[:, None] * np.einsum("nji,nj->ni", Rt, e)
        return total

    def tip_from_tip(self, P, angles=None, strokes=None):
        """Tip coordinates: the tip in the work frame.  It is P, plus the strokes where the machine has them."""
        n, single = self._prep(dict(angles or {}, **(strokes or {})), P)
        P = self._points(P, n)
        if not self.strokes or not strokes:
            return self._out(P.copy(), single)
        return self._out(P + self._stroke_sum(angles, strokes, n), single)

    def tipcoords_from_tip(self, tip, angles=None, strokes=None):
        """The inverse of tip_from_tip."""
        n, single = self._prep(dict(angles or {}, **(strokes or {})), tip)
        tip = self._points(tip, n)
        return self._out(tip - self._stroke_sum(angles, strokes, n), single)


# =============================================================================== LinuxCNC's modules
def con_sign(conventional_directions):
    """trtfuncs.c and maxkins.c: the pin conventional-directions true -> +1, false (the default) -> -1."""
    return 1.0 if conventional_directions else -1.0


def _pin(pins, prefix, name, default=0.0):
    """A pin by its bare name ("y-offset") or its full name ("xyzac-trt-kins.y-offset")."""
    if name in pins:
        return float(pins[name])
    full = "%s.%s" % (prefix, name)
    return float(pins[full]) if full in pins else default


def _con(pins, prefix, conventional_directions):
    if conventional_directions is None:
        conventional_directions = bool(_pin(pins, prefix, "conventional-directions", 0.0))
    return con_sign(conventional_directions)


def switch_types(module, sparm=""):
    """{switchkins type number: TIP / SLIDES / UNKNOWN} by module name and sparm (note B section 7, V)."""
    first_identity = "identityfirst" in (sparm or "")
    if module in ("xyzac-trt-kins", "xyzbc-trt-kins", "5axiskins"):
        return {0: SLIDES, 1: TIP, 2: UNKNOWN} if first_identity else {0: TIP, 1: SLIDES, 2: UNKNOWN}
    if module == "xyzab_tdr_kins":
        return {0: SLIDES, 1: TIP}
    if module in ("xyzacb_trsrn", "xyzbca_trsrn"):
        return {0: SLIDES, 1: TIP, 2: UNKNOWN}
    if module == "maxkins":
        return {0: TIP}
    return {}


def xyzac_trt(pins, tool_length=0.0, conventional_directions=None, sparm=""):
    """xyzac-trt-kins: tilting table A on the bed, rotary table C on it.
    pins: x-rot-point y-rot-point z-rot-point y-offset z-offset conventional-directions"""
    p = "xyzac-trt-kins"
    xr, yr, zr = (_pin(pins, p, "%s-rot-point" % a) for a in "xyz")
    dy, dz = _pin(pins, p, "y-offset"), _pin(pins, p, "z-offset")
    con = _con(pins, p, conventional_directions)
    return Machine(p, table=[Axis("A", X, (xr, yr + dy, zr + dz), con),
                             Axis("C", Z, (xr, yr, zr + dz), con)],
                   tool_length=tool_length, types=switch_types(p, sparm))


def xyzbc_trt(pins, tool_length=0.0, conventional_directions=None, sparm=""):
    """xyzbc-trt-kins: tilting table B on the bed, rotary table C on it.
    pins: x-rot-point y-rot-point z-rot-point x-offset z-offset conventional-directions"""
    p = "xyzbc-trt-kins"
    xr, yr, zr = (_pin(pins, p, "%s-rot-point" % a) for a in "xyz")
    dx, dz = _pin(pins, p, "x-offset"), _pin(pins, p, "z-offset")
    con = _con(pins, p, conventional_directions)
    return Machine(p, table=[Axis("B", Y, (xr + dx, yr, zr + dz), con),
                             Axis("C", Z, (xr, yr, zr + dz), con)],
                   tool_length=tool_length, types=switch_types(p, sparm))


def xyzab_tdr(pins, tool_length=0.0, conventional_directions=None, sparm=""):
    """xyzab_tdr_kins: table B on the bed, table A on B, the work on A; both conventional (no pin).
    pins: x-rot-point y-rot-point z-rot-point z-offset   (x-offset cancels)"""
    p = "xyzab_tdr_kins"
    xr, yr, zr = (_pin(pins, p, "%s-rot-point" % a) for a in "xyz")
    dz = _pin(pins, p, "z-offset")
    return Machine(p, table=[Axis("B", Y, (xr, yr, zr), 1.0),
                             Axis("A", X, (xr, yr, zr + dz), 1.0)],
                   tool_length=tool_length, types=switch_types(p, sparm))


def fiveaxis(pins, tool_length=0.0, conventional_directions=None, sparm=""):
    """5axiskins: head C on the ram, B under it carrying the spindle (B left-handed), both through
    the pivot, pivot-length above the gauge point.  W: a stroke along the tool (no motor).
    pins: pivot-length"""
    p = "5axiskins"
    pl = _pin(pins, p, "pivot-length")
    return Machine(p, head=[Axis("C", Z, (0.0, 0.0, pl), 1.0),
                            Axis("B", Y, (0.0, 0.0, pl), -1.0)],
                   strokes=[Stroke("W", Z, 1)],
                   tool_length=tool_length, types=switch_types(p, sparm))


def maxkins(pins, tool_length=0.0, conventional_directions=None, sparm=""):
    """maxkins: tilting head B (pivot-length above the gauge point), table C about machine X = Y = 0
    (conventional whatever the pin says).  U, V, W: strokes as the source writes them.  One type: tip.
    pins: pivot-length conventional-directions"""
    p = "maxkins"
    pl = _pin(pins, p, "pivot-length")
    con = _con(pins, p, conventional_directions)
    return Machine(p, table=[Axis("C", Z, (0.0, 0.0, 0.0), 1.0)],
                   head=[Axis("B", Y, (0.0, 0.0, pl), con)],
                   strokes=[Stroke("W", Z, 1), Stroke("U", X, -1), Stroke("V", Y, 0)],
                   tool_length=tool_length, types=switch_types(p, sparm))


def xyzacb_trsrn(pins, tool_length=0.0, conventional_directions=None, sparm=""):
    """xyzacb_trsrn: table A about X; head C about Z on the slides, nutating B carrying the spindle.
    pins: y-pivot z-pivot x-offset y-offset y-rot-axis z-rot-axis nut-angle (degrees)"""
    p = "xyzacb_trsrn_kins"
    ly, lz = _pin(pins, p, "y-pivot"), _pin(pins, p, "z-pivot")
    dx, dy = _pin(pins, p, "x-offset"), _pin(pins, p, "y-offset")
    s, c = sincos_deg(_pin(pins, p, "nut-angle"))
    return Machine("xyzacb_trsrn",
                   table=[Axis("A", X, (0.0, _pin(pins, p, "y-rot-axis"), _pin(pins, p, "z-rot-axis")), 1.0)],
                   head=[Axis("C", Z, (dx, dy + ly, lz), 1.0),
                         Axis("B", (0.0, float(s), float(c)), (0.0, ly, lz), 1.0)],
                   tool_length=tool_length, types=switch_types("xyzacb_trsrn", sparm))


def xyzbca_trsrn(pins, tool_length=0.0, conventional_directions=None, sparm=""):
    """xyzbca_trsrn: table B about Y; head C about Z on the slides, nutating A carrying the spindle.
    pins: x-pivot z-pivot x-offset y-offset x-rot-axis z-rot-axis nut-angle (degrees)"""
    p = "xyzbca_trsrn_kins"
    lx, lz = _pin(pins, p, "x-pivot"), _pin(pins, p, "z-pivot")
    dx, dy = _pin(pins, p, "x-offset"), _pin(pins, p, "y-offset")
    s, c = sincos_deg(_pin(pins, p, "nut-angle"))
    return Machine("xyzbca_trsrn",
                   table=[Axis("B", Y, (_pin(pins, p, "x-rot-axis"), 0.0, _pin(pins, p, "z-rot-axis")), 1.0)],
                   head=[Axis("C", Z, (dx + lx, dy, lz), 1.0),
                         Axis("A", (float(s), 0.0, float(c)), (lx, 0.0, lz), 1.0)],
                   tool_length=tool_length, types=switch_types("xyzbca_trsrn", sparm))


MODULES = {
    "xyzac-trt-kins": xyzac_trt,
    "xyzbc-trt-kins": xyzbc_trt,
    "xyzab_tdr_kins": xyzab_tdr,
    "5axiskins": fiveaxis,
    "maxkins": maxkins,
    "xyzacb_trsrn": xyzacb_trsrn,
    "xyzbca_trsrn": xyzbca_trsrn,
}

# the pins each module's geometry is read from (HAL names; all in machine units, nut-angle in degrees)
MODULE_PINS = {
    "xyzac-trt-kins": ("xyzac-trt-kins", ("x-rot-point", "y-rot-point", "z-rot-point", "y-offset", "z-offset", "conventional-directions")),
    "xyzbc-trt-kins": ("xyzbc-trt-kins", ("x-rot-point", "y-rot-point", "z-rot-point", "x-offset", "z-offset", "conventional-directions")),
    "xyzab_tdr_kins": ("xyzab_tdr_kins", ("x-rot-point", "y-rot-point", "z-rot-point", "z-offset")),
    "5axiskins": ("5axiskins", ("pivot-length",)),
    "maxkins": ("maxkins", ("pivot-length", "conventional-directions")),
    "xyzacb_trsrn": ("xyzacb_trsrn_kins", ("y-pivot", "z-pivot", "x-offset", "y-offset", "y-rot-axis", "z-rot-axis", "nut-angle")),
    "xyzbca_trsrn": ("xyzbca_trsrn_kins", ("x-pivot", "z-pivot", "x-offset", "y-offset", "x-rot-axis", "z-rot-axis", "nut-angle")),
}


def from_module(module, pins, tool_length=0.0, conventional_directions=None, sparm=""):
    """The machine of a LinuxCNC kinematics module from its pin values, or None for a module the
    model does not know (the released rule stays in force for it)."""
    make = MODULES.get(module)
    return make(pins, tool_length, conventional_directions, sparm) if make else None


# =============================================================================== a described machine
_DIRECTIONS = {"X": X, "Y": Y, "Z": Z}
_DEFAULT_DIRECTION = {"A": "X", "B": "Y", "C": "Z"}


def parse_axis(letter, text, origin=None):
    """One ROTARY_<letter> value of the ini file -> Axis.

      X | Y | Z | -X | -Y | -Z   [x y z | ORIGIN]   a direction by name, then a point of the axis line
      nx ny nz                   [x y z | ORIGIN]   a direction by its three components

    Nothing at all: the letter's own direction (A: X, B: Y, C: Z).
    A minus sign (or a direction pointing the other way) is the reversed sense.
    No point, or the word ORIGIN: the point origin (the caller's: for a table axis the origin of
    the work coordinate system in machine coordinates, for a head axis 0 0 0).
    ValueError for anything else, a number that is not finite (nan, inf, 1e999) among it."""
    words = (text or "").replace(",", " ").split()
    sense = 1.0
    origin = (0.0, 0.0, 0.0) if origin is None else origin

    def numbers(three):
        values = [float(v) for v in three]
        if not all(math.isfinite(v) for v in values):
            raise ValueError("ROTARY_%s = %s: a number that is not finite" % (letter, text))
        return values
    if not words:
        return Axis(letter, _DIRECTIONS[_DEFAULT_DIRECTION[letter.upper()]], origin)
    w = words[0].upper()
    if w.lstrip("+-") in _DIRECTIONS:
        if w.startswith("-"):
            sense = -1.0
        direction = _DIRECTIONS[w.lstrip("+-")]
        rest = words[1:]
    else:
        if len(words) < 3:
            raise ValueError("ROTARY_%s = %s: a direction is X, Y, Z, -X, -Y, -Z or three numbers" % (letter, text))
        direction = numbers(words[:3])
        rest = words[3:]
    if len(rest) == 1 and rest[0].upper() == "ORIGIN":
        rest = []
    if len(rest) not in (0, 3):
        raise ValueError("ROTARY_%s = %s: the point of the axis line takes three numbers or the word ORIGIN" % (letter, text))
    point = numbers(rest) if rest else origin
    return Axis(letter, direction, point, sense)


def described(desc, name="described", origin=None):
    """A machine from an ini-style description (a dict of the [CUT_SIMULATOR] keys):

      ROTARY_TABLE = A C        the rotary axes that turn the work, from the machine to the work
      ROTARY_HEAD = B           the rotary axes that turn the spindle, from the ram to the spindle
      ROTARY_A = -X 0 20 10     direction and a point of the axis line (see parse_axis); a table axis
                                in machine coordinates, a head axis relative to the gauge point, both
                                with every rotary at zero

    origin: the point a table axis passes through when its key gives none (the origin of the work
    coordinate system in machine coordinates, less nothing: the preview's frame)."""
    def letters(key):
        return [w.upper() for w in (desc.get(key) or "").replace(",", " ").split()]
    table, head = letters("ROTARY_TABLE"), letters("ROTARY_HEAD")
    seen = set()
    for letter in table + head:
        if len(letter) != 1 or letter not in "ABC":
            raise ValueError("ROTARY_TABLE and ROTARY_HEAD take the letters A, B and C, not %s" % letter)
        if letter in seen:
            raise ValueError("%s is named twice in ROTARY_TABLE and ROTARY_HEAD" % letter)
        seen.add(letter)
    return Machine(name,
                   table=[parse_axis(l, desc.get("ROTARY_%s" % l), origin) for l in table],
                   head=[parse_axis(l, desc.get("ROTARY_%s" % l)) for l in head])


def kmotioncnc():
    """KMotionCNC's rule, and the Stock's of release 0.1.2: X Y Z = the tip on the part, the tool
    turned about X by A, then about Y by B, then about Z by C - a head C, B, A, all conventional."""
    return Machine("KMotionCNC", head=[Axis("C", Z), Axis("B", Y), Axis("A", X)], types={0: TIP})


def columns(axis_positions, axis_letters):
    """{letter: column} of the preview record's axis_positions for the letters it holds."""
    out = {}
    for k, letter in enumerate((axis_letters or "").upper()):
        out[letter] = np.asarray(axis_positions, dtype=np.float64)[:, k]
    return out


# =============================================================================== the poses of a program
# Design sections 5.3 and 5.4: from the preview's record to the poses, arrays in and arrays out.
# kmotion_stock.py reads the record from LinuxCNC and hands the poses to the engine and to the
# follower of a run; a machine without a rotary letter never comes here (it keeps the released code).

NINE = "XYZABCUVW"      # the columns of a record and of a status position
STOCK_PIECE = 0.05      # inch: a move longer than this is given in pieces (the default of the ini key)
STOCK_ANGLE = 2.0       # degrees: and so is a move that turns more than this
MAX_PIECES = 500        # of one step of the record, as in release 0.1.2
REFINE = 1.5            # a piece that is longer than this many STOCK_PIECE on the work is cut again
BLOCK = 1 << 14         # poses laid and mapped at a time (map_poses): what is made on the way stays under 20 MB
FOLLOW_WEIGHT = 0.005   # inch per degree in the follow space: the path tolerance of 0.01 inch is 2 degrees
SIMPOSE_MOVE, SIMPOSE_RAPID, SIMPOSE_OFF = 1, 2, 4      # the engine's pose flags (check_poses.py compares them)
LAST_DRAWN_KIND = 2     # the preview's vertex kinds: 0 traverse, 1 feed, 2 arc; 3, 4, 5 are records (jump, dwell, tool change)


def record_nine(axis_positions, axis_letters):
    """The preview's record (geom.axis_positions, geom.axis_letters) as (N, 9) float64 in the
    columns X Y Z A B C U V W; a letter the machine does not have is 0."""
    a = np.asarray(axis_positions, dtype=np.float64)
    out = np.zeros((a.shape[0], 9))
    for k, letter in enumerate((axis_letters or "").upper()):
        if letter in NINE:
            out[:, NINE.index(letter)] = a[:, k]
    return out


def _offsets_nine(tools, n):
    """Tool offsets as (n, 9): from nothing, one offset or n offsets of 3 (x y z) or 9 values."""
    out = np.zeros((n, 9))
    if tools is not None and n:
        t = np.asarray(tools, dtype=np.float64)
        t = t.reshape(1, -1) if t.ndim == 1 else t
        out[:, :t.shape[1]] = t
    return out


_MOVES = [None]                                               # moves_of(): (what tells the record asked for last, first, frac)


def moves_of(rec, lines, kinds):
    """first (N,) and frac (N,): the vertex each vertex's program move STARTS AFTER, and how far
    along that move the vertex is (1.0 at the move's end).

    The preview's renderer cuts every move in which A, B or C changes into
    m = ceil(max(whole turn / 10, 10)) vertices, the nine values interpolated linearly, one line
    number on all (gcode_renderer.cc, fill()).  A move that does not turn is one vertex.  So a run
    of vertices with one line, one kind and equal steps in every value, m long with m as that rule
    gives it, is one move (of several such lengths the longest).  Every other vertex, a record
    vertex (kinds 3, 4, 5) too, is a move of its own: first = its index - 1, frac = 1.

    The answer for the record asked for last is kept (told apart by its values, not by the arrays
    it comes in): a load asks three times, and every time a run maps a program's tail again.
    The arrays returned are not to be written to."""
    rec = np.ascontiguousarray(rec, dtype=np.float64)
    N = len(rec)
    first = np.arange(N, dtype=np.int64) - 1
    frac = np.ones(N)
    if N < 11:
        return first, frac
    lines, kinds = np.ascontiguousarray(lines), np.ascontiguousarray(kinds)
    key = tuple((a.shape, a.dtype.str, zlib.crc32(a)) for a in (rec, lines, kinds))
    if _MOVES[0] is not None and _MOVES[0][0] == key:
        return _MOVES[0][1], _MOVES[0][2]
    step = np.zeros_like(rec)
    step[1:] = rec[1:] - rec[:-1]
    scale = np.maximum(1.0, np.abs(rec).max(axis=0))
    tol = 16.0 * 1.2e-7 * scale                               # the record is float32: rounding of two neighbours
    eps = 0.4 * 1.2e-7 * float(scale[3:6].max()) + 1e-9       # the same on a whole turn, over 10
    turning = (kinds <= LAST_DRAWN_KIND) & np.any(step[:, 3:6] != 0.0, axis=1)
    turning[0] = False
    new = np.ones(N + 1, dtype=bool)                          # where another line or kind begins
    new[1:N] = (lines[1:] != lines[:-1]) | (kinds[1:] != kinds[:-1])
    bounds = np.nonzero(new)[0]
    end_of = bounds[np.searchsorted(bounds, np.arange(N), side="right")]
    at = np.nonzero(turning)[0]
    k = 0
    while k < len(at):
        i = int(at[k])
        end = int(end_of[i])
        near = min(end, i + 64)
        same = np.all(np.abs(step[i + 1:near] - step[i]) <= tol, axis=1)
        if near < end and same.all():
            same = np.all(np.abs(step[i + 1:end] - step[i]) <= tol, axis=1)
        L = 1 + (len(same) if same.all() else int(np.argmin(same)))      # vertices with the first one's step
        m = 0
        if L >= 10:
            cand = np.arange(10, L + 1)
            turn = np.abs(rec[i - 1 + cand, 3:6] - rec[i - 1, 3:6]).max(axis=1)
            fits = np.nonzero(np.maximum(10.0, np.ceil(turn / 10.0 - eps)) == cand)[0]
            if len(fits):
                m = int(cand[fits[-1]])
        if m:
            first[i:i + m] = i - 1
            frac[i:i + m] = np.arange(1, m + 1) / m
            k = int(np.searchsorted(at, i + m))
        else:                                                 # not the renderer's cut: a move of its own
            k += 1
    first.flags.writeable = frac.flags.writeable = False
    _MOVES[0] = (key, first, frac)
    return first, frac


# reasons of this module's own for a stretch that is not cut (the words of the Stock's message 5, beside
# kmotion_kinscan's WHY_*)
WHY_ARC = "an arc"
WHY_HIDDEN = "a change of kinematics between moves the preview does not draw"
WHY_OFFSET = "a tool offset that changes at an angle"
WHY_RECORD = "a move the preview drew from another point"
WHY_START = "moves in front of the first one the preview drew"
WHY_DOUBT = "a move the text does not fix"
WHY_TWICE = "a line that runs twice in a row, drawn as one move"
DELTA_EPS = 1e-9        # inch: a delta below this is none


class Timeline:
    """What the text of a program says of every vertex of its record: timeline() makes it from the
    scan, a Plan takes it.  One row per vertex; the fields are kmotion_kinscan.Laid's, as arrays:

    modes      (N,) TIP / SLIDES / UNKNOWN: the coordinates of the move INTO the vertex
    numbers    (N,) the kinematics type number, -1 where the text does not tell
    own, pre, ahead, doubt   (N, 3) bool: which of X Y Z the vertex's own line words absolutely as a
               plain G0 .. G3, which a move the record does not hold worded so behind the last change
               of type on the way (ahead: in front of a hidden one), which may have been moved
    worded     own | pre (the design's word)
    before, mid, after   (N,) indices into reasons (0: none): what the preview's own X Y Z fed into
               on the way, in front of the change made at the vertex before, between it and a hidden
               one, behind the last one; for_good: the indices of G10 L20, G92, G52
    hidden     (N,) bool, stands (N, 3) for A B C (0 at the machine's zero, 1 as at the vertex before,
               2 not known), via (N,) the coordinates in force when the first hidden change came
    turned, switch, mark     as Laid's;  why: the reason where the type is not known (message 4)
    through    a list, one tuple per vertex: Laid's - the type numbers the text's sure switches put the machine on,
               one after the other, on the way to the vertex (what a run may find the machine on there)
    coded      (N,) bool: the text has a tool offset code on the way; code (N, 3): where A B C stood at it
               (stands' numbers, and 3: where the moves the record does not hold left the axis); early
               (N, 3) bool: of pre and ahead, the axes worded in front of it; late (N,) bool: a move lies
               behind it on the way; codemode (N,): the coordinates the TEXT has in force at the code
    harm       None, or (N, 3): before, mid, after again, of the reasons that can do harm alone - one that comes
               where the text itself has made the preview's X Y Z the machine's again is left out
               (kmotion_kinscan.Laid.harm).  None: every reason of the three fields can
    joints_stay  what a tool offset code does on this LinuxCNC under tip coordinates: True - the joints stay
               and the position is read again from them (master, whose status has kins_type; rule 7);
               False - the position stays and the joints go: no number of X Y Z changes but by the offset
    joined     (N,) Laid's: 1 a move of the record that holds two runs of its line, 2 with a change between them
    drawn      (N,) bool: a vertex of a move (kinds 0, 1, 2), not a jump, dwell or tool change record
    start_mode the coordinates the walk began on (the live type at load); start_matters, notes

    Timeline(modes, worded) alone is a program of plain absolute moves: worded says which of X Y Z
    each vertex's move words (None: all three)."""

    def __init__(self, modes, worded=None, numbers=None):
        self.modes = np.array(modes, dtype="U7").reshape(-1)
        n = len(self.modes)
        self.numbers = np.full(n, -1, dtype=np.int64) if numbers is None else np.array(numbers, dtype=np.int64)
        self.own = np.ones((n, 3), dtype=bool) if worded is None else np.array(worded, dtype=bool).reshape(n, 3)
        self.pre, self.ahead, self.doubt = (np.zeros((n, 3), dtype=bool) for _ in range(3))
        self.before, self.mid, self.after = (np.zeros(n, dtype=np.int16) for _ in range(3))
        self.harm, self.joints_stay = None, True
        self.reasons, self.for_good = [None], set()
        self.hidden, self.turned = np.zeros(n, dtype=bool), np.zeros(n, dtype=bool)
        self.stands = np.zeros((n, 3), dtype=np.int8)
        self.via = np.full(n, "", dtype="U7")
        self.switch, self.mark = np.zeros(n, dtype=np.int64), np.zeros(n, dtype=np.int8)
        self.through = [()] * n
        self.coded, self.late = np.zeros(n, dtype=bool), np.zeros(n, dtype=bool)
        self.code, self.early = np.zeros((n, 3), dtype=np.int8), np.zeros((n, 3), dtype=bool)
        self.codemode = np.full(n, UNKNOWN, dtype="U7")
        self.joined = np.zeros(n, dtype=np.int8)
        self.drawn = np.ones(n, dtype=bool)
        self.why = [None] * n
        self.start_mode, self.start_matters, self.notes = None, False, []

    @property
    def worded(self):
        return self.own | self.pre

    def learn(self, machine, learned):
        """A copy with what runs taught laid over it (design 4.5, steps 3, 5 and 6).  learned:
        [(b, type number)]: from the boundary in front of vertex b (a move's first vertex, or the
        record in front of it) the machine was on that type; it holds to the scan's next switch
        outside every condition, and no other change is taken to lie between."""
        out = copy.copy(self)
        for name in ("modes", "numbers", "pre", "hidden", "after"):
            setattr(out, name, getattr(self, name).copy())
        out.why = list(self.why)
        n = len(out.modes)
        sure = np.nonzero(out.mark & 1)[0]
        laid = [int(b) for b, _ in learned or () if 0 <= int(b) < n]
        for b, number in sorted(learned or ()):
            b = int(b)
            if not 0 <= b < n:
                continue
            d = b
            while d < n - 1 and not out.drawn[d]:               # the records in front of a move are its boundary too
                d += 1
            k = np.searchsorted(sure, d + 1)
            e = int(sure[k]) if k < len(sure) else n
            out.modes[b:e] = machine.types.get(int(number), UNKNOWN)
            out.numbers[b:e] = int(number)
            out.why[b:e] = [None] * (e - b)
            out.pre[b:e] |= out.ahead[b:e]
            out.after[b:e] = np.where(out.after[b:e] == 0, out.mid[b:e], out.after[b:e])
            out.hidden[b:e] = False
        if laid and out.harm is not None:
            # the machine changed its type where the text has no change: from there on the text cannot tell
            # where the preview's X Y Z are the machine's again, and every reason counts as it did
            out.harm = out.harm.copy()
            out.harm[min(laid):] = np.stack([out.before, out.mid, out.after], axis=1)[min(laid):]
        return out


def timeline(machine, scan, rec, lines, kinds, laid=None):
    """From the scan of a program's text to what a Plan takes (design 4.2 to 4.4): the ONE way from
    kmotion_kinscan's scan() to the poses.

    machine   the Machine; its types say what X Y Z are under each type number
    scan      kmotion_kinscan.scan(program, cfg, start_type=the live type, ...)
    rec, lines, kinds   the record: record_nine(), its line numbers and vertex kinds
    laid      the scan laid on the record, if the caller has it already; else it is made here:
              kmotion_kinscan.lay(scan, lines, kinds, moves=move_numbers(rec, lines, kinds))
    Returns a Timeline: Plan(machine, timeline=...)."""
    import kmotion_kinscan as ks                              # standard library only; the one place the two modules meet

    def mode(number):
        return UNKNOWN if number is None else machine.types.get(number, UNKNOWN)

    if laid is None:
        laid = ks.lay(scan, [int(x) for x in lines], [int(x) for x in kinds], moves=move_numbers(rec, lines, kinds).tolist())
    n = len(laid.numbers)
    tl = Timeline([mode(t) for t in laid.numbers], numbers=[-1 if t is None else t for t in laid.numbers])
    if n:
        tl.own[:] = np.array(laid.own, dtype=bool).reshape(n, 3)
        tl.pre[:], tl.ahead[:], tl.doubt[:] = (np.array(a, dtype=bool).reshape(n, 3) for a in (laid.pre, laid.ahead, laid.doubt))
    codes = {None: 0}
    for name in ("before", "mid", "after"):
        col = getattr(tl, name)
        for v, reason in enumerate(getattr(laid, name)):
            if reason is not None:
                if reason not in codes:
                    codes[reason] = len(tl.reasons)
                    tl.reasons.append(reason)
                col[v] = codes[reason]
    harm = getattr(laid, "harm", None)
    if harm is not None:
        tl.harm = np.zeros((n, 3), dtype=np.int16)
        for v, three in enumerate(harm):
            for k, reason in enumerate(three):
                if reason is not None:
                    if reason not in codes:
                        codes[reason] = len(tl.reasons)
                        tl.reasons.append(reason)
                    tl.harm[v, k] = codes[reason]
    tl.joints_stay = bool(getattr(scan, "g434", True))
    tl.for_good = {codes[r] for r in ks.FOR_GOOD if r in codes}
    for v in range(n):
        if laid.hidden[v] is not None:
            tl.hidden[v], tl.stands[v], tl.via[v] = True, laid.hidden[v], mode(laid.via[v])
        if laid.code[v] is not None:
            tl.coded[v], tl.code[v], tl.early[v], tl.late[v] = True, laid.code[v], laid.early[v], laid.late[v]
            tl.codemode[v] = mode(laid.codetype[v])
    tl.turned[:], tl.switch[:], tl.mark[:], tl.joined[:] = laid.turned, laid.switch, laid.mark, laid.joined
    tl.through = [tuple(int(t) for t in way) for way in getattr(laid, "through", ())] or [()] * n
    tl.drawn = np.asarray(kinds).reshape(n) <= LAST_DRAWN_KIND
    tl.why = list(laid.why)
    tl.start_mode, tl.start_matters = mode(scan.start_type), bool(scan.start_matters)
    tl.notes = list(scan.notes) + list(laid.notes)
    return tl


Stretch = collections.namedtuple("Stretch", "first last change reason message line number")
Stretch.__doc__ = """Vertices first .. last of a record that nothing is cut at or into (Poses.stretches); the last
one may be known again: the move into it began where nothing was known, the tool only appears there.

message  the Stock's message that says it: 4 the text does not tell the type (reason: kmotion_kinscan's
         WHY_P, WHY_COND, WHY_FILE, WHY_LONG, WHY_TEXT); 3 a type the model does not know (number);
         5 the preview's X Y Z are not the machine's (reason: kmotion_kinscan's MESSAGE5, or WHY_ARC,
         WHY_HIDDEN, WHY_OFFSET, WHY_RECORD, WHY_START, WHY_DOUBT)
change   the vertex the machine stood at when it changed its type (-1: in front of the record); line:
         the line of that change in the text (0: none)"""


class _Resync:
    def __init__(self, true, start, known, whole):
        self.true, self.start, self.known, self.whole = true, start, known, whole
        self.stretches = []


def _resync(machine, rec, tools, tl, first=None, frac=None, kinds=None, begin=None, at=None):
    """resynchronise() for a Timeline.  begin: Plan.start; at: (b, nine values) - the status's point
    for the step into vertex b where the vertex before it is not known (design 4.5, step 3)."""
    N = len(rec)
    true = np.array(rec, dtype=np.float64)
    start = true.copy()
    start[1:] = true[:-1]
    modes = tl.modes
    okmode = modes != UNKNOWN
    known = okmode.copy()
    whole = np.ones(N, dtype=bool)
    whole[1:] = okmode[:-1]
    out = _Resync(true, start, known, whole)
    if not N:
        return out
    if first is None:
        first, frac = np.arange(N, dtype=np.int64) - 1, np.ones(N)
    drawn = tl.drawn if kinds is None else np.asarray(kinds) <= LAST_DRAWN_KIND
    arc = np.zeros(N, dtype=bool) if kinds is None else np.asarray(kinds) == 2
    rot = [NINE.index(ch) for ch in machine.letters() if ch in "ABC"]
    tag = np.zeros(N, dtype=np.int32)
    tags = [None]
    harm = np.stack([tl.before, tl.mid, tl.after], axis=1) if tl.harm is None else tl.harm
    good = np.zeros(N, dtype=bool)
    for code in tl.for_good:
        good |= np.any(harm == code, axis=1)
    event = np.zeros(N, dtype=bool)                           # where a record that is right can stop being so
    event[1:] = (modes[1:] != modes[:-1]) | tl.hidden[1:] | np.any(tools[1:, :3] != tools[:-1, :3], axis=1)
    event |= tl.joined == 2
    event[0] = True
    if at is not None:
        event[int(at[0])] = True
    events = np.nonzero(event)[0]
    oks = np.nonzero(okmode)[0]

    delta, lost = [0.0, 0.0, 0.0], [False, False, False]
    state = {"cur": 0, "origin": (-1, 0), "spoiled": False, "gone": False, "suspect": False}

    def clean():
        return not (lost[0] or lost[1] or lost[2]) and max(abs(delta[0]), abs(delta[1]), abs(delta[2])) <= DELTA_EPS

    def lose(message, reason, number=None, line=None, new=False, axes=(0, 1, 2)):
        """These axes (all three) are not known from here; the record's number stands for them.  A
        stretch in which an axis is not known already goes on under the reason it began with, unless
        the new one is of another kind (new)."""
        if new or not (lost[0] or lost[1] or lost[2]):
            tags.append((message, reason, state["origin"][0], state["origin"][1] if line is None else line, number))
            state["cur"] = len(tags) - 1
        for a in axes:
            delta[a], lost[a] = 0.0, True

    def hit(code):
        """Something the preview's own X Y Z fed into: harmless while they are the machine's.  (Where the
        text itself shows that they are - every one worded absolutely since the last change of type - the
        reason is not in harm, and does not come here.)"""
        if code and not clean():
            lose(5, tl.reasons[code], new=code in tl.for_good)
            state["spoiled"] = True
            state["gone"] = state["gone"] or code in tl.for_good

    def whole_turn(angle):
        return abs(math.remainder(angle, 360.0)) < 1e-9

    v = 0
    while v < N:
        if v and clean() and not state["suspect"]:            # right up to the next place that can change it
            k = np.searchsorted(events, v)
            if k == len(events):
                break
            v = int(events[k])
        u = v - 1
        if u < 0:
            if begin is not None:
                p, offs, mode_u = (np.array(begin[0], dtype=np.float64), _offsets_nine(begin[1], 1)[0], begin[2])
            else:
                p, offs, mode_u = true[0].copy(), tools[0], tl.start_mode or modes[0]
            ip = [float(x) for x in p[:3]]                     # the interpreter's own point: the parse began there
            loose = begin is None and bool(tl.pre[0].any() or tl.ahead[0].any() or tl.doubt[0].any() or tl.turned[0])
        else:
            p, offs, mode_u, loose = true[u].copy(), tools[u], modes[u], False
            ip = [float(x) for x in rec[u, :3]]
        if modes[v] == UNKNOWN:                               # nothing is known to the end of such a stretch
            k = np.searchsorted(oks, v)
            w = int(oks[k]) if k < len(oks) else N
            state["origin"] = (u, int(tl.switch[v]))
            number = int(tl.numbers[v])
            lose(3 if tl.why[v] is None and number >= 0 else 4, tl.why[v], number if number >= 0 else None, new=True)
            tag[v:w] = state["cur"]
            if good[v:w].any():
                state["gone"] = True
                v = v + int(np.argmax(good[v:w]))
                break
            v = w
            continue
        if tl.joined[v] == 2:                                 # two runs of a line as one move, a change between them:
            w = v                                             # which vertex the change lies at the record does not tell
            while w < N and tl.joined[w] == 2:
                w += 1
            state["origin"] = (u, int(tl.switch[v]))
            lose(5, WHY_TWICE, new=True)
            known[v:w] = False
            tag[v:w] = state["cur"]
            v = w
            continue
        state["spoiled"] = False
        shift = tools[v] - offs
        moved = bool(np.any(shift[:3] != 0.0))
        handed = at is not None and int(at[0]) == v and (mode_u == UNKNOWN or lost[0] or lost[1] or lost[2])
        skip = [False, False, False]                          # axes worded in front of a tool offset code that moved them
        if handed:                                            # the status's point, in the coordinates of this vertex
            p = np.array(at[1], dtype=np.float64)
            delta[:] = [float(p[a]) - (ip[a] - float(shift[a])) for a in range(3)]
            lost[:] = [False, False, False]
            state["origin"] = (u, int(tl.switch[v]))
            sound = True
        else:
            hit(int(harm[v, 0]))
            angles = {ch: p[3 + k] + offs[3 + k] for k, ch in enumerate("ABC")}
            strokes = {ch: p[6 + k] + offs[6 + k] for k, ch in enumerate("UVW")}
            flat = all(whole_turn(angles[NINE[c]]) for c in rot) and not (loose and tl.turned[0]) and \
                not (machine.strokes and any(strokes.values()))
            target = tl.via[v] if tl.hidden[v] else modes[v]
            if target != mode_u:                              # rule 1: the machine reads its position again
                if target == UNKNOWN or mode_u == UNKNOWN:
                    if not (lost[0] and lost[1] and lost[2]):
                        lose(5, WHY_HIDDEN, line=int(tl.switch[v]))
                elif not flat:
                    if loose:
                        state["origin"] = (u, int(tl.switch[v]))
                        lose(5, WHY_START)
                    elif lost[0] or lost[1] or lost[2]:            # the new X Y Z are made of all three old ones
                        lose(5, None)
                    else:
                        tip = machine.tip_from_tip(p[:3], angles, strokes) if mode_u == TIP else \
                            machine.tip_from_slides(p[:3], angles, tool_offset=offs[:3])
                        q = machine.tipcoords_from_tip(tip, angles, strokes) if target == TIP else \
                            machine.slides_from_tip(tip, angles, tool_offset=offs[:3])
                        p[:3] = q
                        delta[:] = [float(q[a]) - ip[a] for a in range(3)]
                        state["origin"] = (u, int(tl.switch[v]))
            if moved:                                         # the tool offset changed on the way
                ip = [ip[a] - float(shift[a]) for a in range(3)]
                # Where the code came, among the moves the record does not hold: the text says it (coded).
                # level: every rotary axis stood at a whole turn there; told: the angles there are known.
                # A machine with strokes (5axiskins' W, maxkins' U V W) too: the stroke a pose has is added
                # to its tip and taken off again on the way back (rule 7 below), so its value at the code
                # cancels (build 3: random programs against the compiled head modules, check_poses part 8)
                coded = bool(tl.coded[v])
                there, early = dict(angles), [bool(tl.pre[v, a] or tl.ahead[v, a]) for a in range(3)]
                if coded:
                    early, level, told = [bool(tl.early[v, a]) for a in range(3)], True, True
                    for c in rot:
                        s = int(tl.code[v, c - 3])
                        if s == 0:
                            there[NINE[c]] = 0.0
                        elif s == 3 and not drawn[v]:         # the record vertex stands where the code came
                            there[NINE[c]] = float(rec[v, c] + tools[v, c])
                        elif s == 2 or (loose and tl.turned[0]):
                            level = told = False
                            continue
                        if not whole_turn(there[NINE[c]]):
                            level = False
                    plain, tipped = target == SLIDES, target == TIP and told
                    if tl.joints_stay and plain and not level and tl.codemode[v] != SLIDES:
                        # Under slide coordinates the code moves no slide.  But the TEXT is on tip coordinates
                        # at the code (a change to them and back while the machine stands): master's
                        # interpreter may have read its own point again there, by its own type.  Whether it
                        # did, the first move behind shows; among moves the record does not hold, nothing does
                        plain = not (tl.late[v] or tl.turned[v] or tl.pre[v].any() or tl.ahead[v].any() or tl.doubt[v].any())
                        state["suspect"] = plain and not tl.hidden[v]
                else:                                         # no code in the text: somewhere on the way
                    level = flat and not tl.turned[v]
                    plain, tipped = target == mode_u == SLIDES, target == mode_u == TIP and not tl.turned[v]
                # A LinuxCNC whose status has no kins_type (2.9, 2.10, linuxcnc-dev): neither its interpreter nor
                # its motion reads the position again at a tool offset code.  Under slide coordinates the code moves
                # no slide there either, and what follows holds as it does on master.  But under TIP coordinates
                # the position stays and it is the joints that go (GUI run 7d): no number of X Y Z changes but by
                # the offset, in the preview as on the machine, and every delta stays
                on_tip = not tl.joints_stay and (tl.codemode[v] != SLIDES if coded else target == mode_u == TIP)
                if on_tip and not level:
                    if target == TIP and (not coded or tl.codemode[v] == TIP):
                        p[:3] -= shift[:3]
                    else:                                     # the code and the vertex are on different coordinates
                        state["origin"] = (u, int(tl.switch[v]))
                        lose(5, WHY_OFFSET)
                        skip = early
                # Under slide coordinates a code moves no slide, at any angle.  A hidden change on the way does
                # not alter that where the text has slide coordinates in force at every code of the way:
                # whether that change is harmless is looked at below, by the angles it came at
                elif level or (plain and (not tl.hidden[v] or (coded and tl.codemode[v] == SLIDES))):
                    p[:3] -= shift[:3]                        # the joints stay, and so does every delta
                elif tipped and not tl.hidden[v]:
                    if lost[0] or lost[1] or lost[2]:
                        lose(5, None)
                        skip = early
                    else:                                     # rule 7: the tip goes along the tool by the change
                        tip = machine.tip_from_tip(p[:3], there, strokes)
                        s = machine.slides_from_tip(tip, there, tool_offset=offs[:3]) - shift[:3]
                        q = machine.tipcoords_from_tip(machine.tip_from_slides(s, there, tool_offset=tools[v, :3]),
                                                       there, strokes)
                        jump = [float(q[a]) - (float(p[a]) - float(shift[a])) for a in range(3)]
                        p[:3] = q
                        delta[:] = [float(q[a]) - ip[a] for a in range(3)]
                        state["origin"] = (u, int(tl.switch[v]))
                        # An axis a move worded in front of the code was right there and jumped with it.  The
                        # record holds the number of before for sure only where the renderer wrote it at its
                        # own point (a record vertex, no move behind the code); else master's interpreter may
                        # have read the point again, and which of the two it is the record does not tell
                        stale = (coded and not drawn[v] and not tl.late[v]) or not tl.joints_stay   # (without kins_type no
                                                                                 # interpreter reads its point again)
                        for a in range(3):
                            if early[a] and abs(jump[a]) > DELTA_EPS:
                                skip[a] = True
                                if stale:
                                    delta[a] = jump[a]
                                else:
                                    lose(5, WHY_OFFSET, axes=(a,))
                else:
                    state["origin"] = (u, int(tl.switch[v]))
                    lose(5, WHY_OFFSET)
                    skip = early
            p[3:] -= shift[3:]
            sound = not (lost[0] or lost[1] or lost[2])       # the step into v begins at a point that is known
            if tl.hidden[v]:
                hit(int(harm[v, 1]))
                if not state["spoiled"]:
                    for a in range(3):
                        if tl.ahead[v, a] and not skip[a]:
                            delta[a], lost[a] = 0.0, False
                harmless = not machine.strokes
                for c in rot:
                    s = int(tl.stands[v, c - 3])
                    if s == 2 or (s == 1 and not (whole_turn(angles[NINE[c]]) and not (loose and tl.turned[0]))):
                        harmless = False
                if not harmless:                              # the machine changed its type somewhere else, at an angle
                    state["origin"] = (u, int(tl.switch[v]))
                    lose(5, WHY_HIDDEN)
        if moved and handed:
            ip = [ip[a] - float(shift[a]) for a in range(3)]
        start[v] = p
        whole[v] = sound and not (lost[0] or lost[1] or lost[2])
        hit(int(harm[v, 2]))
        if state["gone"]:
            break
        point = not drawn[v]
        words = [bool(tl.pre[v, a] or (point and tl.own[v, a])) and not skip[a] for a in range(3)]
        own = [bool(tl.own[v, a]) and not point and not arc[v] and not state["spoiled"] for a in range(3)]
        for a in range(3):
            if tl.doubt[v, a] and abs(delta[a]) > DELTA_EPS:
                lose(5, WHY_DOUBT, axes=(a,))
            if tl.joined[v] and own[a] and abs(delta[a]) > DELTA_EPS:     # how far along its own run a vertex is, is not told
                lose(5, WHY_TWICE, axes=(a,))
            if words[a] and not state["spoiled"]:
                delta[a], lost[a] = 0.0, False
        if arc[v] and (state["suspect"] or not clean()):
            lose(5, WHY_ARC)
        e = v
        if not point:
            while e + 1 < N and first[e + 1] == u:            # the renderer's cut of a turning move
                e += 1
        # rules 2 and 4: an axis nobody worded holds the stale number in the record, or the one master's
        # interpreter read again at its G43.4; anything else is a move this book-keeping does not know
        for a in range(3):
            if lost[a] or own[a] or words[a] or skip[a] or tl.doubt[v, a]:
                continue
            tol = 2e-6 * max(1.0, abs(ip[a]), abs(rec[e, a]))
            if state["suspect"]:                              # the number of before, or the record is another's
                if abs(rec[e, a] - ip[a]) > tol:
                    lose(5, WHY_RECORD)
                    break
                continue
            if abs(delta[a]) <= max(DELTA_EPS, 2.0 * tol) or abs(rec[e, a] - ip[a]) <= tol:
                continue
            if abs(rec[e, a] - ip[a] - delta[a]) <= tol:
                if point:
                    delta[a] = 0.0
                else:
                    own[a] = True
            else:
                lose(5, WHY_RECORD)
                break
        if not point:
            state["suspect"] = False
        bad = lost[0] or lost[1] or lost[2]
        for i in range(v, e + 1):
            t = float(frac[i])
            for a in range(3):
                true[i, a] = rec[i, a] + ((1.0 - t) * delta[a] if own[a] else delta[a])
            if i > v:
                start[i] = true[i - 1]
                whole[i] = not bad
            if i == e:
                for a in range(3):
                    if own[a]:
                        delta[a], lost[a] = 0.0, False
                bad = lost[0] or lost[1] or lost[2]
            if bad:
                known[i] = False
            if bad or not whole[i]:
                tag[i] = state["cur"]
        v = e + 1
    if state["gone"]:                                         # the work offset itself is another from here on
        known[v:] = False
        whole[v:] = False
        tag[v:] = state["cur"]
    # nothing is cut at these vertices, or into them (a record vertex has no move into it: the tool stands there)
    bad = np.nonzero(~known | (~whole & np.asarray(drawn, dtype=bool)))[0]
    if len(bad):
        cut = np.nonzero((np.diff(bad) != 1) | (tag[bad[1:]] != tag[bad[:-1]]))[0] + 1
        for part in np.split(bad, cut):
            message, reason, change, line, number = tags[int(tag[part[0]])] or (4, None, -1, 0, None)
            out.stretches.append(Stretch(int(part[0]), int(part[-1]), change, reason, message, line, number))
    return out


def resynchronise(machine, rec, modes, tools, worded=None, first=None, frac=None, kinds=None, start=None, at=None):
    """The record as the machine will show it (design 4.4).

    At a change of the kinematics type the machine stands still, keeps its joints and reads its
    position again under the new type, while LinuxCNC's preview goes on from the number it had.
    So behind a change at an angle the record is right only in the axes the program has worded
    since.  Kept per axis X Y Z: delta = what the machine shows less the record, or "not known".

      1  at the change, delta = the model's inverse of the tip under the new coordinates, at the
         same joints and tool offset, less the record; in front of the first vertex the point is
         the machine's own when the program was loaded (start)
      2  an axis nobody words keeps its delta: the machine shows the record's number plus delta
      3  a plain absolute move that words an axis ends right in it; along that move the record is
         off by (1 - t) delta, t from moves_of()
      4  master's G43.4 may have read the interpreter's point again: an axis nobody worded then
         holds the new number in the record instead of the stale one, and is right from that move on
      6  while a delta is not zero, a line the preview's own X Y Z feed into (an incremental move, a
         canned cycle, G28, a value read from the position, an arc, a change of type where the record
         has no vertex) leaves all three not known, each until the end of a plain absolute move that
         words it; after G10 L20, G92 or G52 to the end of the program.  The same holds behind a
         stretch whose type is not known
      7  a tool offset that changes under tip coordinates at an angle: the joints stay, the tip goes
         along the tool; delta from the slides of the old tip with the old offset

    rec     (N, 9) float64, record_nine()
    modes   a Timeline (timeline()), or (N,) TIP / SLIDES / UNKNOWN with worded (N, 3) bool: which of
            X Y Z the move into each vertex words (None: all three)
    tools   (N, 9) the tool offset in force at each vertex
    first, frac   moves_of(), or None;  kinds: the record's vertex kinds, or None (every vertex a line)
    start   Plan.start;  at: (b, nine values), the status's point for map_tail()

    Returns true (N, 9): the nine values the machine will show at each vertex; start (N, 9): where
    the step into vertex i begins, in the coordinates of vertex i (vertex i - 1 itself, or after a
    change its re-expression: the pose of rule 5); known (N,): False where nothing can be cut."""
    rec = np.asarray(rec, dtype=np.float64).reshape(-1, 9)
    tl = modes if isinstance(modes, Timeline) else Timeline(np.asarray(modes).reshape(-1), worded)
    r = _resync(machine, rec, _offsets_nine(tools, len(rec)), tl, first, frac, kinds, start, at)
    return r.true, r.start, r.known


def move_numbers(rec, lines, kinds):
    """The program move each vertex of the record belongs to, (N,) int64 from 0 (design 4.5, step 1):
    an arc's chords and the renderer's cut of a turning move are one move; a jump, dwell or tool
    change record goes with the move after it.  A change of the kinematics type lies at a boundary
    between two moves: in front of the first vertex of one."""
    first, _ = moves_of(rec, lines, kinds)
    N = len(first)
    lines, kinds = np.asarray(lines).reshape(N), np.asarray(kinds).reshape(N)
    drawn = kinds <= LAST_DRAWN_KIND
    opens = np.ones(N, dtype=bool)
    if N > 1:
        same = drawn[1:] & drawn[:-1] & (lines[1:] == lines[:-1]) & (kinds[1:] == kinds[:-1]) & \
            ((kinds[1:] == 2) | (first[1:] != np.arange(N - 1)))
        opens[1:] = drawn[:-1] & ~same
    return np.cumsum(opens) - 1


class Plan:
    """What a program is mapped with, beside its record (design 5.1):

    machine   the Machine, lengths in INCHES as the record's are (Machine.scaled(Settings.scale))
    modes     what X Y Z of the record are: TIP, SLIDES or UNKNOWN for the whole program, or one
              of them per vertex (N entries) with worded (N, 3) bool: which of X Y Z each vertex's
              move words, None: all three (a program of plain absolute moves)
    timeline  a Timeline (timeline()): the scan of the program's text laid on the record; it takes
              the place of modes and worded
    piece     STOCK_PIECE in inches; angle: STOCK_ANGLE in degrees (0: no pieces by that rule)
    letters   the rotary letters of [TRAJ] COORDINATES, e.g. "AC", and the machine's stroke letters among
              them (5axiskins' W): the follow space's columns after X Y Z (follow_space)
    start     the machine's own point when the program was loaded: (the nine values of stat.position
              less stat.tool_offset in the record's units, the nine values of stat.tool_offset in
              them, the coordinates then in force: TIP / SLIDES / UNKNOWN).  None: the record's
              first vertex is taken as that point, under the type the scan began on
    learned   [(vertex, type number)]: what earlier runs taught (design 4.5; Timeline.learn)

    A plan of ONE kind of coordinates (modes a string, nothing else given) is mapped as build 1
    mapped it; everything of stage 4 lies behind timeline_of()."""

    def __init__(self, machine, modes=TIP, worded=None, piece=STOCK_PIECE, angle=STOCK_ANGLE, letters="",
                 start=None, learned=None, timeline=None):
        self.machine = machine
        self.modes = modes
        self.worded = worded
        self.piece = float(piece)
        self.angle = float(angle)
        self.letters = "".join(ch for ch in (letters or "").upper() if ch in "ABCUVW")
        self.start = start
        self.learned = learned
        self.timeline = timeline

    def modes_of(self, n):
        """The coordinates of every vertex, (n,) strings."""
        tl = self.timeline_of(n)
        if tl is not None:
            return tl.modes
        return np.full(n, self.modes, dtype="U7")

    def timeline_of(self, n):
        """The Timeline the record is repaired with, what was learned laid over it; None for a plan
        of one kind of coordinates."""
        tl = self.timeline
        if tl is None:
            if isinstance(self.modes, str):
                if not self.learned and (self.start is None or self.start[2] == self.modes):
                    return None
                tl = Timeline(np.full(n, self.modes, dtype="U7"), self.worded)
            else:
                tl = Timeline(self.modes, self.worded)
        if len(tl.modes) != n:
            raise ValueError("%d modes for %d vertices" % (len(tl.modes), n))
        return tl.learn(self.machine, self.learned) if self.learned else tl


class Poses:
    """What map_poses() returns.  Every array has one row per pose, the same index in all:

    status      (n, 9) float64: X Y Z A B C U V W as the status will show them (X Y Z = position less
                tool offset, in inches): the frame of the DRO, of LinuxCNC's lines and of the executed path
    tips        (n, 3) float32: the tool tip in the work frame              } for the engine:
    directions  (n, 3) float32: tip -> spindle in the work frame, or None   } add_poses(tips, tool, flags,
                when every direction is exactly (0, 0, 1)                   }           directions)
    flags       (n,) int32: the SIMPOSE flags; SIMPOSE_OFF where the coordinates are not known
    vertex      (n,) int64: the record's vertex each pose belongs to (its line, its tool)
    follow      (n, 3 + r) float32: follow_space(status, letters), what a run is followed in
    known       (N,) bool, per VERTEX: False where nothing is cut because the coordinates are not known
    switch      (n,) bool: the pose a change of the coordinates adds in front of the move behind it (design
                4.4, rule 5): the tool stands where the pose before left it (the same tip, the same
                direction, flags 0), and the status's X Y Z are the ones the machine reads there under the
                new type.  The DRO jumps from the pose before to this one: no line of the executed path
    stretches   [Stretch]: the vertices that are not cut and why, for the Stock's messages 3, 4 and 5
    modes       (N,) per VERTEX the coordinates it was mapped under; numbers: (N,) the kinematics type
                numbers, -1 where the text does not tell (None for a plan of one kind of coordinates)"""

    def __init__(self, status, tips, directions, flags, vertex, follow, known, switch=None, stretches=(),
                 modes=None, numbers=None):
        self.status, self.tips, self.directions = status, tips, directions
        self.flags, self.vertex, self.follow, self.known = flags, vertex, follow, known
        self.switch = np.zeros(len(vertex), dtype=bool) if switch is None else switch
        self.stretches, self.modes, self.numbers = list(stretches), modes, numbers

    def __len__(self):
        return len(self.vertex)

    def first_pose(self, v):
        """The index of the first pose of vertex v (of the pose its change of coordinates adds, if any)."""
        return int(np.searchsorted(self.vertex, v))

    def status_tips(self):
        """(n, 3) float32: X Y Z of the status's frame, what StockPart._tips is and the executed path is drawn from."""
        return np.ascontiguousarray(self.status[:, :3], dtype=np.float32)


def piece_counts(machine, start, true, moving, piece=STOCK_PIECE, angle=STOCK_ANGLE):
    """How many pieces the step start[i] -> true[i] is given in, (N,) int64: by its X Y Z length,
    one piece per `piece` (counted in float32 as release 0.1.2 counts it), and by its largest turn
    among the machine's rotary axes, one piece per `angle`; at most MAX_PIECES; 1 where not moving."""
    n = np.ones(len(true), dtype=np.int64)
    if piece > 0:
        length = np.linalg.norm(true[:, :3].astype(np.float32) - start[:, :3].astype(np.float32), axis=1)
        n = np.maximum(n, np.ceil(length / np.float32(piece)).astype(np.int64))
    cols = sorted({NINE.index(ch) for ch in machine.letters() if ch in "ABC"})
    if angle > 0 and cols:
        turn = np.abs(true[:, cols] - start[:, cols]).max(axis=1)
        n = np.maximum(n, np.ceil(turn / angle - 1e-9).astype(np.int64))
    return np.where(moving, np.minimum(n, MAX_PIECES), 1)


def _map_rows(machine, modes, S, T, known):
    """Tips and directions in the work frame, float64, of the rows S (n, 9) with the tool offsets
    T (n, 9), each row by its own coordinates.  The model's angles are the joints: the recorded
    A B C plus the tool offset's; its strokes the recorded U V W plus the offset's (design 5.2).
    A row that is not known keeps its X Y Z and stands upright."""
    n = len(S)
    tips = S[:, :3].copy()
    dirs = np.broadcast_to(Z, (n, 3)).copy()
    for mode in (TIP, SLIDES):
        rows = np.nonzero(known & (modes == mode))[0]
        if not len(rows):
            continue
        s, t = (S, T) if len(rows) == n else (S[rows], T[rows])
        angles = {ch: s[:, 3 + k] + t[:, 3 + k] for k, ch in enumerate("ABC")}
        if mode == TIP:
            strokes = {ch: s[:, 6 + k] + t[:, 6 + k] for k, ch in enumerate("UVW")}
            tips[rows] = machine.tip_from_tip(s[:, :3], angles, strokes)
        else:
            tips[rows] = machine.tip_from_slides(s[:, :3], angles, tool_offset=t[:, :3])
        dirs[rows] = machine.direction_work(angles)
    return tips, dirs


def map_poses(plan, rec, flags, tools=None, lines=None, kinds=None):
    """The poses of a program (design 5.3): its record cut into pieces and mapped through the model.

    plan    a Plan
    rec     (N, 9) the record, record_nine(): X Y Z in inches (position less tool offset), degrees
    flags   (N,) the SIMPOSE flags of each vertex (kmotion_stock.pose_flags): a move into it or not
    tools   the tool offset in force at each vertex, (N, 9) or (N, 3), in the record's units
            (inches, degrees); one offset for all; None: zero
    lines, kinds   the record's line numbers and vertex kinds; needed only where the coordinates
            change inside the program (resynchronise)

    Each step of the record that is a move is given in pieces (piece_counts; then, where a piece
    is longer than REFINE pieces on the work, in that many more: far from a table's axis a small
    turn is a long way).  The nine values are interpolated linearly along it, as LinuxCNC's
    planner does, the last piece ending on the vertex itself; then every pose is mapped by its
    vertex's coordinates.  Any other vertex is one pose.  Returns a Poses.

    Where the coordinates change inside the program the record is repaired first (resynchronise):
    a vertex that is not known gets SIMPOSE_OFF, a known one whose move begins where nothing is
    known gets flags 0 (the tool only appears there), and each change adds the pose of Poses.switch."""
    return _map(plan, rec, flags, tools, lines, kinds, 0, None)


def map_tail(plan, rec, flags, tools, lines, kinds, b, status=None):
    """The poses of the vertices from b on, mapped again (design 4.5, steps 3 and 4): the whole
    record is repaired under the plan as it is now (plan.learned holds what the run just taught),
    and the vertices b .. N - 1 are laid and mapped.  Returns a Poses of those vertices only, as
    map_poses() would give them: Poses.vertex counts in the record, known is of all N.

    The stretch begins at the model's inverse of the tip at vertex b - 1.  Where that vertex is not
    known (a type the model lacks, a stretch not cut) and status is given - the nine values of
    stat.position less stat.tool_offset in the record's units, read under the type vertex b is now
    mapped with - the step into b begins there, and an axis not worded since keeps the status's value."""
    return _map(plan, rec, flags, tools, lines, kinds, int(b), status)


def _map(plan, rec, flags, tools, lines, kinds, begin, status):
    machine = plan.machine
    rec = np.asarray(rec, dtype=np.float64).reshape(-1, 9)
    N = len(rec)
    flags = np.asarray(flags, dtype=np.int32).reshape(N)
    tools = _offsets_nine(tools, N)
    tl = plan.timeline_of(N)
    extra = np.zeros(N, dtype=np.int64)
    stand, stretches, numbers = None, (), None
    if tl is None:                                            # one kind of coordinates: the record is the machine's
        modes = plan.modes_of(N)
        true = np.array(rec, dtype=np.float64)
        start = true.copy()
        start[1:] = true[:-1]
        known = modes != UNKNOWN
        moving = ((flags & SIMPOSE_MOVE) != 0) & known
    else:
        modes, numbers = tl.modes, tl.numbers
        first = frac = None
        if N and lines is not None and kinds is not None:
            first, frac = moves_of(rec, lines, kinds)
        r = _resync(machine, rec, tools, tl, first, frac, kinds, plan.start,
                    None if status is None or not 0 < begin < N else (begin, status))
        true, start, known, stretches = r.true, r.start, r.known, r.stretches
        moving = ((flags & SIMPOSE_MOVE) != 0) & known & r.whole
        stand = known & ~r.whole                              # the tool only appears: its move began where nothing is known
        # A change of coordinates in front of a known vertex gives one pose more, in front of the
        # step's pieces (design 4.4, rule 5): the tool only stands there (flags 0), at start[i],
        # the same tip read again in the new coordinates.
        extra[1:] = (modes[1:] != modes[:-1]) & known[1:] & r.whole[1:]
    moving[:1] = False                                        # nothing travels to the first vertex
    lo = max(begin - 1, 0)                                    # a tail is laid from the vertex before it: the same pieces

    def lay(counts):
        per = (counts + extra)[lo:]
        vertex = np.repeat(np.arange(lo, N, dtype=np.int64), per)
        at = np.cumsum(per) - per                             # the first pose of every vertex
        j = np.arange(len(vertex)) - at[vertex - lo] + 1 - extra[vertex]      # 1 .. count: the piece; 0: a switch's pose
        n = len(vertex)
        S, tips, dirs = np.empty((n, 9)), np.empty((n, 3)), np.empty((n, 3))
        # block by block: laid and mapped all at once, what is made on the way (the rows of both
        # ends of every piece, a matrix per pose and axis) takes a kilobyte a pose
        for a in range(0, n, BLOCK):
            v, piece = vertex[a:a + BLOCK], j[a:a + BLOCK]
            f = (piece / counts[v])[:, None]
            s = start[v] + f * (true[v] - start[v])
            ends = piece == counts[v]
            s[ends] = true[v[ends]]                           # the last piece ends on the vertex, to the bit
            T = tools[v]                                      # (a switch's pose too: start[v] is in the offset of v)
            S[a:a + BLOCK] = s
            tips[a:a + BLOCK], dirs[a:a + BLOCK] = _map_rows(machine, modes[v], s, T, known[v])
        return S, vertex, j, tips, dirs

    counts = piece_counts(machine, start, true, moving, plan.piece, plan.angle)
    S, vertex, j, tips, dirs = lay(counts)
    if plan.piece > 0 and len(S) > 1 and (machine.table or machine.head or machine.strokes):
        piece = (j[1:] >= 1) & moving[vertex[1:]] & known[vertex[:-1]]
        longest = np.zeros(N)
        np.maximum.at(longest, vertex[1:][piece], np.linalg.norm(tips[1:] - tips[:-1], axis=1)[piece])
        more = longest > REFINE * plan.piece
        if more.any():
            again = np.where(more, np.minimum(counts * np.ceil(longest / plan.piece).astype(np.int64), MAX_PIECES), counts)
            if np.any(again != counts):
                S = vertex = j = tips = dirs = None           # not both layings in memory at once
                S, vertex, j, tips, dirs = lay(again)
    out = np.where(known[vertex], flags[vertex], SIMPOSE_OFF).astype(np.int32)
    if stand is not None:
        out[stand[vertex]] = 0
    out[j == 0] = 0
    if begin > 0:                                             # the vertex in front of a tail was laid for its neighbour only
        keep = int(np.searchsorted(vertex, begin))
        S, tips, dirs, out, vertex, j = S[keep:], tips[keep:], dirs[keep:], out[keep:], vertex[keep:], j[keep:]
    upright = bool(np.all(dirs == Z))                         # then the engine gets no direction array, as released
    return Poses(S, tips.astype(np.float32), None if upright else dirs.astype(np.float32), out, vertex,
                 follow_space(S, plan.letters), known, j == 0, stretches, modes, numbers)


# ------------------------------------------------------------------------------- following a run
def _follow_columns(letters):
    """The columns of the nine values after X Y Z: the rotary letters first, then the strokes."""
    letters = (letters or "").upper()
    return [NINE.index(ch) for ch in letters if ch in "ABC"] + [NINE.index(ch) for ch in letters if ch in "UVW"]


def follow_rotary(letters):
    """How many of the follow space's columns after X Y Z are rotary positions (follow_difference)."""
    return sum(ch in "ABC" for ch in (letters or "").upper())


def follow_space(status, letters="", weight=FOLLOW_WEIGHT):
    """The poses in the space a run is followed in (design 5.4), (n, 3 + r + s) float32: X Y Z of the
    status's frame in inches, then the rotary letters (those of [TRAJ] COORDINATES) times weight,
    so that a move that only turns has a length, then the strokes among the letters (U V W, in
    inches as X Y Z), so that a move along the tool by a W word alone has one too.  Without a letter
    it is the X Y Z alone."""
    status = np.asarray(status)
    cols = _follow_columns(letters)
    out = np.empty((len(status), 3 + len(cols)), dtype=np.float32)
    out[:, :3] = status[:, :3]
    for k, c in enumerate(cols):
        out[:, 3 + k] = status[:, c] * (weight if c < 6 else 1.0)
    return out


def follow_point(position, tool_offset, letters="", scale=1.0, weight=FOLLOW_WEIGHT):
    """The status's point in the same space, (3 + r + s,) float32: position less tool offset (the
    status's nine values each, stat.actual_position and stat.tool_offset), X Y Z and the strokes
    times scale (machine units to inches, Settings.scale), the rotary letters times weight."""
    out = [(position[k] - tool_offset[k]) * scale for k in range(3)]
    out += [(position[c] - tool_offset[c]) * (weight if c < 6 else scale) for c in _follow_columns(letters)]
    return np.array(out, dtype=np.float32)


def follow_difference(d, weight=FOLLOW_WEIGHT, rotary=None):
    """A difference "tool less pose" of the follow space, (..., 3 + r + s), with its rotary part
    reduced by whole turns: the status counts a wrapped axis modulo 360 while the record counts on.
    rotary: how many columns after X Y Z are rotary (follow_rotary; None: all of them); the strokes
    behind them are lengths and stay as they are."""
    d = np.asarray(d)
    if d.shape[-1] <= 3:
        return d
    turn = 360.0 * weight
    out = d.copy()
    end = d.shape[-1] if rotary is None else 3 + int(rotary)
    out[..., 3:end] -= turn * np.round(out[..., 3:end] / turn)
    return out


def lines_go_back(lines, lo, hi):
    """The guard on line numbers (design 5.4): whether the record's line numbers from pose lo to
    pose hi go back somewhere, with another line between the two.  Then the number of pose hi's
    line does not say which of the record's lines with that number the status means (another
    subroutine file, a loop, a second call), and the line is believed only when the tool stands
    on it.  False when they only rise, or no other line lies between."""
    part = np.asarray(lines[lo:hi + 1])
    if len(part) < 3:
        return False
    runs = np.concatenate([part[:1], part[1:][part[1:] != part[:-1]]])
    return len(runs) > 2 and bool(np.any(runs[1:] < runs[:-1]))
