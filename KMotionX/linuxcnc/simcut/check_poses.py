# Copyright (c) 2026 DynoMotion Incorporated.  SPDX-License-Identifier: MIT
"""make check-poses: from the preview's record to the poses (kmotion_machine.py: moves_of, map_poses)
and to the shape the engine cuts with them.  numpy and the engine (kmotion_simcut); nothing of
LinuxCNC is imported.

  1  moves_of() finds the renderer's own cut of a turning move again: on records made by a
     stand-in of the renderer's fill() (written from gcode_renderer.cc) for the sphere program,
     for LinuxCNC's boat sample and for moves chosen to be awkward, and on the record AXIS itself
     had of the switching demo xyzac_switchkins.ngc.
  2  The released rule: the sphere program through the new code under KMotionCNC's rule gives, at
     every vertex, the tip and the tool direction of release 0.1.2 and the same exactly upright
     poses, the released count of pieces wherever a step turns no more than STOCK_ANGLE, and on
     the engine a sphere and a post that are round.
  3  Pieces: their count in cases worked by hand; the last piece ends on the vertex to the bit;
     a piece of 2 degrees misses the true arc by r (1 - cos 1 degree); no direction array when
     every pose is upright; a pose the tool only appears at where the coordinates change; the
     follow space.
  6  A shape that must come out of the engine: on a described A table (slide coordinates) a
     square bar is turned round and gets a helical groove with the program's pitch and hand.
     The demos of the three table modules (demos/make_demos.py; `6d` runs these alone), each from
     the record LinuxCNC's own preview parse made of its text (tests/data/demo-records.npz, written
     by demos/record_demos.py) through scan, timeline, Plan and map_poses into the engine: the
     pocket of design walk-through (v) under the identity type, in tip coordinates and in tip
     coordinates with changes of type in its middle is one shape, of the part's width, length and
     depth in the right side; the switching demo's four grooves against the program's helices swept
     by the module's tool direction (tests/check_reference.py); the boats cut over their length
     inside their blocks without a rapid cutting; every pose inside the ini files' limits.
     What the numeric core does not cut yet is shown as "note" (dist/5axis/build2/demos-found.md).

  4  X Y Z across a change of the kinematics type (design 4.4), from a program's text through
     kmotion_kinscan's scan() and lay(), kmotion_machine's timeline(), Plan and map_poses():
     the X Y Z that LinuxCNC's sample xyzac_switchkins_test_3.ngc says its DRO shows after each
     change, and the structure of test_1; random programs on the three table modules against
     LinuxCNC's own compiled kinematics (tests/kins; a machine keeps its joints at a change and
     reads its position again through the other type's forward kinematics) - where the modules
     are not built, against the numbers they gave when tests/data/switch-oracle.npz was written
     (`python3 check_poses.py freeze` writes it again); what cannot be followed (rule 6), worked
     by hand; what a run taught (4.5): a change the text does not show, a tail mapped again.
  5  The switching demo, its text as LinuxCNC had it and the record AXIS had of it, against the
     run a LinuxCNC logged (tests/data/switchkins-run.tsv): every pose the machine showed lies
     on the repaired path, every place its tool had on the work on the engine's tips.
  2  also: a plan of one kind of coordinates gives the arrays of build 1's frozen
     dist/5axis/baseline/kmotion_machine.py to the bit.
  7  Build 2c.  The picture of a program does not depend on the type the machine is on when it is
     opened: the loads of that build's probe (tests/data/build2c-records.npz: AXIS's own record,
     the status and what the GUI's Stock said at each) on type 1 give the poses of the load on
     type 0 from the first feed on, on master's record and on linuxcnc-dev's, which has a tool
     change record for an M61; made-up texts with an offset code, a read of the position or an
     incremental move behind a change, cut where X, Y and Z are worded in front of it and not
     cut and said where they are not, against a machine run by LinuxCNC's compiled module; a
     G53 move where it moves the slides; a tool offset code at an angle on each tree, from the
     numbers two GUI runs measured; and that the programs the tests have, loaded on type 0,
     get the timeline and the poses of the tree as it was before that build
     (dist/5axis/build2c/before), to the bit.
  8  Build 3, the head machines.  Random programs on 5axiskins (its W a stroke along the tool) and
     maxkins (table C, head B; one type) against LinuxCNC's compiled modules, as in 4: every vertex
     of plain programs is known and is the machine's; with traverses the preview does not draw and
     tool offset codes among them, what is given as known is the machine's (and from the record of
     an interpreter that reads its point again).  The dome demos (demos/dome-holes-*.ngc, LinuxCNC
     master's records in tests/data/head-records.npz) through scan, timeline, Plan and map_poses on
     the bridge mill, on max5 and on max5triv's described machine, cut by the engine: nothing lost,
     the dome round, eight holes to their depth along the tool, no rapid that cuts.

A reference never comes from the code under test: it is the stand-in's own book-keeping, the
program's text read by hand, release 0.1.2's code and the modules' formulas
(tests/check_reference.py), LinuxCNC's compiled modules, what LinuxCNC's samples state, what a
running LinuxCNC logged, the frozen copy where "unchanged" is the claim, or geometry.
Each comparison is also shown something wrong, which it must refuse.
"""
import copy
import ctypes
import hashlib
import importlib.util
import json
import lzma
import math
import os
import re
import shutil
import sys
import tempfile
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "tests"))
import check_reference as ref          # noqa: E402
import kmotion_kinscan as ks           # noqa: E402
import kmotion_machine as km           # noqa: E402
import kmotion_simcut as sim           # noqa: E402
from kmotion_machine import SIMPOSE_MOVE as MOVE, SIMPOSE_RAPID as RAPID, SIMPOSE_OFF as OFF, TIP, SLIDES, UNKNOWN   # noqa: E402

DATA = os.path.join(HERE, "tests", "data")
MM = 1 / 25.4
UP = np.array([0.0, 0.0, 1.0])
FAILS = []


def report(text, good):
    print("  %-4s %s" % ("ok" if good else "FAIL", text))
    if not good:
        FAILS.append(text)
    return bool(good)


def refuses(text, good):
    """A comparison shown something wrong: good = it refused."""
    print("  %-4s %s" % ("ok" if good else "FAIL", "refused: " + text if good else "NOT refused: " + text))
    if not good:
        FAILS.append("not refused: " + text)


# ------------------------------------------------------------------------------- stand-ins
WORD = re.compile(r"([XYZABCG])\s*([-+]?\d*\.?\d+)")


def program_moves(text):
    """The end points of a program of plain G0 / G1 lines: (n, 9) values, kinds (0 traverse,
    1 feed) and line numbers.  A few lines of text handling, not an interpreter."""
    pos = dict.fromkeys("XYZABC", 0.0)
    rows, kinds, lines = [], [], []
    motion = 0
    for n, line in enumerate(text.splitlines(), 1):
        words = WORD.findall(re.sub(r"\(.*?\)", "", line).split(";")[0].upper())
        moved = False
        for letter, value in words:
            if letter == "G":
                if float(value) in (0.0, 1.0):
                    motion = int(float(value))
            else:
                pos[letter] = float(value)
                moved = True
        if moved:
            rows.append([pos["X"], pos["Y"], pos["Z"], pos["A"], pos["B"], pos["C"], 0.0, 0.0, 0.0])
            kinds.append(motion)
            lines.append(n)
    return np.array(rows), np.array(kinds), np.array(lines)


def renderer(points, kinds, lines, least=10):
    """The preview's record of a list of program moves, as GCodeRenderer::fill() writes it
    (gcode_renderer.cc): a move in which A, B or C changes becomes ceil(max(largest turn / 10,
    10)) vertices, all nine values interpolated linearly, t p2 + (1 - t) p1, the same line on
    each; any other move one vertex; the first move starts at a jump record (kind 3).  The
    record is float32.  Returns the record read back into float64, kinds, lines, and for every
    vertex the number of the move it belongs to (the book-keeping moves_of() must find again).
    least: the renderer's 10; another number makes a wrong stand-in, which the real record refuses."""
    rows, ks, ls, mv = [points[0]], [3], [lines[0]], [0]
    for i in range(1, len(points)):
        p1, p2 = points[i - 1], points[i]
        dc = float(np.abs(p2[3:6] - p1[3:6]).max())
        steps = int(math.ceil(max(dc / 10.0, least))) if np.any(p1[3:6] != p2[3:6]) else 1
        if steps == 1:
            rows.append(p2)
        else:
            t = (np.arange(1, steps + 1) / steps)[:, None]
            rows.extend(t * p2 + (1.0 - t) * p1)
        ks.extend([kinds[i]] * steps)
        ls.extend([lines[i]] * steps)
        mv.extend([i] * steps)
    return np.array(rows, dtype=np.float32).astype(np.float64), np.array(ks), np.array(ls), np.array(mv)


def moves_wanted(move):
    """first and frac as moves_of() must give them, from the stand-in's move numbers."""
    n = len(move)
    starts = np.nonzero(np.r_[True, move[1:] != move[:-1]])[0]
    size = np.diff(np.r_[starts, n])
    first = np.repeat(starts - 1, size)
    frac = (np.arange(n) - np.repeat(starts, size) + 1) / np.repeat(size, size)
    return first, frac


def misplaced(got, want):
    return int(np.sum((got[0] != want[0]) | (np.abs(got[1] - want[1]) > 1e-12)))


def pose_flags(kinds):
    """SIMPOSE flags of a record's vertices, as kmotion_stock.pose_flags() makes them."""
    kinds = np.asarray(kinds)
    f = np.where(kinds == 0, MOVE | RAPID, np.where(kinds <= 2, MOVE, 0)).astype(np.int32)
    f[0] = 0
    return f


def text_of(name):
    with lzma.open(os.path.join(DATA, name), "rt", errors="replace") as f:
        return f.read()


def ends_of(vertex):
    """The pose that stands on each vertex itself: the last pose of the vertex."""
    return np.nonzero(np.r_[vertex[1:] != vertex[:-1], True])[0]


def cut(lo, hi, poses, diameter, resolution=0.0, wait=600, from_pose=0):
    """The engine's surface after it has cut the poses: points (n, 3) float64, their kind (0 uncut,
    1 cut by a feed, 2 by a rapid), the lattice step it used.  from_pose: the poses in front of it
    have a tool of diameter 0, which cuts nothing (the Stock's spindle tool 0 before the program's
    own tool change)."""
    stock = sim.Stock()
    stock.define(tuple(float(v) for v in lo), tuple(float(v) for v in hi), resolution)
    tool = stock.add_tool_image("", 1.0, (0.0, 0.0, 0.0), float(diameter))
    which = np.full(len(poses), tool, np.int32)
    if from_pose:
        which[:from_pose] = stock.add_tool_image("", 1.0, (0.0, 0.0, 0.0), 0.0)
    stock.add_poses(poses.tips, which, poses.flags, poses.directions)
    t0 = time.time()
    stock.cut_all()
    quiet = 0
    while time.time() - t0 < wait and quiet <= 6:
        stock.wait_idle(500)
        quiet = 0 if stock.busy() else quiet + 1
        time.sleep(0.1)
    parts = [np.frombuffer(bytes(v), dtype=np.uint8).reshape(-1, sim.VERTEX_BYTES) for _, v, _ in stock.take_meshes()]
    V = np.concatenate(parts + [np.zeros((0, sim.VERTEX_BYTES), np.uint8)])      # no surface at all: nothing of the stock is left
    X = np.frombuffer(V[:, :12].tobytes(), dtype=np.float32).reshape(-1, 3).astype(np.float64)
    kind = np.frombuffer(V[:, 12:16].tobytes(), dtype=np.float32)
    print("       the engine: %d poses, lattice step %.4f in, %.1f s, %d surface points%s" % (
        len(poses), stock.resolution_in_use(), time.time() - t0, len(X), ", FAILED" if stock.failed() else ""))
    return X, kind, stock.resolution_in_use()


class rule_off:
    """kmotion_machine with design 4.4 switched off: the record is taken as what the machine shows."""

    def __enter__(self):
        self.keep = km._resync

        def plain(machine, rec, tools, tl, *more, **named):
            true = np.array(rec, dtype=np.float64)
            start = true.copy()
            start[1:] = true[:-1]
            return km._Resync(true, start, tl.modes != UNKNOWN, np.ones(len(rec), dtype=bool))
        km._resync = plain

    def __exit__(self, *exc):
        km._resync = self.keep


# ------------------------------------------------------------------------------- 1: moves_of
def part1(sphere):
    print("1  moves_of(): the renderer's cut of a turning move, found again")
    trivial = lambda n: (np.arange(n) - 1, np.ones(n))        # noqa: E731  every vertex a move of its own
    boat = renderer(*program_moves(text_of("boat-xyzac.ngc.xz")))
    # moves chosen to be awkward: a wrapped axis far from zero whose steps are 10 degrees less a
    # rounding, a turn that is not a multiple of 10, the same short move three times on one line
    # (a loop), a move that only turns, straight moves between
    pts = [[0, 0, 0, 0.3, 0, 0], [1, 0, 0, 1000.3, 0, 0], [2, 0, 0, 2441.7, 0, 0], [2, 1, 0, 2441.7, 0, 0],
           [2, 1, 0, 2471.7, 0, 5], [2, 1, 0, 2501.7, 0, 10], [2, 1, 0, 2531.7, 0, 15], [3, 1, 0, 2531.7, 0, 15],
           [3, 1, 0, 2531.7, 0, -75], [3, 1, 1, 7211.7, 12.5, -75], [0, 0, 0, 7211.7, 12.5, -75]]
    awkward = renderer(np.array([p + [0, 0, 0] for p in pts], float), np.array([0, 1, 1, 0, 1, 1, 1, 1, 0, 1, 0]),
                       np.array([1, 2, 3, 4, 5, 5, 5, 6, 7, 8, 9]))
    for name, (rec, kinds, lines, move) in (("the sphere program", sphere), ("LinuxCNC's boat-xyzac.ngc", boat), ("awkward moves", awkward)):
        want = moves_wanted(move)
        t0 = time.time()
        bad = misplaced(km.moves_of(rec, lines, kinds), want)
        report("%s: %d vertices in %d moves, %d of them cut by the renderer; %d vertices put into another move than the stand-in made (%.2f s)"
               % (name, len(rec), move.max() + 1, int(np.sum(np.bincount(move) > 1)), bad, time.time() - t0), bad == 0)
        refuses("%s with every vertex taken as a move of its own" % name, misplaced(trivial(len(rec)), want) > 0)

    # the answer is kept for the record asked for last, and told apart by the record's values: another record of the
    # same size - the awkward moves with their turns taken out, where every vertex is a move of its own - gets its own
    rec, kinds, lines, move = awkward
    still = rec.copy()
    still[:, 3:6] = 0.0
    kept, other, again = km.moves_of(rec, lines, kinds), km.moves_of(still, lines, kinds), km.moves_of(rec, lines, kinds)
    report("moves_of() asked for a record, for another one of the same size without a turn, and for the first again: the "
           "second has every vertex as a move of its own, the first its moves both times",
           misplaced(other, trivial(len(rec))) == 0 and misplaced(kept, moves_wanted(move)) == 0 and misplaced(again, moves_wanted(move)) == 0)
    refuses("the answer for the first record held for the second's", misplaced(kept, trivial(len(rec))) > 0)

    # the record AXIS had of xyzac_switchkins.ngc (the live probe's).  By hand, from the three
    # program files: of the recorded lines only helix_ac.ngc's 16 (g0 a c) and 19 (g0 x0 y0 z a0
    # c0) turn, by 20 and 45 degrees, so each is 10 vertices; line 17 is the helix, an arc's
    # chords at a fixed angle, each a move of its own, as is everything else.
    z = np.load(os.path.join(DATA, "switchkins-record.npz"))
    rec, lines, kinds = km.record_nine(z["axis_positions"], str(z["letters"])), z["lines"].astype(int), z["kinds"].astype(int)
    run = np.cumsum(np.r_[True, (lines[1:] != lines[:-1]) | (kinds[1:] != kinds[:-1])]) - 1
    turning = np.isin(lines, (16, 19)) & (kinds == 0)
    move = np.where(turning, 0, np.arange(len(rec)) + 1) + np.where(turning, -run, 0)       # one number per run of 16 or 19
    move = np.cumsum(np.r_[True, move[1:] != move[:-1]]) - 1
    sizes = np.bincount(run[turning])
    want = moves_wanted(move)
    got = km.moves_of(rec, lines, kinds)
    report("the record AXIS had of xyzac_switchkins.ngc: %d vertices; lines 16 and 19 are %d runs of %s vertices, each found as one move; "
           "everything else, the helix's %d chords too, a move of its own" % (len(rec), np.sum(sizes > 0), sorted(set(sizes[sizes > 0].tolist())),
                                                                             int(np.sum(kinds == 2))),
           misplaced(got, want) == 0 and np.sum(sizes > 0) == 7 and set(sizes[sizes > 0].tolist()) == {10})
    refuses("that record with every vertex taken as a move of its own", misplaced(trivial(len(rec)), want) > 0)
    # the stand-in itself against LinuxCNC's renderer: that record made again from the ends of
    # its moves (it begins, after a tool change's record, with the jump record of the first move)
    ends = np.nonzero(np.r_[move[1:] != move[:-1], True])[0][1:]

    def again(least):
        made = renderer(rec[ends], kinds[ends], lines[ends], least)[0]
        return len(made), (float(np.abs(made - rec[1:]).max()) if len(made) == len(rec) - 1 else float("inf"))
    n, diff = again(10)
    report("the stand-in makes that record again from the ends of its moves: %d vertices, largest difference %.1e (float32 rounds at 1e-6 here)"
           % (n, diff), diff < 2e-6)
    refuses("a stand-in that cuts a turning move into nine vertices at least (%d vertices for %d)" % (again(9)[0], len(rec) - 1), not again(9)[1] < 2e-6)


# ------------------------------------------------------------------------------- 2: the released rule
def part2(sphere):
    print("2  the released rule: the sphere program under KMotionCNC's rule")
    rec, kinds, lines, _ = sphere
    flags = pose_flags(kinds)
    rec32 = rec.astype(np.float32)
    plan = km.Plan(km.kmotioncnc(), TIP, letters="AB")
    t0 = time.time()
    p = km.map_poses(plan, rec, flags, lines=lines, kinds=kinds)
    took = time.time() - t0
    at = ends_of(p.vertex)
    old = ref.released_tool_direction(rec32[:, 3], rec32[:, 4], rec32[:, 5])
    new = p.directions[at]
    report("%d vertices -> %d poses in %.2f s; at every vertex the tip is the record's X Y Z to the bit" % (len(rec), len(p), took),
           len(at) == len(rec) and np.array_equal(p.tips[at], rec32[:, :3]) and np.array_equal(p.status_tips(), p.tips))
    diff = float(np.abs(new - old).max())
    report("at every vertex the direction is release 0.1.2's tool_direction(): largest difference %.1e (float32 rounds at 6e-8)" % diff, diff < 1e-6)
    up_old, up_new = np.all(old == UP.astype(np.float32), axis=1), np.all(new == UP.astype(np.float32), axis=1)
    report("exactly upright vertices: %d released, %d new, the same ones" % (up_old.sum(), up_new.sum()), up_old.sum() > 0 and np.array_equal(up_old, up_new))
    wrong = km.map_poses(km.Plan(km.described({"ROTARY_HEAD": "A B"}), TIP), rec, flags)
    refuses("the head A, B in place of KMotionCNC's B, A (%.2f off)" % np.abs(wrong.directions[ends_of(wrong.vertex)] - old).max(),
            not np.abs(wrong.directions[ends_of(wrong.vertex)] - old).max() < 1e-6)
    # the count of pieces: release 0.1.2's by the length, and one piece per STOCK_ANGLE of turn
    released = ref.released_pieces(rec32[:, :3], flags, km.STOCK_PIECE)
    turn = np.zeros(len(rec))
    turn[1:] = np.abs(rec[1:, 3:6] - rec[:-1, 3:6]).max(axis=1)
    more = (turn > km.STOCK_ANGLE) & ((flags & MOVE) != 0)
    counts = np.bincount(p.vertex, minlength=len(rec))
    by_angle = np.maximum(released, np.ceil(turn / km.STOCK_ANGLE - 1e-9).astype(np.int64))
    report("pieces: release 0.1.2's count on the %d steps that turn no more than %g degrees; on the other %d one piece per %g degrees "
           "where that is more: %d poses for the release's %d" % ((~more).sum(), km.STOCK_ANGLE, more.sum(), km.STOCK_ANGLE, len(p), released.sum()),
           np.array_equal(counts[~more], released[~more]) and np.array_equal(counts[more], by_angle[more]) and more.sum() > 0)
    no_angle = km.map_poses(km.Plan(km.kmotioncnc(), TIP, angle=0.0), rec, flags)
    report("with STOCK_ANGLE = 0 the count is the release's on every step", np.array_equal(np.bincount(no_angle.vertex, minlength=len(rec)), released))
    refuses("the count without the rule of STOCK_ANGLE, held against the count with it",
            not np.array_equal(np.bincount(no_angle.vertex, minlength=len(rec))[more], by_angle[more]))
    # the shape: the measure of dist/5axis/sphere_check.py (a sphere of radius 1 inch about
    # (0, 0, 1.866025404) on a post of radius 0.5; a 0.25 inch flat end mill; the program's block)
    def measure(poses, wait=600):
        X, kind, _ = cut((-1.1, -1.1, -0.02), (1.1, 1.1, 3.0), poses, 0.25, resolution=0.01, wait=wait)
        r = np.linalg.norm(X - [0.0, 0.0, 1.866025404], axis=1)
        on = (X[:, 2] > 1.15) & (r < 1.06) & (kind > 0.5)
        e = np.abs(r[on] - 1.0)
        rr = np.hypot(X[:, 0], X[:, 1])
        post = (X[:, 2] > 0.05) & (X[:, 2] < 0.80) & (rr < 0.6) & (kind > 0.5)
        e2 = np.abs(rr[post] - 0.5)
        return on.sum(), np.percentile(e, 99), e.max(), post.sum(), np.percentile(e2, 99), e2.max()
    n, e99, emax, n2, p99, pmax = measure(p)
    report("cut by the engine: the sphere is round (%d surface points, radius within %.4f in for 99 of 100 and within %.4f for all) "
           "and so is the post (%d points, %.4f and %.4f)" % (n, e99, emax, n2, p99, pmax),
           n > 50000 and e99 < 0.001 and emax < 0.002 and n2 > 5000 and p99 < 0.001 and pmax < 0.002)
    # the same measure on a wrong cut: the first part of the program with B leaning the other way
    k = int(np.searchsorted(p.vertex, len(rec) // 8))
    part = km.map_poses(km.Plan(km.described({"ROTARY_HEAD": "B A", "ROTARY_B": "-Y"}), TIP), rec[:len(rec) // 8], flags[:len(rec) // 8])
    n, e99, emax, _, _, _ = measure(part)
    refuses("a sphere cut with B leaning the other way (first eighth of the program, %d poses: radius off by up to %.3f in)" % (k, emax), not emax < 0.002)


# ------------------------------------------------------------------------------- 3: pieces
def part3():
    print("3  pieces")
    inch = km.described({"ROTARY_TABLE": "A"}, origin=(0.0, 0.0, 0.0))           # a table about X through the origin
    row = lambda x=0.0, y=0.0, z=0.0, a=0.0, b=0.0, c=0.0: [x, y, z, a, b, c, 0.0, 0.0, 0.0]   # noqa: E731

    def counts(machine, mode, rows, flags, **plan):
        p = km.map_poses(km.Plan(machine, mode, **plan), np.array(rows, float), np.array(flags, np.int32))
        return np.bincount(p.vertex, minlength=len(rows)).tolist(), p
    # by hand, STOCK_PIECE 0.05 inch and STOCK_ANGLE 2 degrees:
    #   0.12 inch                    ceil(0.12 / 0.05) = 3
    #   9 degrees at the same point  ceil(9 / 2) = 5
    #   0.12 inch with 9 degrees     the larger, 5
    #   a dwell's record             1
    #   30 inches                    600, held to 500
    #   10 degrees at the same point 5
    rows = [row(), row(x=0.12), row(x=0.12, c=9), row(x=0.24, c=18), row(x=0.24, c=18), row(x=30.24, c=18), row(x=30.24, c=28)]
    flags = [0, MOVE, MOVE | RAPID, MOVE, 0, MOVE, MOVE]
    got, p = counts(km.kmotioncnc(), TIP, rows, flags)
    report("the count by length and by angle, worked by hand: %s" % got, got == [1, 3, 5, 5, 1, 500, 5])
    report("the pieces carry their vertex's flags, a vertex that is not a move is one pose that is no move",
           np.array_equal(p.flags, np.repeat(flags, got)))
    got, _ = counts(km.kmotioncnc(), TIP, rows, flags, angle=0.0)
    refuses("the count with the rule of STOCK_ANGLE switched off: %s" % got, got != [1, 3, 5, 5, 1, 500, 5])
    #   on the table, slide coordinates, the tool 10 inches above the axis: 10 degrees are 5 pieces
    #   of 2 degrees, each a chord of 20 sin 1 = 0.349 inch on the work: more than 1.5 pieces, so
    #   5 x ceil(0.349 / 0.05) = 35.  At 1 inch a piece of 2 degrees is 0.0349 inch: 5 stay 5.
    got, p = counts(inch, SLIDES, [row(z=10), row(z=10, a=10), row(z=1, a=10), row(z=1, a=20)], [0, MOVE, MOVE | RAPID, MOVE])
    report("far from a table's axis a piece that is long on the work is cut again: %s" % got, got == [1, 35, 180, 5])
    got2, _ = counts(inch, TIP, [row(z=10), row(z=10, a=10), row(z=1, a=10), row(z=1, a=20)], [0, MOVE, MOVE | RAPID, MOVE])
    refuses("the same count for tip coordinates, where nothing moves on the work: %s" % got2, got2 != got and got2 == [1, 5, 180, 5])

    # walk-through (ii): G1 X40 A1440 at Z18 (mm), the table's axis through the work origin at
    # machine (100, 50, 30); the record as the renderer makes it, 144 vertices of 10 degrees
    origin = np.array([100.0, 50.0, 30.0]) * MM
    bar = km.described({"ROTARY_TABLE": "A"}, origin=origin)
    pts = np.array([row(*(origin + [0, 0, 18 * MM])), row(*(origin + [40 * MM, 0, 18 * MM]), a=1440.0)])
    rec, kinds, lines, _ = renderer(pts, np.array([1, 1]), np.array([1, 2]))
    p = km.map_poses(km.Plan(bar, SLIDES, letters="A"), rec, pose_flags(kinds))
    at = ends_of(p.vertex)
    report("the last piece of every step ends on the vertex itself, to the bit (status, tip and direction of %d vertices)" % len(rec),
           np.array_equal(p.status[at], rec)
           and np.array_equal(p.tips[at], bar.tip_from_slides(rec[:, :3], {"A": rec[:, 3]}).astype(np.float32))
           and np.array_equal(p.directions[at], bar.direction_work({"A": rec[:, 3]}).astype(np.float32)))
    q = (p.tips.astype(np.float64) - origin) / MM
    r = np.hypot(q[:, 1], q[:, 2])
    mid = 0.5 * (q[1:] + q[:-1])
    sag = 18.0 - np.hypot(mid[:, 1], mid[:, 2]).min()
    step = np.diff(p.status[:, 3])
    report("G1 X40 A1440 at radius 18 mm: %d poses, pieces of %.3f degrees; every tip at radius %.5f .. %.5f; the straight piece misses "
           "the arc by %.5f mm (18 (1 - cos 1 degree) = %.5f)" % (len(p), step.max(), r.min(), r.max(), sag, 18 * (1 - math.cos(math.radians(1)))),
           len(p) == 721 and abs(step.max() - 2.0) < 1e-9 and abs(step.min() - 2.0) < 1e-9 and np.abs(r - 18.0).max() < 2e-5
           and abs(sag - 18 * (1 - math.cos(math.radians(1)))) < 2e-5)
    k = 90                                                         # an eighth of the way: X5 A180, the tool under the bar
    report("at X5 A180 the tip is (5, 0, -18) mm from the origin as the bar sees it and the tool points down: %s, %s"
           % (np.round(q[k], 4), p.directions[k]), np.abs(q[k] - [5.0, 0.0, -18.0]).max() < 1e-4 and np.array_equal(p.directions[k], [0.0, 0.0, -1.0]))
    wrong = km.map_poses(km.Plan(km.kmotioncnc(), TIP, letters="A"), rec, pose_flags(kinds))
    rw = np.hypot(*((wrong.tips.astype(np.float64) - origin) / MM)[:, 1:].T)
    refuses("the released rule on that record: the tip stays above the bar (it never leaves Y0 Z18)",
            not np.abs(((wrong.tips.astype(np.float64) - origin) / MM)[k] - [5.0, 0.0, -18.0]).max() < 1e-4 and np.abs(rw - 18.0).max() < 2e-5)

    # no direction array when every pose is upright; decided on the directions, not on the angles
    table_c = km.described({"ROTARY_TABLE": "C"}, origin=(1.0, 2.0, 3.0))
    rows = [row(1, 2, 3), row(2, 2, 3, c=123.456), row(2, 3, 3, c=-720.0)]
    p = km.map_poses(km.Plan(table_c, SLIDES), np.array(rows), np.array([0, MOVE, MOVE]))
    q = km.map_poses(km.Plan(km.kmotioncnc(), TIP), np.array(rows), np.array([0, MOVE, MOVE]))
    report("no direction array when every pose is exactly upright: a C table under an upright spindle, and C alone under KMotionCNC's rule",
           p.directions is None and q.directions is None and len(p) == len(q) > 60)
    q = km.map_poses(km.Plan(km.kmotioncnc(), TIP), np.array(rows + [row(2, 3, 3, a=1e-6, c=-720.0)]), np.array([0, MOVE, MOVE, MOVE]))
    refuses("no direction array for a program that leans by a millionth of a degree", q.directions is not None and q.directions.dtype == np.float32)

    # the coordinates per vertex: slides, tip, not known.  By hand, the table at A90 all the way:
    # a conventional A table has turned the work so that the tool, 1 inch above the axis, stands
    # over the work's Y-1 and points along -Y (the right hand about +X takes Z to -Y).  Steps of
    # 0.1 inch are 2 pieces.  At the change to tip coordinates the machine stands still and reads
    # its position again: one pose more with the same tip, which is no move; the move behind it
    # words X Y Z and goes straight on the work from that tip to (0.2, 0, 1), a way of
    # sqrt(0.1^2 + 1 + 1) = 1.4177 inch in 29 pieces.  A vertex of unknown coordinates is given as it is.
    rows = [row(z=1, a=90), row(x=0.1, z=1, a=90), row(x=0.2, z=1, a=90), row(x=0.3, z=1, a=90), row(x=0.4, z=1, a=90)]
    moves = np.array([0, MOVE, MOVE, MOVE, MOVE])
    modes = [SLIDES, SLIDES, TIP, UNKNOWN, UNKNOWN]

    def per_vertex(p):
        n = 29
        line = np.array([0.1, -1.0, 0.0]) + (np.arange(1, n + 1) / n)[:, None] * np.array([0.1, 1.0, 1.0])
        want = np.vstack([[[0, -1, 0], [0.05, -1, 0], [0.1, -1, 0], [0.1, -1, 0]], line, [[0.3, 0, 1], [0.4, 0, 1]]])
        lean = np.array([[0, -1, 0]] * (4 + n) + [[0, 0, 1]] * 2, float)
        return (len(p) == 6 + n and p.vertex.tolist() == [0, 1, 1] + [2] * (n + 1) + [3, 4]
                and p.flags.tolist() == [0, MOVE, MOVE, 0] + [MOVE] * n + [OFF, OFF]
                and np.abs(p.tips - want).max() < 1e-6 and np.abs(p.directions - lean).max() < 1e-7
                and p.switch.tolist() == [False] * 3 + [True] + [False] * (n + 2)
                and np.abs(p.status[3] - [0.1, -1, 0, 90, 0, 0, 0, 0, 0]).max() < 1e-12
                and p.known.tolist() == [True, True, True, False, False])

    p = km.map_poses(km.Plan(inch, modes), np.array(rows), moves)
    report("per vertex: slide coordinates are mapped through the table, tip coordinates are the point itself; where the "
           "coordinates change one pose more with the same tip, which is no move, and the move behind it starts there; a vertex "
           "whose coordinates are not known is given as it is, upright, with SIMPOSE_OFF", per_vertex(p))
    with rule_off():
        refuses("the same with the record taken as the machine's across the change (design 4.4 switched off)",
                not per_vertex(km.map_poses(km.Plan(inch, modes), np.array(rows), moves)))
    q = km.map_poses(km.Plan(inch, TIP), np.array(rows), moves)
    refuses("every vertex of that record read as tip coordinates (%d poses)" % len(q), not per_vertex(q))

    # a word without a motor (5axiskins' W) reaches the model from the record's column and from the
    # tool offset: the reference is the module's formula (tests/check_reference.py), where the point
    # programmed with the W joint at w is the tip with w, and the tip the tool has is the tip with 0
    pivot, T, b, c, w = 5.0, np.array([1.5, -2.0, 3.0]), 25.0, 40.0, 0.5
    five = km.from_module("5axiskins", {"pivot-length": pivot})
    programmed = ref.fiveaxis_tip_work(T, b, c, pivot, 0.0, w)
    rows = np.array([list(programmed) + [0.0, b, c, 0.0, 0.0, 0.3]] * 2)
    offsets = np.array([[0.0] * 8 + [w - 0.3]] * 2)                 # the W joint = the recorded W + the offset's
    p = km.map_poses(km.Plan(five, TIP), rows, np.array([0, MOVE]), tools=offsets)
    want = ref.fiveaxis_tip_work(T, b, c, pivot, 0.0, 0.0)
    off = np.abs(p.tips - want).max()
    report("5axiskins with a W word, tip coordinates: the tip is the module's with the W joint taken as 0 (off by %.1e), the direction the module's"
           % off, off < 1e-6 and np.abs(p.directions - ref.fiveaxis_tool_dir(b, c)).max() < 1e-6)
    q = km.map_poses(km.Plan(five, TIP), rows, np.array([0, MOVE]))
    refuses("the same with the tool offset's W left out (%.2f off)" % np.abs(q.tips - want).max(), not np.abs(q.tips - want).max() < 1e-6)

    # the ends: a program without a vertex, and one that only stands somewhere
    none = km.map_poses(km.Plan(inch, SLIDES, letters="A"), np.zeros((0, 9)), np.zeros(0, np.int32))
    one = km.map_poses(km.Plan(inch, SLIDES, letters="A"), np.array([row(x=1, z=2)]), np.array([0]))
    report("an empty record gives no pose, a record of one vertex one pose",
           len(none) == 0 and none.tips.shape == (0, 3) and none.follow.shape == (0, 4) and none.directions is None
           and len(one) == 1 and one.tips.tolist() == [[1.0, 0.0, 2.0]] and one.status.tolist() == [row(x=1, z=2)])

    # the follow space (design 5.4): X Y Z and the rotary letters of the machine at 0.005 inch a degree
    rec, kinds, lines, _ = renderer(np.array([row(z=2.0), row(z=2.0, a=90.0)]), np.array([0, 0]), np.array([7, 8]))
    p = km.map_poses(km.Plan(inch, SLIDES, letters="A"), rec, pose_flags(kinds))
    length = np.linalg.norm(np.diff(p.follow, axis=0), axis=1)
    report("G0 A90 at one point: %d vertices, %d poses of %.1f degrees; X Y Z stand still and the move is %.3f inch long in the follow "
           "space (90 x 0.005), in pieces of %.4f" % (len(rec), len(p), np.diff(p.status[:, 3]).max(), length.sum(), length.max()),
           len(rec) == 11 and p.follow.shape == (len(p), 4) and p.follow.dtype == np.float32 and abs(length.sum() - 0.45) < 1e-6
           and np.array_equal(p.follow[:, :3], p.status_tips()) and np.ptp(p.follow[:, :3], axis=0).max() == 0.0)
    here = km.follow_point([25.4, 50.8, 76.2 + 10, 45.0 + 720.0, 0, 0, 0, 0, 0], [0, 0, 10, 0, 0, 0, 0, 0, 0], "A", scale=MM)
    d = km.follow_difference(here - p.follow)
    k = int(np.argmin(np.linalg.norm(d[:, 3:], axis=1)))
    report("a status that counts the axis two turns on (A 765 for 45) is found at the pose of A45 once the difference is reduced by whole turns",
           here.dtype == np.float32 and np.allclose(here, [1, 2, 3, 765 * 0.005]) and abs(p.status[k, 3] - 45.0) < 1e-9 and abs(d[k, 3]) < 1e-6
           and np.allclose(d[k, :3], [1, 2, 1]))
    refuses("the same without the reduction", not abs((here - p.follow)[k, 3]) < 1e-6)
    report("without a rotary letter the follow space is X Y Z alone and a difference stays as it is",
           km.follow_space(p.status).shape == (len(p), 3) and km.follow_difference(np.array([1.0, 2.0, 3.0])).tolist() == [1.0, 2.0, 3.0]
           and km.follow_point([1, 2, 3, 4, 5, 6, 0, 0, 0], [0, 0, 1, 0, 0, 0, 0, 0, 0]).tolist() == [1.0, 2.0, 2.0])
    # the guard on line numbers: lines that only rise are taken as today, lines that go back are not
    report("line numbers that only rise, or with no other line between, do not go back; a second call of a subroutine does",
           not km.lines_go_back(np.array([5, 5, 6, 6, 9, 12]), 0, 5) and not km.lines_go_back(np.array([16, 16, 13]), 0, 2)
           and not km.lines_go_back(np.array([7, 7, 7]), 0, 2) and km.lines_go_back(np.array([20, 23, 25, 13, 16]), 0, 4)
           and km.lines_go_back(np.array([17, 19, 20, 23, 16]), 0, 4) and not km.lines_go_back(np.array([17, 19, 20, 23, 16]), 0, 3))
    report("the engine's pose flags are the ones kmotion_machine counts with",
           (km.SIMPOSE_MOVE, km.SIMPOSE_RAPID, km.SIMPOSE_OFF) == (sim.SIMPOSE_MOVE, sim.SIMPOSE_RAPID, sim.SIMPOSE_OFF))


# ------------------------------------------------------------------------------- 6: the bar
def part6():
    print("6  a shape from the engine: a bar on a described A table (ROTARY_TABLE = A, the axis through the work origin; slide coordinates)")
    origin = np.array([100.0, 50.0, 30.0]) * MM                  # the work origin (G54) in machine coordinates, inches
    model = km.described({"ROTARY_TABLE": "A"}, origin=origin)
    # the program, mm from the work origin: a 40 mm square bar along X is turned round to radius 18
    # in 13 turns of 4 mm, then gets a groove of 3 turns with 10 mm pitch at radius 15; 8 mm end mill
    prog = [(-6, 40, 0, 0), (-6, 18, 0, 0), (46, 18, 4680, 1), (46, 40, 4680, 0), (5, 40, 4680, 0), (5, 15, 4680, 1),
            (35, 15, 5760, 1), (35, 40, 5760, 0)]
    pts = np.array([[origin[0] + x * MM, origin[1], origin[2] + z * MM, a, 0, 0, 0, 0, 0] for x, z, a, _ in prog])
    rec, kinds, lines, _ = renderer(pts, np.array([k for _, _, _, k in prog]), np.arange(1, len(prog) + 1))
    p = km.map_poses(km.Plan(model, SLIDES, letters="A"), rec, pose_flags(kinds))
    X, kind, step = cut(origin + np.array([0.0, -20.0, -20.0]) * MM, origin + np.array([40.0, 20.0, 20.0]) * MM, p, 8.0 * MM, resolution=0.005)
    q = (X - origin) / MM                                         # mm from the work origin
    r = np.hypot(q[:, 1], q[:, 2])
    tol = 0.05                                                    # mm: the pieces of 2 degrees miss the arc by 0.003, the lattice
                                                                  # (0.127 mm) holds its surface points far finer than its step
    inner = (q[:, 0] > 1.0) & (q[:, 0] < 39.0)
    report("between X1 and X39 every surface point is on or inside the round bar and not below the groove's bottom: radius %.3f .. %.3f mm "
           "(18 and 15, within %.2f)" % (r[inner].min(), r[inner].max(), tol), r[inner].max() <= 18.0 + tol and r[inner].min() >= 15.0 - tol)
    # the groove's middle at X has turned A = 360 (X - 5) / 10 and stands at the angle atan2(-y, z)
    # = A on the work (a conventional A table); the 8 mm tool's flat bottom reaches 4 mm either
    # side along X, which is 144 degrees of the groove's turn
    turn = (np.degrees(np.arctan2(-q[:, 1], q[:, 2])) - 360.0 * (q[:, 0] - 5.0) / 10.0 + 180.0) % 360.0 - 180.0
    land = inner & (q[:, 0] > 9.5) & (q[:, 0] < 30.5) & (np.abs(turn) > 150.0)
    report("on the land between the groove's turns the bar is round: %d points at radius %.3f .. %.3f" % (land.sum(), r[land].min(), r[land].max()),
           land.sum() > 100 and np.abs(r[land] - 18.0).max() <= tol)
    bottom = inner & (r < 15.0 + tol) & (q[:, 0] > 9.5) & (q[:, 0] < 30.5)
    # ... and no less: a groove that is narrower was cut by a smaller tool.  6 degrees either way
    # are 0.17 mm along X, a little more than the lattice's step
    reach = float(np.abs(turn[bottom]).max())
    report("the groove winds with the program's pitch and hand, and is as wide as the tool: its bottom's %d points reach %.1f degrees either side "
           "of the program's helix (the 8 mm tool spans 144; 138 .. 150 taken)" % (bottom.sum(), reach),
           bottom.sum() > 100 and 138.0 <= reach <= 150.0)
    other = (np.degrees(np.arctan2(q[:, 1], q[:, 2])) - 360.0 * (q[:, 0] - 5.0) / 10.0 + 180.0) % 360.0 - 180.0
    refuses("a groove of the other hand (it would be up to %.0f degrees off)" % np.abs(other[bottom]).max(), not np.abs(other[bottom]).max() <= 150.0)
    sectors = np.histogram(np.degrees(np.arctan2(q[bottom, 1], q[bottom, 2])), bins=36, range=(-180, 180))[0]
    report("the groove goes all the way round (points in every 10 degree sector: fewest %d)" % sectors.min(), sectors.min() > 0)
    # the same program cut with a 6 mm tool: every other measure above still holds, the width not
    X6, _, _ = cut(origin + np.array([0.0, -20.0, -20.0]) * MM, origin + np.array([40.0, 20.0, 20.0]) * MM, p, 6.0 * MM, resolution=0.005)
    q6 = (X6 - origin) / MM
    low = (q6[:, 0] > 9.5) & (q6[:, 0] < 30.5) & (np.hypot(q6[:, 1], q6[:, 2]) < 15.0 + tol)
    turn6 = (np.degrees(np.arctan2(-q6[low, 1], q6[low, 2])) - 360.0 * (q6[low, 0] - 5.0) / 10.0 + 180.0) % 360.0 - 180.0
    reach6 = float(np.abs(turn6).max()) if len(turn6) else 0.0
    refuses("the groove of a 6 mm tool in place of the 8 mm one (its bottom reaches %.1f degrees either side; 108 is 3 mm)" % reach6,
            not 138.0 <= reach6 <= 150.0)
    # the released rule on the same record: the bar stands still and the tool turns about its tip,
    # which stays over the bar's top; its shank sweeps through the bar
    X, kind, step = cut(origin + np.array([0.0, -20.0, -20.0]) * MM, origin + np.array([40.0, 20.0, 20.0]) * MM,
                        km.map_poses(km.Plan(km.kmotioncnc(), TIP, letters="A"), rec, pose_flags(kinds)), 8.0 * MM, resolution=0.005)
    q = (X - origin) / MM
    r = np.hypot(q[:, 1], q[:, 2])[(q[:, 0] > 1.0) & (q[:, 0] < 39.0)]
    left = "nothing of the bar is left" if not len(r) else "radius %.1f .. %.1f mm is left" % (r.min(), r.max())
    refuses("the bar cut by the released rule, which turns the tool and not the work (%s)" % left,
            not (len(r) and r.max() <= 18.0 + tol and r.min() >= 15.0 - tol))


# ------------------------------------------------------------------------------- 4 and 5: stand-ins
KINS_BUILD = os.path.join(HERE, "tests", "kins", "build")
KINSCAN = os.path.join(HERE, "tests", "kinscan")
ORACLE = os.path.join(DATA, "switch-oracle.npz")
TABLE_MODULES = (("xyzac-trt-kins", "XYZAC", ""), ("xyzac-trt-kins", "XYZAC", "identityfirst"), ("xyzbc-trt-kins", "XYZBC", ""),
                 ("xyzbc-trt-kins", "XYZBC", "identityfirst"), ("xyzab_tdr_kins", "XYZAB", ""))
SAMPLE_REMAPS = {"M428": 1, "M429": 0}      # sim.xyzac-trt's remap bodies: G12.1 P1 and G12.1 P0 (sparm=identityfirst)


def items_of(text, remaps=None, offsets=False):
    """[(line, what, value)] of a program of G0 / G1 lines with numbers, G12.1 Pn, G13.1, G43.1 Zn and
    the remapped M codes of LinuxCNC's samples: ("move", (0 or 1, {letter: number})), ("type", n),
    ("tool", z).  A move under G91 carries True as a third value.  G10, G92 and G52 lines are left out;
    with offsets they are items too: ("offset", ("G10" (L20), "G10 L2", "G92" or "G52", {letter: number})), and a
    move with G53 on its line carries "g53" as its third value: its words are machine coordinates.
    A few lines of text handling, not an interpreter."""
    out, motion, inc = [], 0, False
    for n, line in enumerate(text.splitlines(), 1):
        s = re.sub(r"F\s*(#<\w+>|[\d.]+)", "", re.sub(r"\(.*?\)", "", line).split(";")[0].upper())
        if not s.strip() or s.lstrip().startswith("#"):
            continue
        m = re.search(r"G12\.1\s*P(\d+)", s)
        if m or "G13.1" in s:
            out.append((n, "type", int(m.group(1)) if m else 0))
            continue
        m = re.search(r"G43\.1\s*Z([-+]?[\d.]+)", s)
        if m:
            out.append((n, "tool", float(m.group(1))))
            continue
        m = re.match(r"\s*(M42[89])", s)
        if m:
            out.append((n, "type", (remaps or SAMPLE_REMAPS)[m.group(1)]))
            continue
        m = re.search(r"G10|G92|G52", s)
        if m:
            if offsets:
                code = m.group(0)
                if code == "G10" and not re.search(r"L\s*20", s):
                    code = "G10 L2"                             # sets the offset to its words, whatever the point is
                out.append((n, "offset", (code, {letter: float(value) for letter, value in WORD.findall(s[m.end():]) if letter in "XYZ"})))
            continue
        words, g53 = {}, False
        for letter, value in WORD.findall(s):
            if letter != "G":
                words[letter] = float(value)
            elif float(value) in (0.0, 1.0):
                motion = int(float(value))
            elif float(value) in (90.0, 91.0):
                inc = float(value) == 91.0
            elif float(value) == 53.0:
                g53 = offsets
        if words:
            out.append((n, "move", (motion, words, "g53" if g53 else inc)))
    return out


def preview(items, load, tool=0.0, reread=None, number=0, slides=None):
    """The record LinuxCNC's preview makes of such a program.  Its interpreter is not synchronised at
    a change of the kinematics type: it goes on from the numbers it had (rs274ngc_pre.cc).  Its
    renderer (gcode_renderer.cc) does not draw a traverse in front of the first feed or behind a tool
    offset code, writes a jump record (kind 3) where a move does not begin at the last vertex, and
    cuts a turning move by its rule; at a tool offset code X Y Z of the interpreter and of the
    renderer's point change by the old offset less the new one (the machine's position stays).
    load: the nine values the parse begins at (position less tool offset).  Returns the record
    (float32 read back), kinds, lines, the tool offset (N, 9) of every vertex, and the stand-in's
    book-keeping: the item each vertex belongs to and how far along its move it is (0: the jump record).

    reread: master's interpreter where it can evaluate the kinematics (interp_workplane.cc,
    tool_offset_point): at a tool offset code under a type that is not the identity it reads its own
    point again from the joints of that point, reread(point, old length, new length, type number) ->
    the nine values or None; the renderer's point moves by the offset only all the same
    (gcode_renderer.cc, ToolOffset).  number: the type the interpreter begins on.
    slides: master with [RS274NGC] MACHINE_MOVES_IN_MACHINE_FRAME, where a G53 move off the machine's frame is a
    move of the slides (G53.5; interp_workplane.cc, convert_ptp_joints): slides(point, tool length, type number,
    words) -> the nine values the interpreter ends at, or None where G53 is a plain move."""
    lo = np.array(load, dtype=np.float64)
    ip = lo.copy()                                              # the interpreter's own point; lo: the renderer's
    cur, quiet, tl = None, True, float(tool)
    work = WorkOffsets()                                        # an "offset" item computes from the interpreter's own point
    rows, kinds, lines, tools, item, frac = [], [], [], [], [], []

    def add(point, kind, n, k, t):
        rows.append(point.copy())
        kinds.append(kind)
        lines.append(n)
        tools.append([0.0, 0.0, tl, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        item.append(k)
        frac.append(t)

    for k, (n, what, value) in enumerate(items):
        if what == "type":
            number = value
            continue
        if what == "tool":
            lo[2] += tl - value
            again = reread(ip, tl, value, number) if reread is not None else None
            if again is None:
                ip[2] += tl - value
            else:
                ip = np.array(again, dtype=np.float64)
            tl, quiet = value, True
            continue
        if what == "offset":
            work.code(value, ip)
            continue
        motion, words, inc = value
        end = slides(ip, tl, number, words) if inc == "g53" and slides is not None else None
        if end is None:
            end = ip.copy()
            for letter, worded in words.items():
                i = km.NINE.index(letter)
                end[i] = worded + (ip[i] if inc is True else (-tl if i == 2 else 0.0) if inc == "g53" else work.of(letter))
        else:
            end = np.array(end, dtype=np.float64)
        if motion == 0 and quiet:
            lo, ip = end, end.copy()
            continue
        if cur is None or np.any(lo != cur):
            add(lo, 3, n, k, 0.0)
        quiet = False
        turn = float(np.abs(end[3:6] - lo[3:6]).max())
        steps = int(math.ceil(max(turn / 10.0, 10))) if turn > 0.0 else 1
        for j in range(1, steps + 1):
            t = j / steps
            add(t * end + (1.0 - t) * lo, motion, n, k, t)
        lo, cur, ip = end, end.copy(), end.copy()
    rec = np.array(rows, dtype=np.float32).astype(np.float64).reshape(-1, 9)
    return rec, np.array(kinds), np.array(lines), np.array(tools).reshape(-1, 9), np.array(item), np.array(frac)


class WorkOffsets:
    """The work offsets of the stand-ins, where a program has an offset code (items_of(text, offsets=True)), as the
    interpreter computes them (interp_convert.cc, convert_setup and convert_axis_offsets): G10 L20 makes the
    coordinate system's offset the current point less the word, G10 L2 makes it the word, G92 does as G10 L20
    with the G92 offset, G52 sets the G92 offset to its word.  A point is position less tool offset, the record's numbers."""

    def __init__(self):
        self.g5x, self.g92 = {}, {}

    def of(self, letter):
        return self.g5x.get(letter, 0.0) + self.g92.get(letter, 0.0)

    def code(self, value, point):
        code, words = value
        for letter, word in words.items():
            here = float(point[km.NINE.index(letter)])
            if code == "G10":
                self.g5x[letter] = here - self.g92.get(letter, 0.0) - word
            elif code == "G10 L2":
                self.g5x[letter] = word
            elif code == "G92":
                self.g92[letter] = here - self.g5x.get(letter, 0.0) - word
            else:
                self.g92[letter] = word


class Kins:
    """One of LinuxCNC's kinematics modules as tests/kins/build.sh compiled it, UNCHANGED, on a private
    copy of its shared object (a module keeps its state in statics): the entry points motion uses."""

    def __init__(self, module, letters, sparm, folder):
        self.letters = letters
        path = os.path.join(folder, "%s_%d.so" % (module, len(os.listdir(folder))))
        shutil.copyfile(os.path.join(KINS_BUILD, "lib_%s.so" % module), path)
        self.lib = lib = ctypes.CDLL(path)
        dp = ctypes.POINTER(ctypes.c_double)
        lib.h_load.argtypes = [ctypes.c_char_p] * 3
        lib.h_settool.argtypes = [ctypes.c_double] * 3
        lib.h_forward.argtypes = lib.h_inverse.argtypes = [dp, dp]
        lib.fake_setp.argtypes = [ctypes.c_char_p, ctypes.c_double]
        if lib.h_load(b"", sparm.encode(), b"") != 0:
            raise RuntimeError("%s does not load" % module)
        flags = [lib.h_typeflags(k) for k in range(4)]          # bit 1: the identity type, bit 2: the tip type
        self.types = {k: (SLIDES if f & 1 else TIP if f & 2 else UNKNOWN) for k, f in enumerate(flags) if f >= 0}

    def setp(self, pin, value):
        assert self.lib.fake_setp(pin.encode(), float(value)) == 0, pin

    def switch(self, number):
        assert self.lib.h_switch(int(number)) == 0

    def settool(self, length):
        assert self.lib.h_settool(0.0, 0.0, float(length)) == 0

    def forward(self, joints):
        """joints (the module's own order) -> the nine values of the position."""
        j, p = np.zeros(16), np.zeros(9)
        j[:len(joints)] = joints
        dp = ctypes.POINTER(ctypes.c_double)
        assert self.lib.h_forward(j.ctypes.data_as(dp), p.ctypes.data_as(dp)) == 0
        return p

    def inverse(self, position, seed):
        j, p = np.zeros(16), np.array(position, dtype=np.float64)
        j[:len(seed)] = seed
        dp = ctypes.POINTER(ctypes.c_double)
        assert self.lib.h_inverse(p.ctypes.data_as(dp), j.ctypes.data_as(dp)) == 0
        return j[:len(self.letters)].copy()


MASTER = True      # the walk's g434 for a machine_run() that keeps its joints at a tool offset code (master: the status has kins_type)


def machine_run(kins, items, joints, number, tool, tip_type, joints_stay=True, slide_g53=False):
    """What a machine does with the program, by the module's own code: at a change of the type and at
    a tool offset code it stands still, keeps its joints and reads its position again through the
    forward kinematics (master, build 2b's GUI run 7m; joints_stay False: a LinuxCNC without kins_type,
    run 7d - at a tool offset code its position stays and the joints are read again from it); a move goes
    straight in the coordinates of the type in force from where the
    machine is to the worded numbers, the axes not worded staying (slide_g53: a G53 move off the machine's frame
    moves the slides to its words, the others staying - master with [RS274NGC] MACHINE_MOVES_IN_MACHINE_FRAME; only
    its ends are modelled, for a traverse the record does not hold).  Returns {item: (the nine values the
    DRO shows at the move's start, at its end)} - position less tool offset - and a function that gives
    the tool tip on the work at a fraction of an item's move (the tip type's forward of the joints there)."""
    state = {"j": np.array(joints, dtype=np.float64), "type": int(number), "tl": float(tool)}
    kins.switch(number)
    kins.settool(tool)

    def dro():
        p = kins.forward(state["j"])
        p[2] -= state["tl"]
        return p

    spans, how = {}, {}
    work = WorkOffsets()                                        # an "offset" item computes from the machine's point
    for k, (n, what, value) in enumerate(items):
        if what == "offset":
            work.code(value, dro())
        elif what == "type":
            kins.switch(value)
            state["type"] = int(value)
        elif what == "tool":
            world = kins.forward(state["j"])
            kins.settool(value)
            state["tl"] = float(value)
            if not joints_stay:
                state["j"] = kins.inverse(world, state["j"])
        else:
            begin = dro()
            if value[2] == "g53" and slide_g53 and kins.types.get(state["type"]) == TIP:
                seed = state["j"].copy()
                for letter, v in value[1].items():             # the machine's frame is the identity: a letter names its slide
                    state["j"][kins.letters.index(letter)] = v
                spans[k], how[k] = (begin, dro()), (state["type"], state["tl"], seed)
                continue
            end = begin.copy()
            for letter, v in value[1].items():
                i = km.NINE.index(letter)
                end[i] = v + (begin[i] if value[2] is True else (-state["tl"] if i == 2 else 0.0) if value[2] == "g53" else work.of(letter))
            spans[k], how[k] = (begin, end), (state["type"], state["tl"], state["j"].copy())
            world = end.copy()
            world[2] += state["tl"]
            state["j"] = kins.inverse(world, state["j"])

    def tip(k, t):
        (begin, end), (number, tl, seed) = spans[k], how[k]
        world = begin + t * (end - begin)
        world[2] += tl
        kins.switch(number)
        kins.settool(tl)
        j = kins.inverse(world, seed)
        kins.switch(tip_type)
        p = kins.forward(j)
        return p[:3] - [0.0, 0.0, tl]

    return spans, tip


def oracle_case(rng, module, letters, sparm, traverses=False):
    """One random machine and program: pins, the sense, a tool length, where the machine stands when
    the program is loaded (the rotary axes at zero in half of the cases) and on which type, and plain
    absolute feeds that word some of X Y Z and of the rotary letters, between changes of the type
    and, now and then, of the tool offset.  traverses: four moves in ten are G0, which the preview
    does not draw in front of the first feed and behind a tool offset code, and a tool offset code
    may come anywhere, in front of the first move too."""
    prefix, names = km.MODULE_PINS[module]
    pins = {"%s.%s" % (prefix, name): (float(rng.integers(0, 2)) if name == "conventional-directions" else
                                        float(rng.uniform(-40, 40)) if "offset" in name else float(rng.uniform(-80, 80)))
            for name in names}
    types = km.switch_types(module, sparm)
    two = [k for k in sorted(types) if types[k] in (TIP, SLIDES)]
    quarter = lambda lo, hi: round(float(rng.uniform(lo, hi)) * 4) / 4      # noqa: E731  exact in the record's float32

    def angle():
        r = rng.random()
        return 0.0 if r < 0.15 else float(rng.choice([360.0, -360.0])) if r < 0.25 else round(float(rng.uniform(-170, 170)) * 2) / 2

    rotary = letters[3:]
    flat = rng.random() < 0.5
    joints = [quarter(-150, 150) for _ in "XYZ"] + [0.0 if flat else angle() for _ in rotary]
    tool = quarter(5, 120)
    number = now = int(rng.choice(two))
    text, last, moved = ["G21 G90 F1000"], "", False
    for _ in range(int(rng.integers(8, 15))):
        r = rng.random()
        if r < 0.3:
            now = now if r < 0.03 else two[1 - two.index(now)]     # (now and then the type the machine is on already)
            text.append("G12.1 P%d" % now)
            last = "type"
        elif r < (0.45 if traverses else 0.4) and (traverses or (last == "move" and moved)):
            text.append("G43.1 Z%.2f" % quarter(5, 120))
            last = "tool"
        else:
            words = [ch for ch in letters if rng.random() < 0.5] or [str(rng.choice(list(letters)))]
            if not traverses and last == "tool" and not set(words) & set("XYZ"):     # (a move behind the tool offset before the next change)
                words.append("Z")
            motion = "G0 " if traverses and rng.random() < 0.4 else "G1 "
            text.append(motion + " ".join("%s%s" % (ch, angle() if ch in rotary else quarter(-150, 150)) for ch in words))
            last, moved = "move", True
    if last == "tool" or traverses:
        text.append("G1 X%s" % quarter(-150, 150))
    text.append("M2")
    return pins, joints, tool, number, "\n".join(text) + "\n"


def through(machine, text, rec, kinds, lines, tools, start_type, start=None, folder=None, name="p.ngc", ini=None,
            piece=0.0, angle=0.0, learned=None, **scan):
    """From the text to the poses, the way the Stock goes: scan(), timeline() (which lays the scan on the
    record with lay()), Plan, map_poses()."""
    path = os.path.join(folder, name)
    if text is not None:
        with open(path, "w") as f:
            f.write(text)
    sc = ks.scan(path, ini, start_type=start_type, **scan)
    plan = km.Plan(machine, timeline=km.timeline(machine, sc, rec, lines, kinds), start=start, piece=piece, angle=angle,
                   letters=machine.letters(), learned=learned)
    return km.map_poses(plan, rec, pose_flags(kinds), tools, lines, kinds), plan


def oracle_cases(count=15):
    """The random cases, in a fixed order: (module, joint letters, sparm, pins, joints, tool, type, text)."""
    rng = np.random.default_rng(20261208)
    return [(module, letters, sparm) + oracle_case(rng, module, letters, sparm)
            for module, letters, sparm in TABLE_MODULES for _ in range(count)]


def traverse_cases(count=25):
    """The same with traverses the preview does not draw and tool offset codes among them."""
    rng = np.random.default_rng(20261209)
    return [(module, letters, sparm) + oracle_case(rng, module, letters, sparm, traverses=True)
            for module, letters, sparm in TABLE_MODULES for _ in range(count)]


def rereading(kins):
    """preview()'s reread by a compiled module: the joints of the interpreter's point under the old tool
    length, and the position of those joints under the new one."""
    def reread(point, old, new, number):
        if kins.types.get(number) != TIP:
            return None
        kins.switch(number)
        kins.settool(old)
        world = np.array(point, dtype=np.float64)
        world[2] += old
        joints = kins.inverse(world, np.zeros(len(kins.letters)))
        kins.settool(new)
        again = kins.forward(joints)
        again[2] -= new
        return again
    return reread


def slide_moves(kins):
    """preview()'s slides by a compiled module: the slides the interpreter believes in, from its own point,
    those worded set to their words, and the position of that."""
    def slides(point, tl, number, words):
        if kins.types.get(number) != TIP:
            return None
        kins.switch(number)
        kins.settool(tl)
        world = np.array(point, dtype=np.float64)
        world[2] += tl
        joints = kins.inverse(world, np.zeros(len(kins.letters)))
        for letter, v in words.items():
            joints[kins.letters.index(letter)] = v
        again = kins.forward(joints)
        again[2] -= tl
        return again
    return slides


class early_off:
    """kmotion_machine without the rule that an axis worded in front of a tool offset code is not right
    behind it: such an axis is taken as right, as build 2 took it."""

    def __enter__(self):
        self.keep = km.timeline

        def blind(*args, **named):
            tl = self.keep(*args, **named)
            tl.early[:] = False
            return tl
        km.timeline = blind

    def __exit__(self, *exc):
        km.timeline = self.keep


def oracle_truth(cases, folder):
    """By LinuxCNC's compiled modules, for every vertex of every case's record: the nine values the
    machine shows there, the tool tip on the work, the nine values and the tip at the start of the
    vertex's move; and per case where the machine stands at load and the size of the record.  None
    where the modules are not built."""
    if not all(os.path.exists(os.path.join(KINS_BUILD, "lib_%s.so" % m)) for m, _, _ in TABLE_MODULES):
        return None
    status, tips, begins, begintips, sizes, loads, loaded = [], [], [], [], [], [], {}
    for module, letters, sparm, pins, joints, tool, number, text in cases:
        if (module, sparm) not in loaded:
            loaded[module, sparm] = Kins(module, letters, sparm, folder)
        kins = loaded[module, sparm]
        types = km.switch_types(module, sparm)
        assert kins.types == {k: types.get(k) for k in kins.types}, "the types of %s %s" % (module, sparm)
        for pin, value in pins.items():
            kins.setp(pin, value)
        kins.switch(number)
        kins.settool(tool)
        load = kins.forward(joints)
        load[2] -= tool
        items = items_of(text)
        rec, kinds, lines, tools, item, frac = preview(items, load, tool)
        spans, tip = machine_run(kins, items, joints, number, tool, next(k for k in types if types[k] == TIP))
        for v in range(len(rec)):
            begin, end = spans[item[v]]
            status.append(begin + frac[v] * (end - begin))
            tips.append(tip(item[v], frac[v]))
            begins.append(begin)
            begintips.append(tip(item[v], 0.0))
        sizes.append(len(rec))
        loads.append(load)
    return {"status": np.array(status), "tips": np.array(tips), "begins": np.array(begins), "begintips": np.array(begintips),
            "sizes": np.array(sizes), "loads": np.array(loads)}


def live_pins(name):
    """The pins of a module as the live probe read them from a running LinuxCNC (tests/data/live-*.json)."""
    with open(os.path.join(DATA, name)) as f:
        return json.load(f)["snapshots"][0]["pins"]


# ------------------------------------------------------------------------------- 4: across a change of the type
def part4(freeze=False):
    print("4  X Y Z across a change of the kinematics type (design 4.4), from the program's text to the poses")
    tmp = tempfile.mkdtemp()
    try:
        _part4(tmp, freeze)
    finally:
        shutil.rmtree(tmp)


def _part4(tmp, freeze):
    TOL = 5e-4                                                 # mm: the record is float32
    # ---- what LinuxCNC's own sample programs state
    trt_pins = live_pins("live-trt.json")                     # sim.xyzac-trt: y-offset 20, z-offset 10, not conventional
    trt = km.from_module("xyzac-trt-kins", trt_pins, sparm="identityfirst")
    demos, ini = os.path.join(KINSCAN, "trt", "demos"), os.path.join(KINSCAN, "trt", "xyzac-trt.ini")
    own = dict(g13_type=0, tip_type=1, g434=True)

    def sample(name, machine=trt, text=None, folder=demos):
        with open(os.path.join(demos, name)) as f:
            source = f.read() if text is None else text
        rec, kinds, lines, tools, item, frac = preview(items_of(source), np.zeros(9))
        p, plan = through(machine, text, rec, kinds, lines, tools, 0, folder=folder, name=name, ini=ini, **own)
        return p, rec, lines, source

    name = "xyzac_switchkins_test_3.ngc"
    p, rec, lines, source = sample(name)
    said = {m.group(1): [float(x) for x in m.group(2).split()] for m in re.finditer(r"\(debug,([A-F]) expect:([-\d\s]+)\)", source)}
    more = source.replace("m2", "g1 f1000 x20\nm2")              # one move more, so that the last change has a pose

    def test3(p, q):
        e = ends_of(p.vertex)
        sw, sq = np.nonzero(p.switch)[0], np.nonzero(q.switch)[0]
        return (len(said) == 6 and lines.tolist() == [5, 5, 10] and len(sw) == 1 and len(sq) == 2
                and np.abs(p.status[e[1], :3] - said["A"]).max() < 1e-6 and np.abs(p.status[sw[0], :3] - said["C"]).max() < 1e-6
                and np.abs(p.status[e[2], :3] - said["D"]).max() < 1e-6 and np.abs(q.status[sq[1], :3] - said["F"]).max() < 1e-6
                and said["A"] == said["B"] and said["D"] == said["E"]
                and np.abs(p.tips[sw[0]] - p.tips[e[1]]).max() < 1e-6 and np.all(p.known))

    q = sample(name, text=more, folder=tmp)[0]
    report("%s: the X Y Z its debug lines expect after each change at C90 (A %s, C %s, D %s, F %s) are what the status "
           "shows at the vertex, at the pose of the change, and behind it" % (name, said.get("A"), said.get("C"), said.get("D"), said.get("F")),
           test3(p, q))
    with rule_off():
        refuses("the same with design 4.4 switched off", not test3(sample(name)[0], sample(name, text=more, folder=tmp)[0]))
    wrong = km.from_module("xyzac-trt-kins", dict(trt_pins, **{"xyzac-trt-kins.conventional-directions": 1.0}), sparm="identityfirst")
    refuses("the same on a table that turns the conventional way", not test3(sample(name, wrong)[0], sample(name, wrong, more, tmp)[0]))

    # test_1: four plunges at C90, each Z move under the identity type, then under the tip type, and back.
    # By hand from its text: the slides stand at X10 Y0, X0 Y10, X10 Y30, X30 Y10 with C90; under the tip
    # type the machine then shows (y, -x) of them, as test_3's "C expect" says of X10 Y0
    name = "xyzac_switchkins_test_1.ngc"
    p, rec, lines, source = sample(name)

    def test1(p):
        e = ends_of(p.vertex)
        s = p.status[e]
        tip_lines = {10: (0, -10, 0), 18: (10, 0, 2), 26: (30, -10, 0), 34: (10, -30, 2)}
        ok = np.all(p.known) and int(p.switch.sum()) == 8 and p.modes.tolist().count(TIP) == 4
        for v, line in enumerate(lines.tolist()):
            if line in tip_lines:
                ok = ok and p.modes[v] == TIP and np.abs(s[v, :3] - tip_lines[line]).max() < 1e-6
                ok = ok and np.abs(p.tips[e[v], :2] - p.tips[e[v - 1], :2]).max() < 1e-5 \
                    and abs(abs(p.tips[e[v], 2] - p.tips[e[v - 1], 2]) - 2.0) < 1e-5     # the tip goes along the tool only
            else:
                ok = ok and p.modes[v] == SLIDES and np.abs(s[v] - rec[v]).max() < 1e-6       # the slides are the record's own
        far = np.abs(s[:, :2] - rec[:, :2]).max()
        return bool(ok) and abs(far - 40.0) < 1e-6

    report("%s: under the tip type every Z move ends where its text and test_3's rule put it and moves the tip along "
           "the tool only; back under the identity type the slides are the record's own; the record's X Y are up to 40 mm "
           "from the machine's" % name, test1(p))
    with rule_off():
        refuses("the same with design 4.4 switched off", not test1(sample(name)[0]))

    # ---- the oracle: LinuxCNC's compiled modules
    cases, hidden_cases = oracle_cases(), traverse_cases()
    live, more = oracle_truth(cases, tmp), oracle_truth(hidden_cases, tmp)
    if live is not None:
        live.update(("t/" + k, v) for k, v in more.items())      # the cases with traverses the preview does not draw
    if freeze:
        if live is None:
            raise SystemExit("the compiled modules are not there: nothing to freeze")
        np.savez_compressed(ORACLE, **live)
        print("       written: %s" % ORACLE)
    frozen = dict(np.load(ORACLE)) if os.path.exists(ORACLE) else None
    if live is None:
        print("       tests/kins/build has no compiled modules (make check-modules builds them): the machine's numbers "
              "are the frozen ones of %s" % os.path.basename(ORACLE))
    elif frozen is not None:
        same = lambda a, b: all(a[k].shape == b[k].shape and np.abs(a[k] - b[k]).max() < 1e-9 for k in a)      # noqa: E731
        report("the frozen numbers of %s are the ones the compiled modules give today" % os.path.basename(ORACLE), same(live, frozen))
        refuses("the same with the frozen tips a millionth of a millimetre off", not same(live, dict(frozen, tips=frozen["tips"] + 1e-6)))
    truth = live if live is not None else frozen
    if truth is None:
        report("the machine's numbers: neither the compiled modules nor %s" % os.path.basename(ORACLE), False)
        return

    def run(alter=None, keep=None):
        """Largest errors over all cases: the status at every vertex, the tip, the pose of every change; and counts."""
        worst = {"status": 0.0, "tip": 0.0, "change": 0.0}
        count = {"vertices": 0, "changes at an angle": 0, "not known": 0, "tool offsets at an angle": 0, "both": 0}
        at = 0
        for c, (module, letters, sparm, pins, joints, tool, number, text) in enumerate(cases):
            machine = km.from_module(module, pins if alter is None else alter(dict(pins), module), sparm=sparm)
            load = truth["loads"][c]
            rec, kinds, lines, tools, item, frac = preview(items_of(text), load, tool)
            n = len(rec)
            assert n == truth["sizes"][c]
            want, tips, begins, begintips = (truth[k][at:at + n] for k in ("status", "tips", "begins", "begintips"))
            at += n
            for start in ((load, [0.0, 0.0, tool], machine.types[number]), None):
                p, plan = through(machine, text, rec, kinds, lines, tools, number, start=start, folder=tmp, g434=MASTER)
                e = ends_of(p.vertex)
                worst["status"] = max(worst["status"], np.abs(p.status[e] - want).max())
                worst["tip"] = max(worst["tip"], np.abs(p.tips[e] - tips).max())
                for i in np.nonzero(p.switch)[0]:
                    v = p.vertex[i]                              # (a tool offset code on the same way: the tip of the new length)
                    there = tips[v - 1] if np.all(tools[v] == tools[v - 1]) else begintips[v]
                    worst["change"] = max(worst["change"], np.abs(p.status[i, :3] - begins[v, :3]).max(),
                                          np.abs(p.tips[i] - there).max())
                    count["both"] += int(np.any(tools[v] != tools[v - 1]))
                count["not known"] += int((~p.known).sum()) + len(p.stretches)
            count["vertices"] += n
            jump = begins[1:, :3] - want[:-1, :3]                 # the DRO jumps while the machine stands
            jump[:, 2] += tools[1:, 2] - tools[:-1, 2]            # (a tool offset code alone takes the change from Z)
            behind_tool = np.any(tools[1:, :3] != tools[:-1, :3], axis=1)
            jump = (np.abs(jump).max(axis=1) > 1e-3) & (item[1:] != item[:-1])
            count["changes at an angle"] += int(np.sum(jump & ~behind_tool))
            count["tool offsets at an angle"] += int(np.sum(jump & behind_tool))
            if keep is not None:
                keep.append((c, rec, kinds, lines, tools, item, want, tips, begins))
        return worst, count

    kept = []
    worst, count = run(keep=kept)
    report("%d random programs on xyzac-trt-kins, xyzbc-trt-kins (both orders of their types) and xyzab_tdr_kins, either sense, "
           "random pins, a tool length: at each of %d vertices the status's nine values are the machine's by the module's own "
           "kinematics (off by %.1e mm at most), the tip on the work is (%.1e), and the pose at each change shows what the machine "
           "reads there with the tip where it was, or where a tool offset code on the same way has put it (%.1e); %d changes of "
           "the type at an angle between two moves and %d tool offset codes under tip coordinates at an angle; %d poses of a "
           "change with a tool offset code beside it; with and without the machine's point at load" % (
               len(cases), count["vertices"], worst["status"], worst["tip"], worst["change"], count["changes at an angle"],
               count["tool offsets at an angle"], count["both"]),
           max(worst.values()) < TOL and count["not known"] == 0 and count["changes at an angle"] > 60
           and count["tool offsets at an angle"] > 10 and count["both"] > 10)
    with rule_off():
        off = run()[0]
    refuses("the same with design 4.4 switched off (status off by %.1f mm, tip by %.1f)" % (off["status"], off["tip"]),
            off["status"] > 1.0 and off["tip"] > 1.0)

    def shifted(pins, module):
        pins["%s.x-rot-point" % km.MODULE_PINS[module][0]] += 0.5
        return pins
    off = run(shifted)[0]
    refuses("the same with the tables' axes half a millimetre off in X (status off by %.2f mm)" % off["status"], off["status"] > 0.1)
    _traverses(tmp, hidden_cases, {k[2:]: v for k, v in truth.items() if k.startswith("t/")}, live is not None)
    _rule6(tmp, trt)
    _learned(tmp, kept, cases, truth)
    _any_facts(trt)


def _traverses(tmp, cases, truth, modules):
    """Moves the preview does not draw (a G0 in front of the first feed, behind a tool offset code) and tool
    offset codes among them, against the compiled modules: what the product gives as known is the machine's."""
    TOL = 5e-4

    def run(reread=False):
        worst = 0.0
        count = {"vertices": 0, "known": 0, "early": 0, "kept": 0, "programs": 0}
        at, loaded = 0, {}
        for c, (module, letters, sparm, pins, joints, tool, number, text) in enumerate(cases):
            machine = km.from_module(module, pins, sparm=sparm)
            load, again = truth["loads"][c], None
            if reread:
                if (module, sparm) not in loaded:
                    loaded[module, sparm] = Kins(module, letters, sparm, tmp)
                for pin, value in pins.items():
                    loaded[module, sparm].setp(pin, value)
                again = rereading(loaded[module, sparm])
            rec, kinds, lines, tools, item, frac = preview(items_of(text), load, tool, again, number)
            n = len(rec)
            assert n == truth["sizes"][c]
            want, tips = truth["status"][at:at + n], truth["tips"][at:at + n]
            at += n
            # the machine's point at load is given, as the Stock gives it: without it a tool offset code in front
            # of the first vertex cannot be seen.  A record vertex (a jump) stands under the type in force behind
            # the last traverse, the machine's numbers are those at the start of the feed: its tip is compared
            p, plan = through(machine, text, rec, kinds, lines, tools, number, start=(load, [0.0, 0.0, tool], machine.types[number]),
                              folder=tmp, g434=MASTER)
            e, k = ends_of(p.vertex), p.known
            move = k & (kinds <= 2)
            if k.any():
                worst = max(worst, np.abs(p.tips[e][k] - tips[k]).max())
            if move.any():
                worst = max(worst, np.abs(p.status[e][move] - want[move]).max())
            early = plan.timeline.early.any(axis=1)
            count["early"] += int(early.sum())
            count["kept"] += int((early & k).sum())
            count["known"] += int(k.sum())
            count["vertices"] += n
            count["programs"] += 1
        return worst, count

    worst, count = run()
    share = count["known"] / max(count["vertices"], 1)
    report("%d random programs with traverses the preview does not draw and tool offset codes among them: at each of the %d of "
           "%d vertices the product gives as known the status and the tip are the machine's by the module's own kinematics "
           "(off by %.1e mm at most); %d ways have an axis worded in front of a tool offset code, %d of them end known"
           % (count["programs"], count["known"], count["vertices"], worst, count["early"], count["kept"]),
           worst < TOL and share > 0.8 and count["early"] > 10 and count["kept"] > 5)
    with early_off():
        off = run()[0]
    refuses("the same with an axis worded in front of a tool offset code taken as right behind it (off by %.1f mm)" % off, off > 1.0)
    with rule_off():
        off = run()[0]
    refuses("the same with design 4.4 switched off (off by %.1f mm)" % off, off > 1.0)
    if modules:
        worst, again = run(reread=True)
        report("the same from the record of an interpreter that reads its own point again at a tool offset code (master's, where "
               "it can evaluate the kinematics; the renderer's point moves by the offset only): %d of %d vertices known, off by "
               "%.1e mm at most" % (again["known"], again["vertices"], worst),
               worst < TOL and again["known"] / max(again["vertices"], 1) > 0.7)
        with early_off():
            off = run(reread=True)[0]
        refuses("the same with an axis worded in front of the code taken as right behind it (off by %.1f mm)" % off, off > 1.0)
    else:
        print("       tests/kins/build has no compiled modules: the record of an interpreter that reads its point again is not made")


def _rule6(tmp, trt):
    """What cannot be followed (design 4.4, rules 4, 6 and 7; 4.3, rule 4), on sim.xyzac-trt's machine:
    which lines are cut and which are not, worked by hand from each text."""
    own = dict(g13_type=0, tip_type=1, g434=True)
    ini = os.path.join(KINSCAN, "trt", "xyzac-trt.ini")

    def go(text, drawn=None, rows=(), start=None, start_type=0):
        """drawn: the part of the text the stand-in draws (default: all of it); rows: [(line, kind, nine
        values)] laid behind that by hand (an arc's chords).  -> lines with a cut move, lines given with
        SIMPOSE_OFF, the stretches (first line, last line, reason, message, line of the change), the poses."""
        rec, kinds, lines, tools, item, frac = preview(items_of(text if drawn is None else drawn),
                                                       np.zeros(9) if start is None else start[0])
        if rows:
            rec = np.vstack([rec] + [np.array(r[2], dtype=np.float64) for r in rows])
            kinds, lines = np.r_[kinds, [r[1] for r in rows]], np.r_[lines, [r[0] for r in rows]]
            tools = np.vstack([tools, np.zeros((len(rows), 9))])
        p, plan = through(trt, text, rec, kinds, lines, tools, start_type, start=start, folder=tmp, ini=ini, **own)
        e = ends_of(p.vertex)
        cut = sorted({int(lines[v]) for v in range(len(lines)) if np.any(p.flags[p.vertex == v] & MOVE)})
        off = sorted({int(lines[v]) for v in range(len(lines)) if p.flags[e[v]] == OFF})
        return cut, off, [(int(lines[s.first]), int(lines[s.last]), s.reason, s.message, s.line) for s in p.stretches]

    # the made-up program of check_kinscan.py: behind the M429 at A20 C45 an incremental move, later the same at A0 C0
    with open(os.path.join(KINSCAN, "made", "incremental.ngc")) as f:
        text = f.read()
    got = go(text)
    report("incremental.ngc: G91 behind the M429 at A20 C45: lines 6 to 8 are not cut and line 9, which words X Y Z, is cut "
           "from its end on; G91 behind the M429 at A0 C0 (line 14) is cut: %s" % (got[2],),
           got == ([2, 4, 10, 12, 14, 15], [6, 7, 8], [(6, 9, ks.WHY_INC, 5, 5)]))
    refuses("the same with the first M429 at A0 C0 too (the rule is the delta, not the G91)",
            go(text.replace("G1 A20 C45", "G1 A0 C0"))[2] != got[2])
    # G10 L20 behind a change at an angle: to the end of the program
    text = "G21 G90 G1 F100 X10 Y0 Z0 A30\nG12.1 P1\nG1 Z5\nG10 L20 P0 X0\nG1 X1\nG1 X2 Y2 Z2\nG1 X3\nM2\n"
    got = go(text)
    report("G10 L20 behind a change at A30: the move in front of it is cut, nothing from there to the end of the program: %s" % (got[2],),
           got == ([1, 3], [5, 6, 7], [(5, 7, ks.WHY_G10, 5, 2)]))
    refuses("the same with the change at A0", go(text.replace("A30", "A0"))[2] != got[2])
    # an arc from a point the preview does not have: its chords are laid by hand
    text = "G21 G90 G1 F100 X10 Y0 Z0 C90\nG12.1 P1\nG2 X0 Y-10 I-10\nG1 X1\nG1 Y1 Z1\nG1 X2\nM2\n"

    def arc(c):
        at = lambda x, y, z: [x, y, z, 0, 0, c, 0, 0, 0]      # noqa: E731
        rows = [(3, 2, at(7, -7, 0)), (3, 2, at(3, -9.5, 0)), (3, 2, at(0, -10, 0)), (4, 1, at(1, -10, 0)), (5, 1, at(1, 1, 1)), (6, 1, at(2, 1, 1))]
        return go(text.replace("C90", "C%d" % c), drawn=text.splitlines()[0].replace("C90", "C%d" % c), rows=rows)

    got = arc(90)
    report("an arc behind a change at C90 is not cut, and X Y Z are known again only from the end of the plain moves that word "
           "them (X on line 4, Y and Z on line 5): %s" % (got[2],), got == ([1, 6], [3, 4], [(3, 5, km.WHY_ARC, 5, 2)]))
    refuses("the same with the change at C0", arc(0)[2] != got[2])
    # a type the text does not tell (4.3, rule 4): behind it an axis is known only from a plain move that words it
    text = "G21 G90 G1 F100 X10 Y0 Z0 C90\nG12.1 P#5399\nG1 Z1\nG12.1 P0\nG1 X1\nG1 Y1 Z1\nG1 X2\nM2\n"
    got = go(text)
    report("G12.1 with a computed P: line 3 is not cut, and behind the next G12.1 P0 nothing until X, Y and Z have been "
           "worded (line 6): %s" % (got[2],), got == ([1, 7], [3, 5], [(3, 6, ks.WHY_P, 4, 2)]))
    refuses("the same with a P the text tells", go(text.replace("#5399", "1"))[2] != got[2])
    # a change of the type between traverses the preview does not draw, at an angle the text does not put at
    # the machine's zero
    text = "G21 G90 G0 X10 Y0 Z0 C90\nG12.1 P1\nG0 Z2\nG1 Z0 F100\nG1 X1 Y1\nG1 X2\nM2\n"
    load = (np.zeros(9), np.zeros(9), SLIDES)
    got = go(text, start=load)
    report("a change between traverses the preview does not draw, at C90: Z, worded behind it, is right, X and Y are not "
           "known until line 5 words them: %s" % (got[2],), got == ([6], [4], [(4, 5, km.WHY_HIDDEN, 5, 2)]))
    refuses("the same with G53 G0 ... C0 in front of it (the machine's zero for sure)",
            go(text.replace("G0 X10 Y0 Z0 C90", "G53 G0 X10 Y0 Z0 C0"), start=load)[2] != got[2])
    all3 = go(text.replace("G0 Z2", "G0 X3 Y4 Z2"), start=load)
    report("the same with X, Y and Z worded behind the change: the jump record is right in all three, nothing is lost and "
           "there is nothing to say: %s" % (all3,), all3 == ([4, 5, 6], [], []))
    # a line that runs twice in a row and is ONE move of the record (review F2): two turns of 100 degrees with one
    # step fit the renderer's rule as one move of 200.  Where the change between the two runs lies in it, the
    # record does not tell: the move is not cut, and behind it nothing until X, Y and Z have been worded
    with open(os.path.join(tmp, "turn.ngc"), "w") as f:
        f.write("o<turn> sub\nG1 C[#1]\no<turn> endsub\nM2\n")

    def twice(second):
        text = ("G21 G90 G1 F100 X10 Y0 Z0 C0\no<turn> call [100]\nG12.1 P1\no<turn> call [%d]\nG1 X1\nG1 Y1 Z1\n"
                "G1 X2\nM2\n" % second)
        move = lambda line, **words: (line, "move", (1, words, False))      # noqa: E731
        items = [move(1, X=10, Y=0, Z=0, C=0), move(2, C=100), (3, "type", 1), move(2, C=second), move(5, X=1), move(6, Y=1, Z=1),
                 move(7, X=2)]                                     # (the sub's move is line 2 of its own file both times)
        rec, kinds, lines, tools, item, frac = preview(items, np.zeros(9))
        p, plan = through(trt, text, rec, kinds, lines, tools, 0, folder=tmp, ini=ini, **own)
        e, numbers = ends_of(p.vertex), km.move_numbers(rec, lines, kinds)
        return (int(numbers[item == 3][0] - numbers[item == 1][0]), sorted({int(lines[v]) for v in range(len(lines)) if p.flags[e[v]] == OFF}),
                [(int(lines[s.first]), int(lines[s.last]), s.reason, s.message) for s in p.stretches])

    got = twice(200)
    report("a subroutine's move called to C100 and, behind a change of the type, to C200: one move of the record; it is not cut, "
           "and nothing behind it until line 6 has worded the last of X Y Z: %s" % (got,), got == (0, [2, 5], [(2, 6, km.WHY_TWICE, 5)]))
    other = twice(205)
    refuses("the same with the second call to C205 (the steps differ: two moves of the record, every vertex known): %s" % (other,),
            other == (1, [], []))
    # ... and with the change in front of both runs, at C90 (X Y Z are off by what the change made of them): the
    # move words X, which is right again at the end of its FIRST run - half way along the record's move, or
    # anywhere else: how far along its own run a vertex is, the record does not tell.  The move is not cut; at
    # its end X is what the last run worded (rule 3), and the moves behind it are cut
    with open(os.path.join(tmp, "turnx.ngc"), "w") as f:
        f.write("o<turnx> sub\nG1 X[#2] C[#1]\no<turnx> endsub\nM2\n")

    def twice_behind(second):
        text = ("G21 G90 G1 F100 X10 Y0 Z0 C90\nG12.1 P1\no<turnx> call [190] [5]\no<turnx> call [%d] [0]\nG1 X1\nG1 Y1 Z1\n"
                "G1 X2\nM2\n" % second)
        move = lambda line, **words: (line, "move", (1, words, False))      # noqa: E731
        items = [move(1, X=10, Y=0, Z=0, C=90), (2, "type", 1), move(2, X=5, C=190), move(2, X=0, C=second), move(5, X=1),
                 move(6, Y=1, Z=1), move(7, X=2)]
        rec, kinds, lines, tools, item, frac = preview(items, np.zeros(9))
        p, plan = through(trt, text, rec, kinds, lines, tools, 0, folder=tmp, ini=ini, **own)
        e, numbers = ends_of(p.vertex), km.move_numbers(rec, lines, kinds)
        return (int(numbers[item == 3][0] - numbers[item == 2][0]), sorted({int(lines[v]) for v in range(len(lines)) if p.flags[e[v]] == OFF}),
                [(int(lines[s.first]), int(lines[s.last]), s.reason, s.message) for s in p.stretches])
    got = twice_behind(290)
    report("a subroutine's move that words X, called to C190 and to C290 behind a change of the type at C90: one move of the "
           "record; X is not known along it and it is not cut, the moves behind it are: %s" % (got,),
           got == (0, [2], [(2, 2, km.WHY_TWICE, 5)]))
    other = twice_behind(295)
    refuses("the same with the second call to C295 (two moves of the record, every vertex known): %s" % (other,), other == (1, [], []))
    # a tool offset code behind a traverse the preview does not draw.  Where the tool is upright there, the code moves
    # no number (demos-found 1, review F3: no message); where it is tilted, the X and Y the traverse worded are
    # not right behind the code, and which number the record holds of them it does not tell (review F1)
    text = "G21 G90 G0 X5 Y6 A0 C0\nG43.1 Z7\nG0 Z20\nG1 Z1 F100\nG1 X1\nG1 Y1\nG1 X2\nM2\n"
    load = (np.array([0, 0, 50.0, 0, 0, 0, 0, 0, 0]), np.zeros(9), TIP)
    got = go(text, start=load, start_type=1)
    report("a tool offset code behind a traverse that words X Y A0 C0, under tip coordinates: nothing is lost, every feed is "
           "cut: %s" % (got,), got == ([4, 5, 6, 7], [], []))
    tilted = go(text.replace("A0", "A30"), start=load, start_type=1)
    refuses("the same at A30: X is not known until line 5 words it, Y until line 6: %s" % (tilted,),
            tilted == ([7], [4, 5], [(4, 6, km.WHY_OFFSET, 5, 0)]))
    # the form of LinuxCNC's xyzab-tdr-demo.ngc (demos-found 4): a tool offset code that changes nothing (its G49),
    # G53 G0 to the machine's zero, the tool's offset code under slide coordinates, then the change to tip
    # coordinates, all in front of the first move the preview draws.  A code under slide coordinates moves no
    # slide, whichever of the two it is that changes the offset; and at zero angles both types read the same numbers
    text = "G21 G90 G43.1 Z0\nG53 G0 X5 Y6 Z40 A0 C0\nG43.1 Z7\nG12.1 P1\nG0 X8 Z20\nG1 Z1 F100\nG1 X1\nG1 Y1\nM2\n"
    load = (np.array([0, 0, 50.0, 0, 0, 0, 0, 0, 0]), np.zeros(9), SLIDES)
    got = go(text, start=load)
    report("two tool offset codes under slide coordinates with a traverse between them, then a change to tip coordinates, "
           "all among traverses the preview does not draw, the axes at the machine's zero for sure: nothing is lost: %s"
           % (got,), got == ([6, 7, 8], [], []))
    tilted = go(text.replace("A0 C0", "A30 C0"), start=load)
    refuses("the same with the change made at A30: X and Z are worded behind it, Y is not known until line 8 words it, and no "
            "move begins at a known point: %s" % (tilted,), tilted == ([], [6, 7], [(6, 8, km.WHY_HIDDEN, 5, 4)]))

    # rule 4, master's G43.4: its interpreter may read its own point again.  The record then holds, at the end
    # of the first move behind the change, the new numbers in the axes nobody worded.  test_3 says them: at C90
    # the slides X10 Y0 Z2 are the tip X0 Y-10 Z2.  The same true path must come of both records.
    row = lambda x, y, z: [x, y, z, 0, 0, 90, 0, 0, 0]      # noqa: E731
    modes, worded = [SLIDES, TIP, TIP], [[1, 1, 1], [0, 0, 1], [1, 0, 0]]
    want = np.array([[10, 0, 2], [0, -10, 0], [5, -10, 0]], dtype=np.float64)
    stale = np.array([row(10, 0, 2), row(10, 0, 0), row(5, 0, 0)], dtype=np.float64)
    again = np.array([row(10, 0, 2), row(0, -10, 0), row(5, -10, 0)], dtype=np.float64)
    none = np.array([row(10, 0, 2), row(3, 3, 0), row(5, 3, 0)], dtype=np.float64)
    res = [km.resynchronise(trt, r, modes, np.zeros((3, 9)), np.array(worded, dtype=bool)) for r in (stale, again, none)]
    report("a record whose interpreter read its point again at the change (master's G43.4) and one that went on from the stale "
           "numbers give the same X Y Z, test_3's: (0, -10, 0) behind G1 Z0, then (5, -10, 0)",
           all(np.abs(t[:, :3] - want).max() < 1e-9 and k.all() and np.abs(s[1, :3] - [0, -10, 2]).max() < 1e-9 for t, s, k in res[:2]))
    refuses("a record that holds neither number in X and Y is taken as known", res[2][2].tolist() == [True, False, False])

    # per axis, by hand.  Behind a stretch of unknown type X is worded (Y and Z are not known yet); then the type
    # changes at C90: the new X Y Z are made of all three old ones, so X is not known either, and the vertex that
    # words Y and Z is not known; the one that words X is.  At C0 the change changes no number: X stays known.
    def per_axis(c):
        r = np.array([[10, 0, 2, 0, 0, c, 0, 0, 0], [10, 0, 2, 0, 0, c, 0, 0, 0], [5, 0, 2, 0, 0, c, 0, 0, 0], [5, 0, 2, 0, 0, c, 0, 0, 0],
                      [5, 1, 1, 0, 0, c, 0, 0, 0], [6, 1, 1, 0, 0, c, 0, 0, 0]], dtype=np.float64)
        worded = np.array([[1, 1, 1], [0, 0, 0], [1, 0, 0], [0, 0, 0], [0, 1, 1], [1, 0, 0]], dtype=bool)
        return km.resynchronise(trt, r, [SLIDES, UNKNOWN, SLIDES, TIP, TIP, TIP], np.zeros((6, 9)), worded)[2].tolist()

    report("an axis worded behind a stretch of unknown type is lost again at a change of the type at C90, where the new X Y Z "
           "are made of all three old ones", per_axis(90) == [True, False, False, False, False, True])
    refuses("the same at C0, where the change changes no number: X stays known and the vertex that words Y and Z is known", per_axis(0) == [True, False, False, False, True, True])

    # an axis that may have been moved where the text does not fix it (a move under a condition): not known
    # while its delta is not zero, until a plain move words it
    def doubtful(c):
        r = np.array([[10, 0, 2, 0, 0, c, 0, 0, 0], [10, 0, 0, 0, 0, c, 0, 0, 0], [10, 3, 0, 0, 0, c, 0, 0, 0], [4, 3, 0, 0, 0, c, 0, 0, 0]], dtype=np.float64)
        tl = km.Timeline([SLIDES, TIP, TIP, TIP], np.array([[1, 1, 1], [0, 0, 1], [0, 1, 0], [1, 0, 0]], dtype=bool))
        tl.doubt[2] = [True, False, False]
        return km.resynchronise(trt, r, tl, np.zeros((4, 9)))[2].tolist()

    report("an axis the program may have moved where its text does not fix it is not known while the record is off in it, "
           "until a plain move words it", doubtful(90) == [True, True, False, True])
    refuses("the same at C0, where the record is the machine's: every vertex is known", doubtful(0) == [True, True, True, True])


def _any_facts(trt):
    """Records and facts no program would give, at random: nothing raises, a vertex is given with SIMPOSE_OFF
    exactly where it is not known, the stretches hold every such vertex, and a tail is the whole mapping's."""
    rng = np.random.default_rng(3)
    machine = trt.scaled(MM)
    wrong = []
    for trial in range(300):
        n = int(rng.integers(1, 60))
        rec = np.c_[rng.uniform(-3, 3, (n, 3)).round(2), rng.choice([0.0, 0.0, 30.0, 90.0, 360.0], (n, 3)), np.zeros((n, 3))]
        modes = rng.choice([TIP, SLIDES, SLIDES, TIP, UNKNOWN], n)
        for v in range(1, n):
            keep = rng.random(9) < 0.5
            rec[v, keep] = rec[v - 1, keep]
            modes[v] = modes[v - 1] if rng.random() < 0.8 else modes[v]
        kinds, lines = rng.choice([0, 1, 1, 1, 2, 3, 4, 5], n), np.sort(rng.integers(1, 30, n))
        tl = km.Timeline(modes, rng.random((n, 3)) < 0.5)
        tl.pre[:], tl.ahead[:], tl.doubt[:] = (rng.random((n, 3)) < q for q in (0.1, 0.1, 0.05))
        tl.reasons, tl.for_good = [None, ks.WHY_INC, ks.WHY_G10, ks.WHY_READ], {2}
        for name in ("before", "mid", "after"):
            getattr(tl, name)[:] = np.where(rng.random(n) < 0.08, rng.integers(1, 4, n), 0)
        tl.hidden[:], tl.stands[:], tl.via[:] = rng.random(n) < 0.08, rng.integers(0, 3, (n, 3)), rng.choice([TIP, SLIDES, UNKNOWN], n)
        tl.turned[:], tl.mark[:], tl.drawn, tl.start_mode = rng.random(n) < 0.1, rng.random(n) < 0.2, kinds <= 2, SLIDES
        tools = np.zeros((n, 9))
        tools[:, 2] = np.where(np.arange(n) > n // 2, 0.5, 0.25) if rng.random() < 0.5 else 0.25
        flags, b = pose_flags(kinds), int(rng.integers(0, n))
        try:
            plan = km.Plan(machine, timeline=tl, start=None if rng.random() < 0.5 else (rec[0], tools[0], SLIDES), letters="AC")
            p = km.map_poses(plan, rec, flags, tools, lines, kinds)
            tail, i = km.map_tail(plan, rec, flags, tools, lines, kinds, b), p.first_pose(b)
            covered = np.zeros(n, dtype=bool)
            for st in p.stretches:
                covered[st.first:st.last + 1] = True
            ok = (np.all(np.isfinite(p.status)) and np.array_equal(p.flags[ends_of(p.vertex)] == OFF, ~p.known) and np.all(covered[~p.known])
                  and len(tail) == len(p) - i and np.array_equal(tail.status, p.status[i:]) and np.array_equal(tail.tips, p.tips[i:])
                  and np.array_equal(tail.flags, p.flags[i:]) and np.array_equal(tail.switch, p.switch[i:]))
            plan.learned = [(int(rng.integers(0, n)), int(rng.integers(0, 3)))]
            km.map_tail(plan, rec, flags, tools, lines, kinds, b, status=rec[b])
        except Exception as exc:      # noqa: BLE001  the point of the test
            ok = False
            print("       trial %d: %r" % (trial, exc))
        if not ok:
            wrong.append(trial)
    report("300 records with facts at random (changes, hidden ones, reasons, doubt, tool offsets, learned types, a status handed in): "
           "nothing raises, SIMPOSE_OFF exactly where a vertex is not known, the stretches hold all of those, a tail is the whole "
           "mapping's%s" % ("" if not wrong else "; wrong: %s" % wrong[:10]), not wrong)


def _learned(tmp, kept, cases, truth):
    """Design 4.5: what a run taught laid over the scan, and a tail mapped again - on the oracle's programs."""
    TOL = 5e-4
    worst = {"learned": 0.0, "handed": 0.0}
    count = {"learned": 0, "handed": 0, "tails": 0, "tail differs": 0, "blind": 0, "unhanded": 0, "shifted": 0}
    for c, rec, kinds, lines, tools, item, want, tips, begins in kept:
        module, letters, sparm, pins, joints, tool, number, text = cases[c]
        machine = km.from_module(module, pins, sparm=sparm)
        items = items_of(text)
        start = (truth["loads"][c], [0.0, 0.0, tool], machine.types[number])
        flags = pose_flags(kinds)
        # the type in force for every item, by the text
        now, types = number, []
        for n, what, value in items:
            now = value if what == "type" else now
            types.append(now)
        changes = [k for k, (n, what, value) in enumerate(items) if what == "type" and np.any(item > k)]
        if not changes:
            continue
        k = changes[len(changes) // 2]
        b = int(np.argmax(item > k))                           # the boundary the change lies at: in front of this vertex
        # (a) the text without that change (its line a comment): the scan cannot know, a run teaches it
        rows = text.splitlines()
        rows[items[k][0] - 1] = "(a change the text does not show)"
        blind, plan = through(machine, "\n".join(rows) + "\n", rec, kinds, lines, tools, number, start=start, folder=tmp, g434=MASTER)
        plan.learned = [(b, types[int(item[b])])]            # the type the machine shows on that move
        p = km.map_poses(plan, rec, flags, tools, lines, kinds)
        e, eb = ends_of(p.vertex), ends_of(blind.vertex)
        worst["learned"] = max(worst["learned"], np.abs(p.status[e] - want).max(), np.abs(p.tips[e] - tips).max())
        count["learned"] += 1
        count["blind"] += int(np.abs(blind.status[eb] - want).max() > 1e-3)
        # (b) the tail from that boundary on, mapped again: the tail of the whole mapping, to the bit
        whole, plan = through(machine, text, rec, kinds, lines, tools, number, start=start, folder=tmp, piece=2.0, angle=2.0, g434=MASTER)
        tail = km.map_tail(plan, rec, flags, tools, lines, kinds, b)
        i = whole.first_pose(b)
        lean = lambda q, n: np.broadcast_to(np.float32(UP), (n, 3)) if q.directions is None else q.directions      # noqa: E731
        same = (len(tail) == len(whole) - i and np.array_equal(tail.status, whole.status[i:]) and np.array_equal(tail.tips, whole.tips[i:])
                and np.array_equal(tail.flags, whole.flags[i:]) and np.array_equal(tail.vertex, whole.vertex[i:])
                and np.array_equal(tail.follow, whole.follow[i:]) and np.array_equal(tail.switch, whole.switch[i:])
                and np.array_equal(lean(tail, len(tail)), lean(whole, len(whole))[i:]) and np.array_equal(tail.known, whole.known))
        count["tails"] += 1
        count["tail differs"] += 0 if same else 1
        count["shifted"] += int(i > 0 and np.array_equal(tail.status, whole.status[i - 1:-1]))
        # (c) nothing known in front of the boundary (a type the model lacks, learned for vertex 0): the tail starts
        #     at the status's point, which is the machine's at the start of that move
        plan.learned, plan.piece, plan.angle = [(0, 77), (b, types[int(item[b])])], 0.0, 0.0
        if b and not km.map_poses(plan, rec, flags, tools, lines, kinds).known[b - 1]:
            tail = km.map_tail(plan, rec, flags, tools, lines, kinds, b, status=begins[b])
            e = ends_of(tail.vertex)
            worst["handed"] = max(worst["handed"], np.abs(tail.status[e] - want[b:]).max(), np.abs(tail.tips[e] - tips[b:]).max())
            count["handed"] += 1 if np.all(tail.known[b:]) else 1000
            count["unhanded"] += int(not km.map_tail(plan, rec, flags, tools, lines, kinds, b).known[b])
    report("a change the text does not show, learned for the vertex its boundary is in front of (%d programs): the poses are the "
           "machine's again (off by %.1e mm at most)" % (count["learned"], worst["learned"]), worst["learned"] < TOL and count["learned"] > 50)
    refuses("the same without what was learned: %d of them are wrong" % count["blind"], count["blind"] > 30)
    report("the tail from that vertex on, mapped again, is the tail of the whole mapping to the bit (%d programs, pieces of 2 mm "
           "and 2 degrees)" % count["tails"], count["tail differs"] == 0 and count["tails"] > 50)
    refuses("the tail held against the whole mapping one pose earlier", count["shifted"] == 0)
    report("behind a stretch the model has no type for, the tail starts at the status's point: %d programs, the machine's numbers "
           "from there on (off by %.1e mm at most)" % (count["handed"], worst["handed"]), worst["handed"] < TOL and 20 < count["handed"] < 1000)
    refuses("the same without the status's point: vertex b is not known in %d of them" % count["unhanded"], count["unhanded"] > 10)


def distance(P, A, B, chunk=64):
    """The smallest distance of every point of P to the segments A[j] -> B[j]."""
    AB = B - A
    L2 = np.einsum("jd,jd->j", AB, AB)
    L2 = np.where(L2 > 0, L2, 1.0)
    out = np.empty(len(P))
    for s in range(0, len(P), chunk):
        AP = P[s:s + chunk, None, :] - A[None, :, :]
        t = np.clip(np.einsum("kjd,jd->kj", AP, AB) / L2, 0.0, 1.0)
        D = AP - t[:, :, None] * AB[None, :, :]
        out[s:s + chunk] = np.sqrt(np.einsum("kjd,kjd->kj", D, D).min(axis=1))
    return out


# ------------------------------------------------------------------------------- 5: the logged run
def part5():
    print("5  the switching demo xyzac_switchkins.ngc: its text and the record AXIS had of it, against the run a LinuxCNC logged")
    z = np.load(os.path.join(DATA, "switchkins-record.npz"))
    rec, lines, kinds = km.record_nine(z["axis_positions"], str(z["letters"])), z["lines"], z["kinds"]
    pins = live_pins("live-trt.json")
    demos, ini = os.path.join(KINSCAN, "trt", "demos"), os.path.join(KINSCAN, "trt", "xyzac-trt.ini")
    with open(os.path.join(DATA, "switchkins-run.tsv")) as f:
        rows = [r.split("\t") for r in f.read().splitlines()[1:]]
    run = np.array([[float(x) for x in r[:18]] for r in rows])     # t, lines, type, position X Y Z A B C, joints X Y Z A C, tool offset
    first = int(np.argmax(run[:, 2] == lines[np.argmax(kinds <= 2)]))   # from the first feed on: the traverses in front are in no record
    live = run[first:]
    shown = live[:, 4:10] - np.c_[live[:, 15:18], np.zeros((len(live), 3))]       # position less tool offset, mm and degrees
    follow = np.c_[shown[:, :3] * MM, shown[:, 3] * km.FOLLOW_WEIGHT, shown[:, 5] * km.FOLLOW_WEIGHT]
    # where the tool was on the work: the joints through the module's formulas (tests/check_reference.py)
    pin = lambda name: float(pins.get("xyzac-trt-kins." + name, 0.0))      # noqa: E731
    con = ref.con_sign(bool(pin("conventional-directions")))
    place = np.array([ref.xyzac_tip_work(j[10:13] - j[15:18], j[13], j[14], con, [pin("x-rot-point"), pin("y-rot-point"), pin("z-rot-point")],
                                         pin("y-offset"), pin("z-offset")) for j in live]) * MM

    def far(pins_used=pins):
        machine = km.from_module("xyzac-trt-kins", pins_used, sparm="identityfirst").scaled(MM)
        p, plan = through(machine, None, rec, kinds, lines, None, 0, folder=demos, name="xyzac_switchkins.ngc", ini=ini,
                          piece=km.STOCK_PIECE, angle=km.STOCK_ANGLE, g13_type=0, tip_type=1, g434=True)
        path = ~p.switch[1:]                                    # the DRO's jump at a change is no way the machine goes
        f = p.follow.astype(np.float64)
        d_status = distance(follow, f[:-1][path], f[1:][path]) / MM
        cut = (p.flags[1:] & MOVE) != 0
        tips = p.tips.astype(np.float64)
        d_tip = distance(place, tips[:-1][cut], tips[1:][cut]) / MM
        return d_status.max(), d_tip.max(), p

    d_status, d_tip, p = far()
    moved = np.linalg.norm(p.status[ends_of(p.vertex), :3] - rec[:, :3], axis=1) / MM
    report("from the text through scan, lay, timeline and map_poses: %d poses, %d of them at a change of the type, nothing not known; "
           "%d vertices repaired, all on line %s, by up to %.2f mm" % (len(p), p.switch.sum(), (moved > 1e-6).sum(),
                                                                       sorted(set(lines[moved > 1e-6].tolist())), moved.max()),
           p.known.all() and not p.stretches and int(p.switch.sum()) == 8 and set(lines[moved > 1e-6].tolist()) == {19} and moved.max() > 20.0)
    report("every pose the machine showed (%d samples, X Y Z and the angles at %.3f mm a degree) lies on the repaired path of the "
           "status's frame: at most %.3f mm off" % (len(live), km.FOLLOW_WEIGHT / MM, d_status), d_status < 0.1)
    report("every place the tool had on the work (the logged joints through the module's formulas) lies on the polyline of the "
           "engine's tips: at most %.3f mm off" % d_tip, d_tip < 0.1)
    with rule_off():
        off = far()
    refuses("the same with design 4.4 switched off: the shown pose is up to %.1f mm from the path, the tool up to %.1f mm from "
            "the tips" % off[:2], off[0] > 1.0 and off[1] > 1.0)
    off = far(dict(pins, **{"xyzac-trt-kins.y-offset": 0.0}))
    refuses("the same with the module's y-offset taken as 0 (%.1f mm, %.1f mm)" % off[:2], off[0] > 1.0 and off[1] > 0.1)


# ------------------------------------------------------------------------------- 6: the demos of the three table modules
DEMOS = os.path.join(HERE, "demos")
DEMO_RECORDS = os.path.join(DATA, "demo-records.npz")
# xyzbc-trt.ini's HALCMD lines (the running sims' pins of the other two modules are in tests/data/live-*.json)
BC_PINS = {"xyzbc-trt-kins.x-offset": -20.0, "xyzbc-trt-kins.z-offset": -15.0, "xyzbc-trt-kins.x-rot-point": 0.0,
           "xyzbc-trt-kins.y-rot-point": 0.0, "xyzbc-trt-kins.z-rot-point": 0.0, "xyzbc-trt-kins.conventional-directions": 0.0}
AT_LOAD = (np.r_[0.0, 0.0, 100.0 * MM, np.zeros(6)], np.zeros(9), SLIDES)   # the status the records were made from: X0 Y0 Z100, identity, no tool


def note(text):
    """A fact the test shows and does not judge (a gap of the numeric core, written up in dist/5axis/build2/demos-found.md)."""
    print("  note %s" % text)


class Demo:
    """A demo program of the three table modules, through the product's own way from the text to the poses: kmotion_kinscan's
    scan, kmotion_machine's timeline (which lays the scan on the record), Plan and map_poses.  The record is the one LinuxCNC's
    own preview parse made of the text (tests/data/demo-records.npz, written by demos/record_demos.py); its WORKPIECE box as
    LinuxCNC placed it; the tool's diameter from the configuration's tool table; the limits from its ini file."""

    def __init__(self, name, text, tool, module, pins, sparm, ini, folder, conventional=None):
        z = np.load(DEMO_RECORDS)
        key = name[:-4]
        self.name, self.text = name, text
        self.fresh = str(z[key + "/sha256"]) == hashlib.sha256(text.encode()).hexdigest()
        self.rec = km.record_nine(z[key + "/axis_positions"], str(z[key + "/letters"]))
        self.lines, self.kinds = z[key + "/lines"], z[key + "/kinds"]
        self.tools = np.zeros((len(self.rec), 9))
        for row, values in zip(z[key + "/offset_rows"], z[key + "/offset_values"]):
            self.tools[row:] = values
        wp = z[key + "/workpiece"]
        self.box = (wp.min(axis=0), wp.max(axis=0))
        self.diameter = dict((int(t), d) for t, d in z[key + "/diameters"])[tool] * MM      # tool: the one the program's text loads
        # the vertex the program's tool change is recorded at; in front of it the spindle has tool 0 (the records' status)
        numbers = z[key + "/tool_numbers"][z[key + "/tools"]]
        self.changed = int(np.argmax(numbers == tool)) if (numbers == tool).any() else 0
        self.limits = dict(zip(str(z[key + "/coordinates"]), z[key + "/limits"]))
        self.machine = km.from_module(module, pins, sparm=sparm, conventional_directions=conventional).scaled(MM)
        self.ini, self.folder = ini, folder
        self.flags = pose_flags(self.kinds)

    def poses(self, plan=None):
        if plan is not None:
            return km.map_poses(plan, self.rec, self.flags, self.tools, self.lines, self.kinds)
        p, _ = through(self.machine, None, self.rec, self.kinds, self.lines, self.tools, 0, start=AT_LOAD, folder=self.folder,
                       name=self.name, ini=self.ini, piece=km.STOCK_PIECE, angle=km.STOCK_ANGLE, g13_type=0, tip_type=1, g434=True)
        return p

    def cut(self, p, diameter=None, box=None, resolution=0.0):
        lo, hi = box or self.box
        X, kind, step = cut(lo, hi, p, diameter or self.diameter, resolution=resolution, from_pose=p.first_pose(self.changed))
        return X / MM, kind, step / MM

    def first_feed(self):
        return int(np.argmax((self.kinds == 1) | (self.kinds == 2)))

    def travel(self, p):
        """The largest step over a limit of the configuration ([AXIS_*] and [JOINT_*] of its ini file, the tighter of the
        two): X Y Z of the slides through the model at every pose whose coordinates are known (the tip on the work and
        the angles), and at every other vertex from the record under the coordinates the timeline gives it.  mm, degrees."""
        m, letters = self.machine, self.machine.letters()
        cols = {l: 3 + "ABC".index(l) for l in letters}
        known = p.known[p.vertex]
        off = self.tools[p.vertex][known]
        angles = {l: p.status[known, cols[l]] for l in letters}
        J = [m.slides_from_tip(p.tips[known].astype(np.float64), angles, tool_offset=off[:, :3]) + off[:, :3]]
        A = [np.c_[tuple(angles[l] for l in letters)]]
        rest = ~p.known & (p.modes != UNKNOWN)
        if rest.any():
            r, o = self.rec[rest], self.tools[rest]
            ang = {l: r[:, cols[l]] for l in letters}
            tip = np.asarray(p.modes[rest] == TIP)
            P = np.where(tip[:, None], m.slides_from_tip(m.tip_from_tip(r[:, :3], ang), ang, tool_offset=o[:, :3]), r[:, :3])
            J.append(P + o[:, :3])
            A.append(np.c_[tuple(ang[l] for l in letters)])
        J, A = np.concatenate(J) / MM, np.concatenate(A)
        over, room, worst = 0.0, np.inf, ""
        for k, l in enumerate("XYZ" + letters):
            v = J[:, k] if k < 3 else A[:, k - 3]
            ax_lo, ax_hi, j_lo, j_hi = self.limits[l]
            lo, hi = max(ax_lo, j_lo), min(ax_hi, j_hi)
            o = max(float(lo - v.min()), float(v.max() - hi), 0.0)
            r = min(float(v.min() - lo), float(hi - v.max()))
            over = max(over, o)
            if r < room:
                room, worst = r, "%s %.2f .. %.2f, limits %g .. %g" % (l, v.min(), v.max(), lo, hi)
        return over, worst, len(J)


# the demos copied from a LinuxCNC sample that is not on this machine (make_demos.py looks in ~/linuxcnc-master;
# an install of KMotionX has only the pinned tree): the file in demos/ stands in for make_demos.py's text
FROM_FILE = set()


def demo_texts():
    """{name: text} of every program demos/make_demos.py makes for the three table modules, its variants among them."""
    sys.path.insert(0, DEMOS)
    try:
        import make_demos
    finally:
        sys.path.remove(DEMOS)
    texts = {}
    for name, text, config in make_demos.programs(variants=True):
        if config.split("/")[0] not in ("sim.xyzac-trt", "sim.xyzab-tdr"):
            continue
        if text is None and os.path.exists(os.path.join(DEMOS, name)):
            with open(os.path.join(DEMOS, name), newline="") as f:
                text = f.read()
            FROM_FILE.add(name)
        if text is not None:
            texts[name] = text
    return texts


def lost(demo, p):
    """Note the stretches nothing is cut in; True when none lies behind the end of the program's first feed."""
    for s in p.stretches:
        note("%s: vertices %d .. %d (lines %d .. %d) not cut, message %s: %s" % (
            demo.name, s.first, s.last, demo.lines[s.first], demo.lines[s.last], s.message, s.reason))
    return all(s.last <= demo.first_feed() for s in p.stretches)


def part6_demos():
    print("6  the demos of xyzac-trt-kins, xyzbc-trt-kins and xyzab_tdr_kins: LinuxCNC's own record of each, through scan, "
          "timeline, Plan and map_poses, cut by the engine")
    texts = demo_texts()
    tmp = tempfile.mkdtemp()
    try:
        _part6_demos(texts, tmp)
    finally:
        shutil.rmtree(tmp)


def _part6_demos(texts, tmp):
    trt, tdr = live_pins("live-trt.json"), live_pins("live-tdr.json")
    trt_ini, bc_ini, tdr_ini = (os.path.join(KINSCAN, "trt", "xyzac-trt.ini"), os.path.join(KINSCAN, "trt", "xyzbc-trt.ini"),
                                os.path.join(KINSCAN, "tdr", "xyzab-tdr.ini"))
    for name, text in sorted(texts.items()):
        path = os.path.join(DEMOS, name)
        if name in FROM_FILE:
            note("demos/%s: LinuxCNC's sample is not on this machine, so the file itself is taken and not compared "
                 "with what make_demos.py writes" % name)
        elif os.path.exists(path):
            with open(path, newline="") as f:
                report("demos/%s is what make_demos.py writes" % name, f.read() == text)
        else:
            with open(os.path.join(tmp, name), "w", newline="") as f:
                f.write(text)

    def demo(name, tool, *how, conventional=None):
        d = Demo(name, texts[name], tool, *how, folder=DEMOS if os.path.exists(os.path.join(DEMOS, name)) else tmp, conventional=conventional)
        report("%s: the record is LinuxCNC's of this very text (else run demos/record_demos.py)" % name, d.fresh)
        return d

    TRT = ("xyzac-trt-kins", trt, "identityfirst", trt_ini)

    # the pocket: under the identity type, in tip coordinates, in tip coordinates with changes in its middle
    print("   the pocket (design walk-through v, at A-90): a 30 mm cube's side at -Y, 10 x 10 mm, 4 deep, an 8 mm tool")
    pockets = [demo(n, 2, *TRT) for n in ("pocket-a90-xyzac.ngc", "pocket-tcponly-xyzac.ngc", "pocket-tcp-xyzac.ngc")]
    want = {"X": (-5.0, 5.0), "Y": (-15.0, -11.0), "Z": (10.0, 20.0)}       # the part: make_demos.pocket()

    def spans(q, kind):
        c = q[kind == 1]
        return {l: (float(c[:, k].min()), float(c[:, k].max())) if len(c) else (np.nan, np.nan) for k, l in enumerate("XYZ")}

    def right(sp, tol):
        return all(abs(sp[l][0] - want[l][0]) <= tol and abs(sp[l][1] - want[l][1]) <= tol for l in "XYZ")

    def cells(q, kind):
        """The 0.25 mm cells the cut surface passes through, by their nearest corner (the pocket's walls lie on
        multiples of 0.25: a floor() would toss their points between two cells on the last bit)."""
        return set(map(tuple, np.rint(q[kind == 1] / 0.25).astype(np.int64).tolist()))

    shapes = []
    for d in pockets:
        p = d.poses()
        report("%s: %d poses, %d at a change of the type; nothing is lost behind the first feed" % (d.name, len(p), p.switch.sum()), lost(d, p))
        q, kind, step = d.cut(p, resolution=0.0008)
        sp, tol = spans(q, kind), 0.03 + step
        report("%s: the cut spans X %.3f .. %.3f, Y %.3f .. %.3f, Z %.3f .. %.3f mm: the pocket's width, length and depth in the side at -Y "
               "(within %.3f)" % ((d.name,) + sp["X"] + sp["Y"] + sp["Z"] + (tol,)), right(sp, tol))
        floor = (kind == 1) & (np.abs(q[:, 1] + 11.0) <= tol)
        report("%s: its floor is flat at Y-11: %d points, Y %.3f .. %.3f" % (d.name, floor.sum(), q[floor, 1].min(), q[floor, 1].max()),
               floor.sum() > 1000)
        report("%s: no rapid has cut (%d points)" % (d.name, (kind == 2).sum()), (kind == 2).sum() == 0)
        shapes.append(cells(q, kind))
        if d is pockets[0]:
            ref_q, ref_kind = q, kind
    for d, s in zip(pockets[1:], shapes[1:]):
        differ = len(s ^ shapes[0]) / max(len(s | shapes[0]), 1)
        report("%s cuts the shape %s cuts: %.2f %% of the 0.25 mm cells the two cut differ" % (d.name, pockets[0].name, 100 * differ), differ < 0.01)
    a90, tcp = pockets[0], pockets[2]
    q, kind, _ = a90.cut(a90.poses(km.Plan(a90.machine, TIP, letters="AC")), resolution=0.0008)
    sp = spans(q, kind)
    refuses("%s read as tip coordinates: the cut spans X %.1f .. %.1f, Y %.1f .. %.1f, Z %.1f .. %.1f" % ((a90.name,) + sp["X"] + sp["Y"] + sp["Z"]),
            not right(sp, 0.05))
    with rule_off():
        p = tcp.poses()
    q, kind, _ = tcp.cut(p, resolution=0.0008)
    differ = len(cells(q, kind) ^ shapes[0]) / max(len(cells(q, kind) | shapes[0]), 1)
    sp = spans(q, kind)
    refuses("%s with design 4.4 switched off: %.0f %% of the cells differ, Y %.1f .. %.1f" % (tcp.name, 100 * differ, sp["Y"][0], sp["Y"][1]),
            differ > 0.05 and not right(sp, 0.05))
    q, kind, _ = a90.cut(a90.poses(), diameter=6.0 * MM, resolution=0.0008)
    sp = spans(q, kind)
    refuses("%s cut by a 6 mm tool: X %.2f .. %.2f, Z %.2f .. %.2f (the depth alone would pass: Y %.2f .. %.2f)" % (
        (a90.name,) + sp["X"] + sp["Z"] + sp["Y"]), not right(sp, 0.05))

    # the switching demo: four ring grooves
    print("   the switching demo: helices of radius 10 from Z10 to Z5 in 3 turns round (+-20, +-20), tool 4 (10 mm) at A20 C45")
    sw = demo("xyzac_switchkins_cut.ngc", 4, *TRT)
    p = sw.poses()
    report("%s: %d poses, %d at a change of the type, everything known" % (sw.name, len(p), p.switch.sum()), lost(sw, p) and not p.stretches)
    q, kind, step = sw.cut(p, resolution=0.004)
    # the reference: the 10 mm flat end mill along the program's helices (the values its call states), pointing along the
    # direction LinuxCNC's module gives at A20 C45 (tests/check_reference.py), sampled as a solid and cut off at the block
    d = ref.xyzac_tool_dir(20.0, 45.0, ref.con_sign(False))

    def solid(direction, radius):
        e1 = np.cross(direction, [0.0, 0.0, 1.0])
        e1 /= np.linalg.norm(e1)
        e2 = np.cross(direction, e1)
        s = np.linspace(0.0, 1.0, 1081)[:, None]
        tips = np.c_[-10.0 * np.cos(np.radians(-1080.0 * s)), -10.0 * np.sin(np.radians(-1080.0 * s)), 10.0 - 5.0 * s]
        rho, phi, h = np.meshgrid(np.linspace(0, 1, 6), np.radians(np.arange(0, 360, 10)), np.linspace(0, 8, 17), indexing="ij")
        body = (radius * rho.ravel()[:, None] * (np.cos(phi.ravel())[:, None] * e1 + np.sin(phi.ravel())[:, None] * e2)
                + h.ravel()[:, None] * direction)
        pts = (tips[:, None, :] + body[None, :, :]).reshape(-1, 3)
        return pts[pts[:, 2] <= 10.0]

    def measure(pts):
        """Of points round one centre (0, 0): the lowest Z, the nearest and farthest from the axis, and how far the top
        2 mm reach along +u, -u, +w, -w (u: the tool's lean seen from above)."""
        u = np.array([d[0], d[1], 0.0]) / np.hypot(d[0], d[1])
        w = np.array([-u[1], u[0], 0.0])
        r = np.hypot(pts[:, 0], pts[:, 1])
        top = pts[pts[:, 2] >= 8.0]
        return np.array([pts[:, 2].min(), r.min(), r.max(), (top @ u).max(), -(top @ u).min(), (top @ w).max(), -(top @ w).min()])

    want_g = measure(solid(d, 5.0))
    names = "lowest Z, radius from, radius to, the top's reach +u, -u, +w, -w"
    print("       the reference groove: %s = %s mm" % (names, " ".join("%.2f" % v for v in want_g)))

    def grooves(q, kind, label, expect=True):
        worst, outside, counts = 0.0, 0, []
        cut_ = q[kind == 1]
        centres = np.array([[20.0, 20.0], [-20.0, 20.0], [-20.0, -20.0], [20.0, -20.0]])
        near = np.argmin(np.linalg.norm(cut_[:, None, :2] - centres[None], axis=2), axis=1)
        got = []
        for k, c in enumerate(centres):
            pts = cut_[near == k] - [c[0], c[1], 0.0]
            counts.append(len(pts))
            if not len(pts):
                return False, "quadrant %d not cut" % (k + 1)
            g = measure(pts)
            got.append(g)
            worst = max(worst, float(np.abs(g - want_g).max()))
            outside += int((np.hypot(pts[:, 0], pts[:, 1]) > want_g[2] + 0.3).sum())
        text = "%s: points %s; largest difference from the reference %.3f mm; %d cut points outside the rings" % (label, counts, worst, outside)
        return worst <= 0.3 and outside == 0, text

    good, text = grooves(q, kind, sw.name)
    report(text + " (0.3 allowed)", good)
    note("%s: %d surface points cut by rapids (the turn to A20 C45 about a tip on the top face, the way back up)" % (sw.name, (kind == 2).sum()))
    mirrored = Demo(sw.name, sw.text, 4, "xyzac-trt-kins", trt, "identityfirst", trt_ini, DEMOS, conventional=True)
    q2, kind2, _ = mirrored.cut(mirrored.poses(), resolution=0.004)
    refuses(grooves(q2, kind2, "the same with the module's other sense (conventional-directions true)")[1], not grooves(q2, kind2, "")[0])
    q2, kind2, _ = sw.cut(p, diameter=8.0 * MM, resolution=0.004)
    refuses(grooves(q2, kind2, "the same cut by an 8 mm tool")[1], not grooves(q2, kind2, "")[0])

    # the boats
    for name, tool, how in (("boat-xyzac-stock.ngc", 4, TRT), ("boat-xyzbc-stock.ngc", 2, ("xyzbc-trt-kins", BC_PINS, "identityfirst", bc_ini))):
        b = demo(name, tool, *how)
        print("   %s: tool %.1f mm, the block X %.2f .. %.2f, Y %.2f .. %.2f, Z %.2f .. %.2f mm" % (
            (name, b.diameter / MM) + tuple(v for k in range(3) for v in (b.box[0][k] / MM, b.box[1][k] / MM))))
        p = b.poses()
        report("%s: %d poses; nothing is lost behind the first feed" % (name, len(p)), lost(b, p))
        known = p.known[p.vertex]
        feed = known & ((p.flags & MOVE) != 0) & ((p.flags & RAPID) == 0)
        t = p.tips[feed].astype(np.float64) / MM
        lo, hi = b.box[0] / MM, b.box[1] / MM

        def inside(lo, hi):
            return bool(np.all(t[:, :2] >= lo[:2] - 1e-6) and np.all(t[:, :2] <= hi[:2] + 1e-6) and t[:, 2].min() >= lo[2] - 0.01)

        report("%s: the feeds' tips lie over the block and not below it: X %.2f .. %.2f, Y %.2f .. %.2f, Z from %.2f" % (
            name, t[:, 0].min(), t[:, 0].max(), t[:, 1].min(), t[:, 1].max(), t[:, 2].min()), inside(lo, hi))
        refuses("the same on a block 10 mm shorter at each end", not inside(lo + [10.0, 0.0, 0.0], hi - [10.0, 0.0, 0.0]))
        q, kind, step = b.cut(p, resolution=0.01)
        c = q[kind == 1]
        slabs = np.arange(np.ceil(t[:, 0].min()) + 3.0, t[:, 0].max() - 3.0, 5.0)
        empty = [x for x in slabs if not ((c[:, 0] >= x) & (c[:, 0] < x + 5.0)).any()]
        report("%s: material is taken away over the hull's length: cut points X %.2f .. %.2f, in every 5 mm of X from %.0f to %.0f" % (
            name, c[:, 0].min(), c[:, 0].max(), slabs[0], slabs[-1] + 5.0), len(c) > 1000 and not empty)
        if "xyzbc" in name:      # (a finishing pass made for a roughed part: at the bow it goes up at B-75 through the raw block)
            r = q[kind == 2]
            note("%s: %d surface points cut by rapids, X %.1f .. %.1f, Z %.1f .. %.1f: the sample's own retract at B-75 (lines "
                 "1088, 1089) through the block it never roughed" % (name, len(r), r[:, 0].min(), r[:, 0].max(), r[:, 2].min(), r[:, 2].max()))
        else:
            report("%s: no rapid has cut (%d points)" % (name, (kind == 2).sum()), (kind == 2).sum() == 0)
        fast = copy.copy(p)
        fast.flags = np.where((p.flags & MOVE) != 0, p.flags | RAPID, p.flags).astype(p.flags.dtype)
        q2, kind2, _ = b.cut(fast, resolution=0.02)
        refuses("the same with every move a rapid: %d points cut by rapids" % (kind2 == 2).sum(), (kind2 == 2).sum() > 0)
        over, worst, n = b.travel(p)
        report("%s: inside the travel of xyz%s-trt.ini at all %d poses (the least room: %s)" % (name, "ac" if "ac" in name else "bc", n, worst), over == 0.0)

    # the dual rotary table, and the travel of the rest
    t = demo("xyzab-tdr-stock.ngc", 2, "xyzab_tdr_kins", tdr, "", tdr_ini)
    p = t.poses()
    report("%s: %d poses, %d of %d vertices known; nothing is lost behind the first feed" % (t.name, len(p), int(p.known.sum()), len(p.known)),
           lost(t, p) and bool(p.known[1:].all()))

    # The program sets G54 at the middle of table A's face while on the identity type at A0 B0 (G10 L20, line 10),
    # takes tool 2 (G43 H2) and goes to tip coordinates (M428) before its first move.  Its feeds, read from the text:
    # a square of 60 mm at X1 (lines 39 to 48: Y and Z from -30 to 30, the turns of A and B between its sides leave
    # the tip where it is) and one at X5 (lines 50 to 54, turning on the way).  Under tip coordinates the tip on the
    # work is the programmed point, on a straight line: every feed pose lies on its square.  The plate of the
    # WORKPIECE line is X 0 .. 6, Y and Z -40 .. 40 there
    # The demo's own line 38 (since 2026-12-09: LinuxCNC's sample has a traverse there, inside the plate) enters the first
    # square by a feed from X20 above its corner Y-30 Z-30 down to X1
    def squares(p):
        feed = p.known[p.vertex] & ((p.flags & MOVE) != 0) & ((p.flags & RAPID) == 0)
        at = p.tips[feed].astype(np.float64) / MM - t.box[0] / MM + [0.0, -40.0, -40.0]
        line = t.lines[p.vertex][feed]
        depth = np.where(line <= 48, 1.0, 5.0)
        off = np.maximum(np.abs(at[:, 0] - depth), np.abs(np.maximum(np.abs(at[:, 1]), np.abs(at[:, 2])) - 30.0))
        plunge = np.maximum.reduce([np.abs(at[:, 1] + 30.0), np.abs(at[:, 2] + 30.0), np.maximum(1.0 - at[:, 0], at[:, 0] - 20.0)])
        off = np.where(line == 38, plunge, off)
        return int(feed.sum()), float(off.max()) if feed.any() else np.inf, sorted(set(line.tolist()))
    n, off, fed = squares(p)
    report("%s: its %d feed poses (lines %d to %d) lie on the way the text programs: the feed down to X1 at the corner Y-30 "
           "Z-30 and the two squares, 60 mm wide at X1 and at X5 of the plate: off by %.1e mm at most" % (t.name, n, fed[0], fed[-1], off),
           n > 200 and off < 2e-3 and fed == [38] + list(range(39, 49)) + list(range(50, 55)))       # every G1 line of the text
    as_slides = t.poses(km.Plan(t.machine, SLIDES, piece=km.STOCK_PIECE, angle=km.STOCK_ANGLE))
    refuses("the same read as slide coordinates throughout: off the squares by %.1f mm" % squares(as_slides)[1], squares(as_slides)[1] > 1.0)
    for d in [t, sw] + pockets:
        over, worst, n = d.travel(d.poses() if d is not t else p)
        report("%s: inside the travel of its ini file at all %d poses (the least room: %s)" % (d.name, n, worst), over == 0.0)
    wrong = Demo(t.name, t.text, 2, "xyzab_tdr_kins", tdr, "", tdr_ini, DEMOS)
    wrong.limits = dict(wrong.limits, Z=np.array([-300.0, 300.0, -300.0, -120.0]))
    refuses("%s with joint Z limited to -120 (%s)" % (t.name, wrong.travel(p)[1]), wrong.travel(p)[0] > 0.0)


def verified_copy(path=None):
    """The baseline's kmotion_machine.py (dist/5axis/baseline, build 2 as it was frozen): what "unchanged" is measured against.

    Nothing is written beside it: this test only reads that folder, and it is never refreshed.
    """
    path = path or os.path.join(HERE, "dist", "5axis", "baseline", "kmotion_machine.py")
    spec = importlib.util.spec_from_file_location("kmotion_machine_verified", path)
    module = importlib.util.module_from_spec(spec)
    keep, sys.dont_write_bytecode = sys.dont_write_bytecode, True       # no __pycache__ in the frozen folder
    try:
        spec.loader.exec_module(module)
    finally:
        sys.dont_write_bytecode = keep
    return module


BEFORE = os.path.join(HERE, "dist", "5axis", "build2c", "before")   # the tree as it was before build 2c (build 2b's files)


def tree_before(*names):
    """The files of the tree as it was before build 2c (BEFORE; never refreshed), each loaded on the others:
    {name: module} for kmotion_kinscan and kmotion_machine and whatever else of that folder is named
    (kmotion_stock, after the caller's stand-ins of LinuxCNC's modules).  The texts are executed as they
    stand; an import of one of these names inside them - also the one kmotion_machine.timeline() makes
    each time it is called - finds the copy of that folder, not the tree's.  None where the folder is
    not at hand (it is no part of the repository)."""
    return _tree(BEFORE, names)


def tree_without(name, old, new):
    """The tree's own kmotion_kinscan and kmotion_machine with ONE rule taken out: in the file of this name the text
    old, which must stand there exactly once, is replaced by new.  The twin of a test of that rule."""
    return _tree(HERE, (), {name: (old, new)})


def _tree(folder, names, changes=None):
    import builtins
    import types
    own = {}

    def find(name, globals=None, locals=None, fromlist=(), level=0):
        if level == 0 and name in own:
            return own[name]
        return builtins.__import__(name, globals, locals, fromlist, level)

    scope = dict(vars(builtins), __import__=find)
    try:
        for name in ("kmotion_kinscan", "kmotion_machine") + tuple(names):
            file = os.path.join(folder, name + ".py")
            with open(file) as f:
                text = f.read()
            if changes and name in changes:
                old, new = changes[name]
                if text.count(old) != 1:
                    raise ValueError("%s: the rule to take out stands %d times in the file: %r" % (name, text.count(old), old))
                text = text.replace(old, new)
            module = types.ModuleType(name + "_before")
            module.__file__ = file
            module.__dict__["__builtins__"] = scope
            exec(compile(text, file, "exec", dont_inherit=True), module.__dict__)
            own[name] = module
    except OSError:
        return None
    return own


def unchanged(sphere):
    """A plan of ONE kind of coordinates gives build 1's arrays, to the bit."""
    if not os.path.isfile(os.path.join(HERE, "dist", "5axis", "baseline", "kmotion_machine.py")):
        # (a local frozen copy, not in the repository: a clone has none)
        print("  --   the frozen copy is not at hand (%s): one kind of coordinates is not compared with it"
              % os.path.join(HERE, "dist", "5axis", "baseline"))
        return
    old = verified_copy()
    rng = np.random.default_rng(7)
    boat = renderer(*program_moves(text_of("boat-xyzac.ngc.xz")))
    trt_pins = live_pins("live-trt.json")
    n = 3000
    random = (np.c_[rng.uniform(-3, 3, (n, 3)), rng.uniform(-400, 400, (n, 3)), rng.uniform(-1, 1, (n, 3))].astype(np.float32).astype(np.float64),
              rng.integers(0, 6, n), np.sort(rng.integers(1, 400, n)))
    offsets = np.c_[rng.uniform(-1, 1, (n, 3)), rng.uniform(-5, 5, (n, 3)), rng.uniform(-0.2, 0.2, (n, 3))]

    def machines(m):
        return [("KMotionCNC's rule", m.kmotioncnc(), "ABC"), ("a described A table", m.described({"ROTARY_TABLE": "A"}, origin=(0.5, 1.0, -2.0)), "A"),
                ("xyzac-trt-kins", m.from_module("xyzac-trt-kins", trt_pins, sparm="identityfirst").scaled(MM), "AC"),
                ("5axiskins", m.from_module("5axiskins", {"5axiskins.pivot-length": 250.0}).scaled(MM), "BC")]

    def differ(a, b):
        fields = ("status", "tips", "flags", "vertex", "follow", "known")
        same = all(np.array_equal(getattr(a, f), getattr(b, f)) and getattr(a, f).dtype == getattr(b, f).dtype for f in fields)
        return not (same and (a.directions is None) == (b.directions is None) and (a.directions is None or np.array_equal(a.directions, b.directions)))

    bad, done, poses = [], 0, 0
    for what, (rec, kinds, lines), tools in (("the sphere", sphere[:3], None), ("the boat", boat[:3], [0.0, 0.0, 0.25]), ("random records", random, offsets)):
        flags = pose_flags(kinds)
        for (name, new_m, letters), (_, old_m, _) in zip(machines(km), machines(old)):
            for mode in (TIP, SLIDES, UNKNOWN):
                if what == "the sphere" and (name, mode) not in (("KMotionCNC's rule", TIP), ("a described A table", SLIDES)):
                    continue                                  # (the largest record: the two rules it is used under)
                a = km.map_poses(km.Plan(new_m, mode, letters=letters), rec, flags, tools, lines, kinds)
                b = old.map_poses(old.Plan(old_m, mode, letters=letters), rec, flags, tools, lines, kinds)
                done, poses = done + 1, poses + len(a)
                if differ(a, b):
                    bad.append((what, name, mode))
    report("a plan of one kind of coordinates gives the arrays of build 1's frozen kmotion_machine.py to the bit: the sphere, the boat "
           "and random records with tool offsets, on four machines under TIP, SLIDES and UNKNOWN (%d mappings, %d poses)" % (done, poses),
           not bad and done == 26)
    rec, kinds, lines = boat[:3]
    a = km.map_poses(km.Plan(machines(km)[2][1], SLIDES, letters="AC"), rec, pose_flags(kinds), None, lines, kinds)
    b = old.map_poses(old.Plan(machines(old)[2][1], TIP, letters="AC"), rec, pose_flags(kinds), None, lines, kinds)
    refuses("the boat under slide coordinates is the frozen copy's under tip coordinates", differ(a, b))


# ------------------------------------------------------------------------------- 7: build 2c
RECORDS_2C = os.path.join(DATA, "build2c-records.npz")
TEXTS_2C = os.path.join(DATA, "build2c")       # the two demo programs as that probe had them: the records' line numbers are theirs
# what the probe's two programs ran on: the module, its pins as the live probe read them, sparm, the ini file the walk reads
MACHINES_2C = {"tdr": ("xyzab_tdr_kins", "live-tdr.json", "", ("tdr", "xyzab-tdr.ini"), "xyzab-tdr-stock.ngc"),
               "trt": ("xyzac-trt-kins", "live-trt.json", "identityfirst", ("trt", "xyzac-trt.ini"), "xyzac_switchkins_cut.ngc")}


def load2c(name, tree=None):
    """One load of build 2c's probe, mapped the way the Stock maps it.  tests/data/build2c-records.npz holds what was
    dumped inside AXIS at each load (dist/5axis/build2c/records/README.md): AXIS's own record of the program, the
    status, the kinematics type the machine was on, what the Stock of that day (build 2b) logged; tests/data/build2c
    holds the two programs as they were then.  The parse begins at the status's point on that type.  tree: tree_before()'s modules, for the tree as it was.
    Returns the Poses, the Timeline, the record's lines, that log, and whether the record is of the text at hand."""
    KS, KM = (ks, km) if tree is None else (tree["kmotion_kinscan"], tree["kmotion_machine"])
    z = np.load(RECORDS_2C)
    module, pins, sparm, ini, program = MACHINES_2C[name[:3]]
    machine = KM.from_module(module, live_pins(pins), sparm=sparm).scaled(MM)
    rec = KM.record_nine(z[name + "/axis_positions"], str(z[name + "/letters"]))
    lines, kinds = z[name + "/lines"], z[name + "/kinds"]
    tools = np.zeros((len(rec), 9))
    for row, values in zip(z[name + "/offset_rows"], z[name + "/offset_values"]):
        tools[row:] = values
    status = json.loads(str(z[name + "/status"]))
    k = np.array([MM] * 3 + [1.0] * 3 + [MM] * 3)
    position, offset = np.array(status["position"][:9]), np.array(status["tool_offset"][:9])
    number = int(z[name + "/kins_type"])
    with open(os.path.join(TEXTS_2C, program), "rb") as f:
        fresh = hashlib.sha256(f.read()).hexdigest() == str(z[name + "/sha256"])
    sc = KS.scan(os.path.join(TEXTS_2C, program), os.path.join(KINSCAN, *ini), start_type=number, g13_type=0, tip_type=1,
                 g434=status["kins_type"] != "ABSENT")
    tl = KM.timeline(machine, sc, rec, lines, kinds)
    plan = KM.Plan(machine, timeline=tl, start=((position - offset) * k, offset * k, machine.types[number]),
                   piece=km.STOCK_PIECE, angle=km.STOCK_ANGLE, letters=machine.letters())
    return KM.map_poses(plan, rec, pose_flags(kinds), tools, lines, kinds), tl, lines, str(z[name + "/log"]), fresh


def from_first_move(a, b):
    """Two loads of one program have the same poses from the pose its first move begins at (the record vertex in
    front of the first drawn one) to the end, to the bit: status, tip, direction, flags, what a run is followed in,
    the pose a change of coordinates adds, the vertex of every pose counted from there, the vertices known."""
    (pa, tla), (pb, tlb) = a[:2], b[:2]
    va, vb = int(np.argmax(tla.drawn)), int(np.argmax(tlb.drawn))
    ka, kb = pa.first_pose(va) - 1, pb.first_pose(vb) - 1
    if len(pa) - ka != len(pb) - kb or (pa.directions is None) != (pb.directions is None):
        return False
    names = ("status", "tips", "flags", "follow", "switch") + (() if pa.directions is None else ("directions",))
    return (all(np.array_equal(getattr(pa, n)[ka:], getattr(pb, n)[kb:]) for n in names)
            and np.array_equal(pa.vertex[ka:] - va, pb.vertex[kb:] - vb) and np.array_equal(pa.known[va - 1:], pb.known[vb - 1:]))


def part7():
    print("7  build 2c: the picture of a program does not depend on the type the machine is on when it is opened (R1); "
          "linuxcnc-dev's record of an M61 (R2); a tool offset code at an angle on each tree (R3)")
    before = tree_before()
    if before is None:
        print("  --   the tree as it was before build 2c is not at hand (%s): its twins are not shown" % BEFORE)
    tmp = tempfile.mkdtemp()
    try:
        _opened_on_tip(before)
        _made_up_2c(tmp, before)
        _offset_at_an_angle(tmp, before)
        _unchanged_2c(tmp, before)
    finally:
        shutil.rmtree(tmp)


def _opened_on_tip(before):
    """R1 (a), (c) and R2, from the loads of build 2c's probe."""
    names = ("tdr-master-i-start-type0", "tdr-master-ii-m61q2-m428-type1", "tdr-master-iii-after-run-type1",
             "tdr-master-ii-then-m429-type0", "tdr-master-iv-m429-type0", "tdr-dev-i-start-type0", "tdr-dev-ii-m428-type1",
             "tdr-dev-iii-after-run-type1", "trt-master-switchkins-start", "trt-master-switchkins-reopen-after-abort-type1",
             "trt-dev-switchkins-start", "trt-dev-switchkins-reopen-after-abort-type1")
    now = {name: load2c(name) for name in names}
    report("the records of build 2c's probe (tests/data/build2c-records.npz) are of the two demo programs as that probe had "
           "them (tests/data/build2c)", all(v[4] for v in now.values()))
    was = {} if before is None else {name: load2c(name, before) for name in names}

    def said(name, tree):
        """(poses, vertices known, the stretches as (first line, last line, reason, message, line of the change))."""
        p, tl, lines = tree[name][:3]
        return len(p), int(p.known.sum()), [(int(lines[s.first]), int(lines[s.last]), s.reason, s.message, s.line) for s in p.stretches]

    # ---- R1 (a): the tdr demo.  What the GUI said of the loads on type 1 is in the dumps: the fault, as it was seen
    i, ii, iii = (now[n] for n in names[:3])
    seen = all("122 poses of 122 vertices" in now[n][3] and "WARNING lines 39 to 56 are not cut: after the change of kinematics at line 22 "
               "the preview's X Y Z are not the machine's, and the program goes on from them (G10 L20)" in now[n][3] for n in names[1:3])
    report("xyzab-tdr-stock.ngc opened while the machine is on type 1 (the probe's loads ii: homed, M61 Q2, M428; iii: after a "
           "run, tool offset Z30): every pose from the one the first feed begins at is the pose of the load on type 0, to the bit "
           "(%d poses: status, tip, direction, flags, follow), every vertex is known and no stretch is left uncut.  What the "
           "starting point changes lies in front of that pose: opened on type 0 the program has the pose its change to tip "
           "coordinates adds there (rule 5; flags 0), opened on type 1 the machine stands on tip coordinates at both ends and "
           "there is none - %d poses against %d and %d; and the record vertex of the load itself is on %s and %s coordinates"
           % (len(i[0]) - 2, len(i[0]), len(ii[0]), len(iii[0]), i[1].modes[0], ii[1].modes[0]),
           seen and from_first_move(i, ii) and from_first_move(i, iii) and (len(i[0]), len(ii[0]), len(iii[0])) == (800, 799, 799)
           and int(i[0].switch.sum()) == 1 and bool(i[0].switch[1]) and i[0].flags[1] == 0 and not ii[0].switch.any() and not iii[0].switch.any()
           and all(v[0].known.all() and not v[0].stretches for v in (i, ii, iii)) and (i[1].modes[0], ii[1].modes[0]) == (SLIDES, TIP))
    report("... and opened on type 0 with another tool in the spindle and with the tool offset of a run (the probe's two other "
           "loads on type 0) it has the poses of the first load, all of them",
           all(from_first_move(i, now[n]) and len(now[n][0]) == 800 for n in names[3:5]))
    if before is not None:
        got = [said(n, was) for n in names[1:3]]
        refuses("the tree as it was, the two loads on type 1: %s - what the GUI showed" % (got,),
                got == [(122, 1, [(39, 56, ks.WHY_G10, 5, 22)])] * 2 and not from_first_move(i, was[names[1]]))
        report("the tree as it was gives the loads on type 0 their %d poses too" % len(was[names[0]][0]),
               all(from_first_move(i, was[n]) and len(was[n][0]) == 800 for n in (names[0],) + names[3:5]))
    # ---- R2: linuxcnc-dev's record has a tool change record for the M61 of line 20
    z = np.load(RECORDS_2C)
    m_rec, d_rec = (z[n + "/axis_positions"] for n in (names[0], names[6]))
    report("linuxcnc-dev's record of the tdr demo is master's with one vertex more, a tool change record at line 20 where the "
           "record's first vertex stands (the probe's load ii; kinds %s, lines %s)" % (z[names[6] + "/kinds"][:3], z[names[6] + "/lines"][:3]),
           np.array_equal(d_rec[2:], m_rec[1:]) and np.array_equal(d_rec[1], d_rec[0]) and list(z[names[6] + "/kinds"][:3]) == [5, 5, 3]
           and list(z[names[6] + "/lines"][:3]) == [0, 20, 39] and np.array_equal(z[names[6] + "/lines"][2:], z[names[0] + "/lines"][1:]))
    report("dev's record, the machine on type 1 (loads ii and iii): master's picture - every pose from the one the first feed "
           "begins at is master's, to the bit; %d poses, every vertex known" % len(now[names[6]][0]),
           all(from_first_move(i, now[n]) and now[n][0].known.all() and not now[n][0].stretches for n in names[6:8]))
    # the load at the start: AXIS on dev parsed the program before the GUI's pins were there, the preview read the
    # pivot's pins as 0 (the G10 L20 of line 10): its record and its WORKPIECE stand 50, 50, 100 mm off master's.  The
    # picture is the same cut in a workpiece that stands off by as much: the tip on the work at the end of every vertex
    p0, pd = i[0], now[names[5]][0]
    off = (pd.tips[ends_of(pd.vertex)][3:] - p0.tips[ends_of(p0.vertex)][2:]) / MM
    shift = (z[names[5] + "/workpiece"] - z[names[0] + "/workpiece"]) / MM
    work = i[2][2:] < 56                                        # (line 56 goes back to the machine's zero by G53)
    report("dev's record of the load at the start (type 0; the preview had read the pivot's pins as 0): every vertex known, and at "
           "the end of each vertex of the lines 39 to 54 the tip on the work is master's plus (%.0f, %.0f, %.0f) mm - the shift "
           "that record's WORKPIECE has too; the G53 move of line 56 ends where master's does"
           % tuple(shift[0]), pd.known.all() and not pd.stretches and np.allclose(shift, [50.0, 50.0, 100.0], atol=1e-9)
           and np.abs(off[work] - [50.0, 50.0, 100.0]).max() < 1e-3 and np.abs(off[-1]).max() < 1e-3)
    if before is not None:
        got = [said(n, was) for n in names[5:8]]
        refuses("the tree as it was, dev's three loads: %s" % (got[0],),
                got == [(123, 2, [(39, 56, ks.WHY_G10, 5, 22)])] * 3 and not from_first_move(i, was[names[6]]))
    # ---- R1 (c): the trunnion's switching demo opened again after an abort inside a helix (type 1, A20 C45)
    for tree, start, again in (("master", names[8], names[9]), ("linuxcnc-dev", names[10], names[11])):
        a, b = now[start], now[again]
        report("xyzac_switchkins_cut.ngc opened again on %s while the machine stands inside a helix on type 1 (A20 C45): every "
               "pose from the one the first feed begins at is the pose of the load at the start, to the bit (%d poses), every "
               "vertex known; in front of it %d poses against %d (the pose of the change to tip coordinates, as on the tdr)"
               % (tree, len(a[0]) - a[0].first_pose(int(np.argmax(a[1].drawn))) + 1, b[0].first_pose(3) - 1, a[0].first_pose(3) - 1),
               from_first_move(a, b) and b[0].known.all() and not b[0].stretches and (len(a[0]), len(b[0])) == (1974, 1973)
               and "1623 poses of 1623 vertices" in b[3] and "(G10 L20)" in b[3])
        if before is not None:
            got = said(again, was)
            refuses("the tree as it was: %d poses, %d of 1623 vertices known, %d stretch for %s behind the change at line %d"
                    % (got[0], got[1], len(got[2]), got[2][0][2], got[2][0][4]),
                    got[:2] == (1623, 2) and [s[2:] for s in got[2]] == [(ks.WHY_G10, 5, 15)] and from_first_move(a, was[start]))
    report("the trunnion demo's poses are the same on master's and on dev's record", from_first_move(now[names[8]], now[names[10]]))


class _MadeUp:
    """Made-up texts of build 2c on sim.xyzac-trt's machine, through the walk and the poses, and through a machine that
    runs them by LinuxCNC's compiled module (machine_run) where tests/kins/build has it.

    FRAME_A is opened on slide coordinates: traverses to A30 C20, the change to tip coordinates there, in front of the
    first feed.  The machine reads its position again at the change; the preview's interpreter goes on from the
    numbers it had.  FRAME_B is the shape of the fault: the machine stands on tip coordinates at A30 C20 when the
    program is opened, the text changes to slide coordinates (a real change now), and back in front of its first
    feed.  Into each go the lines that word X Y Z (or do not) and the code the preview's own X Y Z feed into."""
    FRAME_A = "G21 G90 F100\nG0 X10 Y5 Z0 A30 C20\nG12.1 P1\n%s\n%s\nG1 X1 Y2 Z3\nG1 X4\nG1 Y6 Z-1 A10\nM2\n"
    FRAME_B = "G21 G90 F100\nG12.1 P0\n%s\n%s\nG12.1 P1\nG0 X3 Y1 Z4\nG1 X1 Y2 Z3\nG1 X4\nG1 Y6 Z-1 A10\nM2\n"
    STANDS = (12.0, -7.0, 30.0, 30.0, 20.0)                     # the slides and the angles FRAME_B is opened at
    TOL = 5e-4

    def __init__(self, tmp):
        self.tmp, self.pins = tmp, live_pins("live-trt.json")
        self.ini = os.path.join(KINSCAN, "trt", "xyzac-trt.ini")
        self.frame_ini = os.path.join(tmp, "frame.ini")         # the same with the setting LinuxCNC's samples have
        with open(self.ini) as f:
            body = f.read()
        with open(self.frame_ini, "w") as f:
            f.write(body.replace("[RS274NGC]", "[RS274NGC]\nMACHINE_MOVES_IN_MACHINE_FRAME = 1", 1))
        self.kins = None
        if os.path.exists(os.path.join(KINS_BUILD, "lib_xyzac-trt-kins.so")):
            self.kins = Kins("xyzac-trt-kins", "XYZAC", "identityfirst", tmp)
            for pin, value in self.pins.items():
                self.kins.setp(pin, value)

    @staticmethod
    def feed(text):
        return text.splitlines().index("G1 X1 Y2 Z3") + 1

    def go(self, text, tree=None, drawn=None, setting=False, g434=True, learned=None):
        """The text through one tree.  drawn: the text as the preview ran it, where a condition kept lines from running.
        setting: the ini file has [RS274NGC] MACHINE_MOVES_IN_MACHINE_FRAME.  g434: the status has kins_type (master).
        learned: a type number an earlier run showed on the first feed, as the Stock hands it to the plan.
        -> the stretches as (first line, last line, reason, message, line of the change); whether every vertex is
        known; whether no drawn vertex is; and by the module, how far the status of a known drawn vertex is from the
        machine's, and how far the RECORD is at the drawn vertices."""
        KS, KM = (ks, km) if tree is None else (tree["kmotion_kinscan"], tree["kmotion_machine"])
        kins, tip = self.kins, text.startswith(self.FRAME_B[:22])
        items = items_of(text if drawn is None else drawn, offsets=True)
        joints, load = np.array(self.STANDS if tip else [0.0] * 5), np.zeros(9)
        if tip:                                                # (FRAME_B is not run without the module)
            kins.switch(1)
            kins.settool(0.0)
            load = kins.forward(joints)
        on_master = g434 and kins is not None
        rec, kinds, lines, tools, item, frac = preview(items, load, number=int(tip), reread=rereading(kins) if on_master else None,
                                                       slides=slide_moves(kins) if on_master and setting else None)
        path = os.path.join(self.tmp, "made.ngc")
        with open(path, "w") as f:
            f.write(text)
        machine = KM.from_module("xyzac-trt-kins", self.pins, sparm="identityfirst")
        sc = KS.scan(path, self.frame_ini if setting else self.ini, start_type=int(tip), g13_type=0, tip_type=1, g434=g434)
        taught = None if learned is None else [(int(np.nonzero(lines == self.feed(text))[0][0]), int(learned))]
        plan = KM.Plan(machine, timeline=KM.timeline(machine, sc, rec, lines, kinds), start=(load, np.zeros(9), TIP if tip else SLIDES),
                       piece=0.0, angle=0.0, letters=machine.letters(), learned=taught)
        p = KM.map_poses(plan, rec, pose_flags(kinds), tools, lines, kinds)
        stretches = [(int(lines[s.first]), int(lines[s.last]), s.reason, s.message, s.line) for s in p.stretches]
        cuts = kinds <= 2
        if kins is None:
            return stretches, bool(p.known.all()), not p.known[cuts].any(), None, None
        spans, _ = machine_run(kins, items, joints, int(tip), 0.0, 1, joints_stay=g434, slide_g53=g434 and setting)
        truth = np.array([spans[item[v]][0] + frac[v] * (spans[item[v]][1] - spans[item[v]][0]) for v in range(len(rec))])
        k = p.known & cuts
        worst = float(np.abs(p.status[ends_of(p.vertex)][k] - truth[k]).max()) if k.any() else 0.0
        return stretches, bool(p.known.all()), not p.known[cuts].any(), worst, float(np.abs(rec[cuts] - truth[cuts]).max())

    def cut(self, got):
        """Every line is cut, and where the module is at hand the status is the machine's at every drawn vertex."""
        return not got[0] and got[1] and (got[3] is None or got[3] < self.TOL)

    def stays(self, got, text, why):
        """No drawn vertex is known, and the lines from the first feed to the last are said with this reason and the
        change to tip coordinates in front of the first feed (the last change there: the one the message names)."""
        change = text.splitlines().index("G12.1 P1") + 1
        return got[2] and got[0][-1:] == [(self.feed(text), self.feed(text) + 2, why, 5, change)]


def _made_up_2c(tmp, before):
    """R1 (b).  Which lines are cut is worked by hand from each text; where the machine really is, the module says."""
    mu = _MadeUp(tmp)
    A, B, kins = mu.FRAME_A, mu.FRAME_B, mu.kins
    if kins is None:
        print("       tests/kins/build has no compiled modules: where the machine really is is not compared, and the texts "
              "opened on tip coordinates are not run")
    frames = (A,) if kins is None else (A, B)
    codes = (("G10 L20 P0 X1 Z-3", ks.WHY_G10), ("G92 Y7 Z1", ks.WHY_G92), ("G52 X4 Z1", ks.WHY_G52), ("#1 = #<_x>", ks.WHY_READ),
             ("G91 G0 X1 Z2\nG90", ks.WHY_INC))
    worded = ("G0 X2 Y2 Z2", "G0 Z2\nG0 X2 Y2", "G53 G0 X2 Y2 Z2")
    # ---- cut: X, Y and Z worded behind the change by traverses the record does not hold, then the code
    got = {(f, w, c): mu.go(f % (w, c)) for f in frames for w in worded for c, _ in codes}
    report("behind a change at A30 C20 and traverses that word X, Y and Z (one line, two lines, a G53 line), each of G10 L20, G92, "
           "G52, a read of the position and an incremental traverse leaves every line cut: %d texts, opened on slide and on tip "
           "coordinates%s" % (len(got), "" if kins is None else "; at every drawn vertex the status is the machine's by the "
                              "module's own kinematics (off by %.1e mm at most)" % max(v[3] for v in got.values())),
           all(mu.cut(v) for v in got.values()))
    if before is not None and kins is not None:
        was = {key: mu.go(key[0] % key[1:], before) for key in got}
        refuses("the tree as it was, the texts opened on tip coordinates: none is cut, and behind an offset code nothing to the "
                "end of the program (%s)" % (was[B, worded[0], codes[0][0]][0],),
                all(not mu.cut(was[B, w, c]) for w in worded for c, _ in codes)
                and all(mu.stays(was[B, w, c], B % (w, c), why) for w in worded for c, why in codes if why in ks.FOR_GOOD))
        report("... and the texts opened on slide coordinates it cut already, but for the incremental traverse (the line of the "
               "first feed: %s)" % (was[A, worded[0], codes[4][0]][0],),
               all(mu.cut(was[A, w, c]) == (why != ks.WHY_INC) for w in worded for c, why in codes))
    # ---- not cut and said: X Y Z are not all worded so when the code comes
    plain = {"not worded since": "(nothing)", "X and Y only": "G0 X2 Y2", "incrementally": "G91 G0 X2 Y2 Z2\nG90"}
    hidden = {"under a condition": "o100 if [#5399 GT 0]\nG0 X2 Y2 Z2\no100 endif",
              "in a loop the text cannot count": "o101 while [#5399 GT 0]\nG0 X2 Y2 Z2\no101 endwhile"}
    stay = (("G10 L20 P0 Z0", ks.WHY_G10), ("G92 Z0", ks.WHY_G92), ("G52 Z1", ks.WHY_G52))
    got, far = {}, []
    for f in frames:
        for name, words in list(plain.items()) + list(hidden.items()):
            for code, why in stay:
                text = f % (words, code)
                drawn = text.replace(words, "\n".join("(not run)" for _ in words.splitlines())) if name in hidden else None
                got[f, name, code] = mu.go(text, drawn=drawn), text, why
                if kins is not None and why != ks.WHY_G52 and name in ("not worded since", "X and Y only"):
                    far.append(got[f, name, code][0][4])
    report("... and where X Y Z are %s, G10 L20, G92 and G52 leave everything behind them uncut to the end of the program, said "
           "with the code (%d texts: %s)%s" % ("; ".join(list(plain) + list(hidden)), len(got), got[A, "X and Y only", stay[0][0]][0][0][-1],
                                             "" if kins is None else "; behind G10 L20 and G92 the record is %.1f mm and more off "
                                             "the machine's own numbers" % min(far)),
           all(mu.stays(*v) for v in got.values()) and (kins is None or min(far) > 1.0))
    refuses("the same asked of a text that words all three",
            not mu.stays(mu.go(A % (worded[0], stay[0][0])), A % (worded[0], stay[0][0]), ks.WHY_G10))
    # ---- a value read from the position while it was not right, used to word an axis on a LATER line: the preview and
    # the machine each go to a number of their own (here both stay at their own Z), so that axis is not worded and the
    # code behind computes from a Z that is not the machine's (the review of build 2c, finding 1).  WORD does not
    # read "Z#1", which is what happens: neither moves in Z
    late = "#1 = #<_z>\nG0 X2 Y2 Z#1"
    got = {(f, code): (mu.go(f % (late, code)), f % (late, code), why) for f in frames for code, why in stay[:2]}
    report("Z read from the position behind the change and worded with that value on a later line (#1 = #<_z>, then G0 X2 Y2 "
           "Z#1): G10 L20 and G92 behind it leave everything uncut and said, %d texts%s"
           % (len(got), "" if kins is None else "; the record is %.1f mm and more off the machine's own numbers"
              % min(v[0][4] for v in got.values())),
           all(mu.stays(*v) for v in got.values()) and (kins is None or min(v[0][4] for v in got.values()) > 1.0))
    counted = tree_without("kmotion_kinscan", 'fixed |= set(e.fixes or "")', 'fixed |= set(e.words or "")')
    was = {key: mu.go(v[1], counted) for key, v in got.items()}
    refuses("the same asked of a walk that counts every worded letter, whatever its value: it cuts every line%s"
            % ("" if kins is None else ", %.1f mm and more off the machine at vertices it gives as known" % min(v[3] for v in was.values())),
            not any(mu.stays(was[key], got[key][1], got[key][2]) for key in got)
            and (kins is None or min(v[3] for v in was.values()) > 1.0))
    # a number the text itself puts into the parameter is a number the text fixes: worded, and cut
    fixed = "#1 = 2\nG0 X2 Y2 Z#1"
    got = [mu.go(f % (fixed.replace("Z#1", "Z2"), code)) for f in frames for code, _ in stay[:2]]
    scans = []
    for f in frames:
        with open(os.path.join(tmp, "fixed.ngc"), "w") as fh:
            fh.write(f % (fixed, stay[0][0]))
        sc = ks.scan(os.path.join(tmp, "fixed.ngc"), mu.ini, start_type=int(f is B), g13_type=0, tip_type=1, g434=True)
        scans.append([e.safe for e in sc.entries if e.kind == "offset"])
    report("... and with a number the text puts into the parameter (#1 = 2) the walk takes Z as worded: the offset code is "
           "safe (%s), as in the text with Z2 in its place, which is cut and right" % (scans,),
           all(sc == [True] for sc in scans) and all(mu.cut(v) for v in got))
    # ---- a loop the text cannot count that holds a change: its body may run again behind its own change, so an offset
    # code in it is not safe even where X Y Z were all worded in front of the loop (finding 3: the rule had no test)
    loop = A % ("G0 X2 Y2 Z2\no101 while [#5399 GT 0]\nG10 L20 P0 Z0\n%s\no101 endwhile", "(nothing)")
    marks = {}
    for name, body, tree in (("with a change", "G13.1\nG12.1 P1", None), ("without one", "(none)\n(none)", None),
                             ("with a change, by a walk without the rule", "G13.1\nG12.1 P1",
                              tree_without("kmotion_kinscan", "        if i in loop_tops:", "        if False:"))):
        with open(os.path.join(tmp, "loop.ngc"), "w") as fh:
            fh.write(loop % body)
        KS = ks if tree is None else tree["kmotion_kinscan"]
        sc = KS.scan(os.path.join(tmp, "loop.ngc"), mu.ini, start_type=0, g13_type=0, tip_type=1, g434=True)
        marks[name] = [e.safe for e in sc.entries if e.kind == "offset"]
    report("an offset code in a loop the text cannot count, X Y Z all worded in front of the loop: not safe where the loop "
           "holds a change of type, safe where it holds none (%s)" % ({k: v for k, v in marks.items() if "rule" not in k},),
           marks["with a change"] == [False] and marks["without one"] == [True])
    refuses("the same asked of a walk without the rule for such loops (%s)" % (marks["with a change, by a walk without the rule"],),
            marks["with a change, by a walk without the rule"] != [False])
    # ---- G10 L2 sets the offset to its words and takes nothing from the point: harmless wherever it stands
    text = A % ("(nothing)", "G10 L2 P0 Z5")
    got = mu.go(text)
    report("G10 L2 behind the change with nothing worded: every line is cut%s (the stand-in keeps G10 L2 apart from G10 L20: "
           "finding 4)" % ("" if kins is None else ", and the status is the machine's (%.1e mm off)" % got[3],), mu.cut(got))
    refuses("the same asked of G10 L20 in its place", not mu.cut(mu.go(A % ("(nothing)", "G10 L20 P0 Z5"))))
    # a read of the position there is not for good: each axis counts again when a drawn move has worded it (lines 6, 7, 8
    # word X Y Z, X, Y Z); without the read only the first feed is not cut, its start not being known
    text, bare = A % ("G0 X2 Y2", "#1 = #<_z>"), A % ("G0 X2 Y2", "(nothing)")
    got, none = mu.go(text), mu.go(bare)
    report("a read of the position behind X and Y only: not cut from the first feed to the feed that words the last of X Y Z "
           "again (%s); without the read only the first feed is not cut (%s)" % (got[0], none[0]),
           [s[:2] + s[3:] for s in got[0]] == [(6, 8, 5, 3)] and [s[:2] + s[3:] for s in none[0]] == [(6, 6, 5, 3)])
    # ... and likewise behind each of the wordings that do not count.  Opened on slide coordinates: from the first feed to
    # the feed that words the last of X Y Z again.  Opened on tip coordinates the read stands between the two changes,
    # and the traverse behind the second words X Y Z: the first feed
    reads = {}
    for f in frames:
        for name, words in list(plain.items()) + list(hidden.items()):
            text = f % (words, "#1 = #<_z>")
            drawn = text.replace(words, "\n".join("(not run)" for _ in words.splitlines())) if name in hidden else None
            reads[f, name] = text, drawn, mu.go(text, drawn=drawn)

    def left(f, text, got):
        return [s[:2] + s[3:4] for s in got[0]] == [(mu.feed(text), mu.feed(text) + (2 if f is A else 0), 5)] and not got[1]
    report("a read of the position where X Y Z are %s: not cut and said, %d texts (opened on slide coordinates lines %s, "
           "with %r)" % ("; ".join(list(plain) + list(hidden)), len(reads), reads[A, "not worded since"][2][0][0][:2],
                         reads[A, "not worded since"][2][0][0][2]),
           all(left(f, text, got) for (f, _), (text, _, got) in reads.items()))
    safe = A % (worded[0], "#1 = #<_z>")
    refuses("the same asked of a read behind words of all three", not left(A, safe, mu.go(safe)))
    if before is not None:
        report("... which are the lines the tree as it was left uncut there, with its reasons",
               all(mu.go(text, before, drawn=drawn)[:3] == got[:3] for text, drawn, got in reads.values()))
        if kins is not None:
            safe = B % (worded[0], "#1 = #<_z>")
            refuses("the same asked of a read behind words of all three, opened on tip coordinates (cut now: %s, not then: %s)"
                    % (mu.go(safe)[0], mu.go(safe, before)[0]), mu.go(safe, before)[:3] != mu.go(safe)[:3])
    # ---- a type learned from a run (the Stock hands it to the plan at the program's next load): the machine changed its
    # type where the text has no change, and from there on the text cannot tell where the preview's X Y Z are the
    # machine's again - every reason counts as it did
    if before is not None:
        texts = [f % (worded[0], c) for f in frames for c, _ in codes]
        report("the %d texts that word X, Y and Z, with a type learned from a run for the first feed (type 0, type 1): the "
               "lines not cut and their reasons are those of the tree as it was" % len(texts),
               all(mu.go(text, learned=n)[:3] == mu.go(text, before, learned=n)[:3] for text in texts for n in (0, 1)))
        if kins is not None:
            refuses("the same asked without what was learned: the texts opened on tip coordinates are cut now",
                    not all(mu.go(text)[:3] == mu.go(text, before, learned=0)[:3] for text in texts))
    # ---- G53: with X, Y and Z worded it fixes the point under every type and setting (above).  With fewer it fixes the
    # letters it words where it is a plain move; where it moves the SLIDES (master with [RS274NGC]
    # MACHINE_MOVES_IN_MACHINE_FRAME, off the machine's frame) the slides not worded stay where the preview believes
    # them, and nothing is right behind it
    text = A % ("G0 X2 Y2\nG53 G0 Z50", "G10 L20 P0 Z0")
    slides, plain_master, plain_29 = mu.go(text, setting=True), mu.go(text), mu.go(text, setting=True, g434=False)
    report("X and Y worded, then G53 G0 Z50, then G10 L20: not cut on master with MACHINE_MOVES_IN_MACHINE_FRAME (%s%s); cut "
           "where G53 is a plain move - master without the setting, a LinuxCNC without kins_type with it"
           % (slides[0][-1:], "" if kins is None else "; the record is %.1f mm off the machine's numbers there" % slides[4]),
           mu.stays(slides, text, ks.WHY_G10) and mu.cut(plain_master) and mu.cut(plain_29) and (kins is None or slides[4] > 1.0))
    # ... also where Z is worded again behind it and the code then words all three: the G53 move left X and Y where the
    # preview believed their slides, and nothing but new words of all three makes them right (finding 2)
    text3 = A % ("G0 X2 Y2\nG53 G0 Z50\nG0 Z2", "G10 L20 P0 X0 Y0 Z0")
    got = mu.go(text3, setting=True)
    report("X and Y worded, G53 G0 Z50, Z worded again, then G10 L20 P0 X0 Y0 Z0: not cut and said on master with the setting "
           "(%s)" % (got[0][-1:],), mu.stays(got, text3, ks.WHY_G10))
    if kins is not None:
        kept = mu.go(text3, tree_without("kmotion_kinscan", "            if joints:\n                if fixed != all3:",
                                         "            if False:\n                if fixed != all3:"), setting=True)
        refuses("the same asked of a walk that keeps the axes worded in front of such a G53 move: it cuts every line, %.1f mm "
                "off the machine at vertices it gives as known" % kept[3], not mu.stays(kept, text3, ks.WHY_G10) and kept[3] > 1.0)
    bare = A % ("G0 X2 Y2\nG53 G0 Z50", "(nothing)")
    got = mu.go(bare, setting=True)
    report("the same without the offset code: the first feed is not cut, its start not being known (%s), and what follows is "
           "cut and right" % (got[0],), [s[:2] + s[3:] for s in got[0]] == [(7, 7, 5, 3)] and (kins is None or got[3] < mu.TOL))
    if before is not None and kins is not None:
        was = mu.go(text, before, setting=True), mu.go(bare, before, setting=True)
        refuses("the tree as it was cut both: with the offset code %.1f mm off the machine at the drawn vertices, without it "
                "the first feed from a start it did not know (%s, %s)" % (was[0][3], was[0][0], was[1][0]),
                not was[0][0] and was[0][3] > 1.0 and not was[1][0])
    # a G53 move the record holds, behind a change made at a drawn vertex at an angle: where it moves the slides the
    # stretch begins with it and is said with it, until moves the record holds have worded X, Y and Z again
    text = "G21 G90 F100\nG1 X10 Y5 Z0 A30 C20\nG12.1 P1\nG53 G0 Z50\nG1 X1 Y2\nG1 Z3\nM2\n"
    slides, plain_master, plain_29 = mu.go(text, setting=True), mu.go(text), mu.go(text, setting=True, g434=False)
    report("a change at A30 C20, then G53 G0 Z50, G1 X1 Y2, G1 Z3: where G53 moves the slides, not cut and said with the G53 move "
           "until Z is worded again (%s), what is known is the machine's; where G53 is a plain move every line is cut and right"
           % (slides[0],), slides[0] == [(4, 6, ks.WHY_G53, 5, 3)] and (kins is None or slides[3] < mu.TOL)
           and mu.cut(plain_master) and mu.cut(plain_29))
    if before is not None and kins is not None:
        was = mu.go(text, before, setting=True)
        refuses("the tree as it was took the Z of that G53 move as right: %.1f mm off the machine at a vertex it gives as known "
                "(%s)" % (was[3], was[0]), was[3] > 1.0)


def _offset_at_an_angle(tmp, before):
    """R3: a tool offset code at an angle, from what build 2b's GUI runs 7m (master) and 7d (linuxcnc-dev) measured on
    sim.xyzac-trt: homed, G53 G0 Z100, M428, G0 A30 C45 - position (0, 0, 100), the slides at (0, -42.320508,
    77.942286) on both - then G43.1 Z15.  Master: the slides stay, the position is (-5.303301, -5.303301, 102.009619).
    linuxcnc-dev: the position stays, the slides go to (0, -34.820508, 79.951905)."""
    pins, ini = live_pins("live-trt.json"), os.path.join(KINSCAN, "trt", "xyzac-trt.ini")
    text = "G21 G90 F1000\nG53 G0 X0 Y0 Z100\nG12.1 P1\nG1 A30 C45\nG43.1 Z15\nG1 A31\nM2\n"
    position = {"master": np.array([-5.303301, -5.303301, 102.009619]), "linuxcnc-dev": np.array([0.0, 0.0, 100.0])}
    slides = {"master": (0.0, -42.320508, 77.942286), "linuxcnc-dev": (0.0, -34.820508, 79.951905)}
    TOL = 3e-6
    items = items_of(text)
    # the record of each tree's preview: master's interpreter reads its point again at the code (here: to the measured
    # position less the offset), dev's shifts it by the offset; the renderer's point moves by the offset on both
    records = {"master": preview(items, np.zeros(9), reread=lambda point, old, new, number: np.r_[position["master"] - [0.0, 0.0, new], point[3:]]),
               "linuxcnc-dev": preview(items, np.zeros(9))}
    path = os.path.join(tmp, "angle.ngc")
    with open(path, "w") as f:
        f.write(text)

    def go(record, g434, tree=None):
        """-> X Y Z of the status where the code left the machine (the record vertex in front of line 6's feed) and at
        the end of that feed, which words no X Y Z; None where one of the two is not known."""
        KS, KM = (ks, km) if tree is None else (tree["kmotion_kinscan"], tree["kmotion_machine"])
        rec, kinds, lines, tools = records[record][:4]
        machine = KM.from_module("xyzac-trt-kins", pins, sparm="identityfirst")
        sc = KS.scan(path, ini, start_type=0, g13_type=0, tip_type=1, g434=g434)
        plan = KM.Plan(machine, timeline=KM.timeline(machine, sc, rec, lines, kinds), start=(np.zeros(9), np.zeros(9), SLIDES),
                       piece=0.0, angle=0.0, letters=machine.letters())
        p = KM.map_poses(plan, rec, pose_flags(kinds), tools, lines, kinds)
        at = [int(np.nonzero((kinds == 3) & (lines == 6))[0][0]), len(rec) - 1]
        return p.status[ends_of(p.vertex)][at][:, :3] if p.known[at].all() else None

    def off(got, tree):
        return np.inf if got is None else float(np.abs(got - (position[tree] - [0.0, 0.0, 15.0])).max())

    got = {tree: go(tree, tree == "master") for tree in records}
    for tree in records:
        report("G43.1 Z15 on tip coordinates at A30 C45, %s (%s kins_type in the status): behind the code and at the end of the "
               "next feed the status is the measured position less the offset, %s (off by %.1e mm)"
               % (tree, "with" if tree == "master" else "no", (position[tree] - [0.0, 0.0, 15.0]).tolist(), off(got[tree], tree)),
               off(got[tree], tree) < TOL)
    wrong = {"master": go("master", False), "linuxcnc-dev": go("linuxcnc-dev", True)}
    refuses("master's record by the rule of a LinuxCNC without kins_type (off by %.1f mm), dev's by master's rule (off by %.1f mm)"
            % (off(wrong["master"], "master"), off(wrong["linuxcnc-dev"], "linuxcnc-dev")),
            off(wrong["master"], "master") > 1.0 and off(wrong["linuxcnc-dev"], "linuxcnc-dev") > 1.0)
    if before is not None:
        was = {tree: off(go(tree, tree == "master", before), tree) for tree in records}
        report("the tree as it was is right on master's record (off by %.1e mm)" % was["master"], was["master"] < TOL)
        refuses("the tree as it was on dev's record: master's rule there too, %.1f mm off the measured position" % was["linuxcnc-dev"],
                was["linuxcnc-dev"] > 1.0)
    if not all(os.path.exists(os.path.join(KINS_BUILD, "lib_%s.so" % m)) for m, _, _ in TABLE_MODULES):
        print("  --   tests/kins/build has no compiled modules: the measured slides and more angles are not compared")
        return
    kins = Kins("xyzac-trt-kins", "XYZAC", "identityfirst", tmp)
    for pin, value in pins.items():
        kins.setp(pin, value)
    kins.switch(1)
    found = {}
    for tree, length, point in (("before", 0.0, np.array([0.0, 0.0, 100.0])), ("master", 15.0, got["master"][0] + [0.0, 0.0, 15.0]),
                                ("linuxcnc-dev", 15.0, got["linuxcnc-dev"][0] + [0.0, 0.0, 15.0])):
        kins.settool(length)
        found[tree] = kins.inverse(np.r_[point, 30.0, 0.0, 45.0, 0.0, 0.0, 0.0], np.zeros(5))[:3]
    report("LinuxCNC's compiled module puts the slides where they were measured: in front of the code %s, and at the status "
           "above behind it %s on master (they stay) and %s on linuxcnc-dev" % tuple(np.round(found[k], 6).tolist() for k in found),
           np.abs(found["before"] - slides["master"]).max() < TOL and np.abs(found["master"] - slides["master"]).max() < TOL
           and np.abs(found["linuxcnc-dev"] - slides["linuxcnc-dev"]).max() < TOL)
    refuses("the slides of master's status asked to be dev's", np.abs(found["master"] - slides["linuxcnc-dev"]).max() > 1.0)
    # more angles: the random programs of part 4 with traverses and tool offset codes among them, on a machine whose
    # position stays at a tool offset code (machine_run, joints_stay False) and its preview (no point read again)
    cases, loaded = traverse_cases(10), {}

    def run(g434):
        worst, known, vertices = 0.0, 0, 0
        for module, letters, sparm, case_pins, joints, tool, number, case_text in cases:
            if (module, sparm) not in loaded:
                loaded[module, sparm] = Kins(module, letters, sparm, tmp)
            k = loaded[module, sparm]
            for pin, value in case_pins.items():
                k.setp(pin, value)
            k.switch(number)
            k.settool(tool)
            load = k.forward(joints)
            load[2] -= tool
            types = km.switch_types(module, sparm)
            machine = km.from_module(module, case_pins, sparm=sparm)
            its = items_of(case_text)
            rec, kinds, lines, tools, item, frac = preview(its, load, tool, None, number)
            spans, tip = machine_run(k, its, joints, number, tool, next(n for n in types if types[n] == TIP), joints_stay=False)
            p, _ = through(machine, case_text, rec, kinds, lines, tools, number, start=(load, [0.0, 0.0, tool], machine.types[number]),
                           folder=tmp, g434=g434)
            e, ok = ends_of(p.vertex), p.known
            for v in np.nonzero(ok)[0]:
                begin, end = spans[item[v]]
                if kinds[v] <= 2:
                    worst = max(worst, float(np.abs(p.status[e][v] - (begin + frac[v] * (end - begin))).max()))
                worst = max(worst, float(np.abs(p.tips[e][v] - tip(item[v], frac[v])).max()))
            known += int(ok.sum())
            vertices += len(rec)
        return worst, known, vertices

    worst, known, vertices = run(False)
    report("%d random programs with tool offset codes among traverses on a LinuxCNC without kins_type, whose position stays at "
           "the code: at each of the %d of %d vertices the product gives as known the status and the tip are the machine's by the "
           "module's own kinematics (off by %.1e mm at most).  (Master's machine, whose slides stay: part 4)"
           % (len(cases), known, vertices, worst), worst < 5e-4 and known > 0.7 * vertices)
    refuses("the same by master's rule (off by %.1f mm)" % run(True)[0], run(True)[0] > 1.0)


OLD_FIELDS = ("modes", "numbers", "own", "pre", "ahead", "doubt", "hidden", "turned", "stands", "via", "switch", "mark", "coded",
              "late", "code", "early", "codemode", "joined", "drawn")


def differs(a, b):
    """The names of what differs between two (Poses, Timeline): every field a Timeline had before build 2c, the reasons
    by their words, and every array of the Poses, to the bit.  Empty: the same picture."""
    (pa, tla), (pb, tlb) = a[:2], b[:2]
    out = [n for n in OLD_FIELDS if not np.array_equal(getattr(tla, n), getattr(tlb, n))]
    out += [n for n in ("before", "mid", "after") if [tla.reasons[c] for c in getattr(tla, n)] != [tlb.reasons[c] for c in getattr(tlb, n)]]
    out += [n for n in ("why", "start_mode", "start_matters") if getattr(tla, n) != getattr(tlb, n)]
    if len(pa) != len(pb) or (pa.directions is None) != (pb.directions is None):
        return out + ["the number of poses"]
    out += [n for n in ("status", "tips", "follow") + (() if pa.directions is None else ("directions",))
            if not np.array_equal(getattr(pa, n), getattr(pb, n), equal_nan=True)]
    out += [n for n in ("flags", "vertex", "known", "switch") if not np.array_equal(getattr(pa, n), getattr(pb, n))]
    return out + (["stretches"] if [tuple(s) for s in pa.stretches] != [tuple(s) for s in pb.stretches] else [])


def _unchanged_2c(tmp, before):
    """R1 (d): what the tests have, loaded on type 0, through the tree as it was and the tree as it is."""
    if before is None:
        return
    KSB, KMB = before["kmotion_kinscan"], before["kmotion_machine"]
    # ---- the recorded demos, as part 6 loads them
    trt, tdr = live_pins("live-trt.json"), live_pins("live-tdr.json")
    how = {"xyzab-tdr-stock": ("xyzab_tdr_kins", tdr, "", ("tdr", "xyzab-tdr.ini")),
           "xyzab-tdr-stock-2c": ("xyzab_tdr_kins", tdr, "", ("tdr", "xyzab-tdr.ini")),
           "boat-xyzbc-stock": ("xyzbc-trt-kins", BC_PINS, "identityfirst", ("trt", "xyzbc-trt.ini"))}
    texts, z, odd = demo_texts(), np.load(DEMO_RECORDS), []
    keys = sorted(set(k.split("/")[0] for k in z.files))
    for key in keys:
        module, pins, sparm, ini = how.get(key, ("xyzac-trt-kins", trt, "identityfirst", ("trt", "xyzac-trt.ini")))
        path = os.path.join(DEMOS, key + ".ngc") if key != "xyzab-tdr-stock-2c" else os.path.join(TEXTS_2C, "xyzab-tdr-stock.ngc")
        if not os.path.exists(path):
            path = os.path.join(tmp, key + ".ngc")
            with open(path, "w", newline="") as f:
                f.write(texts[key + ".ngc"])
        rec = km.record_nine(z[key + "/axis_positions"], str(z[key + "/letters"]))
        lines, kinds, tools = z[key + "/lines"], z[key + "/kinds"], np.zeros((len(rec), 9))
        for row, values in zip(z[key + "/offset_rows"], z[key + "/offset_values"]):
            tools[row:] = values
        both = []
        for KS, KM in ((ks, km), (KSB, KMB)):
            machine = KM.from_module(module, pins, sparm=sparm).scaled(MM)
            sc = KS.scan(path, os.path.join(KINSCAN, *ini), start_type=0, g13_type=0, tip_type=1, g434=True)
            tl = KM.timeline(machine, sc, rec, lines, kinds)
            plan = KM.Plan(machine, timeline=tl, start=AT_LOAD, piece=km.STOCK_PIECE, angle=km.STOCK_ANGLE, letters=machine.letters())
            both.append((KM.map_poses(plan, rec, pose_flags(kinds), tools, lines, kinds), tl))
        if differs(*both):
            odd.append((key, differs(*both)))
    report("unchanged: the %d recorded demos (%s), loaded on type 0, get the timeline and the poses of the tree as it was, to the "
           "bit %s" % (len(keys), ", ".join(keys), odd or ""), len(keys) == 8 and not odd)
    # ---- the probe's loads on type 0
    same = ("tdr-master-i-start-type0", "tdr-master-ii-then-m429-type0", "tdr-master-iv-m429-type0", "trt-master-switchkins-start",
            "trt-dev-switchkins-start")
    odd = [(n, differs(load2c(n), load2c(n, before))) for n in same]
    report("unchanged: the probe's loads on type 0 - the tdr demo on master three times, the trunnion's on both trees",
           not any(d for _, d in odd))
    d = differs(load2c("tdr-dev-i-start-type0"), load2c("tdr-dev-i-start-type0", before))
    report("changed, and rightly: linuxcnc-dev's record of the tdr demo on type 0 - its tool change record of the M61 had no "
           "place in the text, and nothing was cut (R2); now %d poses, then %d" % (len(load2c("tdr-dev-i-start-type0")[0]), len(load2c("tdr-dev-i-start-type0", before)[0])),
           "the number of poses" in d)
    refuses("the comparison, asked of a load on type 1", bool(differs(load2c("tdr-master-ii-m61q2-m428-type1"),
                                                                      load2c("tdr-master-ii-m61q2-m428-type1", before))))
    # ---- the walk alone, on every program of tests/kinscan and of the demos folder: the entries, field by field
    slots = [s for s in KSB.Entry.__slots__]
    count, odd = 0, []
    for folder, ini in ((os.path.join(KINSCAN, "trt", "demos"), ("trt", "xyzac-trt.ini")), (os.path.join(KINSCAN, "tdr", "demos"), ("tdr", "xyzab-tdr.ini")),
                        (os.path.join(KINSCAN, "made"), ("trt", "xyzac-trt.ini")), (os.path.join(KINSCAN, "probe"), ("trt", "xyzac-trt.ini")),
                        (DEMOS, ("trt", "xyzac-trt.ini"))):
        for name in sorted(n for n in os.listdir(folder) if n.endswith(".ngc")):
            for g434 in (True, False):
                a, b = (K.scan(os.path.join(folder, name), os.path.join(KINSCAN, *ini), start_type=0, g13_type=0, tip_type=1, g434=g434)
                        for K in (ks, KSB))
                ea = [e for e in a.entries if e.what != "M61"]      # (the mark of an M61, new where the status has no kins_type)
                count += 1
                if len(ea) != len(b.entries) or any(getattr(x, s) != getattr(y, s) for x, y in zip(ea, b.entries) for s in slots) \
                        or a.notes != b.notes or a.start_matters != b.start_matters or (len(ea) == len(a.entries) and a.loops != b.loops):
                    odd.append((name, g434))
    report("unchanged: the walk of %d programs (tests/kinscan and the demos folder, with and without kins_type in the status) has "
           "the entries of the tree as it was, field by field, but for the mark of an M61 %s" % (count // 2, odd or ""), count > 30 and not odd)
    # ---- the random programs of part 4 (they begin on either type; their machine is master's)
    if not all(os.path.exists(os.path.join(KINS_BUILD, "lib_%s.so" % m)) for m, _, _ in TABLE_MODULES):
        print("  --   tests/kins/build has no compiled modules: the random programs of part 4 are not compared")
        return
    loaded, same, more, fewer, total = {}, 0, [], [], 0
    for cases in (oracle_cases(15), traverse_cases(25)):
        for module, letters, sparm, pins, joints, tool, number, text in cases:
            if (module, sparm) not in loaded:
                loaded[module, sparm] = Kins(module, letters, sparm, tmp)
            k = loaded[module, sparm]
            for pin, value in pins.items():
                k.setp(pin, value)
            k.switch(number)
            k.settool(tool)
            load = k.forward(joints)
            load[2] -= tool
            rec, kinds, lines, tools, item, frac = preview(items_of(text), load, tool, rereading(k), number)
            path = os.path.join(tmp, "random.ngc")
            with open(path, "w") as f:
                f.write(text)
            both = []
            for KS, KM in ((ks, km), (KSB, KMB)):
                machine = KM.from_module(module, pins, sparm=sparm)
                sc = KS.scan(path, None, start_type=number, g434=True)
                tl = KM.timeline(machine, sc, rec, lines, kinds)
                plan = KM.Plan(machine, timeline=tl, start=(load, [0.0, 0.0, tool], machine.types[number]), piece=0.0, angle=0.0,
                               letters=machine.letters())
                both.append((KM.map_poses(plan, rec, pose_flags(kinds), tools, lines, kinds), tl))
            total += 1
            if not differs(*both):
                same += 1
            elif (both[0][0].known >= both[1][0].known).all():
                more.append(int((both[0][0].known & ~both[1][0].known).sum()))
            else:
                fewer.append(text)
    report("unchanged: of the %d random programs of part 4 %d get the timeline and the poses of the tree as it was, to the bit; "
           "in the other %d more vertices are known now (%d in all) and none fewer" % (total, same, len(more), sum(more)),
           not fewer and same + len(more) == total)


# ------------------------------------------------------------------------------- 8: the head machines (build 3)
HEAD_MODULES = (("5axiskins", "XYZBCW", ""), ("maxkins", "XYZBC", ""), ("xyzacb_trsrn", "XYZABC", ""), ("xyzbca_trsrn", "XYZABC", ""))
HEAD_RECORDS = os.path.join(DATA, "head-records.npz")
WORD_UVW = re.compile(r"([XYZABCUVWG])\s*([-+]?\d*\.?\d+)")     # the stand-ins read U V W words too


def head_case(rng, module, letters, sparm, traverses):
    """oracle_case() for a head module: a module with one type gets no change of it, a stroke letter (W) gets
    lengths, and where the machine stands at load its W too."""
    prefix, names = km.MODULE_PINS[module]
    pins = {"%s.%s" % (prefix, name): (float(rng.integers(0, 2)) if name == "conventional-directions" else float(rng.uniform(-80, 80)))
            for name in names}
    types = km.switch_types(module, sparm)
    two = [k for k in sorted(types) if types[k] in (TIP, SLIDES)]
    quarter = lambda lo, hi: round(float(rng.uniform(lo, hi)) * 4) / 4      # noqa: E731

    def angle():
        r = rng.random()
        return 0.0 if r < 0.15 else float(rng.choice([360.0, -360.0])) if r < 0.25 else round(float(rng.uniform(-170, 170)) * 2) / 2

    rotary = [ch for ch in letters[3:] if ch in "ABC"]
    flat = rng.random() < 0.5
    joints = [quarter(-150, 150) for _ in "XYZ"] + [(0.0 if flat else angle()) if ch in "ABC" else (0.0 if flat else quarter(-30, 30))
                                                    for ch in letters[3:]]
    tool = quarter(5, 120)
    number = now = int(rng.choice(two))
    text, last, moved = ["G21 G90 F1000"], "", False
    for _ in range(int(rng.integers(8, 15))):
        r = rng.random()
        if r < 0.3 and len(two) == 2:
            now = now if r < 0.03 else two[1 - two.index(now)]
            text.append("G12.1 P%d" % now)
            last = "type"
        elif r < (0.45 if traverses else 0.4) and (traverses or (last == "move" and moved)):
            text.append("G43.1 Z%.2f" % quarter(5, 120))
            last = "tool"
        else:
            words = [ch for ch in letters if rng.random() < 0.5] or [str(rng.choice(list(letters)))]
            if not traverses and last == "tool" and not set(words) & set("XYZ"):
                words.append("Z")
            motion = "G0 " if traverses and rng.random() < 0.4 else "G1 "
            text.append(motion + " ".join("%s%s" % (ch, angle() if ch in rotary else quarter(-30, 30) if ch in "UVW" else quarter(-150, 150))
                                          for ch in words))
            last, moved = "move", True
    if last == "tool" or traverses:
        text.append("G1 X%s" % quarter(-150, 150))
    text.append("M2")
    return pins, joints, tool, number, "\n".join(text) + "\n"


def head_kins(module, letters, sparm, joints, folder):
    """The compiled module and the joints in its own order: maxkins has the nine slots X Y Z A B C U V W whatever
    the letters, 5axiskins the letters' order.  The tool's tip is the forward of the joints with W at 0: W has no
    motor (the head probe of build 2c, b), so tip() of machine_run() reads it so."""
    if module == "maxkins":
        kins, full = Kins(module, "XYZABCUVW", sparm, folder), [0.0] * 9
        for ch, v in zip(letters, joints):
            full["XYZABCUVW".index(ch)] = v
        return kins, full
    return Kins(module, letters, sparm, folder), list(joints)


def part8():
    print("8  builds 3 and 4, the head machines: random programs on 5axiskins, maxkins and the two nutating heads (xyzacb_trsrn, "
          "xyzbca_trsrn) against LinuxCNC's compiled modules; the dome demos through the pipeline, cut by the engine")
    tmp = tempfile.mkdtemp()
    word, globals()["WORD"] = WORD, WORD_UVW
    try:
        if all(os.path.exists(os.path.join(KINS_BUILD, "lib_%s.so" % m)) for m, _, _ in HEAD_MODULES):
            _part8_oracle(tmp)
        else:
            # as part 7: the modules come from make check-modules (LinuxCNC's own sources, a tree of the right
            # version); an install runs make check alone, so their absence is said, not failed
            print("  --   tests/kins/build has no compiled head modules (make check-modules builds them): the random "
                  "programs are not compared with LinuxCNC's own kinematics")
        _part8_domes(tmp)
        _part8_follow()
    finally:
        globals()["WORD"] = word
        shutil.rmtree(tmp)


def _part8_oracle(tmp):
    TOL = 5e-4
    sets = []
    for traverses in (False, True):
        rng = np.random.default_rng(20261210 + traverses)
        sets.append([(m, l, sp) + head_case(rng, m, l, sp, traverses) for m, l, sp in HEAD_MODULES for _ in range(15)])

    def truth(cases, reread=False):
        out = []
        for module, letters, sparm, pins, joints, tool, number, text in cases:
            kins, j = head_kins(module, letters, sparm, joints, tmp)
            for pin, value in pins.items():
                kins.setp(pin, value)
            switchable = bool(kins.types)
            if not switchable:
                kins.switch = lambda n: None                  # maxkins has one type: G12.1 is not for it
            kins.switch(number)
            kins.settool(tool)
            load = kins.forward(j)
            load[2] -= tool
            items = items_of(text)
            rec, kinds, lines, tools, item, frac = preview(items, load, tool, rereading(kins) if reread else None, number)
            types = km.switch_types(module, sparm)
            tip_type = next(k for k in types if types[k] == TIP)
            spans, tip = machine_run(kins, items, j, number, tool, tip_type)
            if "W" in kins.letters:
                plain, wi = kins.forward, kins.letters.index("W")

                def no_w(jj, plain=plain, wi=wi):
                    jj = np.array(jj, dtype=np.float64)
                    jj[wi] = 0.0
                    return plain(jj)
                kins.forward = no_w
            want = np.array([spans[item[v]][0] + frac[v] * (spans[item[v]][1] - spans[item[v]][0]) for v in range(len(rec))])
            tips = np.array([tip(item[v], frac[v]) for v in range(len(rec))])
            out.append((load, rec, kinds, lines, tools, want, tips))
        return out

    def run(cases, made, traverses, alter=None):
        worst, count = {"status": 0.0, "tip": 0.0}, {"vertices": 0, "not known": 0, "W": 0}
        for (module, letters, sparm, pins, joints, tool, number, text), (load, rec, kinds, lines, tools, want, tips) in zip(cases, made):
            machine = km.from_module(module, pins, sparm=sparm)
            if alter is not None:
                machine = alter(machine)
            types = km.switch_types(module, sparm)
            starts = ((load, [0.0, 0.0, tool], machine.types[number]),) + ((None,) if not traverses else ())
            for start in starts:
                p, plan = through(machine, text, rec, kinds, lines, tools, number, start=start, folder=tmp, g434=MASTER,
                                  g13_type=next((k for k in types if types[k] == SLIDES), 0),
                                  tip_type=next(k for k in types if types[k] == TIP))
                e, k = ends_of(p.vertex), p.known
                status = k & (kinds <= 2) if traverses else k   # (as _traverses: of a jump record its tip only)
                if status.any():
                    worst["status"] = max(worst["status"], np.abs(p.status[e] - want)[status].max())
                if k.any():
                    worst["tip"] = max(worst["tip"], np.abs(p.tips[e] - tips)[k].max())
                count["not known"] += int((~k).sum())
                count["vertices"] += len(rec)
                count["W"] += int(np.any(rec[:, 8] != 0.0))
        return worst, count

    plain, hidden = sets
    made = truth(plain)
    worst, count = run(plain, made, False)
    report("%d random plain programs on 5axiskins (W a stroke along the tool, at load and in the words), maxkins (either sense, "
           "one type) and the nutating heads xyzacb_trsrn and xyzbca_trsrn (a table and a head, G12.1 P0 / P1 among the moves), "
           "random pins, a tool length, with and without the machine's point at load: at each of %d vertices the status's "
           "nine values are the machine's by the module's own kinematics (off by %.1e mm at most) and so is the tip on the work, W "
           "taken as the stroke it is (%.1e); %d not known" % (len(plain), count["vertices"], worst["status"], worst["tip"], count["not known"]),
           max(worst.values()) < TOL and count["not known"] == 0 and count["W"] > 10)

    def strokes_off(machine):
        machine.strokes = [km.Stroke(st.letter, -st.along, st.with_head) for st in machine.strokes]
        return machine
    off = run(plain, made, False, strokes_off)[0]
    refuses("the same with the strokes the other way along the tool (tip off by %.1f mm)" % off["tip"], off["tip"] > 1.0)

    def con_off(machine):
        for a in machine.head:
            if a.letter == "B":
                a.sense = -a.sense
        return machine
    off = run(plain, made, False, con_off)[0]
    refuses("the same with the head's B the other way round (tip off by %.1f mm)" % off["tip"], off["tip"] > 1.0)

    def nut_off(machine):                                     # the nutating axis slanted the other way: nut-angle -v
        if machine.name.endswith("_trsrn"):
            machine.head[1].direction = machine.head[1].direction * [-1.0, -1.0, 1.0]
        return machine
    off = run(plain, made, False, nut_off)[0]
    refuses("the same with the nutating axis slanted the other way, as by a nut-angle of the other sign (tip off by %.1f mm)" % off["tip"],
            off["tip"] > 1.0)
    for reread in (False, True):
        made = truth(hidden, reread)
        worst, count = run(hidden, made, True)
        report("%d random programs on the four with traverses the preview does not draw and tool offset codes among them%s: at the %d "
               "of %d vertices given as known the status and the tip are the machine's (off by %.1e mm at most)" % (
                   len(hidden), ", from the record of an interpreter that reads its own point again at a tool offset code" if reread else "",
                   count["vertices"] - count["not known"], count["vertices"], max(worst.values())),
               max(worst.values()) < TOL and count["not known"] < 0.3 * count["vertices"])


def _part8_follow():
    """The follow space with a stroke (design 5.4, build 3): the bridge mill's W words move the tool along itself while
    X Y Z and the angles stand still (dome-holes-5axis.ngc's holes), so W is a column of the space, in inches as X Y Z."""
    five = km.from_module("5axiskins", {"pivot-length": 10.0})
    nine = lambda x=0.0, b=0.0, c=0.0, w=0.0: [x, 0.0, 2.0, 0.0, b, c, 0.0, 0.0, w]      # noqa: E731
    rec, kinds, lines, _ = renderer(np.array([nine(b=-30.0, c=45.0), nine(b=-30.0, c=45.0, w=-0.16), nine(b=-30.0, c=45.0)]),
                                    np.array([0, 1, 1]), np.array([7, 8, 9]))
    p = km.map_poses(km.Plan(five, TIP, letters="BCW"), rec, pose_flags(kinds))
    length = np.linalg.norm(np.diff(p.follow, axis=0), axis=1).sum()
    report("a W word alone (W-0.16 and back): the poses' follow space is X Y Z, B and C at 0.005 inch a degree, then W in inches "
           "(%d columns); X Y Z and the angles stand still, and the two moves are %.2f inch long there" % (p.follow.shape[1], length),
           p.follow.shape == (len(p), 6) and np.ptp(p.follow[:, :5], axis=0).max() == 0.0 and abs(length - 0.32) < 1e-5
           and np.allclose(p.follow[ends_of(p.vertex), 5], rec[:, 8], atol=1e-6))
    refuses("the space without the stroke: the two moves have no length", np.abs(np.diff(km.follow_space(p.status, "BC"), axis=0)).max() == 0.0)
    # the status, standing in the hole (machine units mm, the tool offset's W taken off as its X Y Z) is found at the pose at W-0.16,
    # and a stroke 1.8 inch off (one turn's worth of the rotary columns) is not reduced as a turn
    here = km.follow_point([0.0, 0.0, 2.0 * 25.4 + 5.0, 0.0, -30.0, 45.0 + 360.0, 0.0, 0.0, -0.16 * 25.4 + 1.0],
                           [0.0, 0.0, 5.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0], "BCW", scale=MM)
    rotary = km.follow_rotary("BCW")
    d = km.follow_difference(here - p.follow, rotary=rotary)
    k = int(np.argmin(np.linalg.norm(d, axis=1)))
    far = km.follow_difference(np.array([0, 0, 0, 0, 0, 1.8], dtype=np.float32), rotary=rotary)
    report("the status in the hole (C counted a turn on, a tool offset with W in it) is found at the pose at W-0.16 (off by %.1e); a stroke "
           "difference of 1.8 inch stays 1.8 (the turns are taken off the %d rotary columns only)" % (float(np.linalg.norm(d[k])), rotary),
           rotary == 2 and len(here) == 6 and abs(p.follow[k, 5] + 0.16) < 1e-6 and float(np.linalg.norm(d[k])) < 1e-5 and abs(far[5] - 1.8) < 1e-6)
    refuses("the same with every column taken as rotary (the stroke's 1.8 inch taken for a turn)",
            abs(km.follow_difference(np.array([0, 0, 0, 0, 0, 1.8], dtype=np.float32))[5] - 1.8) > 1e-6)


def _part8_domes(tmp):
    """The dome demos through the product's own way, cut by the engine; the part by geometry (make_demos.dome():
    a sphere of radius 40 about (0, 0, -40) of the work, finished to 40 degrees from the top; eight holes 4 deep
    along the normals 30 degrees from the top at 337.5, 292.5 .. 22.5 degrees round).  The nutating heads (build 4)
    switch to TCP by M429 (G12.1 P1) at the start, from the identity type the record was made on."""
    z = np.load(HEAD_RECORDS)
    bm_ini = os.path.join(KINSCAN, "bm", "5axis.ini")
    nut = {"nut-angle": 55.0, "z-pivot": 120.0, "x-offset": 0.0, "y-offset": 0.0, "z-rot-axis": -2000.0}       # the pyvcp panels
    acb = dict(nut, **{"y-pivot": 50.0, "y-rot-axis": -1000.0})
    bca = dict(nut, **{"x-pivot": 50.0, "x-rot-axis": 1000.0})
    max5 = {"maxkins.pivot-length": 0.0, "maxkins.conventional-directions": 0.0}      # max5kins.hal: [MAX] B_PIVOT_LENGTH 0
    triv = {"ROTARY_TABLE": "C", "ROTARY_HEAD": "B", "ROTARY_C": "Z 0 0 0", "ROTARY_B": "-Y 0 0 0"}    # max5triv.ini [CUT_SIMULATOR]
    setups = [("dome-holes-5axis", lambda: km.from_module("5axiskins", {"5axiskins.pivot-length": 250.0}), True),
              ("dome-holes-maxkins", lambda: km.from_module("maxkins", max5), False),
              ("dome-holes-max5triv", lambda: km.described(triv), False),
              ("dome-holes-xyzacb", lambda: km.from_module("xyzacb_trsrn", acb), False),
              ("dome-holes-xyzbca", lambda: km.from_module("xyzbca_trsrn", bca), False)]

    def poses(key, machine):
        rec = km.record_nine(z[key + "/axis_positions"], str(z[key + "/letters"]))
        lines, kinds = z[key + "/lines"], z[key + "/kinds"]
        tools = np.zeros((len(rec), 9))
        for row, values in zip(z[key + "/offset_rows"], z[key + "/offset_values"]):
            tools[row:] = values
        if machine.types.get(1) == SLIDES:                    # the bridge mill: the scan and the timeline, from type 0 at load
            p, _ = through(machine, None, rec, kinds, lines, tools, 0, start=(np.zeros(9), np.zeros(9), TIP), folder=DEMOS,
                           name=key + ".ngc", ini=bm_ini, piece=km.STOCK_PIECE, angle=km.STOCK_ANGLE, g13_type=1, tip_type=0, g434=True)
        elif machine.types.get(1) == TIP:                     # the nutating heads: the same, from type 0 (identity) at load
            ini = os.path.join(KINSCAN, "trsrn", key.replace("dome-holes-", "") + "-trsrn.ini")
            p, _ = through(machine, None, rec, kinds, lines, tools, 0, start=(np.zeros(9), np.zeros(9), SLIDES), folder=DEMOS,
                           name=key + ".ngc", ini=ini, piece=km.STOCK_PIECE, angle=km.STOCK_ANGLE, g13_type=0, tip_type=1, g434=True)
        else:
            mode = TIP if machine.types else SLIDES
            p = km.map_poses(km.Plan(machine, modes=mode, letters=machine.letters() + "".join(st.letter for st in machine.strokes)),
                             rec, pose_flags(kinds), tools, lines, kinds)
        numbers = z[key + "/tool_numbers"][z[key + "/tools"]]
        return p, int(np.argmax(numbers == 10))

    def measure(key, p, changed):
        wp = z[key + "/workpiece"]
        lo, hi = wp.min(axis=0), wp.max(axis=0)
        X, kind, step = cut(lo, hi, p, 10.0 * MM, resolution=0.004, from_pose=p.first_pose(changed))
        q = X[kind == 1] / MM - [(lo[0] + hi[0]) / 2 / MM, (lo[1] + hi[1]) / 2 / MM, hi[2] / MM - 40.0]     # the block's middle, its top - 40
        r = np.linalg.norm(q, axis=1)
        phi = np.degrees(np.arccos(np.clip(q[:, 2] / np.maximum(r, 1e-9), -1.0, 1.0)))
        theta = np.degrees(np.arctan2(q[:, 1], q[:, 0])) % 360.0
        centres = (337.5 - 45.0 * np.arange(8)) % 360.0
        s30, c30 = km.sincos_deg(30.0)
        axes = np.c_[s30 * np.cos(np.radians(centres)), s30 * np.sin(np.radians(centres)), np.full(8, c30)]
        apart = np.degrees(np.arccos(np.clip((q / np.maximum(r, 1e-9)[:, None]) @ axes.T, -1.0, 1.0)))     # (n, 8)
        hole = apart.min(axis=1) < 9.0                        # within a hole's mouth: 5 mm about its axis is 7.2 degrees at r 40
        dome = (phi < 36.0) & ~hole
        bottoms = hole & (r < 36.0 + 2 * step / MM)
        seen = set(np.argmin(apart[bottoms], axis=1).tolist())
        return dict(dome=(float((r[dome] - 40.0).min()), float((r[dome] - 40.0).max())), deepest=float(r[hole].min()) if hole.any() else np.nan,
                    holes=len(seen), rapids=int((kind == 2).sum()), step=step / MM)

    got = {}
    for key, make, typed in setups:
        machine = make().scaled(MM)
        if typed:
            machine.types = {0: TIP, 1: SLIDES}
        p, changed = poses(key, machine)
        m = measure(key, p, changed)
        got[key] = m
        ridge = 0.25 + m["step"]                             # the ridges between the turns are 0.15 mm high
        report("%s: %d poses, %d stretches not cut; the dome is round (%.3f .. %+.3f mm off the radius 40, the ridges between the turns "
               "and the lattice), the eight holes are there, %.2f mm deep at most (4 along the tool: radius 36), no rapid cuts (%d points)"
               % (key + ".ngc", len(p), len(p.stretches), m["dome"][0], m["dome"][1], 40.0 - m["deepest"], m["rapids"]),
               not p.stretches and -m["step"] - 0.01 < m["dome"][0] and m["dome"][1] < ridge and m["holes"] == 8
               and abs(m["deepest"] - 36.0) < 2 * m["step"] and m["rapids"] == 0)
    # the twins: the bridge mill's B the conventional way (the released rule's lean), and its W words left out
    key, make, _ = setups[0]
    machine = make().scaled(MM)
    machine.types = {0: TIP, 1: SLIDES}
    for a in machine.head:
        a.sense = -a.sense if a.letter == "B" else a.sense
    m = measure(key, *poses(key, machine))
    refuses("%s with the head's B the other way round: the dome %.2f .. %+.2f mm off" % (key, m["dome"][0], m["dome"][1]),
            not (m["dome"][1] < 0.25 + m["step"] and m["dome"][0] > -m["step"] - 0.01))
    machine = make().scaled(MM)
    machine.types = {0: TIP, 1: SLIDES}
    machine.strokes = []
    m = measure(key, *poses(key, machine))
    refuses("%s without its W stroke: %d holes, the deepest at radius %.2f" % (key, m["holes"], m["deepest"]),
            not (m["holes"] == 8 and m["deepest"] < 37.0))
    # and the nutating head's axis slanted the other way (a nut-angle of the other sign)
    key, make, _ = setups[3]
    machine = make().scaled(MM)
    machine.head[1].direction = machine.head[1].direction * [1.0, -1.0, 1.0]
    m = measure(key, *poses(key, machine))
    refuses("%s with the nutating axis slanted the other way: the dome %.2f .. %+.2f mm off, %d holes" % (key, m["dome"][0], m["dome"][1], m["holes"]),
            not (m["dome"][1] < 0.25 + m["step"] and m["dome"][0] > -m["step"] - 0.01 and m["holes"] == 8))


def main():
    sys.stdout.reconfigure(line_buffering=True)          # the engine's parts take a while: show each line as it comes
    freeze = "freeze" in sys.argv[1:]                    # write tests/data/switch-oracle.npz again from the compiled modules
    which = ["4"] if freeze else sys.argv[1:] or ["1", "2", "3", "4", "5", "6", "7", "8"]
    t0 = time.time()
    sphere = renderer(*program_moves(text_of("sphere_2in_post_1in_AB_linuxcnc.ngc.xz"))) if set(which) & {"1", "2"} else None
    for name, part in (("1", lambda: part1(sphere)), ("2", lambda: (part2(sphere), unchanged(sphere))), ("3", part3),
                       ("4", lambda: part4(freeze)), ("5", part5), ("6", lambda: (part6(), part6_demos())), ("6d", part6_demos), ("7", part7), ("8", part8)):
        if name in which:
            part()
    if FAILS:
        print("\ncheck-poses FAILED (%d):" % len(FAILS))
        for f in FAILS:
            print("  " + f)
        return 1
    print("\ncheck-poses passed (parts %s, %.0f s)" % (" ".join(which), time.time() - t0))
    return 0


if __name__ == "__main__":
    sys.exit(main())
