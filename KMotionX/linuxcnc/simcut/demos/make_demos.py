#!/usr/bin/env python3
# make_demos.py : writes the Cut Simulator's demo programs for machines with rotary axes
# Copyright (c) 2026 DynoMotion Incorporated.  SPDX-License-Identifier: MIT (see SimCut-LICENSE.txt
# beside SimCut.cpp)
"""The demo programs for machines with rotary axes come out of this file.

A part is described once, in the WORK frame: the frame fixed to the block, which is the program's
own X Y Z while every rotary axis stands at zero.  A step of a part says where the tool tip goes
(millimetres from the work origin) and how the tool points there (the unit vector from the tip
toward the spindle).  post() turns the steps into a program for one machine and one kind of
coordinates through kmotion_machine.py, the model the Cut Simulator maps a program back with:
the rotary words are the angles at which the model points the tool as the step says, X Y Z the
slides (or the tip) that put the tip where the step says.

    make_demos.py            writes the programs beside this file
    make_demos.py --check    writes nothing: exit 1 unless the programs beside this file are
                             what it would write

    bar-helix-xyza.ngc   one rotary table (A) on trivkins: a bar turned round, a groove wound round it
    die-xyzac.ngc        two rotary tables (A carries C) on trivkins: a die
    pocket-*.ngc         xyzac-trt-kins: a pocket in a side of a tilted cube, by slides and by tip
    dome-holes-*.ngc     the head machines: a dome finished with the tool normal to it, eight holes
                         along the tool, for 5axiskins (W strokes), maxkins and trivkins (sim.max5),
                         and the nutating heads xyzacb_trsrn and xyzbca_trsrn (their tables at 0)

A program is written for one configuration (SETUPS below: its ini keys, where G54 is, its tool,
its travel) and is refused when a move would leave that travel.  A copy of each program lies in
its configuration's folder as the file opened at the start.
"""
import os
import textwrap
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))           # kmotion_machine.py is one folder up
import kmotion_machine as km                         # noqa: E402

RAPID, FEED, CODE = "rapid", "feed", "code"
X, Y, Z = km.X, km.Y, km.Z
DECIMALS = 4                                         # of a word: 0.0001 mm, 0.0001 degree


# ------------------------------------------------------------------------------- parts
class Part:
    """A part in the work frame.  steps: (how, tip, direction, feed, note); direction None means
    every rotary axis at zero, which is how a program begins and how the die ends."""

    def __init__(self, name, title, text, box, diameter, rpm=3000):
        self.name = name                # the program's file name
        self.title = title              # one line: what is cut
        self.text = text                # the part in a few lines, for the program's header
        self.box = box                  # the block: (xmin, ymin, zmin), (xmax, ymax, zmax)
        self.diameter = diameter        # of the flat end mill it is made for
        self.rpm = rpm
        self.steps = []
        self.hints = {}                 # {step: {letter: degrees}}: where the search for the step's angles begins
        self.along = set()              # steps that go along the tool from the last step not in this set

    def _hint(self, near, along):
        if near:
            self.hints[len(self.steps) - 1] = dict(near)
        if along:
            self.along.add(len(self.steps) - 1)

    def rapid(self, tip, direction=None, note="", near=None, along=False):
        self.steps.append((RAPID, np.array(tip, dtype=float), direction, 0.0, note))
        self._hint(near, along)

    def feed(self, tip, direction, feed, note="", near=None, along=False):
        self.steps.append((FEED, np.array(tip, dtype=float), direction, float(feed), note))
        self._hint(near, along)

    def code(self, line, note=""):
        """A line written as it is, such as M428: the setup's codes say which coordinates follow it."""
        self.steps.append((CODE, line, None, 0.0, note))


def bar():
    """A square bar along X made round by a tool that goes along it while the bar turns, then a
    helical groove.  The tool always points away from the bar's axis: at the angle t about +X it
    stands at (0, -sin t, cos t), so both cuts are right-handed screws about +X."""
    p = Part("bar-helix-xyza.ngc", "a square bar turned round, then a groove wound round it",
             ["a bar 40 x 40 mm, 40 mm long, its middle on the axis the work turns about.",
              "An 8 mm end mill held 18 mm from that axis goes along the bar while the bar",
              "turns 13 times, 4 mm along for a turn: the bar comes out round, 36 mm across.",
              "Then 3 more turns at 15 mm, 10 mm along for a turn: a groove 8 wide and 3 deep",
              "winds round the bar as a right-handed thread does."],
             ((0, -20, -20), (40, 20, 20)), 8.0)
    clear = 40.0                                     # the bar's corners pass at 28.3 from the axis

    def out(t):
        s, c = km.sincos_deg(t)
        return np.array([0.0, -float(s), float(c)])

    def wind(x0, x1, radius, t0, turns, feed):
        n = turns * 36                               # a point every 10 degrees
        for k in range(1, n + 1):
            d = out(t0 + 10.0 * k)
            p.feed(np.array([x0 + (x1 - x0) * k / n, 0.0, 0.0]) + radius * d, d, feed)
        return t0 + 10.0 * n

    p.rapid((-6, 0, clear))
    p.rapid((-6, 0, 18), Z, "round: 13 turns from X-6 to X46, the tool 18 from the axis")
    t = wind(-6, 46, 18.0, 0.0, 13, 80)
    p.rapid(np.array([46.0, 0, 0]) + clear * out(t), out(t))
    p.rapid(np.array([5.0, 0, 0]) + clear * out(t), out(t), "the groove: 3 turns from X5 to X35, 3 deep")
    p.feed(np.array([5.0, 0, 0]) + 15.0 * out(t), out(t), 100)
    t = wind(5, 35, 15.0, t, 3, 150)
    p.rapid(np.array([35.0, 0, 0]) + clear * out(t), out(t))
    return p


def die():
    """A die as it lies on the table with its six down: one on top, and round the sides 2, 3, 5,
    4, so that opposite sides add up to seven and 1, 2, 3 go round their corner anticlockwise, as
    on a die.  The six would be on the face the cube stands on.  Each face is seen from outside
    with u to the right and v up (u x v = its normal); a pip is a plunge along the normal."""
    half, grid, deep, above, clear = 15.0, 7.5, 2.0, 3.0, 45.0
    p = Part("die-xyzac.ngc", "a die: a cube gets its pips on five faces",
             ["a cube of 30 mm with the work origin in its middle. One pip goes into the",
              "top. Then the cube tips over and turns, and its four sides get 2, 3, 5 and 4",
              "pips: opposite sides add up to seven, as on a die. The six would be on the",
              "face the cube stands on. A pip is a plunge of a 5 mm end mill, 2 mm deep."],
             ((-half,) * 3, (half,) * 3), 5.0)
    corners = [(-1, 1), (1, -1), (-1, -1), (1, 1)]
    pips = {1: [(0, 0)], 2: corners[:2], 3: [corners[0], (0, 0), corners[1]], 4: corners, 5: corners + [(0, 0)]}
    faces = [(1, Z, X, Y, "the top"), (2, Y, -X, Z, "the side at +Y"), (3, -X, -Y, Z, "the side at -X"),
             (5, -Y, X, Z, "the side at -Y"), (4, X, Y, Z, "the side at +X")]
    p.rapid(clear * Z)
    for count, n, u, v, name in faces:
        p.rapid(clear * n, n, "%s: %d" % (name, count))
        for a, b in pips[count]:
            c = half * n + grid * (a * u + b * v)
            p.rapid(c + above * n, n)
            p.feed(c - deep * n, n, 200)
            p.rapid(c + above * n, n)
        p.rapid(clear * n, n)
    p.rapid(clear * Z, None, "every axis back to zero")
    return p


POCKET_TEXT = ["a cube of 30 mm standing on the table, the work origin in the middle of its",
               "bottom. The table tilts it by A-90, so that its side at -Y looks up, and an 8 mm",
               "end mill cuts a pocket of 10 x 10 mm, 4 deep, into the middle of that side: two",
               "levels of 2 mm and a last pass round the bottom. The pocket's corners come out",
               "round, as the tool is.",
               "The Stock cuts nothing where the tool stands before the program's first move: not",
               "where the machine stood when the program was opened (this sim homes the tip to the",
               "block's bottom, X0 Y0 Z0), nor at the tool changes in front of that move."]


def pocket(name, title, codes, notes):
    """The pocket of design walk-through (v), mirrored: A-90, as A is limited to -100..50.  codes:
    the lines at the start, after the first level, after the second level and at the end ("" for
    none); the setup says which coordinates follow each (sim.xyzac-trt: M428 tip, M429 slides).
    The two in the middle come while the tool stands in the pocket, and the move after each cuts."""
    half, clear, above = 15.0, 40.0, 3.0
    p = Part(name, title, POCKET_TEXT + notes, ((-half, -half, 0.0), (half, half, 2 * half)), 8.0)
    n = -Y                                            # the side at -Y: its outward normal, the tool's direction
    c = np.array([0.0, -half, half])                  # the middle of that side
    u, v = X, Z                                       # across the side
    loop = [(1, -1), (1, 1), (-1, 1), (-1, -1), (1, -1), (0, 0)]     # the tool's middle: the pocket less 4 mm

    def level(deep, note=""):
        for a, b in loop:
            p.feed(c - deep * n + a * u + b * v, n, 300, note)
            note = ""

    if codes[0]:
        p.code(codes[0])
    p.rapid(60.0 * Z)
    p.rapid(c + clear * n, n, "A-90: the side at -Y looks up")
    p.rapid(c + above * n, n, "the first level, 2 deep")
    p.feed(c - 2.0 * n, n, 150)
    level(2.0)
    if codes[1]:
        p.code(codes[1], "the tool stands in the pocket")
    p.feed(c - 4.0 * n, n, 150, "the second level, 4 deep")
    level(4.0)
    if codes[2]:
        p.code(codes[2], "the tool stands in the pocket")
    level(4.0, "a last pass round the bottom")
    p.rapid(c + clear * n, n)
    p.rapid(60.0 * Z, None, "every axis back to zero")
    if codes[3]:
        p.code(codes[3])
    return p


def pocket_slides():
    return pocket("pocket-a90-xyzac.ngc", "a cube tilted by A-90 gets a pocket in its side, slide coordinates",
                  ("M429", "", "", ""), ["", "M429 (the identity type) holds all through: X Y Z are the slides."])


def pocket_tip():
    return pocket("pocket-tcp-xyzac.ngc", "the pocket of pocket-a90-xyzac.ngc, tip coordinates and a change in the middle",
                  ("M428", "M429", "M428", "M429"),
                  ["", "The same part as pocket-a90-xyzac.ngc, programmed in tip coordinates (M428):",
                   "X Y Z are the tool tip on the work. The second level is programmed in slide",
                   "coordinates: M429 in front of it and M428 behind it, each while the tool stands",
                   "in the pocket, the DRO jumps there. The pocket comes out the same."])


def pocket_tip_only():
    """Not a demo of its own: check_poses.py compares its pocket with the other two."""
    return pocket("pocket-tcponly-xyzac.ngc", "the pocket of pocket-a90-xyzac.ngc, tip coordinates throughout",
                  ("M428", "", "", "M429"), ["", "Tip coordinates (M428) all through."])


DOME_TEXT = ["a block 70 x 70 mm, 25 deep, the work origin in the middle of its top. A 10 mm end",
             "mill held normal to the surface finishes a dome on it: a sphere of radius 40 whose top",
             "is the top of the block, down to 40 degrees from the top (51 mm across, 9.4 high).",
             "From the top the tool goes out in a spiral, two turns one way to 20 degrees, once",
             "round there turning back, then two turns on to 40 and once round the foot: the head",
             "tilts and turns all the time. Then eight holes 4 mm deep are drilled along the tool,",
             "30 degrees from the top, each pointing at the sphere's centre.",
             "The end of a flat end mill touches the dome at its middle, so the dome comes out",
             "smooth but for low ridges between the turns, 7 mm apart and 0.15 mm high; round its",
             "foot the edge of the tool cuts a sloping ring into the block, 30 mm from the middle.",
             "The holes are 10 mm across and flat at the bottom."]


# a C axis that turns at most 320 degrees either way (the nutating samples) cannot go round twice one way:
# there the tool goes out a turn at a time, from theta -180 to 180, and once round back after each turn
DOME_RINGS_TEXT = ["From the top the tool goes out in a spiral, 10 degrees lower each turn, and after each",
                   "turn once round the other way (C turns at most 320 degrees either way on this machine),",
                   "the last time round the foot: the head tilts and turns all the time. Then eight holes",
                   "4 mm deep are drilled along the tool, 30 degrees from the top, each pointing at the",
                   "sphere's centre."]


def dome(name, title, notes, rings=False):
    """The dome of design section 7: a spherical cap finished with the tool normal to it, then
    eight holes along the tool pointing at the centre.  Latitude phi from the top, longitude theta:
    the direction is (sin phi cos theta, sin phi sin theta, cos phi); the heads of sim.bridgemill and
    sim.max5 point there with B = -phi, C = theta, which is where the search for the angles begins
    (a Setup's near turns these hints into its own machine's: the nutating heads).
    rings: the path for a C axis of less than a turn either way (DOME_RINGS_TEXT)."""
    R, cap, clear, above, deep, at = 40.0, 40.0, 20.0, 6.0, 4.0, 30.0
    centre = np.array([0.0, 0.0, -R])
    text = DOME_TEXT[:3] + DOME_RINGS_TEXT + DOME_TEXT[7:] if rings else DOME_TEXT
    p = Part(name, title, text + notes, ((-35.0, -35.0, -25.0), (35.0, 35.0, 0.0)), 10.0)

    def normal(phi, theta):
        sp, cp = km.sincos_deg(phi)
        st, ct = km.sincos_deg(theta)
        return np.array([float(sp * ct), float(sp * st), float(cp)])

    def on(phi, theta, feed, note=""):
        n = normal(phi, theta)
        p.feed(centre + R * n, n, feed, note, near={"B": -phi, "C": theta})

    if rings:
        p.rapid(centre + (R + clear) * Z, Z, near={"B": 0.0, "C": -180.0})
        on(0.0, -180.0, 300, "the dome: out from the top a turn at a time, once round back after each")
        for r in range(4):                           # 10 degrees lower each turn: the passes 7 mm apart at most
            for k in range(1, 37):
                on(10.0 * (r + k / 36.0), -180.0 + 10.0 * k, 1000, "" if k > 1 else "turn %d out" % (r + 1))
            for k in range(1, 37):
                on(10.0 * (r + 1), 180.0 - 10.0 * k, 1000, "" if k > 1 else "once round back" if r < 3 else "once round the foot")
        last = -180.0
    else:
        p.rapid(centre + (R + clear) * Z, Z, near={"B": 0.0, "C": 0.0})
        on(0.0, 0.0, 300, "the dome: out from the top, C turning one way")
        turn = 72                                    # 2 turns, a point every 10 degrees
        for k in range(1, turn + 1):
            on(cap / 2 * k / turn, 10.0 * k, 1000)
        # once round at 20 degrees where C turns back: without it the last turn out and the first turn back
        # are up to 20 degrees (14 mm) apart where they part, wider than the tool (build 3's check_poses part 8)
        for k in range(1, 37):
            on(cap / 2, 720.0 - 10.0 * k, 1000, "" if k > 1 else "once round, C turning back")
        for k in range(1, turn + 1):
            on(cap / 2 * (1 + k / turn), 360.0 - 10.0 * k, 1000, "" if k > 1 else "on out")
        for k in range(1, 37):
            on(cap, -360.0 + 10.0 * k, 1000, "" if k > 1 else "once round the foot")
        last = 0.0
    # away from the foot along the tool and 1 mm up the dome: straight along the tool its side would slide on
    # the wall the ring has just cut round the foot, and the engine gives such a wall to the rapid (build 3)
    n = normal(cap, last)
    up = normal(cap - 90.0, last)                    # the dome's tangent at the foot, towards the top
    p.rapid(centre + (R + above) * n + up, n, near={"B": -cap, "C": last})
    for j in range(8):
        theta = (157.5 if rings else -22.5) - 45.0 * j     # the same eight places either way
        n, near = normal(at, theta), {"B": -at, "C": theta}
        p.rapid(centre + (R + above) * n, n, ("hole %d, %s degrees round" if rings else "hole %d at C%s") % (j + 1, number(theta)) if j else
                "eight holes along the tool, %s deep" % number(deep), near=near)
        p.feed(centre + (R - deep) * n, n, 300, near=near, along=True)
        p.rapid(centre + (R + above) * n, n, near=near, along=True)
    # over the top and the head set upright there, both as feeds: in a rapid the slides of max5 go
    # faster than they may (the axes X and Y each at full speed), and a rapid turn of B swings the
    # bridge mill's slides round the pivot too fast
    p.feed(centre + (R + clear) * Z, n, 1000, "over the top, then the head upright, slowly", near=near)
    p.feed(centre + (R + clear) * Z, Z, 1200, near={"B": 0.0, "C": near["C"]})
    p.rapid(centre + (R + clear) * Z, None, "every axis back to zero")
    return p


DOME_STOCK = "The Stock takes this machine from %s pins (%s): it shows the dome with its eight holes%s."


def dome_5axis():
    return dome("dome-holes-5axis.ngc", "a dome finished with the tool normal to it, eight holes drilled by W words",
                ["", "Tip coordinates (M428): X Y Z are the tool tip. The holes are drilled by W words:",
                 "the head moves along the tool while X Y Z stand still, so the preview's lines show",
                 "no stroke into the holes, only the W column of the DRO does."])


def dome_maxkins():
    return dome("dome-holes-maxkins.ngc", "the dome of dome-holes-5axis.ngc on maxkins, tip coordinates",
                ["", "maxkins has one kinematics type, the tip coordinates: X Y Z are the tool tip on",
                 "the part, which the table C turns. The holes are drilled by X Y Z along the tool."])


def dome_max5triv():
    return dome("dome-holes-max5triv.ngc", "the dome of dome-holes-5axis.ngc on max5 with trivkins, slide coordinates",
                ["", "trivkins: X Y Z are the slides, worked out from the machine described in the ini",
                 "file. The tool tip goes straight from point to point only where the angles stand",
                 "still (the holes); on the spiral it bows a little between the points."])


def dome_xyzacb():
    return dome("dome-holes-xyzacb.ngc", "the dome of dome-holes-5axis.ngc on xyzacb_trsrn, a nutating head",
                ["", "Tip coordinates (M429, TCP): X Y Z are the tool tip on the part. Table A stays at 0."],
                rings=True)


def dome_xyzbca():
    return dome("dome-holes-xyzbca.ngc", "the dome of dome-holes-5axis.ngc on xyzbca_trsrn, a nutating head",
                ["", "Tip coordinates (M429, TCP): X Y Z are the tool tip on the part. Table B stays at 0."],
                rings=True)


# ------------------------------------------------------------------------------- configurations
class Setup:
    """A machine as one LinuxCNC configuration has it.  Lengths in millimetres."""

    def __init__(self, name, sample, machine, keys, origin, tool, travel, kind=km.SLIDES, wrapped="", extra=(),
                 module=None, codes=None, made=None, ini=None, stroke="", start=(), set_g54=False, decimals=DECIMALS,
                 hold=None, near=None):
        self.name = name            # the configuration's folder
        self.sample = sample        # LinuxCNC's sample it is a copy of
        self.machine = machine      # the machine in a line, for the program's header
        self.keys = keys            # its [CUT_SIMULATOR] keys that describe the rotary axes
        self.origin = origin        # G54 in machine coordinates
        self.tool = tool            # number, diameter, length (the tool table's Z)
        self.travel = travel        # {letter: (min, max)} of the slides (and rotary joints), machine coordinates
        self.kind = kind            # km.SLIDES: X Y Z are the slides;  km.TIP: the tip on the work
        self.wrapped = wrapped      # letters with WRAPPED_ROTARY = 1
        self.extra = extra          # more lines for the header
        self.module = module        # (kinematics module, its pins, sparm): the machine from its pins, no keys
        self.codes = codes or {}    # {code: the kind of coordinates after it}
        self.made = made            # the header's line on the configuration, where it is not a copy with lines
        self.ini = ini              # the ini file in that folder, where it has more than one
        self.stroke = stroke        # a letter that moves the tip along the tool (5axiskins' W): steps along the tool use it
        self.start = list(start)    # lines in front of everything else (a kinematics type)
        self.set_g54 = set_g54      # the program sets G54 to origin itself (G10 L2 P1), in front of the WORKPIECE line
        self.decimals = decimals    # of a word
        self.hold = dict(hold or {})  # {letter: degrees} rotary axes that stay there (a table under a head that does the work)
        self.near = near            # f(model, hint) -> the machine's own hint from a part's (B = -phi, C = theta); None: as it is

    def model(self):
        if self.module:
            return km.from_module(self.module[0], self.module[1], sparm=self.module[2])
        return km.described(self.keys, name=self.name, origin=self.origin)


# sim.xyzac-trt: its xyzac-trt.ini sets these pins (the HALCMD lines) and loads xyzac-trt-kins sparm=identityfirst
TRT_PINS = {"xyzac-trt-kins.y-offset": 20.0, "xyzac-trt-kins.z-offset": 10.0, "xyzac-trt-kins.x-rot-point": 0.0,
            "xyzac-trt-kins.y-rot-point": 0.0, "xyzac-trt-kins.z-rot-point": 0.0, "xyzac-trt-kins.conventional-directions": 0.0}
TRT = dict(sample="configs/sim/axis/vismach/5axis/table-rotary-tilting (xyzac-trt.ini)",
           machine="xyzac-trt-kins: table A along X carries table C (sim.xyzac-trt, y-offset 20, z-offset 10).",
           keys={}, origin=(0.0, 0.0, 0.0), tool=(2, 8.0, 15.0),
           travel={"X": (-200.0, 200.0), "Y": (-100.0, 100.0), "Z": (-120.0, 120.0), "A": (-100.0, 50.0), "C": (-36000.0, 36000.0)},
           module=("xyzac-trt-kins", TRT_PINS, "identityfirst"), codes={"M428": km.TIP, "M429": km.SLIDES},
           made=["The Stock knows this machine from its kinematics module's pins: nothing to add to the",
                 "ini file. Made for LinuxCNC's sim.xyzac-trt (xyzac-trt.ini): tool 2 is 8 mm across and",
                 "15 long, G54 is at X0 Y0 Z0. M428 and M429 are its remaps: M428 the tip coordinates,",
                 "M429 the identity type (slide coordinates). A is limited to -100..50, so A-90."])

# sim.max5: a copy of LinuxCNC's vismach/5axis/max5; tool 10 is the line added to its max5.tbl (its own
# tools are given in inches on this millimetre machine); [MAX] B_PIVOT_LENGTH = 0
MAX5_TRAVEL = {"X": (-100.0, 200.0), "Y": (-60.0, 60.0), "Z": (-149.0, 1.0), "B": (-90.0, 90.0), "C": (-3600.0, 3600.0)}
MAX5_TOOL = ["Tool 10 (10 mm across, 10 long) is a line added to max5.tbl. G54 is set by the",
             "program: X0 Y0 is on the table's axis C, the dome's top 110 mm under the machine's zero."]
MAX5_SEEN = ["Seen: the table C turns the dome under the head while the head B tilts, so that the",
             "tool always stands normal to the surface; then the holes."]

# sim.xyzacb-trsrn and sim.xyzbca-trsrn: copies of LinuxCNC's vismach/5axis/table-rotary_spindle-rotary-nutating with
# its folders flattened; their pins come from the pyvcp panels (initval), tool 10 is the line added to the .tbl
NUT_ACB_PINS = {"xyzacb_trsrn_kins.nut-angle": 55.0, "xyzacb_trsrn_kins.y-pivot": 50.0, "xyzacb_trsrn_kins.z-pivot": 120.0,
                "xyzacb_trsrn_kins.x-offset": 0.0, "xyzacb_trsrn_kins.y-offset": 0.0, "xyzacb_trsrn_kins.y-rot-axis": -1000.0,
                "xyzacb_trsrn_kins.z-rot-axis": -2000.0}
NUT_BCA_PINS = {"xyzbca_trsrn_kins.nut-angle": 55.0, "xyzbca_trsrn_kins.x-pivot": 50.0, "xyzbca_trsrn_kins.z-pivot": 120.0,
                "xyzbca_trsrn_kins.x-offset": 0.0, "xyzbca_trsrn_kins.y-offset": 0.0, "xyzbca_trsrn_kins.x-rot-axis": 1000.0,
                "xyzbca_trsrn_kins.z-rot-axis": -2000.0}
NUT_TRAVEL = {"X": (-5000.0, 5000.0), "Y": (-5000.0, 5000.0), "Z": (-5000.0, 5000.0), "A": (-360.0, 360.0), "B": (-185.0, 185.0),
              "C": (-320.0, 320.0)}
NUT_START = "M429 ; the tip coordinates (TCP, kinematics type 1); the sample starts on the identity type (M428)"
NUT_MADE = ("Made for sim.%s (%s), a copy of LinuxCNC's vismach/5axis/\n"
            "table-rotary_spindle-rotary-nutating/%s with its pyvcp panel's values: nutation\n"
            "angle 55, %s 50, z-pivot 120. Tool 10 (10 mm across, 50 long) is a line added to its\n"
            "tool table. G54 is set by the program: %s Z-1975, the block standing on table %s,\n"
            "whose axis runs through %s Z-2000. M429 is the sample's remap for TCP.")
NUT_SEEN = ["Nutating: the head's second axis turns about a line 55 degrees off the vertical, so",
            "turning it alone leans the tool and turns the lean round at once; C makes up the rest.",
            "Seen: the head turns C and the nutating axis together round the dome, the tool normal",
            "to the surface and the slides swinging the head round it; then the holes."]
NUT_NAMED = "nut-angle, %s-pivot, z-pivot, the offsets and the table's axis"


def nutating_near(letter):
    """Setup.near for a nutating head (letter: its nutating axis): the part's hint B = -phi, C = theta becomes
    the nutating angle that tilts the tool by phi and the C that turns that tilt to theta, the nutating
    angle taken positive.  Upright, C is where a tool that just leaves the upright points to theta."""
    def near(model, hint):
        if not hint:
            return {}
        phi, theta = -hint["B"], hint["C"]
        nu = model.head[1].direction
        c2 = float(nu[2]) ** 2
        a = float(np.degrees(np.arccos(np.clip((np.cos(np.radians(phi)) - c2) / (1.0 - c2), -1.0, 1.0))))
        d = model.direction_machine({letter: a}) if a > 0.0 else np.cross(nu, Z)    # upright: the way it leaves the upright
        return {letter: a, "C": theta - float(np.degrees(np.arctan2(d[1], d[0])))}
    return near


SETUPS = {
    "dome-holes-5axis.ngc": Setup(
        "sim.bridgemill", "configs/sim/axis/vismach/5axis/bridgemill",
        "5axiskins: a bridge mill whose head turns, C on the ram and B under it carrying the spindle.",
        {}, (0.0, 0.0, -100.0), (10, 10.0, 10.0),
        {"X": (-500.0, 500.0), "Y": (-500.0, 500.0), "Z": (-500.0, 100.0), "B": (-120.0, 120.0),
         "C": (-36000.0, 36000.0), "W": (-100.0, 500.0)},
        kind=km.TIP, module=("5axiskins", {"5axiskins.pivot-length": 250.0}, ""),
        codes={"M428": km.TIP, "M429": km.SLIDES}, ini="5axis.ini", stroke="W", set_g54=True, decimals=6,
        start=["M428 ; the tip coordinates (kinematics type 0), whatever type the machine was left on"],
        made=["Made for sim.bridgemill (5axis.ini), a copy of LinuxCNC's vismach/5axis/bridgemill: the",
              "pivot is 250 mm above the gauge point, tool 10 is 10 mm across and 10 long. G54 is set",
              "by the program: the dome's top 100 mm under the machine's zero. M428 is the sample's",
              "remap for the tip coordinates."],
        extra=["Seen: the head tilts and turns round the dome, the slides swinging the pivot round",
               "it, the tool normal to the surface; then the head moves along the tool into each hole."]
              + textwrap.wrap(DOME_STOCK % ("5axiskins'", "pivot-length", ", the W strokes cutting them"), 88, break_on_hyphens=False)),
    "dome-holes-maxkins.ngc": Setup(
        "sim.max5", "configs/sim/axis/vismach/5axis/max5", "maxkins: a head that tilts in B, a rotary table C on the table.",
        {}, (0.0, 0.0, -110.0), (10, 10.0, 10.0), MAX5_TRAVEL, kind=km.TIP,
        module=("maxkins", {"maxkins.pivot-length": 0.0, "maxkins.conventional-directions": 0.0}, ""),
        ini="max5kins.ini", set_g54=True, decimals=6,
        made=["Made for sim.max5 (max5kins.ini), a copy of LinuxCNC's vismach/5axis/max5: B tilts",
              "the head about the gauge point ([MAX] B_PIVOT_LENGTH = 0)."] + MAX5_TOOL,
        extra=MAX5_SEEN + textwrap.wrap(DOME_STOCK % ("maxkins'", "pivot-length and conventional-directions", ""), 88, break_on_hyphens=False)),
    "dome-holes-max5triv.ngc": Setup(
        "sim.max5", "configs/sim/axis/vismach/5axis/max5",
        "trivkins: the same machine as max5kins.ini; X Y Z are the slides.",
        {"ROTARY_TABLE": "C", "ROTARY_HEAD": "B", "ROTARY_C": "Z 0 0 0", "ROTARY_B": "-Y 0 0 0"},
        (0.0, 0.0, -110.0), (10, 10.0, 10.0), MAX5_TRAVEL, kind=km.SLIDES, ini="max5triv.ini", set_g54=True, decimals=6,
        made=["Made for sim.max5 (max5triv.ini), a copy of LinuxCNC's vismach/5axis/max5, whose",
              "[CUT_SIMULATOR] section describes the machine: C the table about machine X0 Y0,",
              "B the head, reversed, about the gauge point."] + MAX5_TOOL,
        extra=MAX5_SEEN + ["The Stock knows this machine from the ini file's description already: it shows",
                           "the dome with its eight holes."]),
    "dome-holes-xyzacb.ngc": Setup(
        "sim.xyzacb-trsrn", "configs/sim/axis/vismach/5axis/table-rotary_spindle-rotary-nutating (xyzacb-trsrn.ini)",
        "xyzacb_trsrn: table A along X, a head C on the ram and under it B nutating, carrying the spindle.",
        {}, (0.0, -1000.0, -1975.0), (10, 10.0, 50.0), NUT_TRAVEL, kind=km.TIP,
        module=("xyzacb_trsrn", NUT_ACB_PINS, ""), codes={"M429": km.TIP, "M428": km.SLIDES}, ini="xyzacb-trsrn.ini",
        set_g54=True, decimals=6, start=[NUT_START], hold={"A": 0.0}, near=nutating_near("B"),
        made=(NUT_MADE % ("xyzacb-trsrn", "xyzacb-trsrn.ini", "xyzacb-trsrn_twp", "y-pivot", "X0 Y-1000", "A", "Y-1000")).split("\n"),
        extra=NUT_SEEN + textwrap.wrap(DOME_STOCK % ("xyzacb_trsrn's", NUT_NAMED % "y", ""), 88, break_on_hyphens=False)),
    "dome-holes-xyzbca.ngc": Setup(
        "sim.xyzbca-trsrn", "configs/sim/axis/vismach/5axis/table-rotary_spindle-rotary-nutating (xyzbca-trsrn.ini)",
        "xyzbca_trsrn: table B along Y, a head C on the ram and under it A nutating, carrying the spindle.",
        {}, (1000.0, 0.0, -1975.0), (10, 10.0, 50.0), dict(NUT_TRAVEL, A=(-185.0, 185.0), B=(-360.0, 360.0)), kind=km.TIP,
        module=("xyzbca_trsrn", NUT_BCA_PINS, ""), codes={"M429": km.TIP, "M428": km.SLIDES}, ini="xyzbca-trsrn.ini",
        set_g54=True, decimals=6, start=[NUT_START], hold={"B": 0.0}, near=nutating_near("A"),
        made=(NUT_MADE % ("xyzbca-trsrn", "xyzbca-trsrn.ini", "xyzbca-trsrn_twp", "x-pivot", "X1000 Y0", "B", "X1000")).split("\n"),
        extra=NUT_SEEN + textwrap.wrap(DOME_STOCK % ("xyzbca_trsrn's", NUT_NAMED % "x", ""), 88, break_on_hyphens=False)),
    "bar-helix-xyza.ngc": Setup(
        "sim.xyza-wrapped", "sim/axis/wrapped_rotary",
        "X Y Z are the slides (trivkins); the table's axis A lies along X through the work origin.",
        {"ROTARY_TABLE": "A"}, (100.0, 50.0, 30.0), (1, 8.0, 25.0),
        {"X": (0.0, 400.0), "Y": (0.0, 2000.0), "Z": (0.0, 100.0)}, wrapped="A",
        extra=["A has WRAPPED_ROTARY = 1 there: an absolute A word must be less than a turn. So the",
               "turns are written as distances (G91), which any other A axis takes as well."]),
    "die-xyzac.ngc": Setup(
        "sim.gmoccapy-xyzac-tables", "sim/gmoccapy/gmoccapy_XYZAC.ini",
        "X Y Z are the slides (trivkins); table A lies along X and carries table C, along Z.",
        {"ROTARY_TABLE": "A C", "ROTARY_A": "X 300 200 -100", "ROTARY_C": "Z 300 200 -100"},
        (300.0, 200.0, -100.0), (5, 5.0, -1.15),
        {"X": (0.0, 600.0), "Y": (0.0, 400.0), "Z": (-400.0, 4.0)},
        extra=["The two lines ROTARY_A and ROTARY_C give the axes by a point in machine coordinates;",
               "G54 is preset to that point, so the cube's middle is on both axes. Without the",
               "two lines both axes go through the work origin, wherever G54 is."]),
    "pocket-a90-xyzac.ngc": Setup("sim.xyzac-trt", kind=km.SLIDES, **TRT),
    "pocket-tcp-xyzac.ngc": Setup("sim.xyzac-trt", kind=km.TIP, **TRT),
    "pocket-tcponly-xyzac.ngc": Setup("sim.xyzac-trt", kind=km.TIP, **TRT),
}


# ------------------------------------------------------------------------------- posting
def number(v, decimals=DECIMALS):
    s = ("%.*f" % (decimals, v)).rstrip("0").rstrip(".")
    return "0" if s in ("-0", "") else s


def angles_for(model, direction, near, decimals=DECIMALS, hold=None):
    """{letter: degrees} at which the model points the tool along direction in the work frame:
    the solution reached from near by Newton steps, so an axis goes on turning the way it was.
    hold: {letter: degrees} of axes that stay where they are."""
    hold = dict(hold or {})
    letters = [l for l in model.letters() if l not in hold]
    a = np.array([near[l] for l in letters], dtype=float)
    want = np.asarray(direction, dtype=float)

    def miss(a):
        return model.direction_work(dict(zip(letters, a), **hold)) - want
    for _ in range(100):
        r = miss(a)
        if np.abs(r).max() < 1e-12:
            return {l: (hold[l] if l in hold else float(np.round(a[letters.index(l)], decimals)) + 0.0) for l in model.letters()}
        h = 1e-3
        J = np.array([(miss(a + h * e) - miss(a - h * e)) / (2 * h) for e in np.eye(len(a))]).T
        a = a + np.clip(np.linalg.lstsq(J, -r, rcond=1e-9)[0], -30.0, 30.0)
    raise ValueError("%s cannot point its tool along %s" % (model.name, want))


def _one_line(a, b, c):
    """Do a, b, c lie on one straight line of the machine's axes, in this order?"""
    u, w = b - a, c - b
    uu = float(u @ u)
    return uu > 0 and float(u @ w) > 0 and float(np.abs(w - u * (u @ w) / uu).max()) < 1e-7


def post(part, setup):
    """The program text of part on setup."""
    model = setup.model()
    rotary = model.letters()
    stroke = setup.stroke
    letters = "XYZ" + rotary + stroke
    dec = setup.decimals
    origin = np.asarray(setup.origin, dtype=float)
    tool_no, diameter, length = setup.tool
    if abs(diameter - part.diameter) > 1e-9:
        raise ValueError("%s is made for a %s mm tool, tool %d of %s has %s" % (part.name, part.diameter, tool_no, setup.name, diameter))
    offset = np.array([0.0, 0.0, length])            # the tool offset under G43
    rows = []                                         # [how, feed, note, the words' values, kind]; a code: [CODE, line, note, None, kind]
    angles = dict.fromkeys(rotary, 0.0)
    kind = setup.kind
    anchor = None                                     # the tip a step along the tool starts from
    for i, (how, tip, direction, feed, note) in enumerate(part.steps):
        if how == CODE:
            kind = setup.codes.get(tip, kind)
            rows.append([CODE, tip, note, None, kind])
            continue
        hint = part.hints.get(i, {})
        near = dict(angles)
        near.update(setup.near(model, hint) if setup.near else hint)
        near.update(setup.hold)
        angles = dict.fromkeys(rotary, 0.0) if direction is None else angles_for(model, direction, near, dec, setup.hold)
        w = []
        if stroke:
            w = [0.0]
            if i in part.along and kind == km.TIP:   # the stroke alone moves the tip: X Y Z stay at the anchor
                w = [float((tip - anchor) @ model.direction_work(angles))]
                if np.abs(anchor + w[0] * model.direction_work(angles) - tip).max() > 1e-9:
                    raise ValueError("%s: a step along the tool that is not along the tool" % part.name)
        if i not in part.along:
            anchor = tip
        if kind == km.SLIDES:
            p = model.slides_from_tip(origin + tip, angles, tool_offset=offset)
        else:
            p = model.tipcoords_from_tip(origin + tip, angles, strokes=dict(zip(stroke, w)))
        v = np.concatenate([p - origin, [angles[l] for l in rotary], w])
        if (len(rows) > 1 and not note and rows[-1][:2] == [how, feed] and rows[-2][0] != CODE
                and i not in part.hints and _one_line(rows[-2][3], rows[-1][3], v)):
            rows[-1][3] = v                           # one move: the machine passes the step before by itself
        else:
            rows.append([how, feed, note, v, kind])
    moves = [r for r in rows if r[0] != CODE]
    for row in moves:
        row[3] = np.round(row[3], dec) + 0.0
    _travel(part, setup, model, rows, origin, offset)

    lo, hi = part.box
    out = ["; %s - %s" % (part.name, part.title),
           "; A demo of the Dynomotion Cut Simulator. Written by make_demos.py: change that, not this file.",
           ";"]
    out += ["; The part: " + part.text[0]] + [";   " + t if t else ";" for t in part.text[1:]]
    out += [";", "; The machine: " + setup.machine]
    if setup.made:
        out += ["; " + t for t in setup.made]
    else:
        out += ["; Its ini file needs:   [CUT_SIMULATOR]"]
        out += [";                       %s = %s" % kv for kv in setup.keys.items()]
        out += ["; Made for the configuration %s, a copy of LinuxCNC's %s" % (setup.name, setup.sample),
                "; with these lines: tool %d is %s mm across, G54 is at X%s Y%s Z%s." % ((tool_no, number(diameter)) + tuple(number(v) for v in origin))]
    out += ["; " + t for t in setup.extra]
    ends = np.array([r[3][:3] for r in moves])
    out += ["; The program moves between " + ", ".join(
        "%s%s" % (l, number(a, dec)) if a == b else "%s%s and %s" % (l, number(a, dec), number(b, dec))
        for l, a, b in zip("XYZ", ends.min(axis=0), ends.max(axis=0))) + "."]
    out += ["G21 G90 G94 G17 G40 G49 G54 G64 P0.01"]     # the path as written, corners within 0.01 mm
    out += setup.start
    if setup.set_g54:
        out += ["G92.1", "G10 L2 P1 " + " ".join("%s%s" % (l, number(v)) for l, v in
                                                  zip(letters, list(origin) + [0.0] * (len(letters) - 3)))
                + " ; G54, so that the program runs as it is after homing"]
    out += ["(WORKPIECE,BOX,UNITS=MM,XMIN=%s,YMIN=%s,ZMIN=%s,XMAX=%s,YMAX=%s,ZMAX=%s)" % tuple(number(v) for v in lo + hi),
            "T%d M6" % tool_no, "G43 H%d" % tool_no, "S%d M3" % part.rpm]
    k0 = rows.index(moves[0])
    for _, line, note, _, _ in rows[:k0]:
        out.append(line + (" ; " + note if note else ""))
    first = moves[0][3]
    if moves[0][0] != RAPID or any(abs(first[letters.index(l)]) >= 360.0 for l in setup.wrapped):
        raise ValueError("%s: a part begins with a rapid, a wrapped axis within a turn" % part.name)
    out += ["G0 Z%s" % number(first[2], dec),          # up first, wherever the tool stands
            "G0 " + " ".join("%s%s" % (l, number(first[k], dec)) for k, l in enumerate(letters) if l != "Z")]
    last, fed, every = first, None, False
    for how, feed, note, v, _ in rows[k0 + 1:]:
        if how == CODE:
            out.append(feed + (" ; " + note if note else ""))
            every = True                              # the first move after a change of type words every axis
            continue
        if note:
            out.append("; " + note)
        moved = [k for k in range(len(letters)) if every or v[k] != last[k]]
        if not moved:
            continue
        by_distance = any(letters[k] in setup.wrapped for k in moved)
        line = ("G91 " if by_distance else "") + ("G0" if how == RAPID else "G1")
        line += "".join(" %s%s" % (letters[k], number(v[k] - last[k] if by_distance else v[k], dec)) for k in moved)
        if how == FEED and feed != fed:
            line += " F%s" % number(feed)
            fed = feed
        out.append(line)
        if by_distance:
            out.append("G90")
        last, every = v, False
    out += ["M5", "M2"]
    return "\n".join(out) + "\n"


def _travel(part, setup, model, rows, origin, offset):
    """Refuse a program whose slides (or rotary joints) would leave the travel.  On slide coordinates a
    move is straight in the slides, so its ends inside mean all of it inside; under tip coordinates the
    slides of 64 points along every move are tried."""
    rotary = model.letters()
    rows = [r for r in rows if r[0] != CODE]
    nr = len(rotary)

    def tip_coords(v, kind):
        """A row's words as tip coordinates (a row after a change of type starts where the one before ended)."""
        if kind == km.TIP:
            return v
        angles = {l: float(v[3 + i]) for i, l in enumerate(rotary)}
        tip = model.tip_from_slides(v[:3] + origin, angles, tool_offset=offset)
        return np.concatenate([model.tipcoords_from_tip(tip, angles) - origin, v[3:]])

    for k, (how, feed, note, v, kind) in enumerate(rows):
        steps = [1.0] if kind == km.SLIDES or k == 0 else np.linspace(0.0, 1.0, 65)[1:]
        begin = None if kind == km.SLIDES or k == 0 else tip_coords(rows[k - 1][3], rows[k - 1][4])
        for t in steps:
            w = v if begin is None else begin + t * (v - begin)
            angles = {l: float(w[3 + i]) for i, l in enumerate(rotary)}
            strokes = {setup.stroke: float(w[3 + nr])} if setup.stroke else None
            if kind == km.SLIDES:
                slides = w[:3] + origin + offset
            else:
                slides = model.slides_from_tip(model.tip_from_tip(w[:3] + origin, angles, strokes), angles, tool_offset=offset) + offset
            values = dict(zip("XYZ", slides), **angles, **(strokes or {}))
            for letter, (lo, hi) in setup.travel.items():
                if not lo <= values[letter] <= hi:
                    raise ValueError("%s on %s: %s would go to %s, its travel is %s to %s" % (
                        part.name, setup.name, letter, number(values[letter], setup.decimals), number(lo), number(hi)))


PARTS = [bar, die, pocket_slides, pocket_tip, dome_5axis, dome_maxkins, dome_max5triv, dome_xyzacb, dome_xyzbca]
VARIANTS = [pocket_tip_only]        # posted for check_poses.py, not written


# ------------------------------------------------------------------------------- LinuxCNC's samples, copied
# Where a copy's sample is looked for: a LinuxCNC tree (LINUXCNC_TREE, else ~/linuxcnc-master) or the package's examples.
SAMPLE_ROOTS = [os.environ.get("LINUXCNC_TREE", ""), os.path.expanduser("~/linuxcnc-master"),
                "/usr/share/doc/linuxcnc/examples/sample-configs"]
TRT_SAMPLES = "configs/sim/axis/vismach/5axis/table-rotary-tilting/demos/"
TDR_SAMPLES = "configs/sim/axis/vismach/5axis/table-dual-rotary/demos/"


class Copy:
    """A sample program of LinuxCNC with a few lines added or changed.  edits: (line number of the
    sample, lines to put in front of it, the line itself as it is to be, or None to keep it)."""

    def __init__(self, name, sample, config, edits):
        self.name, self.sample, self.config, self.edits = name, sample, config, edits

    def source(self):
        for root in SAMPLE_ROOTS:
            for path in (os.path.join(root, self.sample), os.path.join(root, self.sample.replace("configs/", "", 1))):
                if root and os.path.exists(path):
                    return path
        return None

    def text(self, sample_text):
        lines = sample_text.split("\n")
        for number, before, instead in sorted(self.edits, key=lambda e: -e[0]):
            if instead is not None:
                lines[number - 1] = instead
            lines[number - 1:number - 1] = before
        return "\n".join(lines)


def header(name, what, config, sample, changed):
    """The comment a copy begins its additions with.  changed: lines that say what was added."""
    return (["; %s - %s" % (name, what),
             "; A demo of the Dynomotion Cut Simulator for %s: LinuxCNC's %s with" % (config, sample)]
            + ["; " + t for t in changed] + ["; Written by make_demos.py: change that, not this file."]
            + (["; The Stock cuts nothing where the tool stands before the program's first move: not where",
                "; the machine stood when the program was opened (this sim homes the tip to X0 Y0 Z0, inside",
                "; the block), nor at the tool changes in front of that move."] if "trt" in config else []))


TRT_INI, TRT_B_INI, TDR_INI = "sim.xyzac-trt (xyzac-trt.ini)", "sim.xyzac-trt (xyzbc-trt.ini)", "sim.xyzab-tdr (xyzab-tdr.ini)"
COPIES = [
    Copy("boat-xyzac-stock.ngc", TRT_SAMPLES + "boat-xyzac.ngc", "sim.xyzac-trt/xyzac-trt.ini", [
        (3, header("boat-xyzac-stock.ngc", "a boat hull roughed in tip coordinates (M428 on line 2)", TRT_INI, "boat-xyzac.ngc",
                   ["this comment, the WORKPIECE line below and T4 in place of T1: tool 1 of the table",
                    "is 1 mm across, tool 4 is the 10 mm end mill the program is made for."])
         + ["(WORKPIECE,BOX,XMIN=-52,YMIN=-28,ZMIN=-13.25,XMAX=48,YMAX=24,ZMAX=0.5)"], None),
        (12, [], "T4 M6")]),
    Copy("boat-xyzbc-stock.ngc", TRT_SAMPLES + "boat-xyzbc.ngc", "sim.xyzac-trt/xyzbc-trt.ini", [
        (3, header("boat-xyzbc-stock.ngc", "a boat hull finished in tip coordinates (M428 on line 2)", TRT_B_INI, "boat-xyzbc.ngc",
                   ["this comment, the WORKPIECE line below and tool 2 in place of tool 1: tool 1 of the",
                    "table is 1 mm across, tool 2 (8 mm) is the nearest to the program's 10 mm end mill.",
                    "The block's bottom is the lowest point the program cuts at, Z-8.35."])
         + ["(WORKPIECE,BOX,XMIN=-52,YMIN=-28,ZMIN=-8.35,XMAX=48,YMAX=24,ZMAX=0.5)"], None),
        (10, [], "T2 M6"), (12, [], "G43 H2 Z5.0 M08")]),
    Copy("xyzac_switchkins_cut.ngc", TRT_SAMPLES + "xyzac_switchkins.ngc", "sim.xyzac-trt/xyzac-trt.ini", [
        (2, header("xyzac_switchkins_cut.ngc", "four ring grooves, each cut by a leaning tool in tip coordinates", TRT_INI,
                   "xyzac_switchkins.ngc", ["this comment and the three lines below (tool 4, 10 mm across and of length 0: the sample's tool 0 cuts nothing)."])
         # G54 as the sample's subroutine sets it at each quadrant (the machine's zero).  Without the line the block
         # stood in the G54 the machine happened to have: after a run stopped inside a helix that is the helix's own
         # origin, and the block was drawn beside the grooves when the program was opened again
         + ["G10 L2 P0 X0 Y0 Z0 A0 C0 ; G54 at the machine's zero, where the subroutine puts it: the block below stands in it",
            "T4 M6", "(WORKPIECE,BOX,XMIN=-40,YMIN=-40,ZMIN=0,XMAX=40,YMAX=40,ZMAX=10)"], None)]),
    Copy("xyzab-tdr-stock.ngc", TDR_SAMPLES + "xyzab-tdr-demo.ngc", "sim.xyzab-tdr/xyzab-tdr.ini", [
        (11, header("xyzab-tdr-stock.ngc", "the sample's squares in tip coordinates, cut into a plate on table A", TDR_INI,
                    "xyzab-tdr-demo.ngc", ["this comment, the WORKPIECE line below and lines 25, 28, 35 and 38: a plate 80 x 80",
                                           "mm, 6 thick, on table A's face, placed by the G54 the line above sets (X points away",
                                           "from the face). The TCP show runs 20 mm off the face, not at X0 through the plate;",
                                           "the first square is reached above the plate and entered by a feed (G1 X1)."])
         + ["(WORKPIECE,BOX,XMIN=0,YMIN=-40,ZMIN=-40,XMAX=6,YMAX=40,ZMAX=40)"], None),
        # the sample's TCP show holds the tip on the face (X0) while A and B turn: through the plate, which a real
        # machine would hit and LinuxCNC's preview does not draw (it drops every traverse behind a tool offset change
        # until the first feed: the G43 H2 of line 20).  Run 20 mm off the face instead; the line numbers stay
        (17, [], "g0 x20 y0 z0"), (20, [], "g0 x20 a0"),
        (27, [], "g0 y-30 z-30"), (30, [], "g1 x1")]),
]


def programs(variants=False):
    """[(file name, text or None where the sample is not found, configuration)] of every program this file makes."""
    out = []
    for make in PARTS + (VARIANTS if variants else []):
        part = make()
        setup = SETUPS[part.name]
        out.append((part.name, post(part, setup), setup.name + ("/" + setup.ini if setup.ini else "")))
    for copy in COPIES:
        path = copy.source()
        if path is None:
            out.append((copy.name, None, copy.config))
            continue
        with open(path, newline="") as f:
            out.append((copy.name, copy.text(f.read()), copy.config))
    return out


def main(argv):
    check = "--check" in argv
    good = True
    for name, text, config in programs():
        path = os.path.join(HERE, name)
        if text is None:
            print("skip %s: LinuxCNC's sample is not found (LINUXCNC_TREE names a tree)" % name)
        elif check:
            try:
                with open(path, newline="") as f:
                    same = f.read() == text
            except OSError:
                same = False
            print("%-4s %s %s" % ("ok" if same else "FAIL", name, "is what make_demos.py writes" if same else "is not what make_demos.py writes"))
            good = good and same
        else:
            with open(path, "w", newline="") as f:
                f.write(text)
            print("%s: %d lines, for %s" % (name, text.count("\n"), config))
    return 0 if good else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
