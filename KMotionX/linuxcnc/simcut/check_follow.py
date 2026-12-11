# Copyright (c) 2026 DynoMotion Incorporated.  SPDX-License-Identifier: MIT
"""make check-follow: the Stock's own code (kmotion_stock.py) on a machine with rotary axes, from
the ini file and a preview record to the engine's poses, and its follower of a run, replayed on a
run a real LinuxCNC made.  numpy and the engine (kmotion_simcut); nothing of LinuxCNC is imported:
kmotion_stock.py's text is executed with stand-ins for the linuxcnc module and the rs274 package,
and for the ini file, the canon and the status; its log goes to no file.

  1  The logged run of xyzac_switchkins.ngc (tests/data: the record AXIS had, and the status 20
     times a second) through StockPart.load_program and _follow at the timer's rate.  The program's
     moves are in subroutine files, whose line numbers go back: no pose is done before the machine
     has made its first recorded move, every pose is done at the end, and the tool is at the
     frontier of the cut wherever the preview's X Y Z are the machine's.  And the guard's one
     exception, on a loop: a tool beside the path is followed by its line numbers, as released,
     until it is found on the path again.
     Then the same run with the program's text walked for its changes of the kinematics type
     (tests/kinscan/trt: the program, its subroutine and remap files, the ini file), in every
     clock of a timer of 100, 200 and 500 ms: every move is mapped, and cut, under the type the
     log shows for it; the tool is at the frontier of the cut in every call; the executed path
     has no line where the DRO jumps at a change; every frame's Stock stands by the type in force.
  2  A move that only turns is followed with the angle.
  3  A wrapped axis: the status counts modulo 360 while the record counts on.
  4  What a program's text does not tell of the kinematics type.  A run puts it right: from a
     walk that finds no change, from no walk at all and from a walk that does not find the
     subroutine's file, every move of the logged run is cut under its type; the poses behind
     the cut are exchanged and the engine cuts nothing again; message 6 is said once; what the
     run showed is laid over the program's next load.  A stretch whose type the text does not
     tell takes it in the run, in every run anew; a change the text has and the machine does
     not make is taken out; a change first seen with the machine standing at a move's end
     lies behind that move, in the text or laid there.  The follower's memory of where the
     tool was last found keeps no place in poses that an exchange made anew.  At the load:
     the design's messages 4 and 5 on programs made for them (tests/kinscan/made and three
     written here), each once a program; a program that cannot be walked, or not in the time
     a GUI has (its file gone, a million lines, a walk that fails), is mapped under the type
     in force and nothing is raised; a machine that cannot change its type walks nothing.
  5  When a program is given to the engine again: the triggers of the design's 5.5, counted on
     the part and on the engine - and what is no trigger: a change of type the program does not
     depend on, a run whose changes the walk had right; a run the walk had wrong changes the
     poses behind the cut only.
  6  A machine without a rotary letter: the poses given to the engine and every result of the
     follower are those of release 0.1.2, to the bit (the test keeps a copy of its functions, and
     where the repository's history is at hand it loads the release's own file beside the one
     under test).  One exception, by intent: the flags of the poses in front of the pose a
     program's first move begins at, and of a first traverse from inside the block (part 10,
     which compares everything else of such records).  This part's record has no such pose.
  7  From the ini file to the machine: which machine is shown, case by case (one rotary letter
     and nothing said is a rotary table; a description; KMotionCNC's rule for the rest), the keys,
     and what is said to the user, word for word.  The work origin an axis goes through is that
     of the program's load, and a changed model gives the program again, but not during a run.
     Then LinuxCNC's kinematics modules with tables: the machine from the module's HAL pins
     (handed in as a dictionary), in mm and in inch machine units; a description over the pins;
     pins that cannot be read; pins that change and then stand; the kinematics type in force by
     each of its four sources and what X Y Z are under it; a type the model does not know; a
     change of type while the program waits; a lathe; ROTARY_XYZ = SLIDES.
     Last, the machines the build before showed - a described one, the one letter machine,
     KMotionCNC's rule - get what its frozen copy gives, to the bit (dist/5axis/baseline, loaded
     beside the one under test where it is at hand): the poses, a followed run, the frame.
     (The same exception as in part 6, and here too the record has no pose that it names.)
  8  The whole way, from an ini file, a status and a record to the engine and to the frame: the
     sphere program keeps release 0.1.2's tool directions; a bar on a rotary table comes out
     round; and what is cut at a pose is drawn under the tool at that pose.
  9  What the reviews of the second build found, each on the case that showed it: block delete;
     a change the text has, seen a call early; a run from a line; a long program and one whose
     text is not read (said once a program); the type and the machine's point at the load;
     G43.4 with and without a type in the status; a tool offset changed at an angle (rule 7);
     what a run's correction leaves uncut is said; no pose the engine was told to cut is taken
     back; a second run; what a run showed is kept for the type of its load; an untold stretch
     at a program's end; messages 4 and 5 once a program.
 10  The start of a program, on every machine.  Nothing is cut by the tool merely standing at a
     record in front of the program's first move: master's own tool change at the preview's
     zero (the record LinuxCNC master made of the pocket demo, tests/data/demo-records.npz, on
     sim.xyzac-trt), the point the machine stood at when the program was opened, the program's
     own tool change.  Where the tool's tip stands inside the block, its faces included, when
     the program is given, a first move that is a traverse is not cut either (records laid by
     hand: LinuxCNC's renderer writes no traverse in front of a program's first feed); a feed
     is cut from there, and so is the traverse of a tool that stands outside the block.  The
     block and the tip are the engine's: a table that is turned, a metric machine.  Everything
     else of the poses is the frozen copy's to the bit, the follower of a run and the executed
     path with it, and a run that maps the program again from its start keeps the rule.  A
     record without any move - LinuxCNC master's own of a program of rapids only, and of one
     that is only a tool change (tests/data/master) - cuts nothing.
 11  M61 in the program's text, on every machine.  The tdr demo as LinuxCNC master records it
     with no tool in the spindle (tests/data/demo-records.npz; its M61 Q2 is in no record of
     master's): tool 2 cuts from the M61's line on, and the engine leaves what the Stock's log
     of the run in the GUI shows (run5b, the tool set by MDI first).  The record that has the
     change wins.  M6 changes recorded and an M61 between them that the record lacks (a
     program written here, its records laid by hand as master and as linuxcnc-dev write them):
     the tools vertex by vertex, the three slots against their measures; a record that fits
     neither way is kept, the log says that it cannot be told and the user is told.  M61 Q0, a
     computed Q, a parameter, a block delete line, an M61 in a subroutine: as an M6 of the
     text; "M 61"; an M6 whose tool the text cannot read beside an M61.  Where the reading
     stops, on LinuxCNC master's own records of such programs (tests/data/master): an M61
     behind a condition or in a loop, an M61 in a program that calls a subroutine file (the
     record is kept, the user is told), an M6 made in a subroutine of the file (the M61 counts
     up to it), a move behind an M61 whose Q is computed with no tool in the spindle (its own
     words).  The words about a remap name the code that is remapped; a remapped machine whose
     record has the changes is not read in the record's place; a reading that raises leaves
     the record.  And the run: a load with no tool, the run
     with tool 2 in the spindle behind its M61, the end, the next load and the next run - the
     program is given once a load and not again.
 12  The cut does not run ahead of the tool.  Run 1 of the runs in the GUI (the boat demo on
     sim.xyzac-trt, tests/data/gui-run1.tsv: the status its probe logged five times a second,
     and what that GUI's Stock had done) replayed at the logged times on LinuxCNC master's own
     record of the program: the frozen copy's follower jumps ahead at three places, as that GUI
     did, and what happens at each is shown - LinuxCNC's line is ahead of the tool, and the
     only piece near the tool in the look-ahead is a later pass over the same place.  This
     build's: the poses done never go back; the line of the last one is never past the
     status's line + 1; the cut is never further along the path from the tool than the piece
     just taken and the tolerance; at the end it is not behind the tool.  The rule is under
     one switch, costs little, and turned off leaves the frozen copy's follower.  The other
     runs of the GUI (the switching demo, the boat on xyzbc-trt, the tdr demo, the bar on a
     wrapped A table - its record laid by hand): the cut is the frozen copy's and ends where
     that GUI's log says.  Made up: strokes that end on an outline and the pass along it; a
     path that crosses itself (the reach by the clock and the speed, the first place along the
     path) - and there a machine that stands, a run that is held, a metric machine's speed, a
     rotary axis the status shows a turn further; a row of feeds in one straight line that the
     status names by its last line (G64 P), and the corner into it; a lead-in into a full
     circle; a helix whose turns lie closer together than the tolerance; a program of one
     pose; a status line a second behind the tool; a machine without a rotary letter, which
     keeps the released follower to the bit.
 13  Build 2c, through the Stock.  The tdr demo as AXIS had it at each load of that build's
     probe (tests/data/build2c-records.npz): opened while the machine is on type 1 the engine
     leaves what it leaves of the load on type 0 (the GUI's own volume), on master's record and
     on linuxcnc-dev's with its tool change record of the M61; the tree as it was before
     (dist/5axis/build2c/before) cuts nothing and says the GUI's words.  The program is not
     given again when the type changes while it waits: its picture is that of either type.

A reference never comes from the code under test: it is the logged run, the angle the stand-in
status reports, release 0.1.2's code, the frozen copy of the build before (where "unchanged" is
the claim, and for what the engine cuts of a record that lacks what is not to be cut), the
engine's own volume against the measures of a slot or a hole, the ini lines, the design's messages and its table of the modules' pins read by hand, what a running LinuxCNC showed (tests/data/live-trt.json and
live-tdr.json, the live probe's status snapshots with the modules' pins; the Stock's log of the
runs in the GUI, dist/5axis/build2/gui/logs, its numbers written here, and the status the probe
of those runs logged, tests/data/gui-run*.tsv; the records LinuxCNC master's own preview made
of small programs, tests/data/master), the lines of a made-up
program read by hand, the forward kinematics of LinuxCNC's xyzac-trt-kins as its source has them
(trtfuncs.c), the engine's own rule for cutting anew (SimCut.cpp), or geometry.  Each
comparison is also shown something wrong, which it must refuse.
"""
import importlib.util
import json
import logging
import os
import shutil
import subprocess
import sys
import tempfile
import time
import types
from contextlib import contextmanager

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
os.environ["KMOTION_STOCK_LOG"] = ""                       # the Stock's own log: no file
os.environ.pop("KMOTION_STOCK_DEBUG", None)
os.environ.pop("INI_FILE_NAME", None)                      # of a LinuxCNC this shell was started from: not this test's machine
import check_poses as cp               # noqa: E402  its stand-in of the preview's renderer
import kmotion_machine as km           # noqa: E402
import kmotion_simcut as sim           # noqa: E402

DATA = os.path.join(HERE, "tests", "data")
MM = 1 / 25.4
MODE_MANUAL, MODE_AUTO = 1, 2                              # linuxcnc's constants (include/nml_intf/emc.hh)
INTERP_IDLE, INTERP_READING, INTERP_PAUSED, INTERP_WAITING = 1, 2, 3, 4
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


# ------------------------------------------------------------------------------- the loader
class NoLinuxCNC:
    """On sys.meta_path: the real modules of LinuxCNC are not to be imported by this test."""
    names = ("linuxcnc", "gcode", "hal", "_hal", "rs274", "gremlin", "glnav", "hershey", "emc")
    asked = []                                             # the ones something tried to import

    @classmethod
    def find_spec(cls, name, path=None, target=None):
        if name.split(".")[0] in cls.names:
            cls.asked.append(name)
            raise ImportError("check_follow: the real %s is not to be imported" % name)
        return None


def stand_ins():
    """linuxcnc and the rs274 package, as far as kmotion_stock.py reaches into them while it is
    loaded and while it follows a run: the constants of the status, the vertex kinds of the
    preview's record, and the classes its parts are made from (nothing is drawn here)."""
    lc = types.ModuleType("linuxcnc")
    lc.MODE_MANUAL, lc.MODE_AUTO, lc.MODE_MDI = 1, 2, 3
    lc.INTERP_IDLE, lc.INTERP_READING, lc.INTERP_PAUSED, lc.INTERP_WAITING = 1, 2, 3, 4
    bake = types.ModuleType("rs274.glcanon_bake")
    bake.KIND_TRAVERSE, bake.KIND_FEED, bake.KIND_ARC, bake.LAST_DRAWN_KIND = 0, 1, 2, 2
    scene = types.ModuleType("rs274.glcanon_scene")

    class Part:
        @contextmanager
        def scope(self, ctx):
            yield

        def draw(self, ctx):
            raise NotImplementedError

        def invalidate(self):
            pass

    class ToolPart(Part):
        @staticmethod
        def _apply_rotary(ctx, rx, ry, rz):
            pass

        def _draw_at_tool(self, ctx, pos, rx, ry, rz):
            pass

        def draw(self, ctx):
            pass

    scene.Part, scene.ToolPart = Part, ToolPart
    canon = types.ModuleType("rs274.glcanon")

    class GLCanon:
        def configure_program_geometry(self, geometry, ro, is_foam, want_axis_positions=False):
            self.wanted = want_axis_positions

    canon.GLCanon = GLCanon
    gl = types.ModuleType("rs274.glcanon_gl")
    package = types.ModuleType("rs274")
    package.__path__ = []
    package.glcanon, package.glcanon_bake, package.glcanon_gl, package.glcanon_scene = canon, bake, gl, scene
    sys.modules.update({"linuxcnc": lc, "rs274": package, "rs274.glcanon": canon, "rs274.glcanon_bake": bake,
                        "rs274.glcanon_gl": gl, "rs274.glcanon_scene": scene})
    try:
        import OpenGL.GL                                   # noqa: F401  PyOpenGL as it is; only its names are needed
    except Exception:
        sys.modules["OpenGL"] = types.ModuleType("OpenGL")
        sys.modules["OpenGL.GL"] = sys.modules["OpenGL"].GL = types.ModuleType("OpenGL.GL")
    sys.meta_path.insert(0, NoLinuxCNC)


def load_stock(path, name="kmotion_stock_checked", text=None):
    """The text of a kmotion_stock.py executed as a module of its own (stand_ins() first).  text:
    another text than the file's, loaded as if it stood there."""
    module = types.ModuleType(name)
    module.__file__ = path
    if text is None:
        with open(path) as f:
            text = f.read()
    exec(compile(text, path, "exec", dont_inherit=True), module.__dict__)
    return module


stand_ins()
KS = load_stock(os.path.join(HERE, "kmotion_stock.py"))


class LogList(logging.Handler):
    """What the Stock logs, kept for a check to read."""

    def __init__(self):
        logging.Handler.__init__(self)
        self.lines = []

    def emit(self, record):
        self.lines.append(record.getMessage())


LOG = LogList()
KS.log.addHandler(LOG)
KS.log.setLevel(logging.INFO)
KS.log.propagate = False


# ------------------------------------------------------------------------------- stand-ins
class Ini:
    """linuxcnc.ini over the text of an ini file: find() gives a key's first value, with whatever
    stands behind it on its line, as LinuxCNC's reader does."""

    def __init__(self, text):
        self.items = []
        section = None
        for raw in text.splitlines():
            line = raw.strip()
            if not line or line[0] in "#;":
                continue
            if line[0] == "[":
                section = line[1:line.index("]")]
            elif "=" in line:
                key, value = line.split("=", 1)
                self.items.append((section, key.strip(), value.strip()))

    def find(self, section, key):
        for s, k, v in self.items:
            if s == section and k == key:
                return v
        return None

    def findall(self, section, key):
        return [v for s, k, v in self.items if s == section and k == key]


class Geom:
    """A preview record as rs274.glcanon_bake.ProgramGeometry hands it to the Stock.  rec: (N, 9)
    X Y Z A B C U V W in inches and degrees; letters: the machine's ([TRAJ] COORDINATES);
    axes: False for a record whose parse was not asked to keep the axis positions."""

    def __init__(self, rec, kinds, lines, letters="XYZ", axes=True, tool_offsets=()):
        rec = np.asarray(rec, dtype=np.float64).reshape(-1, 9)
        self._xyz = np.ascontiguousarray(rec[:, :3], dtype=np.float32)
        self.axis_letters = letters
        cols = [km.NINE.index(c) for c in letters] if axes else []
        self.axis_positions = np.ascontiguousarray(rec[:, cols], dtype=np.float32)
        self.lines = np.asarray(lines, dtype=np.int32)
        self.kinds = np.asarray(kinds, dtype=np.uint8)
        self.tools = np.zeros(len(rec), dtype=np.int32)    # no tool change: the tool in the spindle
        self.tool_numbers = [None]
        self.tool_offsets = list(tool_offsets)
        self.is_empty = len(rec) == 0

    def positions(self, ro=0):
        return self._xyz

    def __len__(self):
        return len(self.lines)


class Tool:
    def __init__(self, number, diameter):
        self.id, self.diameter = number, diameter


class Workpiece:
    def __init__(self, lo, hi):
        self.machine_points = np.array([lo, hi], dtype=np.float64)


class Canon:
    """The preview's canon: the record, the tool table (machine units), the WORKPIECE comments."""

    def __init__(self, geom, tools=(), box=None):
        self.program_geometry = geom
        self.tools = list(tools)
        self.workpieces = [Workpiece(*box)] if box is not None else []


class Stat:
    """linuxcnc.stat as far as the Stock reads it.  Lengths in machine units, as the status has them."""

    def __init__(self, mm=True, **more):
        self.task_mode, self.interp_state = MODE_MANUAL, INTERP_IDLE
        self.motion_line = self.queue = self.read_line = 0
        self.paused = False
        self.actual_position = self.position = (0.0,) * 9
        self.tool_offset = self.g5x_offset = self.g92_offset = (0.0,) * 9
        self.rotation_xy = 0.0
        self.linear_units = 1.0 if mm else 1 / 25.4        # machine units per mm
        self.tool_in_spindle = 1
        self.file = ""
        self.__dict__.update(more)

    def at(self, line, position, running=True):
        """The machine at a line of a running program, at position (nine values, or fewer)."""
        position = tuple(float(v) for v in position) + (0.0,) * (9 - len(position))
        self.task_mode, self.interp_state = (MODE_AUTO, INTERP_READING) if running else (MODE_MANUAL, INTERP_IDLE)
        self.motion_line, self.queue = int(line), int(running)
        self.actual_position = self.position = position
        return self


class Recorder:
    """In place of the engine: keeps what program_poses() gives it."""

    def __init__(self):
        self.images, self.poses = [], None

    def add_tool_image(self, path, scale, offset, diameter):
        self.images.append((path, scale, offset, diameter))
        return len(self.images) - 1

    def add_poses(self, tips, tools, flags, directions=None):
        self.poses = (np.array(tips), np.array(tools), np.array(flags), None if directions is None else np.array(directions))


class NoImages:
    """ToolImages: no tool has an image."""

    @staticmethod
    def image(number):
        return ""


def pose_flags(kinds):
    """SIMPOSE flags of a record's vertices, as kmotion_stock.pose_flags() makes them."""
    kinds = np.asarray(kinds)
    f = np.where(kinds == 0, sim.SIMPOSE_MOVE | sim.SIMPOSE_RAPID, np.where(kinds <= 2, sim.SIMPOSE_MOVE, 0)).astype(np.int32)
    f[0] = 0
    return f


def stock_part(ini_text, pins=None):
    """A StockPart for the machine of an ini file, as install() makes it.  pins: HAL, as a
    dictionary {pin name: value} or as a function of a pin's name; None: the Stock's own way to
    HAL, LinuxCNC's hal module, which this test bars (NoLinuxCNC): no pin can be read."""
    return KS.StockPart(KS.Settings(Ini(ini_text), HERE), pins)


def probe(name):
    """The live probe's status snapshots of a running LinuxCNC (tests/data): each with its label,
    the kinematics type, the position X Y Z A B C, the joints, the tool offset X Y Z and the
    kinematics module's pins as HAL had them."""
    with open(os.path.join(DATA, name)) as f:
        return json.load(f)["snapshots"]


TRT_PINS = probe("live-trt.json")[0]["pins"]               # sim.xyzac-trt's: y-offset 20, z-offset 10, the rest zero, not conventional


# ------------------------------------------------------------------------------- 1: the logged run
TRT_INI = """
[KINS]
KINEMATICS = xyzac-trt-kins sparm=identityfirst
[DISPLAY]
GEOMETRY = XYZ-A
[TRAJ]
COORDINATES = XYZAC
LINEAR_UNITS = mm
"""


def logged_run():
    """The status of the live probe's run of xyzac_switchkins.ngc, 20 samples a second: t, the
    executing line, the kinematics type, the position X Y Z A B C (mm, degrees), the tool offset
    X Y Z, the interpreter's state, the queue and the line being read."""
    with open(os.path.join(DATA, "switchkins-run.tsv")) as f:
        head = f.readline().rstrip("\n").split("\t")
        rows = [line.rstrip("\n").split("\t") for line in f if line.strip()]
    col = {name: np.array([float(r[k]) for r in rows]) for k, name in enumerate(head) if name != "call_stack"}
    return {"t": col["t"], "line": col["motion_line"].astype(int), "type": col["kins_type"].astype(int),
            "pos": np.stack([col["pos_" + c] for c in "XYZABC"], axis=1), "tlo": np.stack([col["tlo_" + c] for c in "XYZ"], axis=1),
            "interp": col["interp_state"].astype(int), "queue": col["queue"].astype(int), "read": col["read_line"].astype(int)}


def logged_record():
    """The record AXIS had of that program: rec (N, 9), kinds, lines, the machine's letters."""
    z = np.load(os.path.join(DATA, "switchkins-record.npz"))
    return km.record_nine(z["axis_positions"], str(z["letters"])), z["kinds"].astype(int), z["lines"].astype(int), str(z["letters"])


def replay(part, run, phase, period=0.1, kins=False, canon=None, before=None, each=None):
    """The run through StockPart._follow as install()'s timer calls it, every period seconds from
    phase on.  kins: the status tells the kinematics type in force, as LinuxCNC master's does.
    canon: every call is a frame instead (StockPart.sync, which follows the run and takes the
    frame's sample of where the machine stands).  before(part, sample), each(part, sample): called
    in front of and behind every call, with the index of its sample.
    Returns per call: the sample's index, the poses done after it, and how far the tool then is
    from the last pose done, in the space the run is followed in (inches; nan before any) - or
    from the pose behind that one where it is the pose a change of the kinematics type adds: the
    machine stands there, on its new X Y Z, and that pose is done with the next move's first piece."""
    at = np.unique(np.clip(np.searchsorted(run["t"], np.arange(phase, run["t"][-1] + period, period)), 0, len(run["t"]) - 1))
    stat = Stat(mm=True)
    done, gap = [], []
    for i in at:
        stat.task_mode = MODE_AUTO
        stat.interp_state, stat.queue, stat.read_line = int(run["interp"][i]), int(run["queue"][i]), int(run["read"][i])
        stat.motion_line = int(run["line"][i])
        stat.actual_position = stat.position = tuple(run["pos"][i]) + (0.0, 0.0, 0.0)
        stat.tool_offset = tuple(run["tlo"][i]) + (0.0,) * 6
        if kins:
            stat.kins_type = int(run["type"][i])
        if before is not None:
            before(part, int(i))
        if canon is None:
            part._follow(stat)
        else:
            part.sync(types.SimpleNamespace(stat=stat, canon=canon, lp=None, show_live_plot=True))
        if each is not None:
            each(part, int(i))
        done.append(part._done)
        near = [part._done - 1] if part._done else []
        added = getattr(part._poses, "switch", None)
        if near and added is not None and part._done < len(added) and added[part._done]:
            near.append(part._done)
        path, tip = part._path(), part._tip(stat)
        gap.append(min(float(np.linalg.norm(km.follow_difference(path[k] - tip))) for k in near) if near else float("nan"))
    return at, np.array(done), np.array(gap)


def part1():
    print("1  the logged run of xyzac_switchkins.ngc through load_program and _follow, as a timer of 100 ms calls it")
    run = logged_run()
    rec, kinds, lines, letters = logged_record()
    first_line = int(lines[np.argmax(kinds <= 2)])                # the record's first move: line 17 of helix_ac.ngc
    first_move = float(run["t"][np.argmax(run["line"] == first_line)])
    for phase in (0.0, 0.05):                                     # the two clocks a log of 20 samples a second allows
        part = stock_part(TRT_INI, dict(TRT_PINS))
        part.load_program(Canon(Geom(rec, kinds, lines, letters)), Stat(mm=True))
        n = len(part._lines)
        at, done, gap = replay(part, run, phase)
        t, line, kins = run["t"][at], run["line"][at], run["type"][at]
        early = int(done[t < first_move].max())
        report("clock %.2f s: %d vertices are %d poses, followed in X Y Z A C; before the machine's first recorded move (line %d, at %.1f s; "
               "the status shows lines %s before it, which the record has later) %d poses are done"
               % (phase, len(rec), n, first_line, first_move, sorted(set(run["line"][(run["t"] < first_move) & (run["line"] > 0)].tolist())), early),
               part._follow_path is not None and part._follow_path.shape == (n, 5) and early == 0)
        report("clock %.2f s: at the end of the run every pose is done (%d of %d) and the run is over" % (phase, done[-1], n),
               done[-1] == n and not part._running)
        # where the preview's X Y Z are not the machine's: the program goes back to the identity
        # type after each helix, and the preview is not told (design 4.4; the record is repaired
        # there by the next stage).  The log shows it: the type is 0 while the line is still the
        # helix's, and the move after it (line 19, g0 x0 y0 z a0 c0) starts from that stale point
        stale = (line == 19) | ((line == first_line) & (kins == 0))
        seen = (t >= first_move) & (line > 0) & ~np.isnan(gap)
        worst = float(gap[seen & ~stale].max()) / MM
        report("clock %.2f s: in the %d calls where the preview's X Y Z are the machine's the tool is within %.2f mm of the last pose done "
               "(2 mm allowed; a call comes every 100 ms).  Left out: %d calls after a change back to the identity type, where the preview's "
               "X Y Z are stale until the move is over (up to %.1f mm there)"
               % (phase, int((seen & ~stale).sum()), worst, int((seen & stale).sum()), float(gap[seen & stale].max()) / MM), worst <= 2.0)
        part = stock_part(TRT_INI, dict(TRT_PINS))
        part.load_program(Canon(Geom(rec, kinds, lines, letters)), Stat(mm=True))
        part._guard = False
        at, done, gap = replay(part, run, phase)
        early = int(done[run["t"][at] < first_move].max())
        refuses("clock %.2f s: the same without the guard on line numbers: %d of %d poses are done before the machine's first recorded move"
                % (phase, early, n), not early == 0)
    guard_rest()
    guard_lag()


def guard_rest():
    """The guard's one exception (design 5.4): a tool that is off the path is followed by its line
    numbers as in release 0.1.2, until it is found on the path again.  A loop of three lines run
    three times, each round half a millimetre deeper; every move under the piece length, so a
    vertex is a pose and the counts below are the record's own."""
    loop = [(3, (0.8, 0.8)), (4, (1.6, 0.8)), (5, (0.8, 0.0))]
    moves = [(1, (0.0, 0.0, 1.0)), (2, (0.8, 0.0, 1.0))] + [(n, xy + (z,)) for z in (1.0, 0.5, 0.0) for n, xy in loop]
    moves += [(6, (0.8, -0.8, 0.0)), (7, (0.8, -0.8, 1.0))]
    points = np.array([p + (0.0,) for _, p in moves])
    rec, kinds, lines = record_mm(points, [0] + [1] * (len(moves) - 1), [n for n, _ in moves])

    def followed(calls, rest=None, reach=None):
        part = stock_part(ONE_TABLE_INI)
        part.load_program(Canon(Geom(rec, kinds, lines, "XYZA")), Stat(mm=True))
        if reach is not None:
            part._reach = reach
        stat, done = Stat(mm=True), []
        for line, position in calls:
            if rest is not None:
                part._off_path = rest
            part._follow(stat.at(line, position))
            done.append(part._done)
        return done, len(part._lines)
    # another work offset than at the load: the whole run 30 mm beside the record.  Each line is
    # reported in turn, half way along its move and at its end; the poses before it are done
    away = np.array([0.0, 30.0, 0.0, 0.0])
    calls = [(1, points[0] + away)]
    for i in range(1, len(moves)):
        calls += [(moves[i][0], (points[i - 1] + points[i]) / 2 + away), (moves[i][0], points[i] + away)]
    want = [0] + [i for i in range(1, len(moves)) for _ in (0, 1)]
    done, n = followed(calls)
    report("a loop of three lines run three times, the tool 30 mm beside the path throughout (another work offset than at the load): "
           "%d vertices are %d poses, and after each of %d calls the poses before the reported line are done, round by round (%d at the end)"
           % (len(moves), n, len(calls), done[-1]), n == len(moves) and done == want)
    stuck, _ = followed(calls, rest=False)
    refuses("the same with a guard that never rests: the cut stays at the loop (%d poses at the end)" % stuck[-1], not stuck == want)
    # the machine stood elsewhere at the start than at the load: the first move comes from above,
    # the tool on no piece (the cut advances on the line number, and the guard rests); it arrives,
    # goes round once, and stands at the end of the round when the status reports line 4, which
    # the record has again a round later: the tool is not there, the number is not believed
    calls = [(1, (0.8, 0, 6, 0)), (2, (0.8, 0, 3.5, 0)), (2, (0.8, 0, 1, 0)), (3, (0.8, 0.4, 1, 0)), (4, (1.2, 0.8, 1, 0)),
             (5, (0.8, 0, 1, 0)), (4, (0.8, 0, 1, 0)), (3, (0.8, 0.4, 0.75, 0))]
    want = [0, 1, 2, 3, 4, 5, 5, 6]
    done, _ = followed(calls)
    alone, _ = followed(calls, reach=False)
    report("the first move comes from elsewhere, then the tool is on the path: poses done after each call %s; a line number the record has "
           "again a round later, the tool not on it, is not believed once the tool has been found on the path - by the guard alone "
           "too, without the reach rule (%s)" % (done, alone), done == want and alone == want)
    # (the reach rule holds the cut there as well: the tool is found where it stands, in front of that line)
    resting, _ = followed(calls, rest=True, reach=False)
    refuses("the same with a guard that goes on resting, and no reach rule: %s, a round's line cut ahead of the tool" % resting,
            not resting == want)
    # a run's start puts the guard back.  A program that begins inside a subroutine file (after
    # line 10 its numbers go back to 1) is run once 30 mm beside its path, so the guard rests at
    # the end; the next run starts from elsewhere, and the status reports the subroutine's line 2
    # while the tool is still on its way: not believed
    sub = [(10, (0.0, 0.0, 1.0)), (1, (0.8, 0.0, 1.0)), (2, (0.8, 0.8, 1.0)), (3, (1.6, 0.8, 1.0)), (11, (1.6, 0.0, 1.0))]
    sub_points = np.array([p + (0.0,) for _, p in sub])
    sub_rec, sub_kinds, sub_lines = record_mm(sub_points, [0] + [1] * (len(sub) - 1), [n for n, _ in sub])

    def two_runs(rest=None):
        part = stock_part(ONE_TABLE_INI)
        part.load_program(Canon(Geom(sub_rec, sub_kinds, sub_lines, "XYZA")), Stat(mm=True))
        stat = Stat(mm=True)
        for (line, _), point in zip(sub, sub_points):
            part._follow(stat.at(line, point + away))
        first, rested = part._done, part._off_path
        part._follow(stat.at(11, sub_points[-1] + away, running=False))        # the run is over
        done = []
        for line, position in ((10, (5.0, 5.0, 5.0, 0.0)), (2, (4.0, 4.0, 4.0, 0.0))):
            if rest is not None and done:
                part._off_path = rest
            part._follow(stat.at(line, position))
            done.append(part._done)
        return first, rested, done
    first, rested, done = two_runs()
    report("a program that begins in a subroutine file, run 30 mm beside its path (%d of 5 poses by their line numbers, the guard at rest: "
           "%s), then started again from elsewhere: the guard is on again, and the subroutine's line 2 with the tool not on it is not "
           "believed (poses done %s)" % (first, rested, done), first == 4 and rested and done == [0, 0])
    _, _, kept = two_runs(rest=True)
    refuses("the same with the guard still at rest in the second run: %s" % kept, not kept == [0, 0])


def subroutine_program(calls=3, moves=40, step=0.1):
    """A record in inches (rec, kinds, lines): lines 10 and 11 of a main program, then `calls`
    calls of a subroutine in another file - its lines 1 to `moves`, a zigzag of short feeds, each
    call 0.05 inch deeper - then lines 12 and 13 of the main program."""
    p = [(0, 0, 1, 0, 10), (0, 0, -0.1, 1, 11)]
    for c in range(calls):
        p += [(step * k, 0.3 * (k % 2), -0.1 - 0.05 * c, 1, k + 1) for k in range(moves)]
    p += [(step * (moves - 1), 2.0, -0.1, 1, 12), (step * (moves - 1), 2.0, 1.0, 0, 13)]
    p = np.array(p, dtype=np.float64)
    rec = np.zeros((len(p), 9))
    rec[:, :3] = p[:, :3]
    return rec, p[:, 3].astype(int), p[:, 4].astype(int)


def guard_lag():
    """The status's line trails the tool (a third of a second and more with a planner in front of
    the machine).  In a loop, or a subroutine called again, the line it reports may be one the
    tool has left behind while the record has that number again further on: the cut must not go
    there before the tool does.  The tool goes along the record's own poses at 1.9 inch a second
    and is seen every 100 ms; the status's line is the one it was on `lag` seconds before."""
    inch_ini = "[KINS]\nKINEMATICS = trivkins coordinates=xyza\n[TRAJ]\nCOORDINATES = X Y Z A\nLINEAR_UNITS = inch\n"

    def followed(program, lag, guard=True, bound=None, reach=None):
        """(poses, the most poses done ahead of the tool, the most poses the cut was behind where
        the tool had been lag + 0.2 s before, poses done at the end).  reach: the reach rule, where
        it is not to be as the part has it (on with the guard)."""
        rec, kinds, lines = program
        part = stock_part(inch_ini)
        part.load_program(Canon(Geom(rec, kinds, lines, "XYZA")), Stat(mm=False))
        part._guard = guard
        part._reach = (guard or KS.REACH_ON_EVERY_MACHINE) if reach is None else reach
        stat = Stat(mm=False)
        calls = run_along(part._tips, part._lines, speed=1.9, lag=lag, wander=lambda i: 0.0)
        back = int(np.ceil((lag if bound is None else bound) / 0.1)) + 2
        ahead = late = 0
        for i, (line, point, pose) in enumerate(calls):
            part._follow(stat.at(line, tuple(point) + (0.0,)))
            ahead = max(ahead, part._done - 1 - pose)
            late = max(late, calls[max(i - back, 0)][2] - (part._done - 1))
        return len(part._lines), ahead, late, part._done
    for name, program in (("a loop of three lines run three times", three_axis_program(1.0)),
                          ("a subroutine file of 40 short moves called three times", subroutine_program())):
        for lag in (0.2, 0.35, 0.8):
            n, ahead, late, done = followed(program, lag)
            report("%s, the status %.2f s behind the tool: of %d poses none is done before the tool is there (%d ahead at most), the cut is "
                   "never behind where the tool was %.2f s before (%d poses at most), and all are done at the end (%d)"
                   % (name, lag, n, ahead, lag + 0.2, late, done), ahead == 0 and late <= 0 and done == n)
        n, ahead, late, done = followed(program, 0.35, reach=False)
        report("... and by the guard alone, without the reach rule, the status 0.35 s behind: %d ahead at most, %d poses behind at most, "
               "%d done at the end" % (ahead, late, done), ahead == 0 and late <= 0 and done == n)
        _, ahead, _, _ = followed(program, 0.35, guard=False)
        refuses("the same without the guard on line numbers (and so without the reach rule), the status 0.35 s behind: %d poses are "
                "done ahead of the tool" % ahead, not ahead == 0)
        _, _, late, _ = followed(program, 0.8, bound=0.2)
        refuses("the same, the status 0.80 s behind and the cut held to where the tool was 0.40 s before: %d poses behind that" % late,
                not late <= 0)


# ------------------------------------------------------------------------------- 2, 3: turning moves
ONE_TABLE_INI = """
[KINS]
KINEMATICS = trivkins coordinates=xyza
[TRAJ]
COORDINATES = X Y Z A
LINEAR_UNITS = mm
"""


def record_mm(points, kinds, lines):
    """The preview's record of moves given as X Y Z A in mm and degrees (the renderer's stand-in)."""
    pts = np.zeros((len(points), 9))
    pts[:, :4] = np.asarray(points, dtype=np.float64)
    pts[:, :3] *= MM
    rec, kinds, lines, _ = cp.renderer(pts, np.asarray(kinds), np.asarray(lines))
    return rec, kinds, lines


def follow_turn(part, calls):
    """A run through _follow: calls = (line, X Y Z A in mm and degrees as the STATUS reports them,
    the angle the axis has really turned to).  Returns, per call on the turning line, how far the
    angle of the last pose done is ahead of that angle, in degrees."""
    stat = Stat(mm=True)
    ahead = []
    for line, position, angle in calls:
        part._follow(stat.at(line, position))
        if angle is not None:
            ahead.append(float(part._poses.status[max(part._done - 1, 0), 3]) - angle)
    return np.array(ahead)


def part2():
    print("2  a move that only turns is followed with the angle")
    rec, kinds, lines = record_mm([[0, 0, 50, 0], [10, 0, 5, 0], [10, 0, 5, 90], [20, 0, 5, 90]], [0, 0, 0, 1], [1, 1, 2, 3])
    calls = [(1, (0, 0, 50, 0), None), (1, (5, 0, 27.5, 0), None), (1, (10, 0, 5, 0), None)]
    calls += [(2, (10, 0, 5, a), a) for a in np.arange(0.0, 90.01, 2.5)]              # 25 degrees a second
    calls += [(3, (12, 0, 5, 90), None)]

    def turned(part):
        part.load_program(Canon(Geom(rec, kinds, lines, "XYZA")), Stat(mm=True))
        return part
    part = turned(stock_part(ONE_TABLE_INI))
    ahead = follow_turn(part, calls)
    on_line = int((part._lines == 2).sum())
    report("G0 A90 at one place: %d vertices, %d poses; in each of %d calls the last pose done is the end of the piece the tool is on, "
           "%.2f to %.2f degrees ahead of the angle the status reports (a piece is 2 degrees at most)"
           % (int((lines == 2).sum()), on_line, len(ahead), ahead.min(), ahead.max()),
           len(ahead) == 37 and ahead.min() >= -1e-6 and ahead.max() <= 2.0 + 1e-6)
    blind = turned(stock_part(ONE_TABLE_INI))
    blind._follow_path, blind._follow_letters = None, ""                               # X Y Z alone, as release 0.1.2 follows
    behind = follow_turn(blind, calls)
    refuses("the same followed in X Y Z alone: the cut waits at the first piece (up to %.1f degrees behind the tool)" % -behind.min(),
            not (behind.min() >= -1e-6 and behind.max() <= 2.0 + 1e-6))


def part3():
    print("3  a wrapped axis: the status counts modulo 360, the record counts on")
    # four turns along 40 mm, the walk-through's G1 X40 A1440 at Z18; then four turns at one place
    rec, kinds, lines = record_mm([[0, 0, 40, 0], [0, 0, 18, 0], [40, 0, 18, 1440], [40, 0, 18, 2880], [40, 0, 40, 2880]],
                                  [0, 0, 1, 1, 0], [1, 2, 3, 4, 5])
    helix = [(3, (40.0 * a / 1440.0, 0, 18, a % 360.0), a) for a in np.arange(0.0, 1440.01, 7.3)]
    spin = [(4, (40.0, 0, 18, a % 360.0), a) for a in np.arange(1440.0, 2880.01, 7.3)]
    calls = [(2, (0, 0, 30, 0), None), (2, (0, 0, 18, 0), None)] + helix + spin + [(5, (40, 0, 40, 0), None)]
    # the last pose done is the end of the piece the tool is on: between nothing and a piece (2
    # degrees) ahead of the tool, less the hair by which an earlier piece is taken for the same place
    hair = KS.FOLLOW_TIE / km.FOLLOW_WEIGHT + 1e-6

    def at_the_tool(ahead):
        return ahead.min() >= -hair and ahead.max() <= 2.0 + 1e-6

    def wound(part):
        part.load_program(Canon(Geom(rec, kinds, lines, "XYZA")), Stat(mm=True))
        return part
    part = wound(stock_part(ONE_TABLE_INI))
    ahead = follow_turn(part, calls)
    h, s = ahead[:len(helix)], ahead[len(helix):]
    report("G1 X40 A1440, the status's A between 0 and 360: in each of %d calls the last pose done is %.2f to %.2f degrees ahead of the "
           "angle the axis has turned to" % (len(h), h.min(), h.max()), at_the_tool(h))
    report("G1 A2880 at one place, four turns more: the same in %d calls (%.2f to %.2f degrees): a turn later the axis stands where it "
           "stood, and the cut does not take that for the place" % (len(s), s.min(), s.max()), at_the_tool(s))
    report("at the end every pose is done (%d of %d)" % (part._done, len(part._lines)), part._done == len(part._lines))
    whole = km.follow_difference
    km.follow_difference = lambda d, weight=km.FOLLOW_WEIGHT, rotary=None: d           # no reduction by whole turns
    try:
        lost = follow_turn(wound(stock_part(ONE_TABLE_INI)), calls)
    finally:
        km.follow_difference = whole
    refuses("the same without the reduction by whole turns: the tool is not found after the first turn (the cut up to %.0f degrees behind)"
            % -lost.min(), not at_the_tool(lost))
    def without_reach(part):
        part._reach = False
        return part
    alone = follow_turn(without_reach(wound(stock_part(ONE_TABLE_INI))), calls)
    report("... and without the reach rule, by the first of equally near pieces alone: the same (%.2f to %.2f degrees)"
           % (alone.min(), alone.max()), at_the_tool(alone))
    tie = KS.FOLLOW_TIE
    KS.FOLLOW_TIE = 0.0                                                                # the nearest piece, whichever turn it is of
    try:
        any_turn = follow_turn(without_reach(wound(stock_part(ONE_TABLE_INI))), calls)
    finally:
        KS.FOLLOW_TIE = tie
    refuses("the same with the nearest piece taken whichever turn it is of (the reach rule, which holds the cut to the turn the "
            "axis can be in, left out): the cut runs up to %.0f degrees ahead of the axis" % any_turn.max(), not at_the_tool(any_turn))


# ------------------------------------------------------------------------------- 1, 4, 5: the kinematics type
TRT_FILES = os.path.join(HERE, "tests", "kinscan", "trt")  # sim.xyzac-trt's own files, byte copies: the lines of its ini file that the
TRT_FILE = os.path.join(TRT_FILES, "xyzac-trt.ini")         # walk of a program's text reads, its demo program, and that program's
DEMO = os.path.join(TRT_FILES, "demos", "xyzac_switchkins.ngc")    # subroutine and remap files (tests/kinscan/SOURCES.txt)
MADE = os.path.join(HERE, "tests", "kinscan", "made")
#: the design's messages 4, 5 and 6 (design-model.md, 3.3), word for word
SAID_NOT_TOLD = ("lines %s are not cut yet: the program changes the kinematics type where its text does not show it (%s). They are cut "
                 "when the program runs")
SAID_NOT_FOLLOWED = ("lines %s are not cut: after the change of kinematics at line %d the preview's X Y Z are not the machine's, and the "
                     "program goes on from them (%s)")
SAID_BY_RUN = ("the machine changed its kinematics type at line %d where the program's text did not show it: the cut from there on "
               "follows the machine")
#: what is said of a program whose text was not read for its changes of the type and may have some (the fix of the
#: code review's first finding; its words are not the design's)
SAID_NOT_READ = ("this program's text was not read for changes of the kinematics type (%s): all of it is cut under the type the "
                 "machine is on now, %d. Where the program changes the type, the cut is right only when it runs")
CLOCKS = ((0.1, (0.0, 0.05)), (0.2, (0.0, 0.05, 0.1, 0.15)), (0.5, tuple(0.05 * k for k in range(10))))   # every clock of a timer of
#                                                                 100, 200 and 500 ms that a log of 20 samples a second can tell apart


def typed_part(ini_file=TRT_FILE, pins=None):
    """A StockPart for sim.xyzac-trt, its module's pins as the live probe found them, that knows
    where its ini file is (the third value of Settings; a GUI gets it from INI_FILE_NAME)."""
    return KS.StockPart(KS.Settings(Ini(TRT_INI), HERE, ini_file), dict(TRT_PINS) if pins is None else pins)


def ini_without_remaps(folder):
    """sim.xyzac-trt's ini lines without the REMAP lines, as a file in folder: M428 and M429 are
    then codes of which the walk knows nothing (as it knows nothing of a remap with a Python
    body), and it finds no change of type in the demo program."""
    with open(TRT_FILE) as f:
        kept = [line for line in f.read().splitlines() if not line.strip().upper().startswith("REMAP")]
    path = os.path.join(folder, "no-remaps.ini")
    with open(path, "w") as f:
        f.write("\n".join(kept).replace("./remap_subs", os.path.join(TRT_FILES, "remap_subs")) + "\n")
    return path


def said(part, words="kinematics"):
    """What the part has for the GUI's messages that speaks of the kinematics."""
    return [m for m in part._notices if words in m]


def logged_moves(run):
    """[(line, kinematics type)] of the logged run: every stretch of samples with one executing
    line in which the joints move, and the type most of its moving samples have."""
    moving = np.r_[False, np.any(np.abs(np.diff(run["pos"], axis=0)) > 1e-9, axis=1)]
    out, i, n = [], 0, len(run["t"])
    while i < n:
        if run["line"][i] <= 0 or not moving[i]:
            i += 1
            continue
        j = i
        while j + 1 < n and run["line"][j + 1] == run["line"][i]:
            j += 1
        out.append((int(run["line"][i]), int(np.bincount(run["type"][i:j + 1][moving[i:j + 1]]).argmax())))
        i = j + 1
    return out


def move_ends(lines, kinds):
    """The last vertex of every move of the demo's record: of every run of drawn vertices with one line."""
    drawn = np.nonzero(np.asarray(kinds) <= 2)[0]
    last = np.r_[np.asarray(lines)[drawn][1:] != np.asarray(lines)[drawn][:-1], True]
    return drawn[last]


def moves_off(part, ends, want, kinds):
    """How many of the record's moves (ends: their last vertices) have a vertex that the part has
    mapped under another kinematics type than want gives the move."""
    drawn = np.nonzero(np.asarray(kinds) <= 2)[0]
    drawn = drawn[drawn <= ends[-1]]
    told = np.array([part._told_type(int(v)) for v in drawn])
    move = np.searchsorted(ends, drawn)
    return len(set(move[told != np.asarray(want)[move]].tolist()))


def cut_types(ends):
    """For replay(each=): under which kinematics type every piece of a move is mapped at the call
    that cuts it.  Returns the function, and the list it fills: a set of types for each move."""
    under, state = [set() for _ in ends], {"done": 0}

    def each(part, i):
        for p in range(state["done"], part._done):
            if part._flags[p] & sim.SIMPOSE_MOVE:
                v = int(part._poses.vertex[p])
                under[int(np.searchsorted(ends, v))].add(part._told_type(v))
        state["done"] = part._done
    return each, under


def made_record(text):
    """The record LinuxCNC's preview makes of a made-up program of plain G1 lines (mm), the machine
    at its origin at the load: check_poses.py's stand-in of the preview (which reads the moves and
    nothing else: an o-word line, a G12.1 with a parameter and M2 draw nothing), lengths in inches
    as the preview has them.  Returns rec (N, 9), kinds, lines."""
    rec, kinds, lines = cp.preview(cp.items_of(text), np.zeros(9))[:3]
    rec = rec.copy()
    rec[:, :3] *= MM
    return rec, kinds, lines


def trt_tip(x, y, z, a, c, tool=0.0):
    """LinuxCNC's forward kinematics of xyzac-trt-kins (src/emc/kinematics/trtfuncs.c, xyzac_forward)
    with sim.xyzac-trt's pins - y-offset 20, z-offset 10, the rest zero, the directions not
    conventional - and a tool of no length: the tool tip on the work (mm) of a machine whose
    joints stand at x y z (mm), a c (degrees).  It is what the DRO shows under the tip type.
    tool: a tool's length (the source: dz = z-offset + the tool offset's z); the position the status
    has is then what is returned, and the tip on the work that less the length in Z."""
    dy, dz, a, c = 20.0, 10.0 + tool, np.radians(a), np.radians(c)
    return (float(np.cos(c) * x + np.sin(c) * np.cos(a) * (y - dy) + np.sin(c) * np.sin(a) * (z - dz) + np.sin(c) * dy),
            float(-np.sin(c) * x + np.cos(c) * np.cos(a) * (y - dy) + np.cos(c) * np.sin(a) * (z - dz) + np.cos(c) * dy),
            float(-np.sin(a) * (y - dy) + np.cos(a) * (z - dz) + dz))


def part1_types():
    print("1  the same run with the program's text walked for its changes of the kinematics type (design-model.md, 4.2 to 4.4)")
    run = logged_run()
    rec, kinds, lines, letters = logged_record()
    first_line = int(lines[np.argmax(kinds <= 2)])
    first_move = float(run["t"][np.argmax(run["line"] == first_line)])
    ends = move_ends(lines, kinds)
    by_log = logged_moves(run)[-len(ends):]
    want = [t for _, t in by_log]
    canon = Canon(Geom(rec, kinds, lines, letters))

    def off(part):
        return moves_off(part, ends, want, kinds)
    part = typed_part()
    t0 = time.time()
    part.load_program(canon, Stat(mm=True, kins_type=0, file=DEMO))
    took = time.time() - t0
    added = np.nonzero(part._poses.switch)[0]
    report("the log: %d moves with a line of their own, the last %d of them the record's moves, line for line; the machine made them on "
           "type 1 where the line is 16 or 17 (the M428 of helix_ac.ngc in front, the M429 behind) and on type 0 elsewhere"
           % (len(logged_moves(run)), len(ends)),
           [n for n, _ in by_log] == [int(lines[v]) for v in ends] and all((t == 1) == (n in (16, 17)) for n, t in by_log) and len(ends) == 25)
    report("the load, with the walk of the three files and its laying on the record (%.0f ms): every move is mapped under the type the "
           "log shows for it; %d vertices are %d poses, %d of them the pose a change of type adds - the program changes its type 16 "
           "times, and in each of its 4 quadrants 2 of the changes have a move on both sides; nothing is said of the kinematics"
           % (took * 1000, len(rec), len(part._lines), len(added)),
           off(part) == 0 and len(added) == 8 and not said(part) and part._typed.timeline is not None and took < 5.0)
    with tempfile.TemporaryDirectory() as tmp:
        blind = typed_part(ini_without_remaps(tmp))
        blind.load_program(canon, Stat(mm=True, kins_type=0, file=DEMO))
        wrong = off(blind)
    refuses("the same load with the ini file's REMAP lines taken out held for one that has every move's type (%d of the 25 moves are on "
            "another type than the log's)" % wrong, not wrong == 0)
    # the DRO's jump at a change, and the executed path there
    tips = np.asarray(part._tips, np.float64) / MM
    jump = np.linalg.norm(tips[added] - tips[added - 1], axis=1)
    back = np.nonzero((np.diff(run["type"]) == -1) & (np.abs(run["pos"][1:, 3]) > 1.0))[0] + 1       # back to type 0 with A at 20: after a helix
    logged = np.linalg.norm(run["pos"][back, :3] - run["pos"][back - 1, :3], axis=1)
    feed, rapid = (1.0, 0.0, 0.0, 1.0), (0.0, 1.0, 0.0, 1.0)
    path = KS.done_path_vertices(part._tips, part._flags, feed, rapid)
    drawn = np.linalg.norm(path[1::2, :3] - path[0::2, :3], axis=1)[added - 1] / MM
    report("the DRO's X Y Z jump where the machine goes back to type 0 behind a helix, at A20 C45: %s mm in the log (two samples 50 ms "
           "apart, the second at times the first of the next move: 0.2 mm allowed), %s mm between the pose a change adds and the pose "
           "before it; the executed path has no line there (%.3f mm at most over the %d poses)"
           % (np.round(logged, 2).tolist(), np.round(jump[1::2], 2).tolist(), drawn.max(), len(added)),
           len(logged) == 4 and np.allclose(jump[1::2], logged, atol=0.2) and drawn.max() < 1e-9 and jump[1::2].min() > 15.0)
    moved = np.array(part._flags)
    moved[added] = sim.SIMPOSE_MOVE
    path = KS.done_path_vertices(part._tips, moved, feed, rapid)
    refuses("the executed path with such a pose taken for a move held for one without the jump (a line of %.1f mm)"
            % (np.linalg.norm(path[1::2, :3] - path[0::2, :3], axis=1)[added - 1].max() / MM),
            not np.linalg.norm(path[1::2, :3] - path[0::2, :3], axis=1)[added - 1].max() / MM < 1e-9)
    # the run, at every clock
    given, refeed = [], KS.StockPart.refeed
    for period, phases in CLOCKS:
        early, left, worst, exchanges, kept, told, late, cut = [], [], [], [], [], [], [], []
        for phase in phases:
            part = typed_part()
            part.refeed = lambda why="": given.append(why) or refeed(part, why)
            part.load_program(canon, Stat(mm=True, kins_type=0, file=DEMO))
            loaded, version = np.array(part._poses.tips), part._path_version
            each, under = cut_types(ends)
            at, done, gap = replay(part, run, phase, period, kins=True, each=each)
            cut.append(int(sum(types != {t} for types, t in zip(under, want))))
            t = run["t"][at]
            seen_at = (t >= first_move) & (run["line"][at] > 0) & ~np.isnan(gap)
            early.append(int(done[t < first_move].max()))
            left.append(len(part._lines) - int(done[-1]) + int(part._running))
            worst.append(float(gap[seen_at].max()) / MM)
            late.append(int(np.sum(gap[seen_at] / MM > 2.0)))
            exchanges.append(part._path_version - version)
            kept.append(len(part._typed.learned) + int(not np.array_equal(part._poses.tips, loaded)))
            told.append(len(said(part)))
        report("a timer of %d ms, its %d clocks: no pose is done before the machine's first recorded move (%s); at the end every pose is "
               "done and the run over (%s left); through the %d changes of type the log shows, in every call of a moving line the tool "
               "is within %.2f mm of the last pose done, or of the pose a change adds behind it (2 mm allowed, with no call left out; "
               "calls beyond: %s)" % (period * 1000, len(phases), early, left, int(np.count_nonzero(np.diff(run["type"]))), max(worst), late),
               not any(early) and not any(left) and not any(late))
        report("... every piece of every move is cut under the type the log shows for the move (moves with a piece under another: "
               "%s); nothing is said of the kinematics (%s), nothing is given again (%d), and the poses at the end are the load's "
               "to the bit, nothing learned (%s): where the timer sees the instant between the M428 at a subroutine's end and the "
               "M429 behind it, a type no move is made on, the poses behind the cut are mapped for it and mapped back at the next "
               "call (exchanges: %s)" % (cut, told, len(given), kept, exchanges),
               not any(cut) and not any(told) and not given and not any(kept) and set(exchanges) <= {0, 2})
    part = typed_part()
    part.load_program(canon, Stat(mm=True, kins_type=0, file=DEMO))
    part._guard = False
    at, done, _ = replay(part, run, 0.0, kins=True)
    refuses("the same without the guard on line numbers: %d poses are done before the machine's first recorded move"
            % int(done[run["t"][at] < first_move].max()), not int(done[run["t"][at] < first_move].max()) == 0)
    stale = typed_part(None)
    stale.load_program(canon, Stat(mm=True, kins_type=0, file=""))
    at, done, gap = replay(stale, run, 0.0)
    seen_at = (run["t"][at] >= first_move) & (run["line"][at] > 0) & ~np.isnan(gap)
    refuses("the run on the record as the preview left it (no text read, a status without the type) held for one that keeps the tool at "
            "the frontier (up to %.1f mm away)" % (float(gap[seen_at].max()) / MM), not float(gap[seen_at].max()) / MM <= 2.0)
    # the picture of every frame
    part = typed_part()
    part.load_program(canon, Stat(mm=True, kins_type=0, file=DEMO))
    still = []
    at, _, _ = replay(part, run, 0.0, kins=True, canon=canon, each=lambda p, i: still.append(p.stock_matrix() is None))
    tip = run["type"][at] == 1
    report("the run as %d frames: the Stock stands still in the %d frames in which the log's type is 1, X Y Z the tool tip on the work, "
           "and is turned with the table in the %d of type 0" % (len(at), int(tip.sum()), int((~tip).sum())),
           np.array_equal(np.array(still), tip) and tip.any() and not tip.all())
    part = typed_part()
    part.load_program(canon, Stat(mm=True, kins_type=0, file=DEMO))
    still = []
    replay(part, run, 0.0, canon=canon, each=lambda p, i: still.append(p.stock_matrix() is None))
    refuses("the same frames from a status that does not tell the type (nor do HAL's pins): the Stock is turned with the table in "
            "all but %d of them, as under the type of the load" % int(np.sum(still)), not np.array_equal(np.array(still), tip))


def program_in(folder, name, text):
    """A made-up program written into folder; its path."""
    path = os.path.join(folder, name)
    with open(path, "wb" if isinstance(text, bytes) else "w") as f:
        f.write(text)
    return path


def loaded(path, kins=0, ini_file=TRT_FILE, record=None, part=None):
    """A program loaded on sim.xyzac-trt with the machine on kinematics type kins: the part; what it
    has to say of the kinematics; the lines the load wrote into the log; the seconds it took;
    what it raised (None: nothing).  record: (rec, kinds, lines) of a preview; None: made of the
    program's own text by the stand-in (made_record)."""
    if record is None:
        with open(path, errors="replace") as f:
            record = made_record(f.read())
    part = typed_part(ini_file) if part is None else part
    before, t0, raised = len(LOG.lines), time.time(), None
    try:
        part.load_program(Canon(Geom(record[0], record[1], record[2], "XYZAC")), Stat(mm=True, kins_type=kins, file=path))
    except Exception as e:                                     # nothing of a load may reach the GUI
        raised = e
    return part, said(part), LOG.lines[before:], time.time() - t0, raised


def part4():
    print("4  what a program's text does not tell of the kinematics type: put right by a run (design-model.md, 4.5), said at the load (3.3)")
    run = logged_run()
    rec, kinds, lines, letters = logged_record()
    ends = move_ends(lines, kinds)
    by_log = logged_moves(run)[-len(ends):]
    want = [t for _, t in by_log]
    first_tip = next(n for n, t in by_log if t == 1)           # the first move the machine made on another type than that of the load
    first_move = float(run["t"][np.argmax(run["line"] == int(lines[np.argmax(kinds <= 2)]))])
    canon = Canon(Geom(rec, kinds, lines, letters))
    at_start = Stat(mm=True, kins_type=0, file=DEMO)

    def off(part):
        return moves_off(part, ends, want, kinds)
    with tempfile.TemporaryDirectory() as tmp:
        # (a) the run from a timeline without any change
        bare = ini_without_remaps(tmp)
        # ... (the first one's text is walked and has no change: message 6 tells of the machine's; the other's text is
        # not read, which is said at the load, and message 6 is not: a walk might have found these changes)
        for name, ini_file, file, says in (
                ("the ini file's REMAP lines taken out, so that the walk finds no change of type", bare, DEMO, [SAID_BY_RUN % first_tip]),
                ("the program's file not there, so that no text is walked", TRT_FILE, os.path.join(tmp, "gone.ngc"),
                 [SAID_NOT_READ % ("its file cannot be read", 0)])):
            for period, phases in CLOCKS:
                at_load, after, cut, told, early, left, exchanges = [], [], [], [], [], [], []
                for phase in phases:
                    part = typed_part(ini_file)
                    part.load_program(canon, Stat(mm=True, kins_type=0, file=file))
                    at_load.append(off(part))
                    version = part._path_version
                    each, under = cut_types(ends)
                    at, done, _ = replay(part, run, phase, period, kins=True, each=each)
                    after.append(off(part))
                    cut.append(int(sum(types != {t} for types, t in zip(under, want))))
                    told.append(said(part))
                    early.append(int(done[run["t"][at] < first_move].max()))
                    left.append(len(part._lines) - int(done[-1]) + int(part._running))
                    exchanges.append(part._path_version - version)
                report("%s; a timer of %d ms, its %d clocks: at the load %s of the 25 moves are on another type than the log shows for "
                       "them.  The run exchanges the poses behind the cut %s times (8 changes of the program have a move on both sides; "
                       "an instant between two changes that the timer sees costs two more); every piece of every move is cut under "
                       "the move's type by the log (moves with a piece under another: %s), and at the end every move is mapped under "
                       "it (%s); no pose is done before the first recorded move (%s), all are done at the end (%s left)"
                       % (name, period * 1000, len(phases), sorted(set(at_load)), exchanges, cut, after, early, left),
                       sorted(set(at_load)) == [sum(want)] and set(exchanges) <= {8, 10, 12} and not any(cut) and not any(after)
                       and not any(early) and not any(left))
                report("... said in each run, once: %r" % (told[0][:1],), all(m == says for m in told))
        part = typed_part(bare)
        part.load_program(canon, at_start)
        replay(part, run, 0.0)
        refuses("the same run with a status that does not tell the type (nor do HAL's pins) held for one that ends with every move "
                "on its type (%d on another)" % off(part), not off(part) == 0)
        part = typed_part(bare)
        part.load_program(canon, at_start)
        replay(part, run, 0.0, kins=True, each=lambda p, i: p._told.clear())
        refuses("a Stock that forgets at every call what it has said held for one that says message 6 once (said %d times)"
                % len(said(part)), not said(part) == [SAID_BY_RUN % first_tip])

        # a subroutine file the walk does not find: of its lines neither the type is known nor
        # what they word.  This part does not know the ini file's path, so the demo's subroutine,
        # in a folder only the ini file names, is not found, and every move of the record is that
        # file's.  The run gives the lines their types; they are cut as plain moves
        not_found = SAID_NOT_TOLD % ("17 to 25, 13 to 32, 13 to 39, 13 to 44", "a subroutine file that was not found")

        def without_file(period, phase, part=None):
            """The demo loaded and run on a part that does not find the subroutine's file (part:
            loaded again on that one).  Returns (poses cut at the load, moves with a piece cut
            under another type than the log's, moves on another type at the end, poses left out
            of the cut at the end - from the record's first move on: a record in front of it, where
            the tool only stands, is left out by the rule for a program's start -, poses done
            before the first recorded move, poses not done,
            calls of a moving line with the tool more than 2 mm from the frontier of the cut);
            what the part has said; the part."""
            if part is None:
                part = typed_part(None)
            else:
                part._ended_at -= 3.0                          # the user's reload
            part.load_program(Canon(Geom(rec, kinds, lines, letters)), at_start)
            lit = int(np.sum(part._poses.flags[1:] != sim.SIMPOSE_OFF))
            each, under = cut_types(ends)
            at, done, gap = replay(part, run, phase, period, kins=True, each=each)
            when = run["t"][at]
            seen_at = (when >= first_move) & (run["line"][at] > 0) & ~np.isnan(gap)
            moves = part._poses.vertex >= np.nonzero(np.asarray(kinds) <= 2)[0][0]     # by the record: from its first move on
            return ((lit, int(sum(types != {t} for types, t in zip(under, want))), off(part),
                     int(np.sum(part._poses.flags[moves] == sim.SIMPOSE_OFF)), int(done[when < first_move].max()),
                     len(part._lines) - int(done[-1]) + int(part._running), int(np.sum(gap[seen_at] / MM > 2.0))), said(part), part)
        for period, phases in CLOCKS:
            results = [without_file(period, phase) for phase in phases]
            report("the demo with its subroutine's file not found (a part that does not know the ini file's path); a timer of %d "
                   "ms, its %d clocks: at the load message 4, and none of the moves is cut.  In the run the lines take the type "
                   "the machine is on as the cut comes to them: every piece of every move is cut under the move's type by the "
                   "log, at the end every move is mapped under it and no pose from the first move on is left out of the cut, none is done before the "
                   "first recorded move, all are done, and the tool is within 2 mm of the frontier in every call of a moving "
                   "line (poses cut at the load, moves with a piece under another type, moves on another, poses left out, done "
                   "early, not done, calls beyond 2 mm: %s); nothing but message 4 is said"
                   % (period * 1000, len(phases), sorted(set(counts for counts, _, _ in results))),
                   all(counts == (0, 0, 0, 0, 0, 0, 0) and told == [not_found] for counts, told, _ in results))
        counts, told, part = without_file(0.2, 0.0, results[0][2])
        report("the same program loaded again: all of it is cut at once under what the run showed (%d of the %d poses behind "
               "the first), the next run ends as the first did (%s), and message 4 is not said again (%d)"
               % (counts[0], len(part._lines) - 1, counts[1:], len(told)),
               counts == (len(part._lines) - 1, 0, 0, 0, 0, 0, 0) and told == [not_found])
        plan = KS.km.Plan

        def as_laid(machine, *a, **k):
            if k.get("timeline") is not None:                  # the lines the text lacks, left as lines that word nothing
                k["timeline"].own[np.array([why == KS.ks.WHY_TEXT for why in k["timeline"].why], dtype=bool)] = False
            return plan(machine, *a, **k)
        KS.km.Plan = as_laid
        try:
            counts, _, _ = without_file(0.1, 0.0)
        finally:
            KS.km.Plan = plan
        refuses("the same run with the lines of the file not found left as the laying of the text has them, lines that word "
                "nothing, held for one that cuts every move (%d poses are left out of the cut at the end, %d moves have a "
                "piece that is not cut under the move's type)" % (counts[3], counts[1]), not (counts[3] == 0 and counts[1] == 0))

        # a change the text has and the machine does not make, in the logged run: a copy of the
        # machine's files in which line 12 of helix_ac.ngc is M428 where the machine's own file has
        # M429.  The machine is on type 0 there and stays on it; by this text the move of line
        # 13 behind it, which the record has three times, is made on type 1, and no change of
        # the live type shows that it is not: the status's line in that move does
        copy = os.path.join(tmp, "surplus")
        shutil.copytree(TRT_FILES, copy)
        with open(os.path.join(copy, "remap_subs", "helix_ac.ngc")) as f:
            text = f.read()
        line_12 = "  M429                            ;Identity kinematics\n  g0 x[#<_x> - #<r>]"
        with open(os.path.join(copy, "remap_subs", "helix_ac.ngc"), "w") as f:
            f.write(text.replace(line_12, line_12.replace("M429", "M428")))
        surplus = os.path.join(copy, "xyzac-trt.ini"), Stat(mm=True, kins_type=0, file=os.path.join(copy, "demos", "xyzac_switchkins.ngc"))
        thirteen = np.nonzero((np.asarray(lines) == 13) & (np.asarray(kinds) <= 2))[0].tolist()
        for period, phases in CLOCKS:
            results = []
            for phase in phases:
                part = typed_part(surplus[0])
                part.load_program(Canon(Geom(rec, kinds, lines, letters)), surplus[1])
                at_load, version = off(part), part._path_version
                each, under = cut_types(ends)
                at, done, gap = replay(part, run, phase, period, kins=True, each=each)
                when = run["t"][at]
                seen_at = (when >= first_move) & (run["line"][at] > 0) & ~np.isnan(gap)
                results.append(((at_load, int(sum(types != {t} for types, t in zip(under, want))), off(part),
                                 int(done[when < first_move].max()), len(part._lines) - int(done[-1]) + int(part._running),
                                 int(np.sum(gap[seen_at] / MM > 2.0))),
                                part._path_version - version, sorted(part._typed.learned.items()), said(part)))
            report("the demo with a change in its text that the machine does not make (M428 for the M429 in front of line 13); a "
                   "timer of %d ms, its %d clocks: at the load the %d moves of line 13 are on another type than the log's.  In the "
                   "run each is mapped under the machine's type when the machine is seen in it, before a piece of it is cut "
                   "(moves on another type at the load, with a piece cut under another, on another at the end, poses done early, "
                   "not done, calls beyond 2 mm: %s); the poses behind the cut are exchanged %s times (once for each, twice "
                   "more where the timer sees the instant between two changes); type 0 is laid in front of the vertices %s, and "
                   "message 6 names line 13, once"
                   % (period * 1000, len(phases), len(thirteen), sorted(set(r[0] for r in results)), sorted(set(r[1] for r in results)), thirteen),
                   text.count(line_12) == 1 and len(thirteen) == 3
                   and all(counts == (3, 0, 0, 0, 0, 0) and exchanges in (3, 5) and learned == [(v, 0) for v in thirteen]
                           and told == [SAID_BY_RUN % 13] for counts, exchanges, learned, told in results))
        part = typed_part(surplus[0])
        part.load_program(Canon(Geom(rec, kinds, lines, letters)), surplus[1])
        replay(part, run, 0.0)
        refuses("the same run with a status that does not tell the type (nor do HAL's pins) held for one that ends with every "
                "move on its type (%d on another)" % off(part), not off(part) == 0)

        # the type in force is told by the status (LinuxCNC master) or by HAL's pins.  Where
        # neither tells it, it is taken as 0 for the picture, and a run corrects nothing by it:
        # the program's text is all there is
        results = []
        for told_0 in (False, True):
            part = typed_part()
            part.load_program(Canon(Geom(rec, kinds, lines, letters)), at_start)
            version = part._path_version
            if told_0:
                replay(part, dict(run, type=np.zeros_like(run["type"])), 0.0, kins=True)
            else:
                replay(part, run, 0.0)
            results.append((part._path_version - version, len(said(part)), off(part), len(part._lines) - part._done + int(part._running)))
        report("the demo, its text walked, run with a status and a HAL that do not tell the kinematics type: nothing is "
               "exchanged or said, every move stays under the type its text gives it, which is the log's, and all poses are "
               "done (exchanges, messages, moves on another type, poses left: %s)" % (results[0],), results[0] == (0, 0, 0, 0))
        refuses("the same run with a status that tells type 0 throughout, which is believed (exchanges, messages, moves on "
                "another type than the log's, poses left: %s), held for one that tells nothing" % (results[1],),
                not results[1][:3] == (0, 0, 0))

        # (b) kept for the program's next load in the session
        part = typed_part(bare)
        part.load_program(canon, at_start)
        replay(part, run, 0.0, 0.2, kins=True)
        learned = sorted(part._typed.learned.items())
        part._ended_at -= 3.0                                  # the user's reload, not a GUI's own in the moments after a run
        part.load_program(Canon(Geom(rec, kinds, lines, letters)), at_start)
        at_once, version, tips = off(part), part._path_version, np.array(part._poses.tips)
        replay(part, run, 0.0, 0.2, kins=True)
        report("what a run showed is kept for the session: the same program loaded again has every move under its type at once (%d "
               "on another; %d changes laid over the text, in front of the vertices %s); its next run exchanges nothing (%d), ends "
               "with the poses of that load, and message 6 is not said again (%d time in all)"
               % (at_once, len(learned), [b for b, _ in learned], part._path_version - version, len(said(part))),
               at_once == 0 and len(learned) == 8 and part._path_version == version and np.array_equal(part._poses.tips, tips)
               and said(part) == [SAID_BY_RUN % first_tip])
        part._ended_at -= 3.0
        part.load_program(Canon(Geom(np.vstack([rec, rec[-1:]]), np.r_[kinds, kinds[-1]], np.r_[lines, lines[-1]], letters)), at_start)
        report("the program edited (its record a vertex longer) is another program: nothing of the first is laid over it (%d moves on "
               "another type than the log's, as its own text has them)" % off(part), off(part) == sum(want))
        part._learned.clear()
        part._ended_at -= 3.0
        part.load_program(Canon(Geom(rec, kinds, lines, letters)), at_start)
        refuses("the first program loaded once more, with what was kept taken away, held for one that has every move on its type "
                "(%d on another)" % off(part), not off(part) == 0)

        # (c) the engine: the exchange cuts nothing again.  Its cutting thread starts the cut anew
        # when the path changes below its count of applied poses (SimCut.cpp, CSimCutStock::Run)
        box = ((-1.8, -1.8, -0.8), (1.8, 1.8, 0.45))           # inches: the four helices lie inside
        part = typed_part(bare)
        part.load_program(Canon(Geom(rec, kinds, lines, letters), [Tool(1, 6.0)], box=box), at_start)
        counts, exchange, last = [], part._exchange, {"type": 0}

        def counted(b, stat):
            applied = part.stock.stats()["applied"]
            exchange(b, stat)
            part.stock.stats()                                 # answered in front of or behind the cutting thread's look at the change ...
            counts.append((applied, part.stock.stats()["applied"], part._poses.first_pose(b)))      # ... and this one behind it

        def before(p, i):
            if int(run["type"][i]) != last["type"]:            # the call that sees a change: the engine has cut what it was given
                p.stock.wait_idle(60000)
            last["type"] = int(run["type"][i])
        part._exchange = counted
        replay(part, run, 0.0, 0.2, kins=True, before=before)
        part.stock.wait_idle(60000)
        whole = (part.stock.stats()["applied"], part.stock.nb_poses(), len(part._lines))
        report("the same run with the engine cutting a block (tool 6 mm): at each of the %d exchanges the engine's count of applied "
               "poses is as it was, and the first pose exchanged is not below it (applied before, right after, first pose "
               "exchanged: %s); at the end all %d poses are cut" % (len(counts), counts, whole[2]),
               len(counts) == 8 and all(a == b and a <= k for a, b, k in counts) and max(a for a, _, _ in counts) > 1000
               and whole[0] == whole[1] == whole[2])
        del counts[:]
        counted(100, Stat(mm=True, kins_type=0))
        refuses("an exchange from vertex 100 on, which the engine has cut: its first pose, %d, is below the count of applied poses, "
                "%d, and the cut begins again (the count right after: %d)" % (counts[0][2], counts[0][0], counts[0][1]),
                not (counts[0][0] == counts[0][1] and counts[0][0] <= counts[0][2]))
        part._exchange = exchange

        # (c2) the reach rule's memory and the exchange.  The place the tool was last found at (_found) is a piece of
        # the path, and an exchange makes other pieces of those from the tail's first pose on: a place in the tail,
        # or on the piece that ends at its first pose, is forgotten; one in front of it is kept.  At each exchange of
        # the same run the memory is set by hand to such a piece in turn, and compared with the path's own poses
        part = typed_part(bare)
        part.load_program(Canon(Geom(rec, kinds, lines, letters)), at_start)
        exchange, seen = part._exchange, []

        def remembered(b, stat):
            k = part._poses.first_pose(b)
            where = k + (-2, -1, 0, 50)[len(seen) % 4]         # in front of the tail; the piece into it; in it
            where = min(max(where, 0), len(part._lines) - 2)
            piece = np.array(part._path()[where:where + 2])
            part._found = (where, 0.5)
            exchange(b, stat)
            after = np.array(part._path()[where:where + 2])
            seen.append((where - k, part._found is not None, piece.shape == after.shape and bool(np.array_equal(piece, after))))
        part._exchange = remembered
        replay(part, run, 0.0, 0.2, kins=True)
        part._exchange = exchange
        report("the same run, the follower's memory of where the tool was last found set at each of its %d exchanges to a piece "
               "2 poses in front of the tail, to the piece that ends at its first pose, to its first piece and to one 50 "
               "poses in (piece less the tail's first pose, kept, the piece's two poses the same after: %s): a place is "
               "kept only on a piece the exchange left as it was, the one in front of the tail is, and the run is followed "
               "to its end (%d of %d poses)" % (len(seen), seen, part._done, len(part._lines)),
               len(seen) == 8 and all(same for _, kept, same in seen if kept) and all(kept for off, kept, _ in seen if off < -1)
               and any(not same for _, _, same in seen) and not any(kept for off, kept, _ in seen if off >= -1)
               and part._done == len(part._lines))
        refuses("the places in the tail held for kept ones (%d of %d are)" % (sum(kept for off, kept, _ in seen if off >= -1),
                                                                             sum(off >= -1 for off, _, _ in seen)),
                not all(kept for off, kept, _ in seen if off >= -1))

        # (d) a stretch whose type the text does not tell gets it in the run.  A program of four
        # moves: line 1 turns the table to A20 C45, line 2 changes the type by a parameter the
        # text does not set, lines 3 and 4 are moves, line 5 is back on the identity type.  The
        # machine is seen at the ends of its moves; under the tip type the ends of lines 3 and
        # 4 are the programmed X Y Z, on the DRO and on the work
        def followed(path, record, calls, kins=0, of=(), part=None):
            """A program loaded with the machine on type kins and run, the machine at (line,
            position, type) call by call - a fourth value is the status's queue, 0 for a machine
            that stands between two moves: the part; what it said at the load; for each line of
            `of` (the kinematics type it is mapped under, the tip in mm of the engine's pose at its
            end); (poses left out of the cut at the load, after the run, poses not done at the end).
            part: the part of an earlier load, in which the user loads the program again."""
            if part is not None:
                part._ended_at -= 3.0                          # the user's reload, not a GUI's own in the moments after a run
            part, at_load, _, _, _ = loaded(path, kins, record=record, part=part)
            at_load, dark = list(at_load), int(np.sum(part._poses.flags == sim.SIMPOSE_OFF))
            stat = Stat(mm=True)
            for line, position, number, *queue in calls:
                stat.kins_type = number
                stat.at(line, position)
                if queue:
                    stat.queue = queue[0]
                part._follow(stat)
            left = len(part._lines) - part._done
            part._follow(stat.at(0, calls[-1][1], running=False))
            pose, ends = cp.ends_of(part._poses.vertex), {}
            for n in of:
                v = int(np.nonzero(record[2] == n)[0][-1])
                ends[n] = (part._told_type(v), tuple(np.round(np.asarray(part._poses.tips[pose[v]], float) / MM, 4).tolist()))
            return part, at_load, ends, (dark, int(np.sum(part._poses.flags == sim.SIMPOSE_OFF)), left)
        text = "G21 G90 G1 F100 X0 Y0 Z0 A20 C45\nG12.1 P#5399\nG1 X10 Y0 Z0\nG1 Y10\nG13.1\nG1 X0 Y0 Z0 A0 C0\nM2\n"
        path, made = program_in(tmp, "parameter.ngc", text), made_record(text)
        seen_at = [(1, (0, 0, 0, 10, 0, 22.5)), (1, (0, 0, 0, 20, 0, 45)), (3, (10, 0, 0, 20, 0, 45)), (4, (10, 10, 0, 20, 0, 45)), (6, (0, 0, 0, 0, 0, 0))]
        programmed = {3: (1, (10.0, 0.0, 0.0)), 4: (1, (10.0, 10.0, 0.0))}
        not_told = SAID_NOT_TOLD % ("3 to 6", "a G12.1 with a computed P")
        part, at_load, ends, (dark, dark_after, left) = followed(path, made, [m + (t,) for m, t in zip(seen_at, (0, 0, 1, 1, 0))], 0, (3, 4))
        report("a program that changes the type by a parameter (G12.1 P#5399) behind a turn to A20 C45: at the load the design's "
               "message 4 for the lines 3 to 6 (3 and 4 of a type not told; 6, behind the G13.1, begins where they end), %d poses "
               "left out of the cut.  Run with the machine going to type 1 there: lines 3 and 4 are mapped under type 1 and end at "
               "the programmed X Y Z on the work (type, tip: %s); no pose is left out or undone (%d, %d); nothing more is said, "
               "message 6 neither: %r" % (dark, ends, dark_after, left, said(part)),
               at_load == [not_told] and said(part) == [not_told] and ends == programmed and dark > 0 and (dark_after, left) == (0, 0))
        part, at_load, ends, (dark, dark_after, left) = followed(path, made, [m + (t,) for m, t in zip(seen_at, (1, 1, 1, 1, 0))], 1, (3, 4))
        report("the same loaded and run on type 1, so that the type does not change at the parameter: the stretch takes the type "
               "in force when the cut comes to it (%s; %d poses left out, %d undone, said %d)" % (ends, dark_after, left, len(said(part))),
               said(part) == [not_told] and ends == programmed and dark > 0 and (dark_after, left) == (0, 0))
        _, _, ends, _ = followed(path, made, [m + (0,) for m in seen_at], 0, (3, 4))
        refuses("the run of a machine that stays on type 0 held for the one that went to type 1 (type and tip at the ends of "
                "lines 3 and 4: %s)" % (ends,), not ends == programmed)
        # what the text does not tell is a matter of the run (here: of a parameter), not of the
        # program: the type an earlier run showed is the picture at the next load, and the next
        # run goes by the type the machine is then on
        again = []
        for second in ((0, 0, 0, 0, 0), (0, 0, 1, 1, 0)):
            part = followed(path, made, [m + (t,) for m, t in zip(seen_at, (0, 0, 1, 1, 0))], 0)[0]
            part, _, ends, (dark, dark_after, left) = followed(path, made, [m + (t,) for m, t in zip(seen_at, second)], 0, (3, 4), part)
            again.append(({n: t for n, (t, _) in ends.items()}, [tip for _, tip in ends.values()], dark, dark_after, left, said(part)))
        types, tips, dark, dark_after, left, told = again[0]
        slides = [trt_tip(10, 0, 0, 20, 45), trt_tip(10, 10, 0, 20, 45)]      # the programmed X Y Z are the joints there
        report("the same program loaded again behind a run in which the machine went to type 1: it is cut whole at once under "
               "what that run showed (%d poses left out).  The next run finds the machine staying on type 0 there: lines 3 and 4 "
               "are mapped under type 0 (%s), and their ends on the work are where LinuxCNC's kinematics put the tool with the "
               "joints at the programmed X Y Z (%s; by the module's formula %s); all poses are cut and done (%d, %d), and "
               "nothing but the load's message 4 is said (%d)"
               % (dark, types, tips, np.round(slides, 4).tolist(), dark_after, left, len(told)),
               types == {3: 0, 4: 0} and np.allclose(tips, slides, atol=1e-3) and (dark, dark_after, left) == (0, 0, 0)
               and told == [not_told])
        refuses("a second run in which the machine goes to type 1 again held for one that stays on type 0 (types of lines 3 and "
                "4: %s)" % (again[1][0],), not again[1][0] == {3: 0, 4: 0})

        # behind a stretch of a type the model does not know there is no tip to go on from: the
        # stretch a run gives its type begins at the status's point of that call.  Line 2 puts
        # the machine on type 2 (the user's own kinematics), line 4 on a type the text does not
        # tell.  The machine is seen standing behind that change, on type 1, its DRO at X4 Y7 Z3,
        # then at the ends of lines 5 (X10) and 6 (Y0); under the tip type the DRO is the tip
        text = "G21 G90 G1 F100 X0 Y0 Z0 A20 C45\nG12.1 P2\nG1 X5 Y5 Z5\nG12.1 P#5399\nG1 X10\nG1 Y0\nM2\n"
        path, made = program_in(tmp, "beyond.ngc", text), made_record(text)
        calls = [(1, (0, 0, 0, 20, 0, 45), 0), (3, (5, 5, 5, 20, 0, 45), 2), (3, (4, 7, 3, 20, 0, 45), 1), (5, (10, 7, 3, 20, 0, 45), 1),
                 (6, (10, 0, 3, 20, 0, 45), 1)]
        from_status = {5: (1, (10.0, 7.0, 3.0)), 6: (1, (10.0, 0.0, 3.0))}
        unknown = SAID_TYPE % (2, "xyzac-trt-kins")
        part, at_load, ends, (dark, dark_after, left) = followed(path, made, calls, 0, (5, 6))
        report("a program that puts the machine on type 2, which the model does not know, and then on a type its text does not "
               "tell: at the load the design's message 3 (the lines from there on are left out of the cut, %d poses).  In the run "
               "the machine is seen on type 1 at X4 Y7 Z3 behind the second change: the stretch begins at that point, and the "
               "axes its moves do not word stay there - lines 5 and 6 end at %s; what the machine does on type 2 stays uncut (%d "
               "pose), all poses are done (%d left); message 3 is not said again: %r" % (dark, ends, dark_after, left, said(part)),
               at_load == [unknown] and said(part) == [unknown] and ends == from_status and (dark, dark_after, left) == (3, 1, 0))
        map_tail = KS.km.map_tail
        KS.km.map_tail = lambda *a, **k: map_tail(*a, **dict(k, status=None))
        try:
            _, _, ends, _ = followed(path, made, calls, 0, (5, 6))
        finally:
            KS.km.map_tail = map_tail
        refuses("the same with the status's point not handed to the mapping (lines 5 and 6: %s)" % (ends,), not ends == from_status)

        # two moves between two calls of the timer, and the machine on another type at the second:
        # the change is laid in front of the move where the text has one it could not be sure of,
        # else in front of the first (the design's 4.5, step 2).  The timer sees the end of line
        # 2 on type 0 and then the end of line 7 on type 1; lines 3 and 7 are the moves between
        body = "G21 G90 G1 F100 X0 Y0 Z0 A20 C45\nG1 X1\nG1 X2 Y0 Z0\n%sG1 X3 Y1 Z0\nG13.1\nG1 X0 Y0 Z0 A0 C0\nM2\n"
        calls = [(1, (0, 0, 0, 20, 0, 45), 0), (2, (1, 0, 0, 20, 0, 45), 0), (7, (3, 1, 0, 20, 0, 45), 1), (9, (0, 0, 0, 0, 0, 0), 0)]
        text = body % "(nothing)\n(of a change)\n(in the text)\n"
        part, at_load, ends, _ = followed(program_in(tmp, "two.ngc", text), made_record(text), calls, 0, (2, 3, 7, 9))
        plain = {n: t for n, (t, _) in ends.items()}
        report("two moves between two calls and nothing in the text: the change is laid in front of the first of them (types of "
               "the lines %s), and message 6 names its line: %r" % (plain, said(part)),
               plain == {2: 0, 3: 1, 7: 1, 9: 0} and at_load == [] and said(part) == [SAID_BY_RUN % 3])
        text = body % "o100 if [#5399 GT 0]\n  G12.1 P1\no100 endif\n"
        part, at_load, ends, _ = followed(program_in(tmp, "two_if.ngc", text), made_record(text), calls, 0, (2, 3, 7, 9))
        unsure = {n: t for n, (t, _) in ends.items()}
        report("the same with a change under a condition between the two moves (lines 4 to 6): the change is laid there, in front "
               "of the second (%s); message 4 was said at the load and nothing in the run: %r" % (unsure, said(part)),
               unsure == {2: 0, 3: 0, 7: 1, 9: 0} and said(part) == at_load == [SAID_NOT_TOLD % ("7 to 9", "a change inside a condition or a loop")])
        refuses("the place of the change with nothing in the text held for the place with the condition", not plain == unsure)

        # a change the text has and the machine does not make (a line the walk read otherwise
        # than the interpreter, a change laid on the wrong one of two equal line numbers): no
        # change of the live type shows it.  The machine is seen in line 3 on type 0, where the
        # text has it on type 1: from that move on the program is mapped under the machine's type
        text = "G21 G90 G1 F100 X0 Y0 Z0 A20 C45\nG12.1 P1\nG1 X10 Y0 Z0\nG1 Y10\nG13.1\nG1 X0 Y0 Z0 A0 C0\nM2\n"
        path, made = program_in(tmp, "not_made.ngc", text), made_record(text)
        seen_at = [(1, (0, 0, 0, 20, 0, 45)), (3, (10, 0, 0, 20, 0, 45)), (4, (10, 10, 0, 20, 0, 45)), (6, (0, 0, 0, 0, 0, 0))]
        results = []
        for machine in ((0, 0, 0, 0), (0, 1, 1, 0)):
            part, at_load, ends, (dark, dark_after, left) = followed(path, made, [m + (t,) for m, t in zip(seen_at, machine)], 0, (3, 4, 6))
            results.append(({n: t for n, (t, _) in ends.items()}, at_load, said(part), (dark, dark_after, left), [ends[3][1], ends[4][1]]))
        types, at_load, told, counts, tips = results[0]
        report("a program whose text puts lines 3 and 4 on type 1 (G12.1 P1), run on a machine that stays on type 0: the lines "
               "are mapped under the machine's type as it is seen in line 3 (%s), their ends on the work where the module's "
               "formula puts the tool with the joints at the programmed X Y Z (%s); every pose is cut and done (left out at the "
               "load, behind the run, not done: %s), and message 6 says it once: %r" % (types, tips, counts, told),
               types == {3: 0, 4: 0, 6: 0} and np.allclose(tips, [trt_tip(10, 0, 0, 20, 45), trt_tip(10, 10, 0, 20, 45)], atol=1e-3)
               and at_load == [] and told == [SAID_BY_RUN % 3] and counts == (0, 0, 0))
        types, _, told, _, _ = results[1]
        refuses("the run of a machine that makes the change as the text has it held for one that stays on type 0 (%s, said %d)"
                % (types, len(told)), not (types == {3: 0, 4: 0, 6: 0} and told == [SAID_BY_RUN % 3]))

        # a move in front of a change that the timer does not see begin: the status has the move's
        # line until the next move begins, so the first call with the new type finds the machine
        # standing at that move's end, the change made (as the logged run shows it four times,
        # the queue empty; the DRO there is the tip, by the module's formula).  The change is
        # behind that move: where the text has it, and where it is laid if the text has none
        body = "G21 G90 G1 F100 X0 Y0 Z0 A20 C45\nG1 X1\nG1 X2\n%s\nG1 X3 Y1 Z0\nG13.1\nG1 X0 Y0 Z0 A0 C0\nM2\n"
        stands = [(1, (0, 0, 0, 20, 0, 45), 0), (2, (0.5, 0, 0, 20, 0, 45), 0), (3, trt_tip(2, 0, 0, 20, 45) + (20, 0, 45), 1, 0),
                  (5, (3, 1, 0, 20, 0, 45), 1), (7, (0, 0, 0, 0, 0, 0), 0)]
        moving = stands[:2] + [(3, trt_tip(1.5, 0, 0, 20, 45) + (20, 0, 45), 1)] + stands[3:]     # seen inside line 3 instead
        short = {}
        for name, change, calls in (("told", "G12.1 P1", stands), ("untold", "(no change in the text)", stands),
                                    ("moving", "(no change in the text)", moving)):
            text = body % change
            part, _, ends, counts = followed(program_in(tmp, "short_%s.ngc" % name, text), made_record(text), calls, 0, (2, 3, 5, 7))
            short[name] = ({n: t for n, (t, _) in ends.items()}, ends[3][1], counts, len(part._typed.learned), said(part))
        behind_3, at_end = {2: 0, 3: 0, 5: 1, 7: 0}, trt_tip(2, 0, 0, 20, 45)
        types, tip, counts, learned, told = short["told"]
        report("a move the timer does not see begin (line 3) in front of a change the text has (G12.1 P1 in line 4): the machine "
               "is first seen on type 1 standing at the end of line 3, the status's line still 3.  The change is where the text "
               "has it: nothing is exchanged or said (%d, %d), line 3 stays under type 0 (%s) and ends where the module's formula "
               "has the tool with the joints at X2 Y0 Z0 (%s, the formula: %s)"
               % (learned, len(told), types, tip, np.round(at_end, 4).tolist()),
               types == behind_3 and np.allclose(tip, at_end, atol=1e-3) and not learned and not told and counts == (0, 0, 0))
        types, tip, counts, learned, told = short["untold"]
        report("the same calls on a program whose text has no change there: the change is the machine's own, and it is laid "
               "behind the move at whose end the machine stood - line 3 stays under type 0 and ends at the same point (%s, %s), "
               "line 5 is the first under type 1, and message 6 names it: %r" % (types, tip, told),
               types == behind_3 and np.allclose(tip, at_end, atol=1e-3) and learned == 1 and told == [SAID_BY_RUN % 5]
               and counts == (0, 0, 0))
        refuses("the run of the program without the change (%d laid over the text, said %d) held for the run of the one that "
                "has it" % (learned, len(told)), not (learned == 0 and not told))
        types, _, _, _, told = short["moving"]
        refuses("the same with the machine seen moving in line 3 on type 1, the queue not empty (types %s, said %r), held for "
                "the run in which it stood behind line 3" % (types, told), not (types == behind_3 and told == [SAID_BY_RUN % 5]))

        # (e) at the load: what is said, each once a program, and in the log
        def copy_of(name, old, new):
            with open(os.path.join(MADE, name)) as f:
                return program_in(tmp, "other_" + name, f.read().replace(old, new))
        condition = program_in(tmp, "condition.ngc", "G21 G90 G1 F100 X0 Y0 Z0\no100 if [#5399 GT 0]\n  G12.1 P1\no100 endif\n"
                                                     "G1 X10\nG1 Y10\nG13.1\nG1 X0\nM2\n")
        program_in(tmp, "not_here.ngc", "o<not_here> sub\no<not_here> endsub\nM2\n")
        cases = [
            ("a G12.1 with a computed P (line 3; 4 and 5 are of a type not told, and 7, behind the M429, goes on from where they end)",
             os.path.join(MADE, "computed_p.ngc"), SAID_NOT_TOLD % ("4 to 7", "a G12.1 with a computed P"), "the text does not tell",
             copy_of("computed_p.ngc", "P#5399", "P1"), "the same with P1"),
            ("a subroutine file that is not found (called in line 3; M428 in line 5)",
             os.path.join(MADE, "missing_file.ngc"), SAID_NOT_TOLD % ("4 to 6", "a subroutine file that was not found"), "the text does not tell",
             copy_of("missing_file.ngc", "(made up", "(made up"), "the same with the file beside the program"),
            ("a change under a condition the text cannot decide (lines 2 to 4; G13.1 in line 7)",
             condition, SAID_NOT_TOLD % ("5 to 8", "a change inside a condition or a loop"), "the text does not tell",
             program_in(tmp, "decided.ngc", open(condition).read().replace("#5399", "1")), "the same with a condition of numbers"),
            ("an incremental move behind a change of type at A20 C45 (the M429 of line 5; line 9 is the first to word X, Y and Z)",
             os.path.join(MADE, "incremental.ngc"), SAID_NOT_FOLLOWED % ("6 to 9", 5, "an incremental move"), "are not the machine's",
             copy_of("incremental.ngc", "G1 A20 C45", "G1 A0 C0"), "the same with the change at A0 C0"),
        ]
        for name, program, message, logged_as, other, other_name in cases:
            part, told, log_lines, _, raised = loaded(program)
            dark = part._poses.flags == sim.SIMPOSE_OFF
            in_log = [line for line in log_lines if line.startswith("program: vertices") and logged_as in line]
            part._ended_at -= 3.0
            _, again, _, _, _ = loaded(program, part=part)
            report("%s: %r - said once, also when the program is loaded again (%d), and in the log (%d line); %d of its %d poses are "
                   "left out of the cut, those of the vertices that are not known"
                   % (name, told, len(again), len(in_log), int(dark.sum()), len(dark)),
                   raised is None and told == [message] and again == [message] and len(in_log) == 1 and dark.any()
                   and np.array_equal(dark, ~part._poses.known[part._poses.vertex]))
            _, told, _, _, _ = loaded(other)
            refuses("%s: %r" % (other_name, told), not told == [message])

        # (f) a program that cannot be walked, or not in the time a GUI has, is mapped under the
        # type in force, with a line in the log; nothing is raised; and it is said, once a
        # program (says: the reason in the message) - unless one pass over the text shows that
        # nothing in it changes the type
        rec32 = rec.astype(np.float32)[:, :3]

        def unwalked(what, path, record=None, kins=1, why="", ini_file=TRT_FILE, within=3.0, says=None):
            part, told, log_lines, took, raised = loaded(path, kins, ini_file, (rec, kinds, lines) if record is None else record)
            want = [] if says is None else [SAID_NOT_READ % (says, kins)]
            noted = [line for line in log_lines if "not walked" in line or "the walk of its text for changes of the kinematics type failed" in line]
            pose = cp.ends_of(part._poses.vertex) if part._poses is not None else None
            as_tip = pose is not None and bool(np.array_equal(part._poses.tips[pose], np.asarray(record[0] if record else rec, np.float32)[:, :3]))
            report("%s: loaded in %.2f s with nothing raised, not walked (the log: %r), and mapped under the type in force, 1: its "
                   "tips are the record's X Y Z to the bit; said of it: %s"
                   % (what, took, noted[0][:150] if noted else None, "that its text was not read (%s)" % says if says else "nothing"),
                   raised is None and took < within and len(noted) == 1 and why in noted[0] and part._typed is not None
                   and part._typed.timeline is None and as_tip and told == want)
            return part
        gone = unwalked("a program whose file is gone", os.path.join(tmp, "gone.ngc"), why="cannot be read", says="its file cannot be read")
        refuses("the same loaded with the machine on type 0 held for tips that are the record's X Y Z",
                not np.array_equal(loaded(os.path.join(tmp, "gone.ngc"), 0, record=(rec, kinds, lines))[0]._poses.tips[cp.ends_of(gone._poses.vertex)], rec32))
        long_one = program_in(tmp, "million.ngc", "G21 G90 G1 F100 X0 Y0 Z0\n" + "G1 X1\nG1 X0\n" * 500000)
        unwalked("a program of a million plain lines (a walk reads some 20000 lines a second; one pass over the text shows that "
                 "nothing in it changes the type)", long_one, why="more than %d lines" % KS.SCAN_LINES)
        with open(long_one, "a") as f:
            f.write("M428\nG1 X1\nM429\n")
        part, told, _, _, _ = loaded(long_one, 1, record=(rec, kinds, lines))
        refuses("the same with M428 on a line near its end held for a text that changes nothing: %r" % told, not told == [])
        report("... of that one it is said that its text was not read (%d), once also when it is loaded again"
               % len(told), told == [SAID_NOT_READ % ("it has more than %d lines" % KS.SCAN_LINES, 1)]
               and loaded(long_one, 1, record=(rec, kinds, lines), part=part)[1] == told)
        calls = "o<w> sub\nG1 X1\nG1 X0\nG1 Y1\nG1 Y0\no<w> endsub\nG21 G90 G1 F100 X0 Y0 Z0\n%sM2\n"
        unwalked("a program of 30000 lines, each the call of a subroutine of four moves: 180000 lines to walk",
                 program_in(tmp, "calls.ngc", calls % ("o<w> call\n" * 30000)), why="lines walked", within=6.0,
                 says="with its subroutines and loops it has more than %d lines" % KS.SCAN_LINES)
        part, _, log_lines, _, _ = loaded(program_in(tmp, "few.ngc", calls % ("o<w> call\n" * 300)), 1, record=(rec, kinds, lines))
        refuses("the same with 300 calls held for a program that is not walked",
                not (part._typed.timeline is None or any("not walked" in line for line in log_lines)))
        kept, KS.SCAN_VERTICES = KS.SCAN_VERTICES, len(rec) - 1
        try:
            unwalked("the demo program with a record of more vertices than are walked (the limit, %d, put at %d for this)"
                     % (kept, len(rec) - 1), DEMO, why="%d vertices" % len(rec),
                     says="its record has %d vertices, more than %d" % (len(rec), len(rec) - 1))
        finally:
            KS.SCAN_VERTICES = kept
        scan = KS.ks.scan

        def breaks(path, *a, **k):
            raise RuntimeError("check_follow: a walk that fails")

        def removes(path, *a, **k):
            os.remove(path)
            return scan(path, *a, **k)
        try:
            KS.ks.scan = breaks
            unwalked("the demo program with a walk that raises", DEMO, why="failed", says="the walk of it failed, the log has the error")
            KS.ks.scan = removes
            unwalked("a program whose file goes away between the count of its lines and the walk",
                     program_in(tmp, "leaves.ngc", "G21 G90 G1 F100 X0 Y0 Z0\nM2\n"), why="not walked", says="its file cannot be read")
        finally:
            KS.ks.scan = scan
        latin = program_in(tmp, "latin.ngc", open(os.path.join(MADE, "computed_p.ngc"), "rb").read().replace(b"made up", b"fabriqu\xe9, d\xe9j\xe0 \xff"))
        part, told, _, _, raised = loaded(latin)
        report("a program with bytes that are no UTF-8 in a comment is walked all the same: it says what computed_p.ngc says (%d)"
               % len(told), raised is None and told == [SAID_NOT_TOLD % ("4 to 7", "a G12.1 with a computed P")])

        # (g) the ini file's path; and the machines that cannot change their type
        os.environ["INI_FILE_NAME"] = TRT_FILE
        try:
            named = KS.Settings(Ini(TRT_INI), HERE).ini_file
        finally:
            del os.environ["INI_FILE_NAME"]
        part, told, _, _, raised = loaded(DEMO, 0, None, (rec, kinds, lines))
        dark = int(np.sum(part._poses.flags[1:] == sim.SIMPOSE_OFF))
        report("the ini file whose REMAP lines and subroutine folders the walk reads is the one LinuxCNC's launcher names in "
               "INI_FILE_NAME (%s).  Without it the demo's subroutine, which is in a folder only the ini file names, is not found: "
               "message 4 for all the record's lines, as they rise four times, and none of the program is cut before it runs (%d of "
               "%d poses left out): %r" % (os.path.basename(named or ""), dark, len(part._lines), told),
               named == TRT_FILE and KS.Settings(Ini(TRT_INI), HERE).ini_file is None and raised is None and dark == len(part._lines) - 1
               and told == [SAID_NOT_TOLD % ("17 to 25, 13 to 32, 13 to 39, 13 to 44", "a subroutine file that was not found")])
        walks = []
        KS.ks.scan = lambda *a, **k: walks.append(a[0]) or scan(*a, **k)
        try:
            fixed = []
            for text, coords in ((ini("X Y Z A C", "trivkins coordinates=xyzac", keys="ROTARY_TABLE = A C"), "XYZAC"), (ini(), "XYZA"),
                                 (ini("X Y Z A C", TRT, keys="ROTARY_XYZ = TIP"), "XYZAC"), (ini("X Y Z", "trivkins coordinates=xyz"), "XYZ")):
                part = KS.StockPart(KS.Settings(Ini(text), HERE, TRT_FILE), dict(TRT_PINS))
                part.load_program(Canon(Geom(rec, kinds, lines, coords)), Stat(mm=True, kins_type=0, file=DEMO))
                fixed.append((len(walks), part._typed is None, part.source.switches() if part.settings.rotary else False))
            part = typed_part()
            part.load_program(canon, at_start)
        finally:
            KS.ks.scan = scan
        report("a machine whose X Y Z do not go by the kinematics type - a table described on trivkins, the one letter machine, "
               "xyzac-trt-kins with ROTARY_XYZ = TIP, three axes - loads the demo program without a walk of its text (walks, no "
               "types kept, can change: %s); sim.xyzac-trt walks it once (%d)" % (fixed, len(walks)),
               fixed == [(0, True, False)] * 4 and len(walks) == 1 and part._typed is not None)


class Counting:
    """An engine whose calls are counted by name: calls, {method: times}."""

    def __init__(self, engine):
        self.engine, self.calls = engine, {}

    def __getattr__(self, name):
        attr = getattr(self.engine, name)
        if not callable(attr):
            return attr

        def call(*a, **k):
            self.calls[name] = self.calls.get(name, 0) + 1
            return attr(*a, **k)
        return call


def watched(part):
    """Counts what a part does from now on: (why the program was given again, each time; the loads,
    True for one of the program that was loaded already; the engine's calls {method: times})."""
    given, loads = [], []
    refeed, load = part.refeed, part.load_program
    part.refeed = lambda why="": given.append(why) or refeed(why)
    part.load_program = lambda canon, stat, again=False: loads.append(again) or load(canon, stat, again)
    part.stock = Counting(part.stock)
    return given, loads, part.stock.calls


def part5():
    print("5  when a program is given to the engine again (design-model.md, 5.5): its triggers do it, and nothing else does")
    run = logged_run()
    rec, kinds, lines, letters = logged_record()

    def waiting(path, record, pins=None, ini_file=TRT_FILE):
        """A program loaded by a frame on sim.xyzac-trt, the machine idle on type 0: the part, the
        status, the canon, and the counts from then on (watched)."""
        part = typed_part(ini_file, pins)
        idle = Stat(mm=True, kins_type=0, file=path)
        canon = Canon(Geom(record[0], record[1], record[2], "XYZAC"), [Tool(1, 6.0), Tool(2, 3.0)])
        part.sync(seen(idle, canon))
        return (part, idle, canon) + watched(part)

    def ticks(part, stat, n):
        part._stat = stat
        return [part.tick() for _ in range(n)]
    with tempfile.TemporaryDirectory() as tmp:
        # a program whose poses depend on the type the machine is on at its load: it moves, at
        # an angle, before it sets a type (here: never sets one)
        text = "G21 G90 G1 F100 X0 Y0 Z0\nG1 X10 A20 C45\nG1 Y10\nM2\n"
        pins = dict(TRT_PINS)
        part, idle, canon, given, loads, engine = waiting(program_in(tmp, "plain.ngc", text), made_record(text), pins)
        seen_by = [(len(given), len(loads), engine.get("clear_poses", 0))]

        def count():
            seen_by.append((len(given), len(loads), engine.get("clear_poses", 0)))
        ticks(part, idle, 30)                                  # nothing changes
        count()
        idle.kins_type = 1                                     # an MDI M428
        asked = ticks(part, idle, 1)
        count()
        ticks(part, idle, 30)
        count()
        mapped = part._mapped
        part.images.changed = lambda: True                     # the tool table edited
        part._ticks = 9
        part.tick()                                            # the tenth call of the timer looks at the tables
        del part.images.changed
        ticks(part, idle, 30)
        count()
        pins["xyzac-trt-kins.y-offset"] = 25.0                 # a pin of the kinematics module
        ticks(part, idle, 60)
        count()
        idle.tool_in_spindle = 2                               # an MDI T2 M6
        ticks(part, idle, 30)
        count()
        part.sync(seen(idle, Canon(Geom(*made_record(text), "XYZAC"), [Tool(1, 6.0)])))        # the GUI loads a program
        ticks(part, idle, 30)
        count()
        report("a program that waits, its poses depending on the type of its load (the walk says so: %s), through 30 calls of the "
               "timer after each event - (times given again, loads, times the engine's poses were cleared): nothing changes %s; the "
               "machine put on type 1, at the first call %s (it asks for a frame: %s) and then %s, mapped as %s; the tool table "
               "edited %s; a pin of the kinematics module moved %s; another tool put in the spindle %s (loaded as it is, not read "
               "again); the GUI loads a program %s" % ((part._start_matters,) + tuple(seen_by[1:3]) + (asked[0], seen_by[3], mapped) + tuple(seen_by[4:])),
               seen_by == [(0, 0, 0), (0, 0, 0), (0, 0, 0), (1, 1, 1), (2, 2, 2), (3, 3, 3), (3, 4, 4), (3, 5, 5)] and asked == [True]
               and mapped == (1, km.TIP) and loads == [False, False, False, True, False]
               and ["kinematics type" in given[0], "tool table" in given[1], "machine model" in given[2]] == [True] * 3)

        part, idle, canon, given, loads, engine = waiting(program_in(tmp, "plain.ngc", text), made_record(text))
        part._start_matters = False
        idle.kins_type = 1
        ticks(part, idle, 30)
        refuses("the same program held for one whose poses do not depend on the type of its load: the machine put on type 1, and "
                "it is given again %d times" % len(given), not len(given) == 1)

        # the demo program sets the type before its first move: it does not depend on the type of the load
        part, idle, canon, given, loads, engine = waiting(DEMO, (rec, kinds, lines))
        ticks(part, idle, 5)
        idle.kins_type = 1
        asked = ticks(part, idle, 30)
        report("the demo program, which sets the type before it moves (the walk: the type of the load does not matter, %s): the "
               "machine put on type 1 while it waits - the timer asks for a frame once, the Stock standing otherwise now (%s), and "
               "nothing is given again in 30 calls (given %d, loads %d, cleared %d)"
               % (not part._start_matters, asked[:2], len(given), len(loads), engine.get("clear_poses", 0)),
               part._start_matters is False and asked[:2] == [True, False] and (len(given), len(loads), engine.get("clear_poses", 0)) == (0, 0, 0))
        part, idle, canon, given, loads, engine = waiting(DEMO, (rec, kinds, lines))
        part._start_matters = True
        idle.kins_type = 1
        ticks(part, idle, 30)
        refuses("the same held for a program whose poses depend on the type of the load (given again %d time)" % len(given),
                not len(given) == 0)

        # a run: what the machine shows and the timeline does not have changes the poses behind
        # the cut and nothing else; a run the walk had right changes nothing
        calls = ("clear_poses", "uncut_from", "set_pose_count", "add_poses")
        part, idle, canon, given, loads, engine = waiting(DEMO, (rec, kinds, lines), ini_file=ini_without_remaps(tmp))
        at_load = dict(engine)
        replay(part, run, 0.0, 0.2, kins=True)
        part._ended_at -= 3.0
        ticks(part, Stat(mm=True, kins_type=0, file=DEMO), 30)
        blind = [engine.get(name, 0) - at_load.get(name, 0) for name in calls]
        report("a run in which the machine shows 8 changes of type the walk did not find (the ini file's REMAP lines taken out), "
               "and 30 calls of the timer after it: the program is not given again (%d) nor loaded (%d), the engine's poses are "
               "not cleared (%d); the Stock is uncut once, at the start (%d), and 8 times the engine's count of poses is set "
               "back to the cut and the poses behind it are added anew (%d, %d)" % (len(given), len(loads), blind[0], blind[1], blind[2], blind[3]),
               (len(given), len(loads)) == (0, 0) and blind == [0, 1, 8, 8])
        part, idle, canon, given, loads, engine = waiting(DEMO, (rec, kinds, lines))
        at_load = dict(engine)
        replay(part, run, 0.0, 0.2, kins=True)
        part._ended_at -= 3.0
        ticks(part, Stat(mm=True, kins_type=0, file=DEMO), 30)
        walked = [engine.get(name, 0) - at_load.get(name, 0) for name in calls]
        report("the same run with the text walked as it is: nothing is given again, loaded or cleared, and no pose is exchanged "
               "(%d, %d; engine calls %s)" % (len(given), len(loads), dict(zip(calls, walked))),
               (len(given), len(loads)) == (0, 0) and walked == [0, 1, 0, 0])
        refuses("the run the walk had right held for one that exchanges poses 8 times", not walked == blind)


# ------------------------------------------------------------------------------- 6: three axes
def released_split_moves(tips, lines, tools, flags, axis, piece):
    """Release 0.1.2's split_moves (kmotion_stock.py at git 4873f37), copied: the reference of part 6."""
    if piece <= 0 or len(tips) < 2:
        return tips, lines, tools, flags, axis
    seg = tips[1:] - tips[:-1]
    length = np.linalg.norm(seg, axis=1)
    pieces = np.ones(len(tips), dtype=np.int64)
    moving = (flags[1:] & sim.SIMPOSE_MOVE) != 0
    pieces[1:] = np.where(moving, np.maximum(1, np.ceil(length / piece).astype(np.int64)), 1)
    pieces = np.minimum(pieces, 500)
    if pieces.max() <= 1:
        return tips, lines, tools, flags, axis
    total = int(pieces.sum())
    out_tips = np.empty((total, 3), dtype=np.float32)
    out_lines = np.empty(total, dtype=np.int64)
    out_tools = np.empty(total, dtype=np.int32)
    out_flags = np.empty(total, dtype=np.int32)
    out_axis = np.empty((total, 3), dtype=np.float32) if axis is not None else None
    at = 0
    for i in range(len(tips)):
        n = int(pieces[i])
        if n == 1:
            out_tips[at] = tips[i]
            if out_axis is not None:
                out_axis[at] = axis[i]
        else:
            f = (np.arange(1, n + 1, dtype=np.float32) / n)[:, None]
            out_tips[at:at + n] = tips[i - 1] + f * (tips[i] - tips[i - 1])
            if out_axis is not None:
                d = axis[i - 1] + f * (axis[i] - axis[i - 1])
                out_axis[at:at + n] = d / np.maximum(np.linalg.norm(d, axis=1), 1e-9)[:, None]
        out_lines[at:at + n] = lines[i]
        out_tools[at:at + n] = tools[i]
        out_flags[at:at + n] = flags[i]
        at += n
    return out_tips, out_lines, out_tools, out_flags, out_axis


class Released:
    """Release 0.1.2's follower of a run, copied from kmotion_stock.py at git 4873f37: _tip,
    _tool_on_line and _progress, with the lines of _start_run and _follow that feed them."""
    TOL, LOOKAHEAD = 0.01, 600

    def __init__(self, lines, tips, scale):
        self._lines, self._tips, self.scale = lines, tips, scale
        self._done, self._frontier, self._ignore_line = 0, (0, 0.0), None
        self.started = False

    def follow(self, stat):
        if not self.started:                                   # _start_run
            self.started = True
            self._done, self._frontier = 0, (0, 0.0)
            self._ignore_line = int(getattr(stat, "motion_line", 0) or 0) or None
        done, front = self._progress(stat)
        if front != self._frontier:
            self._frontier = front
        if done > self._done:
            self._done = done

    def _tip(self, stat):
        try:
            pos, off, k = stat.actual_position, stat.tool_offset, self.scale
            return np.array([(pos[0] - off[0]) * k, (pos[1] - off[1]) * k, (pos[2] - off[2]) * k], dtype=np.float32)
        except (AttributeError, TypeError, IndexError):
            return None

    def _tool_on_line(self, stat, ml):
        tip = self._tip(stat)
        if tip is None:
            return False
        idx = np.nonzero(self._lines == ml)[0]
        if not len(idx):
            return False
        lo, hi = max(int(idx[0]) - 1, 0), int(idx[-1])
        if hi <= lo:
            return float(np.linalg.norm(self._tips[hi] - tip)) <= self.TOL
        a, b = self._tips[lo:hi], self._tips[lo + 1:hi + 1]
        ab = b - a
        ab2 = np.einsum("ij,ij->i", ab, ab)
        t = np.clip(np.einsum("ij,ij->i", tip - a, ab) / np.where(ab2 > 0, ab2, 1), 0, 1)
        return float(np.linalg.norm(a + ab * t[:, None] - tip, axis=1).min()) <= self.TOL

    def _progress(self, stat):
        lines = self._lines
        n = len(lines)
        done, front = self._done, self._frontier
        ml = int(getattr(stat, "motion_line", 0) or 0)
        if ml <= 0:
            return done, front
        if self._ignore_line is not None:
            if ml != self._ignore_line:
                self._ignore_line = None
            elif not self._tool_on_line(stat, ml):
                return done, front
            else:
                self._ignore_line = None
        d = max(done - 1, 0)
        hits = np.nonzero(lines[d:] == ml)[0]
        if not len(hits):
            return done, front
        first = d + int(hits[0])
        last = first
        while last + 1 < n and lines[last + 1] == ml:
            last += 1
        count = first
        front = max(front, (max(first - 1, 0), 0.0))
        tip = self._tip(stat)
        if tip is None:
            return max(done, count), front
        found = False
        lo = max(first - 1, 0)
        if last > lo:
            a = self._tips[lo:last]
            b = self._tips[lo + 1:last + 1]
            ab = b - a
            ab2 = np.einsum("ij,ij->i", ab, ab)
            t = np.clip(np.einsum("ij,ij->i", tip - a, ab) / np.where(ab2 > 0, ab2, 1), 0, 1)
            near = a + ab * t[:, None]
            dist = np.linalg.norm(near - tip, axis=1)
            k = int(np.argmin(dist))
            if dist[k] <= self.TOL:
                count = lo + k + 2
                front = max(front, (lo + k, float(t[k])))
                found = True
        elif np.linalg.norm(self._tips[first] - tip) <= self.TOL:
            count = first + 1
            found = True
        lo = max(count - 1, 0)
        hi = min(lo + self.LOOKAHEAD, n - 1)
        if not found and hi > lo:
            a = self._tips[lo:hi]
            b = self._tips[lo + 1:hi + 1]
            ab = b - a
            ab2 = np.einsum("ij,ij->i", ab, ab)
            t = np.clip(np.einsum("ij,ij->i", tip - a, ab) / np.where(ab2 > 0, ab2, 1), 0, 1)
            dist = np.linalg.norm(a + ab * t[:, None] - tip, axis=1)
            k = int(np.argmin(dist))
            if dist[k] <= self.TOL:
                count = max(count, lo + k + 2)
                front = max(front, (lo + k, float(t[k])))
        return max(done, min(count, n)), front


def three_axis_program(unit):
    """A record without rotary axes, in inches: rec (N, 9), kinds, lines.  unit: the program's unit
    in inches.  Long feeds, an arc in chords, a dwell's record, and a loop whose three lines come
    three times (the line numbers go back)."""
    p = [(0, 0, 1, 3, 1), (1, 1, 1, 0, 2), (1, 1, -0.1, 1, 3), (3.3, 1, -0.1, 1, 4)]
    p += [(3.3 + 0.5 * np.sin(a), 1.5 - 0.5 * np.cos(a), -0.1, 2, 5) for a in np.linspace(0, np.pi, 17)[1:]]
    p += [(3.3, 2.0, -0.1, 4, 6)]
    for depth in (-0.2, -0.3, -0.4):
        p += [(1, 2, depth, 1, 8), (1, 3.07, depth, 1, 9), (3, 3.07, depth, 1, 10)]
    p += [(3, 3.07, 1, 0, 12), (0.3, 0.2, 1, 0, 13)]
    p = np.array(p, dtype=np.float64)
    rec = np.zeros((len(p), 9))
    rec[:, :3] = p[:, :3] * unit
    return rec, p[:, 3].astype(int), p[:, 4].astype(int)


def run_along(tips, lines, speed, lag, wander, period=0.1):
    """A tool going along the poses tips (inches) at speed inches a second, seen every period
    seconds: (the line the status reports, where the tool is).  The status's line is the one the
    tool was on lag seconds before; wander(i) is how far beside the path the tool is at call i."""
    tips = np.asarray(tips, dtype=np.float64)
    along = np.r_[0.0, np.cumsum(np.linalg.norm(tips[1:] - tips[:-1], axis=1))]
    calls = []
    for i, now in enumerate(np.arange(0.0, along[-1] / speed + lag + 3 * period, period)):
        s = min(now * speed, along[-1])
        k = min(int(np.searchsorted(along, s, side="right")), len(tips) - 1)
        f = 0.0 if along[k] == along[k - 1] else (s - along[k - 1]) / (along[k] - along[k - 1])
        point = tips[k - 1] + min(max(f, 0.0), 1.0) * (tips[k] - tips[k - 1]) + np.array([0.0, wander(i), 0.0])
        behind = min(int(np.searchsorted(along, max((now - lag) * speed, 0.0), side="right")), len(tips) - 1)
        calls.append((int(lines[behind]), point, k))
    return calls


RELEASE = "4873f37"                                        # release 0.1.2 in the repository's history


def released_stock():
    """Release 0.1.2's kmotion_stock.py itself, read from the repository's history and loaded as
    the one under test is; None where there is no git or no such history (an installed package)."""
    try:
        text = subprocess.run(["git", "-C", HERE, "show", "%s:./kmotion_stock.py" % RELEASE], stdout=subprocess.PIPE,
                              stderr=subprocess.DEVNULL, timeout=60).stdout.decode()
    except (OSError, subprocess.SubprocessError, UnicodeDecodeError):
        return None
    if "class StockPart" not in text or "kmotion_machine" in text:
        return None
    return load_stock(os.path.join(HERE, "kmotion_stock.py"), "kmotion_stock_released", text)


def part6():
    print("6  a machine without a rotary letter: the poses and the follower of release 0.1.2, to the bit")
    print("     (but for the flags of the poses in front of the pose a program's first move begins at - the rule for the start of a "
          "program, part 10.  The record here has one vertex in front of its first move, that pose, and the machine no block: "
          "none of its poses is one of those, and its flags are compared with the rest)")
    model = {name: getattr(km, name) for name in ("map_poses", "record_nine", "follow_point", "follow_difference", "lines_go_back")}
    old_ks = released_stock()

    entered = []

    def never(*a, **k):
        entered.append(1)                                      # counted: the Stock logs an exception and goes on
        raise AssertionError("the model's code was entered")
    for unit, name, ini, offset in ((1.0, "inches", "[KINS]\nKINEMATICS = trivkins\n[TRAJ]\nCOORDINATES = X Y Z\nLINEAR_UNITS = inch\n", 0.0),
                                    (MM, "mm", "[KINS]\nKINEMATICS = trivkins\n[TRAJ]\nCOORDINATES = X Y Z\nLINEAR_UNITS = mm\n", 61.5)):
        rec, kinds, lines = three_axis_program(unit * (1.0 if unit == 1.0 else 20.0))
        geom = Geom(rec, kinds, lines, "XYZ", axes=False)
        flags = pose_flags(kinds)
        want = released_split_moves(np.array(geom.positions(0), dtype=np.float32), np.asarray(geom.lines, dtype=np.int64),
                                    np.zeros(len(rec), np.int32), flags, None, 0.05)
        engine = Recorder()
        del entered[:]
        for fn in model:
            setattr(km, fn, never)
        try:
            got = KS.program_poses(geom, engine, NoImages(), {1: 0.25}, 0.0, 0.05, 1, None)
            part = stock_part(ini)
            part.load_program(Canon(geom, [Tool(1, 0.25 / unit)]), Stat(mm=unit != 1.0))
            released = Released(want[1], want[0], unit if unit != 1.0 else 1.0)
            old_part = old_ks and old_ks.StockPart(old_ks.Settings(Ini(ini), HERE))
            if old_ks:
                old_part.load_program(Canon(geom, [Tool(1, 0.25 / unit)]), Stat(mm=unit != 1.0))
            # the tool leaves the path by up to 0.012 inch now and then (found, or not, at the tolerance of
            # 0.01), and the status's line trails it by 0.35 s: in the loop it then names a line the
            # record has again a round later, which release 0.1.2 takes for that later one
            calls = run_along(want[0], want[1], speed=1.9 * (1.0 if unit == 1.0 else 20.0 * unit), lag=0.35,
                              wander=lambda i: 0.012 * np.sin(0.7 * i) ** 9)
            stat = Stat(mm=unit != 1.0, tool_offset=(0.0, 0.0, offset) + (0.0,) * 6)
            calls = [(12, calls[0][1], 0)] * 2 + calls                 # at first the status still shows the last run's line
            same, same_old, lead = 0, 0, 0
            for line, point, pose in calls:
                part._follow(stat.at(line, tuple(point / unit + np.array([0.0, 0.0, offset]))))
                released.follow(stat)
                same += (part._done, part._frontier) == (released._done, released._frontier)
                if old_ks:
                    old_part._follow(stat)
                    same_old += (part._done, part._frontier) == (old_part._done, old_part._frontier)
                lead = max(lead, released._done - 1 - pose)
            plain = len(entered)
            # the same record with its axis positions (some other part of the GUI asked the parse for them)
            with_axes = stock_part(ini)
            with_axes.load_program(Canon(Geom(rec, kinds, lines, "XYZ"), [Tool(1, 0.25 / unit)]), Stat(mm=unit != 1.0))
        finally:
            for fn, f in model.items():
                setattr(km, fn, f)
        equal = (len(got) == 3 and all(a.dtype == b.dtype and np.array_equal(a, b) for a, b in zip(got, (want[1], want[0], want[3])))
                 and np.array_equal(engine.poses[0], want[0]) and np.array_equal(engine.poses[1], want[2])
                 and np.array_equal(engine.poses[2], want[3]) and engine.poses[3] is None)
        report("%s: %d vertices are %d poses; the line numbers, tips and flags returned and what the engine is given are release 0.1.2's "
               "split_moves to the bit, and the model's code is not entered" % (name, len(rec), len(want[0])),
               equal and part._poses is None and part._follow_path is None and np.array_equal(part._tips, want[0]) and not plain)
        report("%s: nor with a record that has its axis positions: the same poses kept, no model's poses, none of its code entered" % name,
               with_axes._poses is None and with_axes._follow_path is None and with_axes._tips.dtype == want[0].dtype
               and np.array_equal(with_axes._tips, want[0]) and np.array_equal(with_axes._lines, want[1])
               and np.array_equal(with_axes._flags, want[3]) and with_axes.stock.nb_poses() == len(want[0]) and len(entered) == plain)
        report("%s: a run of %d calls, the status's line 0.35 s behind the tool: poses done and frontier are release 0.1.2's after every call "
               "(%d of %d; all %d poses done at the end; in the loop the cut is up to %d poses ahead of the tool, as in release 0.1.2)"
               % (name, len(calls), same, len(calls), part._done, lead), same == len(calls) and part._done == len(want[0]))
        if old_ks:
            # release 0.1.2's own file, with the same record, tool table and status: what its
            # program_poses returns and gives the engine, what its StockPart keeps, how it follows
            def arrays(ks, g):
                given = Recorder()
                back = ks.program_poses(g, given, NoImages(), {1: 0.25}, 0.0, 0.05, 1, None)
                return list(back) + list(given.poses[:3]), given.poses[3]
            (new_arrays, new_axis), (old_arrays, old_axis) = arrays(KS, geom), arrays(old_ks, geom)
            bits = lambda xs, ys: len(xs) == len(ys) and all(a.dtype == b.dtype and np.array_equal(a, b) for a, b in zip(xs, ys))
            kept = lambda p: [p._lines, p._tips, p._flags]
            report("%s: release 0.1.2's kmotion_stock.py itself (git %s), loaded beside the one under test: the same six arrays from "
                   "program_poses and to the engine (no tool directions), the same line numbers, tips and flags kept by the part, %d poses "
                   "in either engine, and the same poses done and frontier after each of the run's %d calls (%d)"
                   % (name, RELEASE, part.stock.nb_poses(), len(calls), same_old),
                   len(new_arrays) == 6 and bits(new_arrays, old_arrays) and new_axis is None and old_axis is None
                   and bits(kept(part), kept(old_part)) and part.stock.nb_poses() == old_part.stock.nb_poses() == len(want[0])
                   and same_old == len(calls) and old_part._done == len(want[0]))
            nudged = np.array(rec)
            nudged[len(rec) // 2, 0] += 0.001
            refuses("%s: the release's file given a record with one X a thousandth of an inch away" % name,
                    not bits(new_arrays, arrays(old_ks, Geom(nudged, kinds, lines, "XYZ", axes=False))[0]))
        else:
            print("  --   %s: release 0.1.2's own file is not at hand (no git, or no history with %s): compared with the copies only" % (name, RELEASE))
        # the comparisons can fail: the same record through the model's path is not the same bits,
        # and with the guard on line numbers the loop is not followed as release 0.1.2 follows it
        mapped = km.map_poses(km.Plan(km.kmotioncnc(), km.TIP, piece=0.05), km.record_nine(geom.positions(0), "XYZ"), flags)
        refuses("%s: the poses the model's path makes of that record (%d poses, %s)" % (
            name, len(mapped), "the same count" if len(mapped) == len(want[0]) else "another count"),
            not (len(mapped) == len(want[0]) and np.array_equal(mapped.status_tips(), want[0])))
        guarded = stock_part(ini)
        guarded.load_program(Canon(geom, [Tool(1, 0.25 / unit)]), Stat(mm=unit != 1.0))
        guarded._guard = True
        released = Released(want[1], want[0], unit if unit != 1.0 else 1.0)
        same, lead = 0, 0
        for line, point, pose in calls:
            guarded._follow(stat.at(line, tuple(point / unit + np.array([0.0, 0.0, offset]))))
            released.follow(stat)
            same += (guarded._done, guarded._frontier) == (released._done, released._frontier)
            lead = max(lead, guarded._done - 1 - pose)
        refuses("%s: the same run followed with the guard on line numbers (%d of %d calls as release 0.1.2; the cut at most %d poses "
                "ahead of the tool)" % (name, same, len(calls), lead), not same == len(calls))


# ------------------------------------------------------------------------------- 7: the ini file
# What is said, as the design words it (dist/5axis/design/design-model.md, section 3.3)
SAID_KMOTIONCNC = ('the rotary axes %s are shown as KMotionCNC shows them: X Y Z is the tool tip on the part, the tool leans and the '
                   'Stock stands still. If an axis turns a table, describe the machine in the ini file, for example [CUT_SIMULATOR] '
                   'ROTARY_TABLE = %s (the guide has the rest under "Rotary axes")')
SAID_ONE_TABLE = ('the rotary axis %s is shown as a table that turns the part about %s through %s, under an upright tool. If the axis '
                  'lies elsewhere, turns the other way or tilts the tool, describe it in the ini file ([CUT_SIMULATOR] ROTARY_%s = a '
                  'direction and a point of the axis, ROTARY_TABLE, ROTARY_HEAD); ROTARY_XYZ = TIP gives KMotionCNC\'s picture, in which '
                  'the tool leans and the Stock stands still (the guide has the rest under "Rotary axes")')
THE_ORIGIN = "the origin of the work offset"
SAID_LETTERS = ("%s in the ini file names %r: it takes the letters A, B and C that are in [TRAJ] COORDINATES (%s), each once, %s. "
                "The description is not used")
SAID_AXIS = ("ROTARY_%s in the ini file is %r: it takes a direction (X, Y, Z, -X, -Y, -Z or three numbers) and then, if wanted, a "
             "point of the axis (three numbers or the word ORIGIN). The description is not used")
SAID_XYZ = "ROTARY_XYZ in the ini file is %r: it takes AUTO, TIP or SLIDES"
SAID_LEFT_OUT = ("ROTARY_TABLE and ROTARY_HEAD in the ini file leave out %s, which is in [TRAJ] COORDINATES and turns in this program: a "
                 "turn of %s is not shown, neither in the cut nor in the drawing. Add %s to ROTARY_TABLE or ROTARY_HEAD")
SAID_NO_AXES = ("this program was read before the Cut Simulator was started, without its rotary positions: it is cut with the tool "
                "upright and the Stock standing still. Load it again")
SAID_NOT_MAPPED = ("this program could not be laid on the machine's rotary axes (the log has the error): it is cut as KMotionCNC shows it, "
                   "the tool leaning and the Stock standing still")
SAID_GEOMETRY = ("[DISPLAY] GEOMETRY = %s turns or mirrors what LinuxCNC draws: the Stock is cut and drawn in plain X Y Z and does "
                 "not lie on LinuxCNC's lines")
G54 = (100.0, 50.0, 30.0)                                  # the work origin of the tests, machine mm
X, Y, Z = (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)
KMOTIONCNC_HEAD = [("C", Z, (0.0, 0.0, 0.0), 1.0), ("B", Y, (0.0, 0.0, 0.0), 1.0), ("A", X, (0.0, 0.0, 0.0), 1.0)]
# the pins of LinuxCNC's nutating samples (the pyvcp panels' initval: xyzacb-trsrn.xml, pyvcp_embed_tab_tcp.xml)
NUTATING_ACB = {"nut-angle": 55.0, "y-pivot": 50.0, "z-pivot": 120.0, "x-offset": 0.0, "y-offset": 0.0, "y-rot-axis": -1000.0,
                "z-rot-axis": -2000.0}
NUTATING_BCA = {"nut-angle": 55.0, "x-pivot": 50.0, "z-pivot": 120.0, "x-offset": 0.0, "y-offset": 0.0, "x-rot-axis": 1000.0,
                "z-rot-axis": -2000.0}
NUT_S, NUT_C = (float(np.round(v, 12)) for v in km.sincos_deg(55.0))


def ini(coords="X Y Z A", kins="trivkins coordinates=xyza", keys="", kmotion="", display="", units="mm"):
    """The text of an ini file of a metric machine (units: or of another): [TRAJ] COORDINATES,
    [KINS] KINEMATICS (None: the file has none), lines of [CUT_SIMULATOR], of [KMOTION] and of
    [DISPLAY]."""
    return ("[DISPLAY]\n%s\n[KINS]\n%s\n[TRAJ]\nCOORDINATES = %s\nLINEAR_UNITS = %s\n[KMOTION]\n%s\n[CUT_SIMULATOR]\n%s\n"
            % (display, "" if kins is None else "KINEMATICS = " + kins, coords, units, kmotion, keys))


def machine_of(part):
    """A part's machine as it is now: (kind, what X Y Z are, the table's axes, the head's axes,
    what is said at the first program that turns) - an axis as (letter, direction, a point of it
    in machine units, sense)."""
    def axes(them):
        return [(a.letter, tuple(float(v) for v in np.round(a.direction, 12)),
                 tuple(float(v) for v in np.round(a.point / part.settings.scale, 9)), a.sense) for a in them]
    m = part.source.machine
    return part.source.kind, part.source.mode, axes(m.table), axes(m.head), part.source.hint()


def shown(text, pins=None):
    """The machine an ini file gives (pins: with this HAL), G54 in force at the load: machine_of()."""
    part = stock_part(text, pins)
    part.source.refresh(origin=KS.work_origin(Stat(g5x_offset=G54 + (0.0,) * 6)))
    return machine_of(part)


def part7():
    print("7  from the ini file to the machine")
    table_a = [("A", X, G54, 1.0)]
    die = "ROTARY_TABLE = A C\nROTARY_A = X 300 200 -100\nROTARY_C = Z 300 200 -100"
    cases = [
        # the owner's decision 1: one rotary letter and nothing said
        ("one rotary letter A on trivkins, nothing said: a table about X through the work origin, X Y Z the slides",
         ini(), ("one table", km.SLIDES, table_a, [], SAID_ONE_TABLE % ("A", "X", THE_ORIGIN, "A"))),
        ("the same with B: about Y", ini("X Y Z B", "trivkins coordinates=xyzb"),
         ("one table", km.SLIDES, [("B", Y, G54, 1.0)], [], SAID_ONE_TABLE % ("B", "Y", THE_ORIGIN, "B"))),
        ("the same with C: about Z", ini("XYZC", "trivkins coordinates=xyzc"),
         ("one table", km.SLIDES, [("C", Z, G54, 1.0)], [], SAID_ONE_TABLE % ("C", "Z", THE_ORIGIN, "C"))),
        ("its ROTARY_A line counts: the other sense, a point in machine coordinates", ini(keys="ROTARY_A = -X 0 20 10"),
         ("one table", km.SLIDES, [("A", X, (0.0, 20.0, 10.0), -1.0)], [], SAID_ONE_TABLE % ("A", "-X", "the point 0 20 10", "A"))),
        ("ROTARY_XYZ = AUTO is as good as absent", ini(keys="ROTARY_XYZ = AUTO"),
         ("one table", km.SLIDES, table_a, [], SAID_ONE_TABLE % ("A", "X", THE_ORIGIN, "A"))),
        ("on a KMotion machine too, while no kinematics run on the KMotion side", ini(kmotion="MODE = simulate"),
         ("one table", km.SLIDES, table_a, [], SAID_ONE_TABLE % ("A", "X", THE_ORIGIN, "A"))),
        # ... and what keeps KMotionCNC's rule
        ("ROTARY_XYZ = TIP: KMotionCNC's picture, and nothing is said", ini(keys="ROTARY_XYZ = TIP"),
         ("KMotionCNC", km.TIP, [], KMOTIONCNC_HEAD, None)),
        ("ROTARY_XYZ = SLIDES only repeats it: the table stays", ini(keys="ROTARY_XYZ = SLIDES"),
         ("one table", km.SLIDES, table_a, [], SAID_ONE_TABLE % ("A", "X", THE_ORIGIN, "A"))),
        ("one letter on another kinematics module", ini("X Y Z C", "rotatekins"),
         ("KMotionCNC", km.TIP, [], KMOTIONCNC_HEAD, SAID_KMOTIONCNC % ("C", "C"))),
        ("one letter and no [KINS] KINEMATICS at all", ini(kins=None), ("KMotionCNC", km.TIP, [], KMOTIONCNC_HEAD, SAID_KMOTIONCNC % ("A", "A"))),
        ("one letter with kinematics on the KMotion side: nothing is said on a KMotion machine",
         ini(kmotion="MODE = board   ; the Kogna\nKINEMATICS = 3Link"), ("KMotionCNC", km.TIP, [], KMOTIONCNC_HEAD, None)),
        ("two rotary letters on trivkins (sim.gmoccapy-xyzab)", ini("X Y Z A B", "trivkins coordinates=xyzab"),
         ("KMotionCNC", km.TIP, [], KMOTIONCNC_HEAD, SAID_KMOTIONCNC % ("A B", "A B"))),
        ("two rotary letters on a KMotion machine", ini("X Y Z A B", "trivkins coordinates=xyzab", kmotion="MODE = simulate"),
         ("KMotionCNC", km.TIP, [], KMOTIONCNC_HEAD, None)),
        ("three rotary letters on genhexkins, a module the Stock does not take from its pins (a hexapod)",
         ini("X Y Z A B C", "genhexkins"), ("KMotionCNC", km.TIP, [], KMOTIONCNC_HEAD, SAID_KMOTIONCNC % ("A B C", "A B C"))),
        # a description
        ("ROTARY_TABLE = A, the lines of sim.xyza-wrapped: the same machine as the one letter gives, and nothing to say",
         ini(kins="trivkins coordinates=xyza kinstype=BOTH", keys="ROTARY_TABLE = A"), ("described", km.SLIDES, table_a, [], None)),
        ("... with ROTARY_XYZ = TIP: X Y Z the tip", ini(keys="ROTARY_TABLE = A\nROTARY_XYZ = tip"), ("described", km.TIP, table_a, [], None)),
        ("the lines of sim.gmoccapy-xyzac-tables: A on the bed, C on A, both through a point in machine coordinates",
         ini("X Y Z A C", "trivkins coordinates=xyzac", keys=die),
         ("described", km.SLIDES, [("A", X, (300.0, 200.0, -100.0), 1.0), ("C", Z, (300.0, 200.0, -100.0), 1.0)], [], None)),
        ("ROTARY_HEAD = A with a comment behind it, a slanted axis by three numbers, the gauge point its place",
         ini(keys="ROTARY_HEAD = A   ; the head\nROTARY_A = 0, 3, 4"), ("described", km.SLIDES, [], [("A", (0.0, 0.6, 0.8), (0.0, 0.0, 0.0), 1.0)], None)),
        ("a table and a head, the keys in [KMOTION]", ini("XYZBC", "trivkins coordinates=xyzbc", kmotion="ROTARY_TABLE = C\nROTARY_HEAD = B"),
         ("described", km.SLIDES, [("C", Z, G54, 1.0)], [("B", Y, (0.0, 0.0, 0.0), 1.0)], None)),
    ]
    for name, text, want in cases:
        got = shown(text)
        report(name + ("" if got == want else ": %r, not %r" % (got, want)), got == want)
    refuses("the one letter machine held against KMotionCNC's rule", not shown(ini()) == ("KMotionCNC", km.TIP, [], KMOTIONCNC_HEAD, None))
    plain = stock_part("[TRAJ]\nCOORDINATES = X Y Z\n")
    report("no rotary letter: no rotary axes, and nothing to say", not plain.settings.rotary and plain.settings.rotary_letters == ""
           and plain.source.hint() is None and not plain.settings.problems)

    # what cannot be taken is said, and the description is not used
    def problems(text):
        part = stock_part(text)
        return part.settings.problems, part.source.kind, part.settings
    two = dict(coords="X Y Z A C", kins="trivkins coordinates=xyzac")
    for name, text, said, kind in (
        ("ROTARY_TABLE with a letter the machine does not have", ini(keys="ROTARY_TABLE = A D", **two),
         [SAID_LETTERS % ("ROTARY_TABLE", "A D", "A C", "from the machine to the work")], "KMotionCNC"),
        ("a letter in ROTARY_TABLE and in ROTARY_HEAD", ini(keys="ROTARY_TABLE = A C\nROTARY_HEAD = C", **two),
         [SAID_LETTERS % ("ROTARY_HEAD", "C", "A C", "from the ram to the spindle")], "KMotionCNC"),
        ("ROTARY_TABLE = B on a machine with A alone: the one letter's table stays", ini(keys="ROTARY_TABLE = B"),
         [SAID_LETTERS % ("ROTARY_TABLE", "B", "A", "from the machine to the work")], "one table"),
        ("a ROTARY_A that is no direction", ini(keys="ROTARY_TABLE = A C\nROTARY_A = W 1 2", **two), [SAID_AXIS % ("A", "W 1 2")], "KMotionCNC"),
        ("a point of two numbers", ini(keys="ROTARY_TABLE = A\nROTARY_A = X 1 2"), [SAID_AXIS % ("A", "X 1 2")], "one table"),
        ("a direction of nan", ini(keys="ROTARY_TABLE = A\nROTARY_A = nan nan nan"), [SAID_AXIS % ("A", "nan nan nan")], "one table"),
        ("a point at infinity", ini(keys="ROTARY_A = X inf 0 0"), [SAID_AXIS % ("A", "X inf 0 0")], "one table"),
        ("a point too large to be a number", ini(keys="ROTARY_TABLE = A C\nROTARY_C = Z 1e999 0 0", **two),
         [SAID_AXIS % ("C", "Z 1e999 0 0")], "KMotionCNC"),
        ("ROTARY_XYZ = WORK: taken as AUTO", ini(keys="ROTARY_XYZ = WORK"), [SAID_XYZ % "WORK"], "one table"),
        ("GEOMETRY = -XYZ mirrors", ini(display="GEOMETRY = -XYZ"), [SAID_GEOMETRY % "-XYZ"], "one table"),
        ("GEOMETRY = XYZ!A turns the drawn path", ini(display="GEOMETRY = XYZ!A"), [SAID_GEOMETRY % "XYZ!A"], "one table"),
        ("GEOMETRY = XZ lacks Y", ini(display="GEOMETRY = XZ"), [SAID_GEOMETRY % "XZ"], "one table"),
        ("GEOMETRY = XZ on a lathe: nothing said", ini(display="GEOMETRY = XZ\nLATHE = 1"), [], "KMotionCNC"),
        ("GEOMETRY = XYZ-A (sim.xyzac-trt's) and AXIS's XYZABCUVW move nothing", ini(display="GEOMETRY = XYZ-A") + ini(display="GEOMETRY = XYZABCUVW"),
         [], "one table"),
        ("STOCK_ANGLE = 0.1: the nearest end of its range", ini(keys="STOCK_ANGLE = 0.1"),
         ["STOCK_ANGLE in the ini file is 0.1: it takes 0.25 to 10 degrees, and 0.25 is used"], "one table"),
        ("STOCK_ANGLE = 30", ini(keys="STOCK_ANGLE = 30"), ["STOCK_ANGLE in the ini file is 30: it takes 0.25 to 10 degrees, and 10 is used"], "one table"),
        ("STOCK_ANGLE = fine: no number", ini(keys="STOCK_ANGLE = fine"), ["STOCK_ANGLE in the ini file is not a number: 'fine'"], "one table"),
    ):
        got, got_kind, _ = problems(text)
        report("%s%s" % (name, "" if got == said and got_kind == kind else ": %r, %s" % (got, got_kind)), got == said and got_kind == kind)
    angles = [problems(ini(keys=k))[2].angle for k in ("", "STOCK_ANGLE = 5", "STOCK_ANGLE = 0.1", "STOCK_ANGLE = 30", "STOCK_ANGLE = fine")]
    report("STOCK_ANGLE: 2 degrees unless the ini file says, within 0.25 to 10 (%s)" % angles, angles == [2.0, 5.0, 0.25, 10.0, 2.0])
    unfinite = [problems(ini(keys="ROTARY_A = " + v))[2].rotary_axis["A"] for v in ("nan nan nan", "X nan 0 0", "X inf 0 0", "-inf 0 0")]
    report("a ROTARY_A with a number that is not finite is not kept (%s)" % unfinite, unfinite == [""] * 4)
    refuses("ROTARY_A = X 1e3 0 0 held for one that is not finite", not problems(ini(keys="ROTARY_A = X 1e3 0 0"))[2].rotary_axis["A"] == "")

    # STOCK_ANGLE and STOCK_PIECE reach the pieces of a program.  A turn of 90 degrees, which
    # LinuxCNC's renderer hands over in 10 steps of 9 degrees: 5 pieces a step at 2 degrees, 2 at
    # 5, 1 at 10.  And a feed of 10 mm: 8 pieces of 0.05 inch, 2 of 5 mm
    def pieces(keys):
        rec, kinds, lines = record_mm([[0, 0, 5, 0], [0, 0, 5, 90], [10, 0, 5, 90]], [0, 1, 1], [1, 2, 3])
        part = stock_part(ini(keys=keys))
        part.load_program(Canon(Geom(rec, kinds, lines, "XYZA")), Stat(mm=True))
        return len(rec), int((part._lines == 2).sum()), int((part._lines == 3).sum())
    got = [pieces(k) for k in ("", "STOCK_ANGLE = 5", "STOCK_ANGLE = 10", "STOCK_PIECE = 5")]
    report("the ini file's STOCK_ANGLE and STOCK_PIECE cut the program: (vertices, poses of a 90 degree turn, poses of a 10 mm feed) with "
           "neither, STOCK_ANGLE = 5, STOCK_ANGLE = 10, STOCK_PIECE = 5 mm: %s" % got,
           got == [(12, 50, 8), (12, 20, 8), (12, 10, 8), (12, 50, 2)])

    # what the ini file has wrong reaches the GUI's own messages: the timer hands each to notify, once
    wrong = stock_part(ini(keys="ROTARY_TABLE = B\nROTARY_A = W 1 2\nROTARY_XYZ = WORK", display="GEOMETRY = -XYZ"))
    told = []
    wrong.notify = told.append
    for _ in range(3):
        wrong.tick()
    want = sorted([SAID_LETTERS % ("ROTARY_TABLE", "B", "A", "from the machine to the work"), SAID_AXIS % ("A", "W 1 2"), SAID_XYZ % "WORK",
                   SAID_GEOMETRY % "-XYZ"])
    right = stock_part(ini())
    told_right = []
    right.notify = told_right.append
    right.tick()
    report("four things wrong in the ini file (ROTARY_TABLE, ROTARY_A, ROTARY_XYZ, GEOMETRY) are given to the GUI's messages by the timer, "
           "each once in three calls (%d given); nothing where the ini file is right (%d)" % (len(told), len(told_right)),
           sorted(told) == want and told_right == [])

    # lengths: the points stay as written and the model follows the machine's unit
    part = stock_part(ini("X Y Z A C", "trivkins coordinates=xyzac", keys=die))
    in_mm = np.array(part.source.machine.table[0].point)
    tiny = Geom(np.zeros((2, 9)), [3, 0], [1, 1], "XYZAC")
    part.sync(types.SimpleNamespace(stat=Stat(mm=False), canon=Canon(tiny), lp=None))      # the status says: an inch machine
    in_inch = np.array(part.source.machine.table[0].point)
    report("the die's axis point 300 200 -100: %s inches on a metric machine; when the status says the machine counts in inches, %s"
           % (np.round(in_mm, 4), in_inch), np.allclose(in_mm, np.array([300.0, 200.0, -100.0]) * MM, atol=1e-12)
           and np.allclose(in_inch, [300.0, 200.0, -100.0], atol=1e-12))

    # the point of an axis at ORIGIN is the work origin of the load: the g5x offset, and the g92
    # offset turned with the program.  By hand: G54 at 100 50 30, a G92 of 10 0 5 and the program
    # turned by 90 degrees put the program's origin at 100 + 0, 50 + 10, 30 + 5
    def axis_point(part):
        return tuple(float(v) for v in np.round(part.source.machine.table[0].point / MM, 9))
    rec, kinds, lines = record_mm([[100, 50, 40, 0], [110, 50, 40, 90]], [0, 1], [1, 2])
    canon = Canon(Geom(rec, kinds, lines, "XYZA"))
    part = stock_part(ini())
    at_load = Stat(mm=True, g5x_offset=G54 + (0.0,) * 6, g92_offset=(10.0, 0.0, 5.0) + (0.0,) * 6, rotation_xy=90.0)
    part.sync(types.SimpleNamespace(stat=at_load, canon=canon, lp=None))
    first, tips = axis_point(part), np.array(part._poses.tips)
    report("the one letter machine's axis goes through the work origin of the load: G54 at 100 50 30 with a G92 of 10 0 5 and the "
           "program turned by 90 degrees is %s" % (first,), first == (100.0, 60.0, 35.0))
    later = Stat(mm=True, g5x_offset=(250.0, 80.0, 30.0) + (0.0,) * 6)          # the program selected another work offset as it ran
    part.sync(types.SimpleNamespace(stat=later, canon=canon, lp=None))
    part.refeed("the check")
    report("the same program given again under another work offset (it selected one as it ran, and then the tool table changed): "
           "the axis stays where the load put it, and so do the poses", axis_point(part) == first and np.array_equal(part._poses.tips, tips))
    part.sync(types.SimpleNamespace(stat=later, canon=Canon(Geom(rec, kinds, lines, "XYZA")), lp=None))
    report("read again by the GUI under that offset (a new canon): the axis goes through it, %s, and the poses are others"
           % (axis_point(part),), axis_point(part) == (250.0, 80.0, 30.0) and not np.array_equal(part._poses.tips, tips))

    # a program without a move (the ini file's block alone is drawn then): the axis goes through
    # the work origin of that load too, not through the machine's origin
    part = stock_part(ini(keys="STOCK_BOX = 90 40 20 140 60 40"))
    unloaded = axis_point(part)
    part.sync(types.SimpleNamespace(stat=Stat(mm=True, g5x_offset=G54 + (0.0,) * 6), canon=Canon(Geom(np.zeros((0, 9)), [], [], "XYZA")), lp=None))
    report("a program without moves, the ini file's block and G54 at 100 50 30: the table's axis goes through %s (before any load: %s)"
           % (axis_point(part), unloaded), axis_point(part) == G54 and part._lines is None and part._box is not None)
    refuses("the axis where it is before any load, through the machine's origin", not unloaded == G54)

    # a canon that comes while its program runs (gmoccapy reads the program again at a pause): the
    # run goes on with the poses it has; given again later, that canon's record is mapped about
    # the origin of that canon's load, not about the one before
    file = "/home/user/nc_files/part.ngc"
    seen = lambda stat, canon: types.SimpleNamespace(stat=stat, canon=canon, lp=None)
    part = stock_part(ini())
    part.sync(seen(Stat(mm=True, g5x_offset=G54 + (0.0,) * 6, file=file), canon))
    run = Stat(mm=True, g5x_offset=(250.0, 80.0, 30.0) + (0.0,) * 6, file=file).at(2, (105.0, 50.0, 40.0, 45.0))
    part.sync(seen(run, canon))
    again = Canon(Geom(rec, kinds, lines, "XYZA"))
    part.sync(seen(run, again))
    during = (part._running, axis_point(part), part._canon is again)
    part.sync(seen(Stat(mm=True, g5x_offset=(250.0, 80.0, 30.0) + (0.0,) * 6, file=file), again))
    part._ended_at -= 3.0
    part.refeed("the check")
    report("a canon that came during the run, under the work offset the program had selected: the run goes on about the first origin "
           "%s; given again after the run, its record is mapped about the origin of its own load, %s" % (during[1], axis_point(part)),
           during == (True, G54, True) and axis_point(part) == (250.0, 80.0, 30.0))

    # the model's own trigger, the place of the next stage's pins and types: when
    # MachineSource.refresh says the model is another, the timer gives the program again; during
    # a run not before its end, and the moments after it (a GUI reloads then) are left alone
    given, changed = [], [False]
    part.refeed = lambda why="": given.append(why) or True
    part.source.refresh = lambda stat=None, origin=None: changed.pop() if changed else False

    def ticks(stat, n=10):
        part._stat = stat
        for _ in range(n):
            part.tick()
        return list(given)
    quiet = ticks(later)
    changed.append(True)
    idle = ticks(later)
    changed.append(True)
    running = ticks(Stat(mm=True).at(2, (105.0, 50.0, 40.0, 45.0)), 20)
    ended = ticks(later, 20)
    part._ended_at -= 3.0
    after = ticks(later)
    report("the model's trigger: nothing is given again while the model stays; a change while idle gives the program again once; a change "
           "during a run not during it nor in the two seconds after its end, and then once (%d, %d, %d, %d, %d)"
           % tuple(len(g) for g in (quiet, idle, running, ended, after)),
           quiet == [] and idle == ["the machine model changed"] and running == idle and ended == idle and after == idle * 2)

    # said once a session, at the first program that turns a rotary axis
    def said_by(part, a, file="/home/user/nc_files/part.ngc"):
        rec, kinds, lines = record_mm([[0, 0, 5, 0], [10, 0, 5, a]], [0, 1], [1, 2])
        part.load_program(Canon(Geom(rec, kinds, lines, "XYZA")), Stat(mm=True, file=file))
        return [n for n in part._notices if "rotary" in n]
    part = stock_part(ini())
    steps = [said_by(part, 0.0), said_by(part, 90.0, "/usr/share/axis/images/axis.ngc"), said_by(part, 90.0), said_by(part, 45.0),
             said_by(part, 30.0, "/home/user/nc_files/another.ngc")]
    one = [SAID_ONE_TABLE % ("A", "X", THE_ORIGIN, "A")]
    report("the one letter machine: nothing at a program that does not turn A, nothing at the program AXIS opens by itself, then once, "
           "also when another program file follows: %s" % [len(s) for s in steps], steps == [[], [], one, one, one])
    part = stock_part(ini("X Y Z A B", "trivkins coordinates=xyzab"))
    rec, kinds, lines, _ = cp.renderer(np.array([[0, 0, 1, 0, 0, 0, 0, 0, 0], [1, 0, 1, 20, 30, 0, 0, 0, 0]], float), np.array([0, 1]), np.array([1, 2]))
    for name in ("part", "part", "another"):
        part.load_program(Canon(Geom(rec, kinds, lines, "XYZAB")), Stat(mm=True, file="/home/user/nc_files/%s.ngc" % name))
    report("two rotary letters: KMotionCNC's rule is said once, whatever program files follow",
           [n for n in part._notices if "rotary" in n] == [SAID_KMOTIONCNC % ("A B", "A B")])

    # a description that leaves out a rotary letter of the machine: said at the first program that turns it
    def left_out(coords, keys, programs):
        letters = coords.replace(" ", "")
        part = stock_part(ini(coords, "trivkins coordinates=" + letters.lower(), keys=keys))
        said = []
        for i, turn in enumerate(programs):
            pts = np.zeros((2, 9))
            pts[:, 2], pts[1, 0], pts[1, 3:6] = 1.0, 1.0, turn
            rec, kinds, lines, _ = cp.renderer(pts, np.array([0, 1]), np.array([1, 2]))
            part.load_program(Canon(Geom(rec, kinds, lines, letters)), Stat(mm=True, file="/home/user/nc_files/p%d.ngc" % i))
            said.append([n for n in part._notices if "leave out" in n])
        return said
    only_a, with_c, b_and_c = (40.0, 0.0, 0.0), (40.0, 0.0, 90.0), (0.0, 20.0, 90.0)
    got = left_out("X Y Z A C", "ROTARY_TABLE = A", [only_a, with_c, with_c])
    c = [SAID_LEFT_OUT % ("C", "C", "C")]
    report("X Y Z A C described as ROTARY_TABLE = A: nothing at a program that turns A alone; at the first that turns C it is said that "
           "C is left out, once: %s" % [len(g) for g in got], got == [[], c, c])
    got = left_out("X Y Z A B C", "ROTARY_TABLE = A", [b_and_c])
    report("two letters left out, both turned", got == [[SAID_LEFT_OUT % ("B C", "B C", "B C")]])
    got = left_out("X Y Z A C", "ROTARY_TABLE = A C", [with_c]) + left_out("X Y Z A C", "", [with_c])
    report("nothing of it where the description names every letter, or where nothing is described", got == [[], []])


# ------------------------------------------------------------------------------- 7, the kinematics modules
# What the design words for them (section 3.3, messages 2 and 3), and this build's own words for
# ROTARY_XYZ = SLIDES on a machine that has no slides to show
SAID_PINS = ("the pins of %s cannot be read (%s): its axes are taken through the machine's origin, and a cut made in slide "
             "coordinates is drawn in the wrong place. The axes can be given in the ini file (ROTARY_TABLE, ROTARY_A ...)")
SAID_TYPE = ("kinematics type %d of %s is not one the Cut Simulator knows (a user's own or tool kinematics): what the machine does "
             "under it is not cut")
SAID_SLIDES = ("ROTARY_XYZ in the ini file is SLIDES: the machine's slides can be shown where the ini file says which rotary axes "
               "turn the part and which the tool (ROTARY_TABLE, ROTARY_HEAD). The rotary axes are shown as with AUTO")
NO_HAL = "LinuxCNC's hal module cannot be used: check_follow: the real hal is not to be imported"
TRT = "xyzac-trt-kins sparm=identityfirst"                 # sim.xyzac-trt's [KINS] KINEMATICS: type 0 the identity, 1 TCP, 2 the user's
#: pins picked by hand, every one another number: a rot-point at 5 -3 2, offsets of 20 and 10
HAND = {"x-rot-point": 5.0, "y-rot-point": -3.0, "z-rot-point": 2.0, "x-offset": 20.0, "y-offset": 20.0, "z-offset": 10.0,
        "conventional-directions": False}


def hal_of(prefix, values, **more):
    """HAL as a dictionary: a module's pins by their full names, and whatever else is to be there."""
    return dict({"%s.%s" % (prefix, name): value for name, value in values.items()}, **more)


def seen(stat, canon=None):
    """A frame's context without a position logger: the parts read the status."""
    return types.SimpleNamespace(stat=stat, canon=canon, lp=None)


def probe_pairs(name):
    """(tip snapshot, identity snapshot) of the probe's file at the same joints and tool offset,
    for every snapshot under the tip type (kinematics type 1 on both sim machines) with a rotary
    axis not at zero."""
    snaps = probe(name)
    return [(t, next(s for s in snaps if s["kins_type"] == 0 and np.allclose(s["joints"], t["joints"]) and s["tool_offset"] == t["tool_offset"]))
            for t in snaps if t["kins_type"] == 1 and any(t["joints"][3:])]


def probe_off(name, kins, coords, unit="mm", change=None, by_hal=False):
    """How far (mm) the Stock's matrix leaves a tip snapshot's point - the tool tip on the work,
    the position less the tool offset under the tip type - from where its identity snapshot has
    the upright tool's tip in the machine, with the machine standing as the identity snapshot
    says and the module's pins as HAL had them: the largest over the file's pairs, and how many
    pairs.  inf where the Stock is not turned at all.  unit "inch": the same machine counted in
    inches - pins, positions and tool offsets.  change(pins): another HAL.  by_hal: the status
    has no kinematics type, HAL's kinstype.is-N pins say it."""
    k = 1.0 if unit == "mm" else MM
    worst, pairs = 0.0, probe_pairs(name)
    for t, s in pairs:
        pins = {n: (v if isinstance(v, bool) else v * k) for n, v in s["pins"].items()}
        if change:
            change(pins)
        more = {}
        if by_hal:
            pins.update({"kinstype.is-0": s["kins_type"] == 0, "kinstype.is-1": s["kins_type"] == 1})
        else:
            more["kins_type"] = s["kins_type"]
        part = stock_part(ini(coords, kins, units=unit), pins)
        position = tuple(v * k for v in s["position"][:3]) + tuple(s["position"][3:]) + (0.0,) * 3
        part.sync(seen(Stat(mm=unit == "mm", position=position, actual_position=position,
                            tool_offset=tuple(v * k for v in s["tool_offset"]) + (0.0,) * 6, **more)))
        m = part.stock_matrix()
        if m is None:
            return float("inf"), len(pairs)
        on_work = np.subtract(t["position"][:3], t["tool_offset"]) * MM
        in_machine = np.subtract(s["position"][:3], s["tool_offset"]) * MM
        worst = max(worst, float(np.abs((m @ np.r_[on_work, 1.0])[:3] - in_machine).max()) / MM)
    return worst, len(pairs)


def part7_modules():
    print("7  ... and LinuxCNC's kinematics modules: the machine from the module's pins, X Y Z by the kinematics type")
    slanted = [("A", X, (5.0, 17.0, 12.0), -1.0), ("C", Z, (5.0, -3.0, 12.0), -1.0)]
    # (a) which machine: the design's table of the modules (section 2.3), pin by pin, read by hand
    trt_hal = hal_of("xyzac-trt-kins", HAND)
    cases = [
        ("xyzac-trt-kins: table A about X through the rot-point moved by y-offset and z-offset, on it table C about Z through the "
         "rot-point moved by z-offset, neither conventional; type 0 the slides (sparm=identityfirst)",
         ini("X Y Z A C", TRT), trt_hal, ("module", km.SLIDES, slanted, [], None)),
        ("the same without sparm: type 0 is the tool tip", ini("X Y Z A C", "xyzac-trt-kins"), trt_hal, ("module", km.TIP, slanted, [], None)),
        ("the pin conventional-directions true: both axes turn the other way", ini("X Y Z A C", TRT),
         hal_of("xyzac-trt-kins", dict(HAND, **{"conventional-directions": True})),
         ("module", km.SLIDES, [("A", X, (5.0, 17.0, 12.0), 1.0), ("C", Z, (5.0, -3.0, 12.0), 1.0)], [], None)),
        ("xyzbc-trt-kins: table B about Y through the rot-point moved by x-offset and z-offset, C on it",
         ini("X Y Z B C", "xyzbc-trt-kins"), hal_of("xyzbc-trt-kins", HAND),
         ("module", km.TIP, [("B", Y, (25.0, -3.0, 12.0), -1.0), ("C", Z, (5.0, -3.0, 12.0), -1.0)], [], None)),
        ("xyzab_tdr_kins: table B about Y through the rot-point, on it table A about X z-offset higher, both conventional; type 0 the slides",
         ini("X Y Z A B", "xyzab_tdr_kins"), hal_of("xyzab_tdr_kins", HAND),
         ("module", km.SLIDES, [("B", Y, (5.0, -3.0, 2.0), 1.0), ("A", X, (5.0, -3.0, 12.0), 1.0)], [], None)),
        ("ROTARY_XYZ = TIP on a module: its axes from the pins, X Y Z the tip whatever the type",
         ini("X Y Z A C", TRT, keys="ROTARY_XYZ = TIP"), trt_hal, ("module", km.TIP, slanted, [], None)),
        ("ROTARY_XYZ = SLIDES on a module: X Y Z the slides (and nothing to say)",
         ini("X Y Z A C", "xyzac-trt-kins", keys="ROTARY_XYZ = SLIDES"), trt_hal, ("module", km.SLIDES, slanted, [], None)),
        # ... and what keeps KMotionCNC's rule
        ("kinematics on the KMotion side: KMotionCNC's rule also on a module with pins",
         ini("X Y Z A C", TRT, kmotion="MODE = board\nKINEMATICS = 5AxisTableAC.txt"), trt_hal, ("KMotionCNC", km.TIP, [], KMOTIONCNC_HEAD, None)),
        ("maxkins (build 3): table C about Z through the machine's origin, head B about Y pivot-length above the gauge point, "
         "reversed while conventional-directions is not set; one type, the tip",
         ini("X Y Z B C", "maxkins"), hal_of("maxkins", {"pivot-length": 150.0, "conventional-directions": 0.0}),
         ("module", km.TIP, [("C", Z, (0.0, 0.0, 0.0), 1.0)], [("B", Y, (0.0, 0.0, 150.0), -1.0)], None)),
        ("... and with conventional-directions B turns the conventional way",
         ini("X Y Z B C", "maxkins"), hal_of("maxkins", {"pivot-length": 150.0, "conventional-directions": 1.0}),
         ("module", km.TIP, [("C", Z, (0.0, 0.0, 0.0), 1.0)], [("B", Y, (0.0, 0.0, 150.0), 1.0)], None)),
        ("5axiskins (build 3): the head of the design's table, C on the ram about Z and under it B about Y the left-handed way, "
         "both through the pivot; type 0 the tip", ini("X Y Z B C W", "5axiskins"), {"5axiskins.pivot-length": 250.0},
         ("module", km.TIP, [], [("C", Z, (0.0, 0.0, 250.0), 1.0), ("B", Y, (0.0, 0.0, 250.0), -1.0)], None)),
        ("xyzacb_trsrn (build 4): table A about X through (0, y-rot-axis, z-rot-axis); on the ram C about Z through the pivot, "
         "under it B about the slanted (0, sin 55, cos 55) through the same point; type 0 the slides",
         ini("X Y Z A B C", "xyzacb_trsrn"), hal_of("xyzacb_trsrn_kins", NUTATING_ACB),
         ("module", km.SLIDES, [("A", X, (0.0, -1000.0, -2000.0), 1.0)],
          [("C", Z, (0.0, 50.0, 120.0), 1.0), ("B", (0.0, NUT_S, NUT_C), (0.0, 50.0, 120.0), 1.0)], None)),
        ("xyzbca_trsrn (build 4): table B about Y through (x-rot-axis, 0, z-rot-axis); C through the pivot, under it A about "
         "(sin 55, 0, cos 55)", ini("X Y Z A B C", "xyzbca_trsrn"), hal_of("xyzbca_trsrn_kins", NUTATING_BCA),
         ("module", km.SLIDES, [("B", Y, (1000.0, 0.0, -2000.0), 1.0)],
          [("C", Z, (50.0, 0.0, 120.0), 1.0), ("A", (NUT_S, 0.0, NUT_C), (50.0, 0.0, 120.0), 1.0)], None)),
        ("... and the same with x-offset 7, y-offset 13 (LinuxCNC's sample checked so): C's line moves by them, B's does not",
         ini("X Y Z A B C", "xyzacb_trsrn"), hal_of("xyzacb_trsrn_kins", dict(NUTATING_ACB, **{"x-offset": 7.0, "y-offset": 13.0})),
         ("module", km.SLIDES, [("A", X, (0.0, -1000.0, -2000.0), 1.0)],
          [("C", Z, (7.0, 63.0, 120.0), 1.0), ("B", (0.0, NUT_S, NUT_C), (0.0, 50.0, 120.0), 1.0)], None)),
    ]
    for name, text, hal, want in cases:
        got = shown(text, hal)
        report(name + ("" if got == want else ": %r, not %r" % (got, want)), got == want)
    refuses("the trunnion's axes with y-offset and z-offset the other way round",
            not shown(ini("X Y Z A C", TRT), hal_of("xyzac-trt-kins", dict(HAND, **{"y-offset": 10.0, "z-offset": 20.0}))) == cases[0][3])
    # the list a module is taken into (PIN_MODULES): one taken out of it is shown by KMotionCNC's rule again
    listed = KS.PIN_MODULES
    KS.PIN_MODULES = tuple(m for m in listed if m != "5axiskins")
    try:
        got = shown(ini("X Y Z B C", "5axiskins"), {"5axiskins.pivot-length": 250.0})
    finally:
        KS.PIN_MODULES = listed
    want = ("KMotionCNC", km.TIP, [], KMOTIONCNC_HEAD, SAID_KMOTIONCNC % ("B C", "B C"))
    report("which modules are shown from their pins is a list (PIN_MODULES, the three table modules, the two head modules and the two "
           "with a nutating head): 5axiskins taken out of it is shown by KMotionCNC's rule%s" % ("" if got == want else ": %r" % (got,)),
           got == want and listed == ("xyzac-trt-kins", "xyzbc-trt-kins", "xyzab_tdr_kins", "5axiskins", "maxkins", "xyzacb_trsrn",
                                      "xyzbca_trsrn"))

    # (b) the machine's unit: the pins are machine units, the model inches
    def first_point(units, stat=None):
        part = stock_part(ini("X Y Z A C", TRT, units=units), dict(trt_hal))
        if stat is not None:
            part.sync(seen(stat, Canon(Geom(np.zeros((2, 9)), [3, 0], [1, 1], "XYZAC"))))
        return np.array(part.source.machine.table[0].point), machine_of(part)[2]
    mm_point, mm_axes = first_point("mm")
    inch_point, inch_axes = first_point("inch")
    told_mm, _ = first_point("inch", Stat(mm=True))
    report("the same pins on a metric and on an inch machine: A's point 5 17 12 is %s inches on the one and %s on the other; and when "
           "the ini file says inch and the status mm, %s" % (np.round(mm_point, 4), inch_point, np.round(told_mm, 4)),
           np.allclose(mm_point, np.array([5.0, 17.0, 12.0]) / 25.4, atol=1e-12) and np.allclose(inch_point, [5.0, 17.0, 12.0], atol=1e-12)
           and mm_axes == slanted and inch_axes == slanted and np.allclose(told_mm, np.array([5.0, 17.0, 12.0]) / 25.4, atol=1e-12))
    refuses("the inch machine's point held for the metric machine's", not np.allclose(inch_point, mm_point, atol=1e-3))

    # (c) the whole way against a running LinuxCNC: the probe's two sim machines, pins as HAL had them
    trt_off, n_trt = probe_off("live-trt.json", TRT, "X Y Z A C")
    tdr_off, n_tdr = probe_off("live-tdr.json", "xyzab_tdr_kins", "X Y Z A B")
    report("the Stock's matrix from the module's pins, under the identity type: for %d status snapshots of a running LinuxCNC on "
           "xyzac-trt-kins and %d on xyzab_tdr_kins the tool tip on the work (what the tip type showed at the same joints) is taken "
           "to the point the status shows, within %.0e mm" % (n_trt, n_tdr, max(trt_off, tdr_off)),
           n_trt >= 5 and n_tdr >= 5 and max(trt_off, tdr_off) < 1e-9)
    inch_off = max(probe_off("live-trt.json", TRT, "X Y Z A C", "inch")[0], probe_off("live-tdr.json", "xyzab_tdr_kins", "X Y Z A B", "inch")[0])
    hal_off = max(probe_off("live-trt.json", TRT, "X Y Z A C", by_hal=True)[0], probe_off("live-tdr.json", "xyzab_tdr_kins", "X Y Z A B", by_hal=True)[0])
    report("the same two machines counted in inches (pins, positions, tool offsets): the same picture, within %.0e mm; and with a "
           "status that has no kinematics type, the type by HAL's kinstype.is-N pins: within %.0e mm" % (inch_off, hal_off),
           inch_off < 1e-9 and hal_off < 1e-9)
    wrong = (probe_off("live-trt.json", TRT, "X Y Z A C", change=lambda p: p.update({"xyzac-trt-kins.z-offset": 0.0}))[0],
             probe_off("live-trt.json", TRT, "X Y Z A C", change=lambda p: p.update({"xyzac-trt-kins.conventional-directions": True}))[0],
             probe_off("live-tdr.json", "xyzab_tdr_kins", "X Y Z A B", change=lambda p: p.update({"xyzab_tdr_kins.y-rot-point": 0.0}))[0],
             probe_off("live-trt.json", "xyzac-trt-kins", "X Y Z A C")[0],
             probe_off("live-trt.json", TRT, "X Y Z A C", "mm", lambda p: p.update({n: v / 25.4 for n, v in p.items() if not isinstance(v, bool)}))[0])
    refuses("another z-offset (%.0f mm off), the trunnion conventional (%.0f mm), the two tables' rot-point moved (%.0f mm), "
            "xyzac-trt-kins read without its sparm (type 0 taken for the tip: %s), inch numbers on the metric machine (%.0f mm)" % wrong,
            min(wrong) > 1.0)
    # ... and under the tip type the Stock stands still
    stands = []
    for name, kins, coords in (("live-trt.json", TRT, "X Y Z A C"), ("live-tdr.json", "xyzab_tdr_kins", "X Y Z A B")):
        for t, _ in probe_pairs(name):
            part = stock_part(ini(coords, kins), dict(t["pins"]))
            position = tuple(t["position"]) + (0.0,) * 3
            part.sync(seen(Stat(mm=True, position=position, actual_position=position, tool_offset=tuple(t["tool_offset"]) + (0.0,) * 6, kins_type=1)))
            stands.append(part.stock_matrix() is None and part._live.mode == km.TIP and part._live.type == 1)
    report("under the tip type (kinematics type 1 on both) the Stock stands still at all %d of them: X Y Z are the tip on the work" % len(stands),
           len(stands) >= 10 and all(stands))

    # (d) a description in the ini file wins over the pins, and that is logged once
    die = "ROTARY_TABLE = A C\nROTARY_A = X 300 200 -100\nROTARY_C = Z 300 200 -100"
    asked = []

    def hal(name):
        asked.append(name)
        return dict(trt_hal, **{"kinstype.is-0": True})[name]
    before = len(LOG.lines)
    part = stock_part(ini("X Y Z A C", TRT, keys=die), hal)
    part.sync(seen(Stat(mm=True), Canon(Geom(np.zeros((2, 9)), [3, 0], [1, 1], "XYZAC"))))
    for _ in range(30):
        part.tick()
    logged = [line for line in LOG.lines[before:] if "in place of the pins of xyzac-trt-kins" in line]
    want = ("described", km.SLIDES, [("A", X, (300.0, 200.0, -100.0), 1.0), ("C", Z, (300.0, 200.0, -100.0), 1.0)], [], None)
    report("a description on xyzac-trt-kins: the described axes, none of the module's pins is read in a load and 30 calls of the "
           "timer (%d reads, all of the kinematics type), and that it stands in place of the pins is logged %d time"
           % (len(asked), len(logged)), machine_of(part) == want and len(logged) == 1 and asked and set(asked) == {"kinstype.is-0"})
    asked = []
    part = stock_part(ini("X Y Z A C", TRT), hal)
    refuses("the same ini file without its ROTARY_ lines held for a described machine (it reads the module's six pins)",
            not (part.source.kind == "described" or not any(name.startswith("xyzac-trt-kins.") for name in asked)))
    by_type = []
    for keys, number in ((die, 0), (die, 1), (die + "\nROTARY_XYZ = SLIDES", 1), (die + "\nROTARY_XYZ = TIP", 0)):
        part = stock_part(ini("X Y Z A C", TRT, keys=keys), {})
        part.sync(seen(Stat(mm=True, kins_type=number)))
        by_type.append(part._live.mode)
    report("the described machine on that module goes by the module's types (0 the slides, 1 the tip) unless ROTARY_XYZ says: %s" % by_type,
           by_type == [km.SLIDES, km.TIP, km.SLIDES, km.TIP])

    # (e) pins that cannot be read: said once, the axes through the machine's origin, and nothing raised
    report("until here no machine has asked for LinuxCNC's hal module: every one that reads pins was handed them, and the others "
           "read none", "hal" not in NoLinuxCNC.asked)
    through_origin = ("module", km.SLIDES, [("A", X, (0.0, 0.0, 0.0), -1.0), ("C", Z, (0.0, 0.0, 0.0), -1.0)], [], None)

    def unread(pins, loads=2):
        part = stock_part(ini("X Y Z A C", TRT), pins)
        told = []
        part.notify = told.append
        for k in range(loads):
            part.sync(seen(Stat(mm=True, file="/home/user/nc_files/p%d.ngc" % k), Canon(Geom(np.zeros((2, 9)), [3, 0], [1, 1], "XYZAC"))))
            for _ in range(25):
                part.tick()
        return machine_of(part), [m for m in told if m.startswith("the pins of")]   # (the made-up programs have no file: that is said too)
    got, told = unread(None)
    report("LinuxCNC's hal module cannot be had: the trunnion's axes through the machine's origin, and the design's message 2 given "
           "to the GUI once in two loads and 50 calls of the timer%s" % ("" if told == [SAID_PINS % ("xyzac-trt-kins", NO_HAL)] else ": %r" % told),
           got == through_origin and told == [SAID_PINS % ("xyzac-trt-kins", NO_HAL)])
    again = unread(None)
    report("... and the module is asked for once, not at every read (%d time in all)" % NoLinuxCNC.asked.count("hal"),
           NoLinuxCNC.asked.count("hal") == 1 and again[0] == through_origin)

    def one_missing(name):                                     # HAL as the live probe saw it answer for a pin that is not there
        if name == "xyzac-trt-kins.z-offset":
            raise RuntimeError("get_value: %s: not found" % name)
        return trt_hal[name]
    got, told = unread(one_missing)
    report("one pin of the six is not there: none is taken (every axis through the origin, not conventional), said with HAL's own words",
           got == through_origin and told == [SAID_PINS % ("xyzac-trt-kins", "get_value: xyzac-trt-kins.z-offset: not found")])
    odd = [unread(lambda name: "twenty"), unread(lambda name: None), unread(lambda name: {}[name])]
    report("a pin that is no number, a reader that answers nothing, one that raises a KeyError: the same machine, the same message "
           "naming the first pin, and no exception",
           all(got == through_origin and len(t) == 1 and t[0].startswith("the pins of xyzac-trt-kins cannot be read (")
               and "xyzac-trt-kins.x-rot-point" in t[0] for got, t in odd))
    got, told = unread(dict(trt_hal))
    refuses("a trunnion whose pins are all there held for one whose pins cannot be read", not (got == through_origin or told))
    # the Stock's own way to HAL is hal.get_value(name): a stand-in of LinuxCNC's hal module in its place
    calls, fake, kept = [], types.ModuleType("hal"), KS._hal

    def get_value(name):
        calls.append(name)
        if name not in trt_hal:
            raise RuntimeError("get_value: %s: not found" % name)
        return trt_hal[name]
    fake.get_value = get_value
    KS._hal, sys.modules["hal"] = None, fake
    try:
        got = shown(ini("X Y Z A C", TRT))
    finally:
        KS._hal = kept
        del sys.modules["hal"]
    six = ["xyzac-trt-kins." + name for name in ("x-rot-point", "y-rot-point", "z-rot-point", "y-offset", "z-offset", "conventional-directions")]
    report("with LinuxCNC's hal module at hand (a stand-in here) the Stock reads through hal.get_value, pin by pin: the trunnion of the "
           "pins, the module's six asked for at each of two reads", got == cases[0][3] and [c for c in calls if c.startswith("xyzac")] == six * 2)

    # (f) the pins are read at every load and once a second; a change is drawn at once and the
    # program mapped again when they have stood for two reads.  The program: the joints of the
    # probe's poses 1 and 3 under the identity type; its tips on the work are what the probe saw
    # under the tip type at those joints
    pairs = [(t, s) for t, s in probe_pairs("live-trt.json") if not any(t["tool_offset"])]
    points = np.zeros((1 + len(pairs), 9))
    for k, (_, s) in enumerate(pairs):
        points[k + 1, :3], points[k + 1, 3:6] = np.multiply(s["position"][:3], MM), s["position"][3:]
    rec, kinds, lines, _ = cp.renderer(points, np.zeros(len(points), int), np.arange(1, len(points) + 1))
    on_work = np.array([t["position"][:3] for t, _ in pairs])
    file = "/home/user/nc_files/trunnion.ngc"

    def tips_off(part):
        """How far (mm) the poses that stand on the program's two poses are from the probe's tips on the work."""
        ends = cp.ends_of(part._poses.vertex)
        at = ends[[int(np.nonzero(lines == k + 2)[0][-1]) for k in range(len(pairs))]]
        return float(np.abs(np.asarray(part._poses.tips, float)[at] / MM - on_work).max())
    pins = dict(TRT_PINS, **{"xyzac-trt-kins.y-offset": 0.0, "xyzac-trt-kins.z-offset": 0.0})
    reads = []

    def hal(name):
        reads.append(name)
        return pins[name]
    part = stock_part(ini("X Y Z A C", TRT), hal)
    idle = Stat(mm=True, kins_type=0, file=file)
    canon = Canon(Geom(rec, kinds, lines, "XYZAC"), [Tool(1, 6.0)])
    part.sync(seen(idle, canon))
    given, refeed = [], part.refeed
    part.refeed = lambda why="": given.append(why) or refeed(why)

    def ticks(n, stat=None):
        """n calls of the timer with the machine as stat says (None: idle); how often the program has been given again."""
        part._stat = idle if stat is None else stat
        for _ in range(n):
            part.tick()
        return len(given)
    quiet, wrong_by = ticks(30), tips_off(part)
    read_then = len(reads)
    pins.update(TRT_PINS)                                      # the panel sets the pins (sim.xyzab-tdr's did so a second after the start)
    seen_at = [ticks(10), round(float(part.source.machine.table[0].point[1]) / MM, 9), ticks(10), ticks(10), ticks(30)]
    report("pins that change after the load (y-offset and z-offset from 0 to the sim's 20 and 10): nothing is given again while they "
           "stand (30 calls of the timer, %d); the read that finds the change turns the model at once (A's axis at Y %g) and gives "
           "nothing (%d), nor does the next (%d); the second read that finds them as they were gives the program again, once (%d, "
           "and %d after 30 calls more)" % (quiet, seen_at[1], seen_at[0], seen_at[2], seen_at[3], seen_at[4]),
           quiet == 0 and seen_at == [0, 20.0, 0, 1, 1] and given == ["the machine model changed"] and KS.STILL_READS == 2)
    report("the timer reads the module's six pins once in ten calls, a second (60 reads in the 60 calls after the change, with those of "
           "the load it gave: %d)" % (len(reads) - read_then), len(reads) - read_then == 6 * 6 + 6)
    right_by = tips_off(part)
    report("the program given again is mapped with the pins as they are now: its tips on the work are the ones the running LinuxCNC "
           "showed under its tip type, within %.0e mm (%.1f mm off with the pins of the load)" % (right_by, wrong_by),
           right_by < 1e-3 and wrong_by > 1.0)
    for k in range(5):                                         # a pin that is dragged: another value at every read
        pins["xyzac-trt-kins.x-rot-point"] = 1.0 + k
        dragged = ticks(10)
    stood = [ticks(10), ticks(10), ticks(30)]
    report("a pin that has another value at each of five reads gives nothing again (%d); when it stands, once (%s)" % (dragged - 1, stood),
           dragged == 1 and stood == [1, 2, 2])
    pins["xyzac-trt-kins.x-rot-point"] = 0.0
    run = Stat(mm=True, kins_type=0, file=file).at(2, tuple(points[1, :3] / MM) + tuple(points[1, 3:6]))
    during = ticks(40, run)
    ended = ticks(20)
    part._ended_at -= 3.0
    after = ticks(10)
    report("a pin changed while the program runs: nothing is given again during the run (%d), nor in the two seconds after its end "
           "(%d), and then once (%d)" % (during - 2, ended - 2, after - 2), (during, ended, after) == (2, 2, 3))
    pins["xyzac-trt-kins.z-rot-point"] = 7.0
    part.sync(seen(idle, Canon(Geom(rec, kinds, lines, "XYZAC"), [Tool(1, 6.0)])))
    at_load = round(float(part.source.machine.table[0].point[2]) / MM, 9)
    report("a pin changed and then a program loaded: the load reads the pins itself (A's axis at Z %g, the z-rot-point of 7 and the "
           "z-offset of 10), and the timer gives nothing again for it (%d)" % (at_load, ticks(40) - 3),
           at_load == 17.0 and ticks(1) == 3)

    # (g) the kinematics type in force, by each of its four sources, and what X Y Z are under it
    # (the design's table: with sparm=identityfirst 0 is the identity, 1 TCP, 2 the user's own;
    # without it 0 is TCP and 1 the identity).  Counted: the pins a frame asks HAL for
    def typed(stat_more, hal_more, kins=TRT, coords="X Y Z A C", prefix="xyzac-trt-kins", keys=""):
        part = stock_part(ini(coords, kins, keys=keys), hal_of(prefix, HAND, **hal_more))
        stat = Stat(mm=True, **stat_more)
        part.sync(seen(stat))
        before = part.source.reads
        part.sync(seen(stat))                                  # a frame; a new context, so a new sample
        frame_reads = part.source.reads - before
        part._ticks = 0
        part.tick()                                            # a call of the timer that is not a tenth ...
        tick_reads = part.source.reads - before - frame_reads
        part._ticks = 9
        part.tick()                                            # ... and one that is
        return (part._live.type, part._live.mode), frame_reads, tick_reads, part.source.reads - before - frame_reads - tick_reads
    sources = [
        ("the status's kins_type (LinuxCNC master) where it has one, HAL not asked for it (HAL here says 0)",
         typed({"kins_type": 1}, {"kinstype.is-0": True, "kinstype.is-1": False, "motion.kins-type": 0}), ((1, km.TIP), 0, 0, 6)),
        ("else HAL's kinstype.is-N, the first that is true",
         typed({}, {"kinstype.is-0": False, "kinstype.is-1": True, "kinstype.is-2": False, "motion.kins-type": 0}), ((1, km.TIP), 2, 2, 8)),
        ("... is-0 true: one read", typed({}, {"kinstype.is-0": True, "kinstype.is-1": False, "kinstype.is-2": False}), ((0, km.SLIDES), 1, 1, 7)),
        ("... is-2 true: the user's own kinematics, not known", typed({}, {"kinstype.is-0": False, "kinstype.is-1": False, "kinstype.is-2": True}),
         ((2, km.UNKNOWN), 3, 3, 9)),
        ("else HAL's motion.kins-type", typed({}, {"motion.kins-type": 1}), ((1, km.TIP), 2, 2, 8)),
        ("else 0", typed({}, {}), ((0, km.SLIDES), 2, 2, 8)),
        ("xyzac-trt-kins without sparm=identityfirst: type 1 is the identity", typed({"kins_type": 1}, {}, "xyzac-trt-kins"), ((1, km.SLIDES), 0, 0, 6)),
        ("xyzab_tdr_kins: type 1 is the tip, and its machine has four pins", typed({"kins_type": 1}, {}, "xyzab_tdr_kins", "X Y Z A B", "xyzab_tdr_kins"),
         ((1, km.TIP), 0, 0, 4)),
        ("ROTARY_XYZ = SLIDES over everything: the type is not asked of HAL", typed({}, {"kinstype.is-1": True}, keys="ROTARY_XYZ = SLIDES"),
         ((0, km.SLIDES), 0, 0, 6)),
    ]
    for name, got, want in sources:
        report("the type in force: %s - type and X Y Z %s; HAL reads in a frame %d, in a call of the timer %d, in every tenth %d%s"
               % (name, got[0], got[1], got[2], got[3], "" if got == want else ": not %r" % (want,)), got == want)
    refuses("type 1 of xyzac-trt-kins with sparm=identityfirst held for the slides", not sources[0][1][0] == (1, km.SLIDES))
    quiet = []
    for text in (ini(), ini("X Y Z A B", "trivkins coordinates=xyzab"), ini("X Y Z A C", "trivkins coordinates=xyzac", keys=die),
                 "[TRAJ]\nCOORDINATES = X Y Z\n[KINS]\nKINEMATICS = xyzac-trt-kins\n"):
        asked = []
        part = stock_part(text, lambda name: asked.append(name) or 0.0)
        part.sync(seen(Stat(mm=True), Canon(Geom(np.zeros((2, 9)), [3, 0], [1, 1], "XYZ"))))
        for _ in range(20):
            part.tick()
        quiet.append(len(asked) + part.source.reads)
    report("the one letter machine, KMotionCNC's rule, a description on trivkins and a machine without a rotary letter ask HAL for "
           "nothing, in a load and 20 calls of the timer (%s)" % quiet, quiet == [0, 0, 0, 0])

    # (h) a type the model does not know: said once for each, the Stock stands, nothing is cut
    part = stock_part(ini("X Y Z A C", TRT), dict(TRT_PINS))
    told = []
    part.notify = told.append
    stat = Stat(mm=True, kins_type=1, file=file)
    numbers = []
    for number in (1, 0, 2, 2, 5, 2, 5, 0):
        stat.kins_type = number
        for _ in range(3):
            part.sync(seen(stat, canon))
            part.tick()
        numbers.append(len([m for m in told if m.startswith("kinematics type")]))
    stat.kins_type = 2
    part.sync(seen(stat, Canon(Geom(rec, kinds, lines, "XYZAC"), [Tool(1, 6.0)])))
    report("the machine on type 1, 0, 2, 2, 5, 2, 5, 0, three frames and calls of the timer each: the design's message 3 once for type 2 "
           "and once for type 5 (messages after each: %s)" % numbers,
           numbers == [0, 0, 1, 1, 2, 2, 2, 2]
           and [m for m in told if m.startswith("kinematics type")] == [SAID_TYPE % (2, "xyzac-trt-kins"), SAID_TYPE % (5, "xyzac-trt-kins")])
    report("under such a type the Stock stands still, and a program loaded then is not cut: none of its %d poses is known to the engine"
           % len(part._poses), part._live.mode == km.UNKNOWN and part.stock_matrix() is None and part._mapped == (2, km.UNKNOWN)
           and not part._poses.known.any() and bool(np.all(part._poses.flags == sim.SIMPOSE_OFF)))
    stat.kins_type = 0
    part.sync(seen(stat, Canon(Geom(rec, kinds, lines, "XYZAC"), [Tool(1, 6.0)])))
    refuses("the same program loaded under type 0 held for one that is not cut", not (not part._poses.known.any()))

    # (i) a described machine on a module the Stock has no table for: what the module itself
    # declares in LinuxCNC master's status (the design, 3.2: the primary kinematics are the tip,
    # the identity the slides, neither is not known; without the field the slides)
    def declared(flags, number, kins="mykins", keys="ROTARY_TABLE = A C", hal=None):
        part = stock_part(ini("X Y Z A C", kins, keys=keys), {} if hal is None else hal)
        told = []
        part.notify = told.append
        more = {} if flags is None else {"kins_type_flags": flags}
        part.sync(seen(Stat(mm=True, kins_type=number, **more), Canon(Geom(np.zeros((2, 9)), [3, 0], [1, 1], "XYZAC"))))
        part.tick()
        return part._live.mode, [m for m in told if m.startswith("kinematics type")], part.source.reads
    none = (-1,) * 6
    own = [declared((2, 5, 0) + none, 0), declared((2, 5, 0) + none, 1), declared((2, 5, 0) + none, 2), declared((5, 2, 0) + none, 0),
           declared(None, 1), declared((-1,) * 9, 0), declared((0, 0) + (-1,) * 7, 1), declared((2, 5, 0) + none, 1, keys="ROTARY_TABLE = A C\nROTARY_XYZ = TIP")]
    report("a described machine on a module of the user's own: by the flags the module declares - (2, 5, 0): type 0 the tip, type 1 "
           "the slides, type 2 not known and said; (5, 2, 0), xyzac-trt-kins' own with identityfirst: type 0 the slides; a status "
           "without the field, a module that provides no type (trivkins) and one that declares nothing: the slides; ROTARY_XYZ = TIP "
           "over all: %s" % [mode for mode, _, _ in own],
           [mode for mode, _, _ in own] == [km.TIP, km.SLIDES, km.UNKNOWN, km.SLIDES, km.SLIDES, km.SLIDES, km.SLIDES, km.TIP]
           and [told for _, told, _ in own] == [[], [], [SAID_TYPE % (2, "mykins")], [], [], [], [], []] and not any(reads for _, _, reads in own))
    before = len(LOG.lines)
    crossed = [declared((2, 5, 0) + none, 0, TRT, "", dict(TRT_PINS))[0], declared((5, 2, 0) + none, 0, TRT, "", dict(TRT_PINS))[0]]
    warned = [line for line in LOG.lines[before:] if "the name is taken" in line]
    report("on a module the Stock knows by name the name decides: xyzac-trt-kins with identityfirst is on the slides at type 0 whatever "
           "the flags say (%s); flags that say otherwise are logged (%d line), flags that agree are not" % (crossed, len(warned)),
           crossed == [km.SLIDES, km.SLIDES] and len(warned) == 1)

    # (j) a change of type while the program waits (an MDI M428): drawn at the next frame, and the
    # program given again under the new kind of coordinates; a program that has run stays as its
    # run left it until its next start
    part = stock_part(ini("X Y Z A C", TRT), dict(TRT_PINS))
    idle = Stat(mm=True, kins_type=0, file=file)
    canon = Canon(Geom(rec, kinds, lines, "XYZAC"), [Tool(1, 6.0)])
    part.sync(seen(idle, canon))
    given, refeed = [], part.refeed
    part.refeed = lambda why="": given.append(why) or refeed(why)
    rec32, ends = rec.astype(np.float32)[:, :3], cp.ends_of(part._poses.vertex)
    loaded = (part._mapped, bool(np.array_equal(part._poses.tips[ends], rec32)), tips_off(part))
    ticks(5)
    idle.kins_type = 1
    first = (part.tick(), len(given))
    second = (ticks(1), part._mapped, bool(np.array_equal(part._poses.tips[cp.ends_of(part._poses.vertex)], rec32)), ticks(20))
    report("loaded under type 0 the program is mapped as slide coordinates (its tips on the work the probe's, within %.0e mm).  The "
           "machine put on type 1 while it waits: the first call of the timer asks for a frame and gives nothing, the second gives "
           "the program again, once, mapped as tip coordinates: its tips are the record's X Y Z to the bit" % loaded[2],
           loaded[0] == (0, km.SLIDES) and not loaded[1] and loaded[2] < 1e-3 and first == (True, 0) and second == (1, (1, km.TIP), True, 1))
    idle.kins_type, idle.task_mode, idle.interp_state = 0, 3, INTERP_READING           # an MDI command that is not done
    busy = ticks(10)
    idle.interp_state = INTERP_IDLE
    done = (ticks(1), part._mapped)
    report("back on type 0 by an MDI command: nothing is given while the interpreter is not idle (%d), then once (%d)" % (busy - 1, done[0] - 1),
           busy == 1 and done == (2, (0, km.SLIDES)))
    run = Stat(mm=True, kins_type=0, file=file).at(2, tuple(points[1, :3] / MM) + tuple(points[1, 3:6]))
    ticks(5, run)
    run.kins_type = 1                                          # the program changes the type as it runs
    during = (ticks(20, run), part._mapped)
    ended = Stat(mm=True, kins_type=1, file=file)
    ticks(5, ended)
    part._ended_at -= 3.0
    after = (ticks(30, ended), part._mapped)
    again = Stat(mm=True, kins_type=1, file=file).at(2, tuple(points[1, :3] / MM) + tuple(points[1, 3:6]))
    started = (ticks(1, again), part._mapped, part._running)
    report("a run in which the type changes, ended on type 1: nothing is given again during it nor after it (%d, %d) - the Stock stays "
           "as the run left it, mapped as it was; the next start on type 1 gives the program again under type 1 and follows it"
           % (during[0] - 2, after[0] - 2),
           during == (2, (0, km.SLIDES)) and after == (2, (0, km.SLIDES)) and started == (2, (1, km.TIP), True))
    fixed = stock_part(ini("X Y Z A C", "trivkins coordinates=xyzac", keys=die), {})
    still = Stat(mm=True, kins_type=0, file=file)
    fixed.sync(seen(still, canon))
    counted, fixed_refeed = [], fixed.refeed
    fixed.refeed = lambda why="": counted.append(why) or fixed_refeed(why)
    for number in (1, 1, 1, 0, 0, 0):
        still.kins_type = number
        fixed.tick()
    report("a machine whose X Y Z do not go by the type (the die described on trivkins) is not given again when the status's number "
           "changes (%d); it cannot change what X Y Z are (MachineSource.switches), the trunnion can" % len(counted),
           counted == [] and not fixed.source.switches() and part.source.switches())

    # (k) a lathe or a foam cutter is never the one letter's table: the picture of release 0.1.2,
    # and nothing said about rotary axes
    def turning(text, pins=None):
        part = stock_part(text, pins)
        pts = np.zeros((2, 9))
        pts[:, 2], pts[1, 0], pts[1, 3:6] = 1.0, 1.0, 40.0
        r, k, l, _ = cp.renderer(pts, np.array([0, 1]), np.array([1, 2]))
        part.load_program(Canon(Geom(r, k, l, "".join(c for c in "XYZABC" if c in text.split("COORDINATES = ")[1].split("\n")[0].upper()))),
                          Stat(mm=True, file="/home/user/nc_files/turn.ngc"))
        return machine_of(part)[:4], [n for n in part._notices if "rotary" in n]
    kmotioncnc = ("KMotionCNC", km.TIP, [], KMOTIONCNC_HEAD)
    lathes = [turning(ini("X Z C", "trivkins coordinates=xzc", display="LATHE = 1")),
              turning(ini("X Z C", "trivkins coordinates=xzc", display="BACK_TOOL_LATHE = 1")),
              turning(ini("X Y U V A", "trivkins coordinates=xyuva", display="FOAM = 1")),
              turning(ini("X Y Z A C", TRT, display="LATHE = 1"), None)]
    report("[DISPLAY] LATHE, BACK_TOOL_LATHE or FOAM with one rotary letter on trivkins, and a lathe on xyzac-trt-kins: KMotionCNC's "
           "rule, nothing said at a program that turns the axis, and the module's pins are not asked for",
           all(got == (kmotioncnc, []) for got in lathes) and NoLinuxCNC.asked.count("hal") == 1)
    others = [turning(ini("X Z C", "trivkins coordinates=xzc")), turning(ini("X Z C", "trivkins coordinates=xzc", display="LATHE = 0")),
              turning(ini("X Z C", "trivkins coordinates=xzc", display="LATHE = 1", keys="ROTARY_TABLE = C"))]
    c_table = [("C", Z, (0.0, 0.0, 0.0), 1.0)]
    report("the other side: without the key, and with LATHE = 0, the one letter is a table and that is said; a lathe whose ini file "
           "describes the axis gets the description",
           others[0] == (("one table", km.SLIDES, c_table, []), [SAID_ONE_TABLE % ("C", "Z", THE_ORIGIN, "C")]) and others[1] == others[0]
           and others[2] == (("described", km.SLIDES, c_table, []), []))

    # (l) ROTARY_XYZ = SLIDES where there are no slides to show: said once, shown as with AUTO
    def slides(text, pins=None):
        part = stock_part(text, pins)
        told = []
        part.notify = told.append
        for _ in range(3):
            part.tick()
        part.sync(seen(Stat(mm=True, kins_type=1), Canon(Geom(np.zeros((2, 9)), [3, 0], [1, 1], "XYZ"))))
        for _ in range(12):
            part.tick()
        return machine_of(part), [m for m in told if "ROTARY_XYZ" in m]
    two = dict(coords="X Y Z A B", kins="trivkins coordinates=xyzab")
    said = [slides(ini(keys="ROTARY_XYZ = SLIDES", **two)), slides(ini("X Y Z A B C", "genhexkins", keys="ROTARY_XYZ = SLIDES")),
            slides(ini(keys="ROTARY_XYZ = SLIDES", kmotion="MODE = board\nKINEMATICS = 3Link")),
            slides(ini("X Z C", "trivkins coordinates=xzc", display="LATHE = 1", keys="ROTARY_XYZ = slides"))]
    report("ROTARY_XYZ = SLIDES with two rotary letters on trivkins, on a module with a head, with kinematics on the KMotion side and "
           "on a lathe: said once, in the words of this build, and the machine is shown as with AUTO - KMotionCNC's rule, and its "
           "hint where AUTO has one",
           [told for _, told in said] == [[SAID_SLIDES]] * 4
           and said[0][0] == ("KMotionCNC", km.TIP, [], KMOTIONCNC_HEAD, SAID_KMOTIONCNC % ("A B", "A B"))
           and said[1][0] == ("KMotionCNC", km.TIP, [], KMOTIONCNC_HEAD, SAID_KMOTIONCNC % ("A B C", "A B C"))
           and said[2][0] == ("KMotionCNC", km.TIP, [], KMOTIONCNC_HEAD, None) and said[3][0] == ("KMotionCNC", km.TIP, [], KMOTIONCNC_HEAD, None))
    unsaid = [slides(ini(keys="ROTARY_XYZ = SLIDES")), slides(ini(keys="ROTARY_TABLE = A\nROTARY_XYZ = SLIDES")),
              slides(ini("X Y Z A C", TRT, keys="ROTARY_XYZ = SLIDES"), dict(TRT_PINS)), slides(ini(**two)),
              slides(ini(keys="ROTARY_XYZ = TIP", **two)), slides("[TRAJ]\nCOORDINATES = X Y Z\n[CUT_SIMULATOR]\nROTARY_XYZ = SLIDES\n")]
    report("the other side, nothing said: on the one letter machine (the table stays), on a described machine and on a module with "
           "pins SLIDES is shown, there the slides also on kinematics type 1; AUTO and TIP; a machine without a rotary letter",
           [told for _, told in unsaid] == [[]] * 6 and [m[:2] for m, _ in unsaid] == [("one table", km.SLIDES), ("described", km.SLIDES),
           ("module", km.SLIDES), ("KMotionCNC", km.TIP), ("KMotionCNC", km.TIP), ("KMotionCNC", km.TIP)])


# ------------------------------------------------------------- 7: the machines of the build before

FROZEN = os.path.join(HERE, "dist", "5axis", "baseline")   # build 2 as its checks and GUI runs passed (2026-12-08); never refreshed:
                                                            # the twins of parts 10 to 12 show the faults it still has


def frozen_stock():
    """The frozen copy's kmotion_stock.py on its own kmotion_machine.py, loaded as the one under
    test is; None where there is no such copy (it is no part of the repository)."""
    try:
        with open(os.path.join(FROZEN, "kmotion_stock.py")) as f:
            text = f.read()
        spec = importlib.util.spec_from_file_location("kmotion_machine_frozen", os.path.join(FROZEN, "kmotion_machine.py"))
        model = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(model)
    except OSError:
        return None
    now = sys.modules["kmotion_machine"]
    sys.modules["kmotion_machine"] = model                 # the frozen text's "import kmotion_machine" finds its own
    try:
        return load_stock(os.path.join(FROZEN, "kmotion_stock.py"), "kmotion_stock_frozen", text)
    finally:
        sys.modules["kmotion_machine"] = now


def before_stock():
    """The tree as it was before build 2c (check_poses.tree_before: build 2b's kmotion_stock.py on its own
    kmotion_machine.py and kmotion_kinscan.py), loaded as the one under test is; None where that folder
    is not at hand."""
    tree = cp.tree_before("kmotion_stock")
    return tree and tree["kmotion_stock"]


def part7_frozen():
    print("7  the machines the build before showed: what its frozen copy gives, to the bit")
    print("     (but for the flags of the poses in front of the pose a program's first move begins at - the rule for the start of a "
          "program, part 10.  The record here has one vertex in front of its first move, that pose, and the machine no block: "
          "none of its poses is one of those, and its flags are compared with the rest)")
    old = frozen_stock()
    if old is None:
        print("  --   the frozen copy is not at hand (%s): not compared" % FROZEN)
        return

    class Listening:
        """The engine, and what its add_poses() got."""

        def __init__(self, engine):
            self.engine, self.got = engine, []

        def __getattr__(self, name):
            return getattr(self.engine, name)

        def add_poses(self, tips, tools, flags, directions=None):
            self.got += [np.array(tips), np.array(tools), np.array(flags), None if directions is None else np.array(directions)]
            return self.engine.add_poses(tips, tools, flags, directions)

    # a program that turns every rotary axis the machine has, X Y Z in mm from the work origin
    # and A B C in degrees: a rapid down, a feed that turns as it goes, a turn at one place, a
    # feed, a rapid home.  The run: the status at every vertex of the record and midway to the
    # next, then idle.  Then three frames, the machine at the first, the middle and the last
    # but one of the vertices
    rows = np.array([(0, 0, 50, 0, 0, 0), (10, 0, 5, 0, 0, 0), (30, 4, 5, 40, 25, 90), (30, 4, 5, 90, -30, 200),
                     (45, -8, 12, 90, -30, 200), (0, 0, 50, 0, 0, 0)], dtype=np.float64)
    origin = tuple(G54) + (0.0,) * 6

    def through(ks, text, letters):
        """A machine through a kmotion_stock: what its part keeps of the program and what its
        engine got; the poses done and the frontier after each status of the run; the Stock's
        matrix in the three frames; what it has to say; and the part."""
        pts = np.zeros((len(rows), 9))
        pts[:, :3] = (rows[:, :3] + G54) * MM
        pts[:, 3:6] = rows[:, 3:6] * [c in letters for c in "ABC"]
        rec, kinds, lines, _ = cp.renderer(pts, np.array([0, 0, 1, 1, 1, 0]), np.array([1, 1, 2, 3, 4, 5]))
        part = ks.StockPart(ks.Settings(Ini(text), HERE))
        part.stock = Listening(part.stock)
        canon = Canon(Geom(rec, kinds, lines, "XYZ" + letters), [Tool(1, 6.0)])
        part.load_program(canon, Stat(mm=True, g5x_offset=origin, file="/home/user/nc_files/part.ngc"))
        poses = part._poses
        kept = [part._lines, part._tips, part._flags] + part.stock.got
        kept += [] if poses is None else [poses.status, poses.tips, poses.directions, poses.vertex]
        status = np.c_[rec[:, :3] / MM, rec[:, 3:6]]
        stat, run = Stat(mm=True, g5x_offset=origin), []
        for k in range(len(rec)):
            calls = [(lines[k], status[k])] + ([(lines[k + 1], 0.5 * (status[k] + status[k + 1]))] if k + 1 < len(rec) else [])
            for line, position in calls:
                part._follow(stat.at(line, position))
                run.append((part._done, part._frontier))
        part._follow(stat.at(0, status[-1], running=False))
        run.append((part._done, part._frontier))
        stands = []
        for k in (0, len(rec) // 2, len(rec) - 2):
            part.sync(frame(part, canon, status[k]))
            stands.append(part.stock_matrix())
        return kept, run, stands, list(part._notices), part

    def same(a, b):
        """To the bit: arrays of one type, shape and content; lists of such; None for None."""
        if a is None or b is None:
            return a is None and b is None
        if isinstance(a, (list, tuple)):
            return isinstance(b, (list, tuple)) and len(a) == len(b) and all(same(x, y) for x, y in zip(a, b))
        a, b = np.asarray(a), np.asarray(b)
        return a.dtype == b.dtype and a.shape == b.shape and np.array_equal(a, b)

    def unchanged(text, letters, was=None):
        """(the four results are the frozen copy's for the same ini file, or for the one of was;
        what this build gives; what the frozen copy gives)"""
        new, frozen = through(KS, text, letters), through(old, text if was is None else was, letters)
        return same(new[:4], frozen[:4]), new, frozen

    trunnion = "ROTARY_TABLE = A C\nROTARY_A = -X 0 20 -10\nROTARY_C = -Z 0 20 0"
    machines = [
        ("described: a trunnion's tables A and C, each with its point", "AC", ini("X Y Z A C", "trivkins coordinates=xyzac", keys=trunnion)),
        ("described: a table C under a head B", "BC", ini("X Y Z B C", "trivkins coordinates=xyzbc",
                                                         keys="ROTARY_TABLE = C\nROTARY_HEAD = B\nROTARY_B = Y 0 0 150")),
        ("described: a table A, X Y Z said to be the tool tip", "A", ini(keys="ROTARY_TABLE = A\nROTARY_XYZ = TIP")),
        ("one rotary letter and nothing said", "A", ini()),
        ("one rotary letter with its ROTARY_A line", "A", ini(keys="ROTARY_A = X 10 20 30")),
        ("one rotary letter on a KMotion machine", "A", ini(kmotion="MODE = simulate")),
        ("KMotionCNC's rule: two rotary letters", "AB", ini("X Y Z A B", "trivkins coordinates=xyzab")),
        ("KMotionCNC's rule: ROTARY_XYZ = TIP on one rotary letter", "A", ini(keys="ROTARY_XYZ = TIP")),
        ("KMotionCNC's rule: kinematics on the KMotion side", "AC", ini("X Y Z A C", "trivkins coordinates=xyzac",
                                                                        kmotion="MODE = board\nKINEMATICS = 5AxisTableAC.txt")),
        ("KMotionCNC's rule: LinuxCNC's genhexkins, a hexapod", "ABC", ini("X Y Z A B C", "genhexkins"))]
    kinds = []
    for name, letters, text in machines:
        good, new, frozen = unchanged(text, letters)
        part, kept, run = new[4], new[0], new[1]
        kinds.append(part.source.kind)
        report("%s: the frozen copy's %d poses kept and given to the engine%s, its poses done and frontier after each of the run's %d "
               "statuses (all done at the end), its Stock's matrix in three frames (%s), and what it says (%d notices)"
               % (name, len(kept[0]), "" if kept[6] is None else " with their tool directions", len(run) - 1,
                  "standing still" if all(m is None for m in new[2]) else "turned", len(new[3])),
               good and part._poses is not None and len(kept) == 11 and len(kept[0]) > 100 and run[-1][0] == len(kept[0])
               and part.stock.nb_poses() == frozen[4].stock.nb_poses() == len(kept[0]))
    report("... which are machines of each kind the build before had: %s" % ", ".join(sorted(set(kinds))),
           set(kinds) == {"described", "one table", "KMotionCNC"})
    # the comparison can fail, whichever build the frozen copy is of: this build's machine held
    # against the copy's for an ini file that differs - by a hundredth of a mm in a point of an
    # axis; by ROTARY_XYZ = TIP on the one letter machine (KMotionCNC's rule in place of the
    # table); and by ROTARY_XYZ = TIP where KMotionCNC's rule is in force anyway, which leaves
    # the poses, the run and the frames alike and takes away only what is said
    moved = ini("X Y Z A C", "trivkins coordinates=xyzac", keys=trunnion.replace("0 20 -10", "0 20.01 -10"))
    for name, (good, new, frozen) in (
            ("the described trunnion with A's axis 0.01 mm away held for the one of the ini file", unchanged(moved, "AC", machines[0][2])),
            ("the one letter machine with ROTARY_XYZ = TIP held for the table", unchanged(ini(keys="ROTARY_XYZ = TIP"), "A", ini()))):
        refuses("%s (%s there, %s here)" % (name, frozen[4].source.kind, new[4].source.kind), not good)
    two = ini("X Y Z A B", "trivkins coordinates=xyzab")
    good, new, frozen = unchanged(ini("X Y Z A B", "trivkins coordinates=xyzab", keys="ROTARY_XYZ = TIP"), "AB", two)
    refuses("two rotary letters with ROTARY_XYZ = TIP held for the same without: the poses, the run and the frames are alike, what "
            "is said is not (%d notices for %d)" % (len(new[3]), len(frozen[3])), not good and same(new[:3], frozen[:3]))


# ------------------------------------------------------------------------------- 8: the whole way
def surface(stock, wait=600):
    """The engine's surface once it is idle: its points, (n, 3) float64."""
    t0, quiet = time.time(), 0
    while time.time() - t0 < wait and quiet <= 6:
        stock.wait_idle(500)
        quiet = 0 if stock.busy() else quiet + 1
        time.sleep(0.1)
    parts = [np.frombuffer(bytes(v), dtype=np.uint8).reshape(-1, sim.VERTEX_BYTES) for _, v, _ in stock.take_meshes()]
    v = np.concatenate(parts + [np.zeros((0, sim.VERTEX_BYTES), np.uint8)])
    return np.frombuffer(v[:, :12].tobytes(), dtype=np.float32).reshape(-1, 3).astype(np.float64)


class Logger:
    """LinuxCNC's position logger as the parts of a frame read it.  last(False) is the newest
    point it has logged, where the machine stands.  last(True) is the last point the backplot has
    DRAWN: the backplot draws after the Stock's parts, so to them that is the point of the redraw
    before - here 5 mm and 12 degrees back.  drawn_only: a logger that hands out the drawn point
    whatever is asked.  asked: what the frame's parts asked for."""

    def __init__(self, pose, drawn_only=False):
        self.pose, self.drawn_only, self.asked = tuple(pose), drawn_only, []
        self.drawn = (pose[0] - 5.0, pose[1], pose[2], pose[3] - 12.0, pose[4], pose[5] - 12.0)

    def last(self, show_live_plot=True):
        self.asked.append(bool(show_live_plot))
        return self.drawn if show_live_plot or self.drawn_only else self.pose


def frame(part, canon, position, tool_offset=(0.0,) * 9, logger=True):
    """A frame's context with the machine at position (nine values, machine units and degrees):
    the status, and the position logger as LinuxCNC's tool marker reads it (the position less the
    tool offset; A, MINUS B, C); logger=False: a frame without one; logger="drawn": one that
    hands out the last point drawn whatever is asked."""
    position = tuple(float(v) for v in position) + (0.0,) * (9 - len(position))
    less = [p - o for p, o in zip(position, tool_offset)]
    lp = Logger((less[0], less[1], less[2], less[3], -less[4], less[5]), drawn_only=logger == "drawn")
    stat = Stat(mm=True, actual_position=position, position=position, tool_offset=tuple(tool_offset), g5x_offset=G54 + (0.0,) * 6)
    return types.SimpleNamespace(stat=stat, canon=canon, lp=lp if logger else None, show_live_plot=True)


def part8():
    print("8  the whole way: ini file, status and record to the engine's poses and to the frame")
    # (i) the sphere program on sim.gmoccapy-xyzab: KMotionCNC's rule, as released
    sphere = cp.renderer(*cp.program_moves(cp.text_of("sphere_2in_post_1in_AB_linuxcnc.ngc.xz")))
    rec, kinds, lines, _ = sphere
    rec32 = rec.astype(np.float32)
    old = cp.ref.released_tool_direction(rec32[:, 3], rec32[:, 4], rec32[:, 5])

    def loaded(keys=""):
        part = stock_part(ini("X Y Z A B", "trivkins coordinates=xyzab", keys=keys))
        part.load_program(Canon(Geom(rec, kinds, lines, "XYZAB"), [Tool(1, 6.35)]), Stat(mm=True, file="/home/user/nc_files/sphere.ngc"))
        return part, cp.ends_of(part._poses.vertex)
    part, at = loaded()
    p = part._poses
    diff = float(np.abs(p.directions[at] - old).max())
    up_old, up_new = np.all(old == np.float32([0, 0, 1]), axis=1), np.all(p.directions[at] == np.float32([0, 0, 1]), axis=1)
    report("the sphere program through load_program: %d vertices, %d poses; at every vertex the tip is the record's X Y Z to the bit and the "
           "direction release 0.1.2's tool_direction() (largest difference %.1e; float32 rounds at 6e-8); %d vertices exactly upright, "
           "the released ones" % (len(rec), len(p), diff, up_new.sum()),
           len(at) == len(rec) and np.array_equal(p.tips[at], rec32[:, :3]) and np.array_equal(part._tips, p.tips) and diff < 1e-6
           and up_old.sum() > 0 and np.array_equal(up_old, up_new) and part.stock.nb_poses() == len(p) and part.stock_matrix() is None)
    same, at2 = loaded("ROTARY_HEAD = B A\nROTARY_XYZ = TIP")
    report("the same machine described, ROTARY_HEAD = B A with ROTARY_XYZ = TIP: the same poses",
           np.array_equal(same._poses.tips, p.tips) and np.array_equal(same._poses.directions, p.directions))
    wrong, at3 = loaded("ROTARY_HEAD = A B\nROTARY_XYZ = TIP")
    off = float(np.abs(wrong._poses.directions[at3] - old).max())
    refuses("the head A, B in place of KMotionCNC's B, A (%.2f off)" % off, not off < 1e-6)

    # (ii) a bar on an A table (sim.xyza-wrapped: ROTARY_TABLE = A, G54 at X100 Y50 Z30): a 40 mm
    # square bar along X is turned round to radius 18 in 13 turns of 4 mm, then gets a groove of
    # 3 turns at radius 15; an 8 mm end mill.  The program's numbers, machine coordinates
    origin = np.array(G54)
    prog = [(-6, 40, 0, 0), (-6, 18, 0, 0), (46, 18, 4680, 1), (46, 40, 4680, 0), (5, 40, 4680, 0), (5, 15, 4680, 1),
            (35, 15, 5760, 1), (35, 40, 5760, 0)]
    rec, kinds, lines = record_mm([[origin[0] + x, origin[1], origin[2] + z, a] for x, z, a, _ in prog], [k for _, _, _, k in prog],
                                  np.arange(1, len(prog) + 1))
    box = ((origin + [0.0, -20.0, -20.0]) * MM, (origin + [40.0, 20.0, 20.0]) * MM)
    canon = Canon(Geom(rec, kinds, lines, "XYZA"), [Tool(1, 8.0)], box)
    at_g54 = Stat(mm=True, g5x_offset=G54 + (0.0,) * 6, file="/home/user/nc_files/bar.ngc")

    def bar(keys):
        part = stock_part(ini(kins="trivkins coordinates=xyza kinstype=BOTH", keys=keys + "\nSTOCK_RESOLUTION = 0.127"))
        part.load_program(canon, at_g54)
        q = (surface(part.stock) / MM - origin)                   # mm from the work origin
        inner = (q[:, 0] > 1.0) & (q[:, 0] < 39.0)
        return part, q[inner], np.hypot(q[inner, 1], q[inner, 2])
    tol = 0.05                                                    # mm, as check_poses.py measures the same bar
    for name, keys in (("ROTARY_TABLE = A", "ROTARY_TABLE = A"), ("one rotary letter and nothing said", "")):
        part, q, r = bar(keys)
        land = (q[:, 0] > 9.5) & (q[:, 0] < 30.5) & (np.abs((np.degrees(np.arctan2(-q[:, 1], q[:, 2])) - 36.0 * (q[:, 0] - 5.0) + 180.0)
                                                              % 360.0 - 180.0) > 150.0)
        report("%s: %d poses through load_program and the engine; between X1 and X39 the bar is round, radius %.3f .. %.3f mm (18, and 15 "
               "in the groove, within %.2f); on the land between the groove's turns %.3f .. %.3f"
               % (name, len(part._poses), r.min(), r.max(), tol, r[land].min(), r[land].max()),
               len(r) > 1000 and r.max() <= 18.0 + tol and r.min() >= 15.0 - tol and land.sum() > 100 and np.abs(r[land] - 18.0).max() <= tol)
    tip_part, q, r = bar("ROTARY_XYZ = TIP")
    refuses("the same bar under KMotionCNC's rule, which leans the tool over a bar that stands still (%s)"
            % ("nothing of it is left" if not len(r) else "radius %.1f .. %.1f mm" % (r.min(), r.max())),
            not (len(r) > 1000 and r.max() <= 18.0 + tol and r.min() >= 15.0 - tol))
    # one pose of it, by hand (the design's walk-through): X5 A180 is the slides at (105, 50, 48);
    # the tip is (5, 0, -18) from the origin as the bar sees it, the tool pointing down; and at A90
    # (5, -18, 0), the tool pointing to -Y
    rec1, kinds1, lines1 = record_mm([[105, 50, 48, 0], [105, 50, 48, 90], [105, 50, 48, 180]], [0, 0, 0], [1, 2, 3])
    part = stock_part(ini(keys="ROTARY_TABLE = A"))
    part.load_program(Canon(Geom(rec1, kinds1, lines1, "XYZA")), at_g54)
    ends = cp.ends_of(part._poses.vertex)
    tips, dirs = part._poses.tips[ends] / MM - origin, part._poses.directions[ends]
    report("the slides at (105, 50, 48) mm: the tip as the bar sees it is %s from the origin at A90 and %s at A180, the tool pointing %s and %s"
           % (np.round(tips[-11], 4), np.round(tips[-1], 4), np.round(dirs[-11], 6), np.round(dirs[-1], 6)),
           np.allclose(tips[-11], [5, -18, 0], atol=1e-3) and np.allclose(tips[-1], [5, 0, -18], atol=1e-3)
           and np.allclose(dirs[-11], [0, -1, 0], atol=1e-6) and np.allclose(dirs[-1], [0, 0, -1], atol=1e-6))
    # the executed path is drawn over the program's lines, which LinuxCNC draws where the slides are
    report("the path the run is drawn on stays at the slides' (105, 50, 48) in all %d poses of that turn" % len(part._tips),
           len(part._tips) == len(part._poses) > 20 and np.allclose(part._tips / MM, [105, 50, 48], atol=1e-3))
    refuses("the poses as the engine has them, turned with the bar, taken for that path",
            not np.allclose(part._poses.tips / MM, [105, 50, 48], atol=1e-3))

    # what is cut at a pose is drawn under the tool at that pose: the Stock's matrix of a frame
    # with the machine at a vertex takes that vertex's tip, as the engine has it, to the point
    # the status shows (the tool's own point where no head turns).  The die's machine, two tables
    die = ini("X Y Z A C", "trivkins coordinates=xyzac", keys="ROTARY_TABLE = A C\nROTARY_A = X 300 200 -100\nROTARY_C = Z 300 200 -100")
    rng = np.random.default_rng(5)
    pts = np.zeros((40, 9))
    pts[:, :3] = (np.array([300.0, 200.0, -100.0]) + rng.uniform(-60, 60, (40, 3))) * MM
    pts[:, 3], pts[:, 5] = rng.uniform(-120, 120, 40), rng.uniform(-400, 400, 40)
    rec, kinds, lines, _ = cp.renderer(pts, np.ones(40, int), np.arange(1, 41))

    def worst(text, logger=True, sense=1.0, offset=(0.0,) * 9):
        part = stock_part(text)
        canon = Canon(Geom(rec, kinds, lines, "XYZAC", tool_offsets=[(0, tuple(np.array(offset) * np.r_[MM, MM, MM, 1, 1, 1, MM, MM, MM]))]))
        part.load_program(canon, Stat(mm=True, g5x_offset=G54 + (0.0,) * 6))
        ends, out = cp.ends_of(part._poses.vertex), 0.0
        for i in range(0, len(rec), 7):
            position = np.r_[rec[i, :3] / MM, sense * rec[i, 3:6], 0, 0, 0] + np.array(offset)      # the status: machine units
            part.sync(frame(part, canon, position, offset, logger))
            placed = part.stock_matrix()
            if placed is None:
                return None
            out = max(out, float(np.abs(placed @ np.r_[part._poses.tips[ends[i]], 1.0] - np.r_[rec[i, :3], 1.0]).max()) / MM)
        return out
    err = worst(die)
    report("two tables (the die's machine), 40 moves: the Stock's matrix at the live pose takes each vertex's tip, as the engine has it, to "
           "the point the status shows there: within %.1e mm (the poses are float32)" % err, err is not None and err < 2e-3)
    err = worst(die, logger=False)
    report("the same in a frame without a position logger (the status's own position)", err is not None and err < 2e-3)
    err = worst(die, offset=(0, 0, 80.0, 0, 0, 0, 0, 0, 0))
    report("the same with a tool 80 mm long (the record and the logger are less the tool offset)", err is not None and err < 2e-3)
    err = worst(die, offset=(0, 0, 80.0, 5.0, 0, -7.0, 0, 0, 0))
    report("the same with a tool offset that has A 5 and C -7 in it (the tables stand at the joints' angles)", err is not None and err < 2e-3)
    off = worst(die, sense=-1.0)
    refuses("a frame that takes the tables' angles the other way round (%.0f mm off)" % off, not off < 2e-3)
    off = worst(die, logger="drawn")
    refuses("a frame sampled at the last point the backplot drew, the redraw before (12 degrees back: %.0f mm off)" % off, not off < 2e-3)
    seen = frame(part, None, (1.0, 2.0, 3.0, 40.0))
    part.sync(seen)
    report("a frame's parts ask the position logger once, and for its newest point, not for the last one drawn", seen.lp.asked == [False])
    report("where the Stock stands still there is no matrix: under ROTARY_XYZ = TIP, and by KMotionCNC's rule",
           worst(die + "ROTARY_XYZ = TIP\n") is None and worst(ini("X Y Z A C", "trivkins coordinates=xyzac")) is None)

    # a head in slide coordinates: the record's X Y Z are the tip of an upright tool, and the real
    # tip has swung about the pivot with the tool's length on the arm.  The pivot 250 mm above the
    # gauge point, a tool 80 mm long (the record's tool offset), B 30: the tip is
    # 2 x 330 x sin 15 = 170.82 mm from the record's point and 330 (1 - cos 30) = 44.21 mm higher
    pts = np.zeros((2, 9))
    pts[:, :3], pts[1, 4] = np.array([50.0, 20.0, 10.0]) * MM, 30.0
    rec, kinds, lines, _ = cp.renderer(pts, np.array([0, 1]), np.array([1, 2]))

    def swung(length):
        part = stock_part(ini("X Y Z B", "trivkins coordinates=xyzb", keys="ROTARY_HEAD = B\nROTARY_B = Y 0 0 250"))
        part.load_program(Canon(Geom(rec, kinds, lines, "XYZB", tool_offsets=[(0, (0.0, 0.0, length * MM) + (0.0,) * 6)])), Stat(mm=True))
        return (part._poses.tips[-1] - rec[-1, :3]) / MM
    by = swung(80.0)
    report("a head about Y, its pivot 250 mm above the gauge point, with a tool 80 mm long at B 30: the tip the engine gets is %.2f mm "
           "from the record's point, %.2f mm higher (170.82 and 44.21 by hand)" % (np.linalg.norm(by), by[2]),
           abs(np.linalg.norm(by) - 170.82) < 0.01 and abs(by[2] - 44.21) < 0.01 and abs(by[1]) < 1e-3)
    bare = swung(0.0)
    refuses("the same without the tool's length on the arm (%.2f mm)" % np.linalg.norm(bare), not abs(np.linalg.norm(bare) - 170.82) < 0.01)

    # a program the model cannot be used for is cut as release 0.1.2 cut it, and then stands
    # still.  The released poses are the ones a machine without rotary axes gets (part 6); the
    # released tool leans by the record's A B C, KMotionCNC's rule: at A 90 along -Y (by hand:
    # Z turned a quarter about X), and stands upright where the record has no axis positions
    rec, kinds, lines = record_mm([[100, 50, 40, 0], [110, 50, 40, 90], [130, 50, 40, 90]], [0, 1, 1], [1, 2, 3])

    class Listening:
        """The engine, and the tool directions its last add_poses() got ("not called" before one)."""

        def __init__(self, engine):
            self.engine, self.directions = engine, "not called"

        def __getattr__(self, name):
            return getattr(self.engine, name)

        def add_poses(self, tips, tools, flags, directions=None):
            self.directions = None if directions is None else np.array(directions, dtype=float)
            return self.engine.add_poses(tips, tools, flags, directions)

    class Failing(Listening):
        """An engine that takes the poses and then fails."""

        def add_poses(self, tips, tools, flags, directions=None):
            Listening.add_poses(self, tips, tools, flags, directions)
            raise MemoryError("the check")

    def given(text, letters="XYZA", axes=True, broken=None, files=("part.ngc",), engine=Listening):
        """The program through load_program, once under each file name, and a frame with the table
        at A 90.  broken: (where, name), a function of the model's path that raises while the
        program is given.  Returns the part and what it has said of a cut as released."""
        part = stock_part(text)
        part.stock = engine(part.stock)
        canon = Canon(Geom(rec, kinds, lines, letters, axes=axes))
        keep = getattr(*broken) if broken else None

        def raises(*a, **k):
            raise MemoryError("the check")
        if broken:
            setattr(broken[0], broken[1], raises)
        try:
            for name in files:
                part.load_program(canon, Stat(mm=True, g5x_offset=G54 + (0.0,) * 6, file="/home/user/nc_files/" + name))
        finally:
            if broken:
                setattr(broken[0], broken[1], keep)
        part.sync(frame(part, canon, (110.0, 50.0, 40.0, 90.0)))
        return part, [n for n in part._notices if n.startswith("this program ")]

    def as_released(part):
        return (part._poses is None and part._lines is not None and np.array_equal(part._lines, plain._lines)
                and np.array_equal(part._tips, plain._tips) and part.stock.nb_poses() == plain.stock.nb_poses())

    def leans(part):
        """The tool the engine got: upright at the first pose (A 0) and along -Y at the last (A 90)."""
        d = part.stock.directions
        return (d is not None and not isinstance(d, str) and len(d) == len(part._lines)
                and np.allclose(d[0], (0.0, 0.0, 1.0), atol=1e-6) and np.allclose(d[-1], (0.0, -1.0, 0.0), atol=1e-6))
    plain, _ = given("[KINS]\nKINEMATICS = trivkins\n[TRAJ]\nCOORDINATES = X Y Z\nLINEAR_UNITS = mm\n", "XYZ")
    table, said = given(ini())
    report("the one letter machine at A 90, its program mapped through the model (%d poses for the %d of a machine without rotary axes): "
           "the Stock is turned, and nothing is said of the released cut" % (table.stock.nb_poses(), plain.stock.nb_poses()),
           table._poses is not None and table.stock_matrix() is not None and not np.allclose(table.stock_matrix(), np.identity(4))
           and said == [] and plain.stock.nb_poses() > 0 and plain.stock.directions is None)
    refuses("that program held for one cut as released", not as_released(table))
    bare, said = given(ini(), axes=False)
    report("the same program in a record without axis positions (AXIS read it before the Stock was installed): the released poses under "
           "an upright tool, the Stock stands still at A 90, and it is said once why and what to do",
           as_released(bare) and bare.stock.directions is None and bare.stock_matrix() is None and said == [SAID_NO_AXES])
    early, said = given(ini(), broken=(km, "map_poses"))
    report("the model's mapping fails (out of memory): the released poses, the tool leaning by A as KMotionCNC has it, the Stock stands "
           "still, and it is said", as_released(early) and leans(early) and early.stock_matrix() is None and said == [SAID_NOT_MAPPED])
    refuses("the tool of the record without axis positions held for a leaning one", not leans(bare))
    late, said = given(ini(), broken=(km.Poses, "status_tips"))
    report("the model's path fails after the engine had its poses: they are taken back, the engine holds the released %d alone"
           % late.stock.nb_poses(), as_released(late) and leans(late) and late.stock_matrix() is None and said == [SAID_NOT_MAPPED])
    twice, said = given(ini(), axes=False, files=("part.ngc", "part.ngc", "other.ngc"))
    report("said once for a program file: the same file given twice and then another one, %d times" % len(said),
           as_released(twice) and said == [SAID_NO_AXES, SAID_NO_AXES])
    refuses("that held for once a file name given", not len(said) == 3)
    lost, said = given(ini(), axes=False, engine=Failing)
    report("the released path fails too, after the engine had its poses: they are taken back, nothing is given and nothing cut "
           "(%d poses in the engine)" % lost.stock.nb_poses(), lost._lines is None and lost.stock.nb_poses() == 0 and said == [])
    refuses("the engine that did not fail held for an empty one (%d poses)" % plain.stock.nb_poses(), not plain.stock.nb_poses() == 0)


# ------------------------------------------------------------------------------- 9: what the reviews of build 2 found
def loaded9(path, record, part=None, **status):
    """A program loaded on sim.xyzac-trt, the status as given (kins_type=, block_delete= ...): the part."""
    part = typed_part() if part is None else part
    part.load_program(Canon(Geom(record[0], record[1], record[2], "XYZAC")), Stat(mm=True, file=path, **status))
    return part


def types9(part, record, lines):
    """{line: the kinematics type its last vertex is mapped under} (-1: not told)."""
    return {n: part._told_type(int(np.nonzero(record[2] == n)[0][-1])) for n in lines}


def run9(part, calls, stat=None, end=True, each=None):
    """A run replayed on the part: the machine at (line, position, type) call by call - a
    fourth value is the status's queue; the type goes into the status's kins_type unless each
    is given (each(stat, type): the test puts it where it wants).  end: the run ends at the last
    position.  Returns the status."""
    stat = Stat(mm=True, file=part._program_key[0]) if stat is None else stat
    for line, position, number, *queue in calls:
        if each is None:
            stat.kins_type = number
        else:
            each(stat, number)
        stat.at(line, position)
        if queue:
            stat.queue = queue[0]
        part._follow(stat)
    if end:
        part._follow(stat.at(0, calls[-1][1], running=False))
    return stat


class Heard:
    """An engine that keeps what it is told to cut and to take back, in order: told, [(method, count)]."""

    def __init__(self, engine):
        self.engine, self.told = engine, []

    def __getattr__(self, name):
        attr = getattr(self.engine, name)
        if name not in ("cut_to", "set_pose_count"):
            return attr

        def call(count, *a, **k):
            self.told.append((name, int(count)))
            return attr(count, *a, **k)
        return call


def part9():
    print("9  what the reviews of build 2 found, each with the case that showed it")
    with tempfile.TemporaryDirectory() as tmp:
        # block delete: the preview's interpreter leaves out a line that begins with "/" when the status has block
        # delete on (rs274/interpret.py: get_block_delete is the status's block_delete), and runs it otherwise
        text = "G21 G90 G1 F100 X0 Y0 Z0 A20 C45\n%sG12.1 P1\nG1 X10 Y0 Z0\nG1 Y10\nG13.1\nG1 X0 Y0 Z0 A0 C0\nM2\n"
        path, made = program_in(tmp, "slash.ngc", text % "/"), made_record(text % "")
        on = loaded9(path, made, kins_type=0, block_delete=True)
        off = loaded9(path, made, kins_type=0, block_delete=False)
        none = loaded9(path, made, kins_type=0)
        got = [types9(part, made, (1, 3, 4, 6)) for part in (on, off, none)]
        report("a change of type on a line with the block delete slash (/G12.1 P1): with block delete on the line is left out "
               "and lines 3 and 4 stay under type 0 (%s); with it off they are under type 1 (%s); nothing is said of either "
               "(%d, %d)" % (got[0], got[1], len(said(on)), len(said(off))),
               got[0] == {1: 0, 3: 0, 4: 0, 6: 0} and got[1] == {1: 0, 3: 1, 4: 1, 6: 0} and not said(on) and not said(off))
        not_told = SAID_NOT_TOLD % ("3 to 6", "a change on a line that begins with the block delete slash")
        report("a status that does not tell block delete: the lines behind the slash are of no type the text tells (%s), and "
               "message 4 says why: %r" % (got[2], said(none)), got[2] == {1: 0, 3: -1, 4: -1, 6: 0} and said(none) == [not_told])
        refuses("the picture with block delete off held for the one with it on", not got[1] == {1: 0, 3: 0, 4: 0, 6: 0})

        # a change the text HAS, one move further on than the status shows (the code reviewer's two replays)
        # (1) the type read from HAL at the call, the line that of the GUI's last poll: the machine has made the rest of
        # line 2, the whole of line 3 (0.1 mm) and the change since.  The text has the change behind line 3
        text = "G21 G90 G1 F100 X0 Y0 Z0 A20 C45\nG1 X10\nG1 X10.1\nM428\nG1 X20 Y0 Z0\nG1 Y10\nM429\nG1 X0 Y0 Z0 A0 C0\nM2\n"
        path, made = program_in(tmp, "short_move.ngc", text), made_record(text)
        by_text = {1: 0, 2: 0, 3: 0, 5: 1, 6: 1, 8: 0}

        def by_hal(late, text_has=True):
            pins = dict(TRT_PINS, **{"kinstype.is-0": True, "kinstype.is-1": False, "kinstype.is-2": False})
            part = typed_part(pins=pins)
            file, record = (path, made) if text_has else (bare, bare_made)
            part.load_program(Canon(Geom(record[0], record[1], record[2], "XYZAC")), Stat(mm=True, file=file))

            def each(stat, number):
                pins.update({"kinstype.is-0": number == 0, "kinstype.is-1": number == 1})
            run9(part, [(1, (0, 0, 0, 10, 0, 22.5), 0), (1, (0, 0, 0, 20, 0, 45), 0), (2, (5, 0, 0, 20, 0, 45), 0),
                        (2, (9.9, 0, 0, 20, 0, 45), 1 if late else 0), (5, (15, 0, 0, 20, 0, 45), 1), (5, (20, 0, 0, 20, 0, 45), 1),
                        (6, (20, 10, 0, 20, 0, 45), 1), (8, (0, 0, 0, 0, 0, 0), 0)], Stat(mm=True, file=file), each=each)
            return types9(part, record, (1, 2, 3, 5, 6, 8)), said(part), sum(len(v) for v in part._learned.values())
        bare_text = text.replace("M428", "(no change)").replace("M429", "(none)")
        bare, bare_made = program_in(tmp, "short_bare.ngc", bare_text), made_record(bare_text)
        types, told, learned = by_hal(True)
        report("a status without the kinematics type, the type read from HAL: a call whose status still has line 2 while HAL "
               "has the new type (a move of 0.1 mm and the M428 of the text lie between) corrects nothing - every line is under "
               "the type the text gives it (%s), nothing is said or kept (%d, %d)" % (types, len(told), learned),
               types == by_text and not told and not learned)
        types, told, learned = by_hal(True, text_has=False)
        refuses("the same calls on a program whose text has no change (the change is then the machine's own: line 3 is laid "
                "under type 1, %s, and message 6 is said, %d): held for the program that has it" % (types, len(told)),
                not (types == by_text and not told and not learned))
        # (2) the machine stands where the first move ends: the status has no line of this run until line 4 moves, two
        # seconds behind the change of line 2.  One call sees type 0, the next type 1
        text = "G21 G90 G1 F100 X0 Y0 Z0\nM428\nG4 P2\nG1 X10 Y0 Z0 A20 C45\nG1 Y10\nM429\nG1 X0 Y0 Z0 A0 C0\nM2\n"
        path, made = program_in(tmp, "start_gap.ngc", text), made_record(text)
        gap = [(0, (0,) * 6, 0), (0, (0,) * 6, 1), (4, (5, 0, 0, 10, 0, 22.5), 1), (4, (10, 0, 0, 20, 0, 45), 1),
               (5, (10, 10, 0, 20, 0, 45), 1), (7, (0, 0, 0, 0, 0, 0), 0)]
        part = loaded9(path, made, kins_type=0)
        run9(part, gap)
        types, learned = types9(part, made, (1, 4, 5, 7)), sum(len(v) for v in part._learned.values())
        report("a first move the machine does not make (it stands there), the M428 of line 2 and a dwell: the status has no "
               "line yet when the new type is seen.  The text has the change behind line 1: nothing is corrected (%s), said or "
               "kept (%d, %d)" % (types, len(said(part)), learned), types == {1: 0, 4: 1, 5: 1, 7: 0} and not said(part) and not learned)
        bare_text = text.replace("M428", "(no change)")
        other = loaded9(program_in(tmp, "start_gap_bare.ngc", bare_text), made_record(bare_text), kins_type=0)
        run9(other, gap)
        refuses("the same calls on a program without the M428 (the change is the machine's own: %r): held for the program that "
                "has it" % said(other), not (not said(other) and not sum(len(v) for v in other._learned.values())))

        # a run from a line: LinuxCNC throws away what the main program's lines in front of it produce (emctaskmain.cc,
        # the interp_list cleared while the call level is 0), so the G12.1 P1 of line 2 is not made.  The picture follows
        # the machine; it is no change of the program's: the next load has the text's picture again
        text = "G21 G90 G1 F100 X0 Y0 Z0 A20 C45\nG12.1 P1\nG1 X10 Y0 Z0\nG1 Y10\nG1 X20\nG1 Y20\nG13.1\nG1 X0 Y0 Z0 A0 C0\nM2\n"
        path, made = program_in(tmp, "from_line.ngc", text), made_record(text)
        by_text, fresh = {1: 0, 3: 1, 4: 1, 5: 1, 6: 1, 8: 0}, loaded9(path, made, kins_type=0)
        part = loaded9(path, made, kins_type=0)
        from_5 = [(5, (10, 0, 0, 20, 0, 45), 0), (5, (20, 0, 0, 20, 0, 45), 0), (6, (20, 10, 0, 20, 0, 45), 0), (6, (20, 20, 0, 20, 0, 45), 0),
                  (8, (10, 10, 0, 10, 0, 22), 0), (8, (0, 0, 0, 0, 0, 0), 0)]
        run9(part, from_5)
        in_run, told, kept = types9(part, made, (1, 3, 4, 5, 6, 8)), said(part), sum(len(v) for v in part._learned.values())
        pose = cp.ends_of(part._poses.vertex)
        tip = np.asarray(part._poses.tips[pose[int(np.nonzero(made[2] == 5)[0][-1])]], float) / MM
        part._ended_at -= 3.0                                  # the user's reload, not a GUI's own in the moments after a run
        loaded9(path, made, part=part, kins_type=0)
        again = types9(part, made, (1, 3, 4, 5, 6, 8))
        same = len(part._poses.tips) == len(fresh._poses.tips) and np.array_equal(part._poses.tips, fresh._poses.tips)
        report("a run from line 5 with the machine on type 0, where the text has type 1 from line 3 on: in the run the lines "
               "are under the machine's type (%s) and line 5 ends where the module's formula has the tool with the joints at "
               "X20 Y10 Z0 (%s); the text's change is not called the machine's (said: %r); the program loaded again has the "
               "text's picture (%s), pose for pose that of a part without the run" % (in_run, np.round(tip, 3).tolist(), told, again),
               in_run == {1: 0, 3: 0, 4: 0, 5: 0, 6: 0, 8: 0} and np.allclose(tip, trt_tip(20, 10, 0, 20, 45), atol=1e-3)
               and not told and not kept and again == by_text and same)
        # the twin: the run from the START on a machine that stays on type 0 (the change of the text is not made: the
        # program's own, part 4 has it) is kept, and the next load is given it
        other = loaded9(path, made, kins_type=0)
        run9(other, [(1, (0, 0, 0, 20, 0, 45), 0), (3, (10, 0, 0, 20, 0, 45), 0)] + from_5)
        other._ended_at -= 3.0
        loaded9(path, made, part=other, kins_type=0)
        refuses("a run from the start in which the machine does not make the change (kept for the next load: %s, said %r) held "
                "for the run from line 5" % (types9(other, made, (3, 4, 5, 6)), said(other)),
                not (types9(other, made, (1, 3, 4, 5, 6, 8)) == by_text and not said(other)))

        # a long program.  The renderer writes ten vertices for a move that turns: 12000 lines of five axis moves are
        # 120001 vertices.  M428 on its first line: every move is in tip coordinates, by the text
        def turning(n, head="M428\n", foot="M429\n"):
            return head + "".join("G1 X%.3f Y%.3f Z%.3f A%.3f C%.3f F1000\n" % (
                10 * np.cos(k / 50), 10 * np.sin(k / 50), 5 + (k % 7) * 0.1, (0.5 * k) % 80 - 40, 0.5 * k) for k in range(n)) + foot + "M2\n"
        text = turning(12000)
        path, made = program_in(tmp, "long.ngc", text), made_record(text)
        part = loaded9(path, made, kins_type=0)
        modes = sorted(set(part._poses.modes[np.asarray(made[1]) <= 2].tolist()))
        report("a program of %d lines and %d vertices with M428 on its first line, loaded with the machine on type 0: its text "
               "is walked and its moves are mapped as tip coordinates (%s); nothing is said of the kinematics (%d)"
               % (text.count("\n"), len(made[0]), modes, len(said(part))),
               part._typed.timeline is not None and modes == [km.TIP] and not said(part))
        kept, KS.SCAN_VERTICES = KS.SCAN_VERTICES, 100000
        try:
            short = loaded9(path, made, kins_type=0)
            again = loaded9(path, made, part=short, kins_type=0)
        finally:
            KS.SCAN_VERTICES = kept
        not_read = SAID_NOT_READ % ("its record has %d vertices, more than 100000" % len(made[0]), 0)
        modes = sorted(set(short._poses.modes.tolist()))
        refuses("the same with the walk's limit at 100000 vertices (not walked, all of it mapped as %s) held for the text's "
                "picture" % modes, not (short._typed.timeline is not None and modes == [km.TIP]))
        report("... and there it is said, once a program, that the text was not read and under which type it is cut: %r"
               % said(short), said(short) == [not_read] and again is short)
        # ... in its run the machine is seen on type 0 and then on type 1: mapped again, and the change is not called
        # one the text did not show
        v = int(np.argmax(np.asarray(made[1]) <= 2))

        def seen_changing(part, record):
            at = [(int(record[2][k]), tuple(float(x) for x in np.r_[record[0][k, :3] / MM, record[0][k, 3:6]]), 1) for k in range(v, v + 40)]
            run9(part, [(0, (0,) * 6, 0)] + at, end=False)
            return sorted(set(part._poses.modes[np.asarray(record[1]) <= 2].tolist())), said(part)
        modes, told = seen_changing(short, made)
        report("... a run in which the machine goes to type 1 in front of the first move maps it again (%s) and says nothing "
               "more (%d said)" % (modes, len(told)), modes == [km.TIP] and told == [not_read])
        # a text of that length in which nothing changes the type is of the type in force: nothing to say; a change the
        # machine makes in its run is the machine's own (message 6)
        plain_text = turning(12000, head="(no change)\n", foot="(none)\n")
        plain_path, plain_made = program_in(tmp, "long_plain.ngc", plain_text), made_record(plain_text)
        kept, KS.SCAN_VERTICES = KS.SCAN_VERTICES, 100000
        try:
            plain = loaded9(plain_path, plain_made, kins_type=0)
        finally:
            KS.SCAN_VERTICES = kept
        modes, at_load = sorted(set(plain._poses.modes.tolist())), said(plain)
        report("the same lines without M428 and M429, the limit at 100000 again: not walked (%s), one pass over the text "
               "shows that nothing in it changes the type: all of it is of the type in force (%s) and nothing is said (%d)"
               % (plain._typed.timeline is None, modes, len(at_load)),
               plain._typed.timeline is None and plain._typed.unread is None and modes == [km.SLIDES] and not at_load)
        modes, told = seen_changing(plain, plain_made)
        refuses("the run of that program, in which the change is the machine's own (said: %r), held for the run of the one "
                "whose text was not read" % [m[:60] for m in told], not told == [])
        report("... and message 6 names the line of its first move, %d" % int(plain_made[2][v]),
               told == [SAID_BY_RUN % int(plain_made[2][v])] and modes == [km.TIP])

        # ---- what the code reviewer's deliberate mistakes showed no test for
        # the walk begins on the type in force at the load
        text = "G21 G90 G1 F100 X1 Y0 Z0\nG1 Y1\nM429\nG1 X2\nM2\n"
        path, made = program_in(tmp, "starts.ngc", text), made_record(text)
        on_tip, on_slides = (types9(loaded9(path, made, kins_type=k), made, (1, 2, 4)) for k in (1, 0))
        report("a program loaded with the machine on type 1: its moves in front of its first change are of type 1, those "
               "behind its M429 of type 0 (%s)" % on_tip, on_tip == {1: 1, 2: 1, 4: 0})
        refuses("the same loaded on type 0 (%s)" % on_slides, not on_slides == {1: 1, 2: 1, 4: 0})

        # the machine's own point at the load, position less tool offset, under the type in force there.  The machine
        # stands on type 1 at A20 C45 with a tool of 7 mm, the DRO at X5 Y3 Z2; the program goes to the identity type
        # and moves X, then Y.  The joints stay at the change: they are the ones the module's formula gives the
        # status's position for (solved from that formula), and the moves end with X, then Y, at 10
        def joints_of(position, a, c, tool):
            zero = np.array(trt_tip(0, 0, 0, a, c, tool))
            m = np.array([np.array(trt_tip(*unit, a, c, tool)) - zero for unit in np.eye(3)]).T
            return np.linalg.solve(m, np.asarray(position, float) - zero)
        text = "M429\nG21 G90 G1 F100 X10\nG1 Y10\nM2\n"
        path = program_in(tmp, "from_tip.ngc", text)

        def from_start(kins=1, tool=7.0, offset=True):
            rec, kinds, lines = cp.preview(cp.items_of(text), np.array([5.0, 3.0, 2.0, 20.0, 0.0, 45.0, 0.0, 0.0, 0.0]), tool=tool)[:3]
            rec = rec.copy()
            rec[:, :3] *= MM
            part = typed_part()
            geom = Geom(rec, kinds, lines, "XYZAC", tool_offsets=[(0, (0.0, 0.0, tool * MM) + (0.0,) * 6)])
            position = (5.0, 3.0, 2.0 + tool, 20.0, 0.0, 45.0, 0.0, 0.0, 0.0)
            part.load_program(Canon(geom), Stat(mm=True, kins_type=kins, file=path, position=position, actual_position=position,
                                                tool_offset=(0.0, 0.0, tool if offset else 0.0) + (0.0,) * 6))
            pose = cp.ends_of(part._poses.vertex)
            return [np.asarray(part._poses.tips[pose[int(np.nonzero(lines == n)[0][-1])]], float) / MM for n in (2, 3)], said(part)
        j = joints_of((5.0, 3.0, 9.0), 20.0, 45.0, 7.0)
        want = [np.array(trt_tip(10.0, j[1], j[2], 20.0, 45.0, 7.0)) - [0, 0, 7.0], np.array(trt_tip(10.0, 10.0, j[2], 20.0, 45.0, 7.0)) - [0, 0, 7.0]]
        got, told = from_start()
        off = float(np.abs(np.array(got) - np.array(want)).max())
        report("a program loaded with the machine on type 1 at A20 C45, the DRO at X5 Y3 Z2 under a tool of 7 mm (the joints "
               "there by LinuxCNC's formula: %s), that goes to the identity type and moves X, then Y, to 10: its moves end "
               "where the formula puts the tip with the joints at X10 and the Y Z they had, then at Y10 (%s and %s mm; "
               "off by %.1e), and nothing is said" % (np.round(j, 3).tolist(), np.round(got[0], 3).tolist(), np.round(got[1], 3).tolist(), off),
               off < 2e-3 and not told)
        for what, other in (("with the machine taken to stand on type 0 at the load", from_start(kins=0)[0]),
                            ("with a status that has the position but not the tool's offset", from_start(offset=False)[0])):
            refuses("the same %s: off by %.1f mm" % (what, np.abs(np.array(other) - np.array(want)).max()),
                    np.abs(np.array(other) - np.array(want)).max() > 0.5)

        # G43.4 changes the type where the status has a kinematics type (master), and nowhere else
        text = "G21 G90 G1 F100 X0 Y0 Z0\nG43.4 H1\nG1 X1\nG49\nG1 X2\nM2\n"
        path, made = program_in(tmp, "g434.ngc", text), made_record(text)
        master = types9(loaded9(path, made, kins_type=0), made, (1, 3, 5))
        by_pins = typed_part(pins=dict(TRT_PINS, **{"kinstype.is-0": True, "kinstype.is-1": False, "kinstype.is-2": False}))
        dev = types9(loaded9(path, made, part=by_pins), made, (1, 3, 5))
        report("G43.4 H1 ... G49: with a kinematics type in the status (master) the move between them is of the tip type, 1, "
               "and the one behind G49 of the identity type again (%s); without one (the type from HAL's pins) G43.4 changes "
               "nothing (%s)" % (master, dev), master == {1: 0, 3: 1, 5: 0} and dev == {1: 0, 3: 0, 5: 0})
        refuses("the picture without a type in the status held for master's", not dev == {1: 0, 3: 1, 5: 0})

        # a tool offset that changes under tip coordinates at an angle (design 4.4, rule 7), through the Stock: the
        # joints stay, the machine reads its point again with the new length.  The preview does not: its record goes on
        # from X0 Y0 Z-7.  By LinuxCNC's formula the point read again is the tip of the joints of X0 Y0 Z0 with the
        # tool 7 mm longer; line 4 words X, line 5 Y, and Z stays what was read
        text = "M428\nG21 G90 G1 F100 X0 Y0 Z0 A20 C45\nG43.1 Z7\nG1 X10\nG1 Y10\nG1 X0 Y0 Z0\nM2\n"
        path = program_in(tmp, "offset.ngc", text)
        rec, kinds, lines, tools = cp.preview(cp.items_of(text), np.zeros(9))[:4]
        told_by_record = [rec[int(np.nonzero(lines == n)[0][-1]), :3].copy() for n in (4, 5)]
        rec = rec.copy()
        rec[:, :3] *= MM
        geom = Geom(rec, kinds, lines, "XYZAC", tool_offsets=[(int(np.argmax(tools[:, 2] != 0)), (0.0, 0.0, 7.0 * MM) + (0.0,) * 6)])
        part = typed_part()
        part.load_program(Canon(geom), Stat(mm=True, kins_type=0, file=path))
        pose = cp.ends_of(part._poses.vertex)
        got = [np.asarray(part._poses.tips[pose[int(np.nonzero(lines == n)[0][-1])]], float) / MM for n in (4, 5)]
        j = joints_of((0.0, 0.0, 0.0), 20.0, 45.0, 0.0)
        again = np.array(trt_tip(j[0], j[1], j[2], 20.0, 45.0, 7.0)) - [0, 0, 7.0]
        want = [np.array([10.0, again[1], again[2]]), np.array([10.0, 10.0, again[2]])]
        off = float(np.abs(np.array(got) - np.array(want)).max())
        report("G43.1 Z7 under the tip type at A20 C45, loaded through the Stock: the machine's point read again is %s by "
               "LinuxCNC's formula, and the moves behind the code end at X10 with that Y and Z, then at Y10 (%s and %s mm; off "
               "by %.1e); nothing is said" % (np.round(again, 3).tolist(), np.round(got[0], 3).tolist(), np.round(got[1], 3).tolist(), off),
               off < 2e-3 and not said(part))
        refuses("the record's own numbers for those ends (%s, %s) held for the machine's: off by %.2f mm"
                % (told_by_record[0].tolist(), told_by_record[1].tolist(), np.abs(np.array(told_by_record) - np.array(want)).max()),
                np.abs(np.array(told_by_record) - np.array(want)).max() > 0.3)

        # what a run's correction leaves uncut is said.  A change only the machine shows, at A20 C45, and an
        # incremental move behind it: not cut from there to the line that words X, Y and Z again (design 4.6), message 5
        text = "G21 G90 G1 F100 X0 Y0 Z0 A20 C45\nG1 X1\n%s\nG1 X5\n%s\nG1 Y3\nG1 X0 Y0 Z0\nG1 X1\nM2\n"
        tip0 = trt_tip(0, 0, 0, 20, 45)
        own = [(1, (0, 0, 0, 10, 0, 22.5), 0), (1, (0, 0, 0, 20, 0, 45), 0),
               (2, (0.5 * (tip0[0] + 1), tip0[1], tip0[2], 20, 0, 45), 1), (2, (1, tip0[1], tip0[2], 20, 0, 45), 1)]

        def corrected(name, g91, g90):
            path, made = program_in(tmp, name, text % (g91, g90)), made_record(text % (g91, g90))
            part = loaded9(path, made, kins_type=0)
            at_load = list(said(part))
            run9(part, own, end=False)
            pose, flags = cp.ends_of(part._poses.vertex), part._poses.flags       # a line is cut: its move's last pose is a move
            cut = {n: bool(flags[pose[int(np.nonzero(made[2] == n)[0][-1])]] & sim.SIMPOSE_MOVE) for n in (1, 2, 4, 6, 7, 8)}
            return at_load, said(part), cut, bool(np.array_equal(flags == sim.SIMPOSE_OFF, ~part._poses.known[part._poses.vertex]))
        at_load, told, cut, dark = corrected("own_incremental.ngc", "G91", "G90")
        not_followed = (SAID_NOT_FOLLOWED % ("4 to 7", 0, "an incremental move")).replace("at line 0", "in front of them")
        report("a change only the machine shows (type 1 from line 2 on, at A20 C45) and G91 G1 X5 behind it: nothing is said "
               "at the load (%d); in the run the moves of lines 4 to 7 are left out of the cut (cut: %s) and that is said, with "
               "message 6: %r" % (len(at_load), cut, told),
               not at_load and told == [not_followed, SAID_BY_RUN % 2] and dark
               and cut == {1: True, 2: True, 4: False, 6: False, 7: False, 8: True})
        _, told, cut, _ = corrected("own_absolute.ngc", "(g91)", "(g90)")
        refuses("the same without G91 (every line is cut, %s; said: %d) held for the program with the incremental move"
                % (cut, len(told)), not (told == [not_followed, SAID_BY_RUN % 2]) and all(cut.values()))

        # a pose the tool only stands at in front of a move that has not begun is not done with the move before it: a
        # change laid in front of that move then takes back nothing the engine was told to cut (design 4.5, step 4).
        # The case: a subroutine of one move called twice - two moves with one line number, one behind the other - and
        # the machine goes to type 1 and back between them, the timer seeing the instant on type 1.  Nothing is cut
        # under the type in between: nothing is said, and the second move is not cut before the machine makes it
        text = "o100 sub\nG1 X[#1]\no100 endsub\nG21 G90 G1 F100 X0 Y0 Z0 A20 C45\no100 call [1]\no100 call [2]\nG1 X3\nM2\n"
        rec, kinds, lines = made_record("G21 G90 G1 F100 X0 Y0 Z0 A20 C45\nG1 X1\nG1 X2\nG1 X3\n")
        made = (rec, kinds, np.array([{1: 4, 2: 2, 3: 2, 4: 7}[int(n)] for n in lines]))
        path = program_in(tmp, "twice.ngc", text)
        second = int(np.nonzero(made[2] == 2)[0][-1])              # the vertex of the second call's move
        tip1 = trt_tip(1, 0, 0, 20, 45)
        there = [(4, (0, 0, 0, 10, 0, 22.5), 0), (4, (0, 0, 0, 20, 0, 45), 0), (2, (0.5, 0, 0, 20, 0, 45), 0), (2, (1, 0, 0, 20, 0, 45), 0),
                 (2, (tip1[0], tip1[1], tip1[2], 20, 0, 45), 1)]

        def pair(then):
            part = loaded9(path, made, kins_type=0)
            part.stock = Heard(part.stock)
            run9(part, there + then, end=False)
            cut, back = 0, []
            for name, count in part.stock.told:
                if name == "cut_to":
                    cut = max(cut, count)
                elif count < cut:
                    back.append((count, cut))
            exchanges = sum(name == "set_pose_count" for name, _ in part.stock.told)
            return part, back, exchanges, part._done - part._poses.first_pose(second), said(part)
        part, back, exchanges, ahead, told = pair([(2, (1, 0, 0, 20, 0, 45), 0)])
        types, kept = types9(part, made, (4, 2, 7)), sum(len(v) for v in part._learned.values())
        report("a subroutine of one move called twice, the machine seen on type 1 and then on type 0 again between the calls: "
               "the poses behind the cut are exchanged twice (%d), never one the engine was told to cut (%s); the program "
               "is as its text has it (%s, %d kept), nothing is said (%d), and the second call's move is not cut while the "
               "machine stands in front of it (%d poses of it done)" % (exchanges, back, types, kept, len(told), ahead),
               exchanges == 2 and not back and types == {4: 0, 2: 0, 7: 0} and not kept and not told and ahead == 0)
        tip2 = trt_tip(2, 0, 0, 20, 45)
        _, back, exchanges, ahead, told = pair([(2, (1.5, tip1[1], tip1[2], 20, 0, 45), 1), (2, (2, tip1[1], tip1[2], 20, 0, 45), 1)])
        refuses("the same with the machine making the second call's move under type 1 (exchanged once: %d; message 6: %r) "
                "held for the pair of changes without a move between" % (exchanges, told), not (exchanges == 2 and not told))
        report("... there the engine is not made to take back a pose either (%s), and message 6 names the line" % back,
               not back and exchanges == 1 and told == [SAID_BY_RUN % 2])

        # a second run: the type the run before ended on is not this run's first.  The text has the change (M428 on
        # its first line); the first run ends on type 1, the machine is put back on the identity type, and the second
        # run does what the first did: the text has it right both times, and nothing is exchanged or said
        text = "M428\nG21 G90 G1 F100 X0 Y0 Z0 A20 C45\nG1 X1\nG1 X2\nM2\n"
        path, made = program_in(tmp, "second_run.ngc", text), made_record(text)
        j2 = joints_of((2.0, 0.0, 0.0), 20.0, 45.0, 0.0)
        moves = [(2, (0, 0, 0, 10, 0, 22.5), 1), (2, (0, 0, 0, 20, 0, 45), 1), (3, (0.5, 0, 0, 20, 0, 45), 1), (3, (1, 0, 0, 20, 0, 45), 1),
                 (4, (2, 0, 0, 20, 0, 45), 1)]

        def two_runs(made_in_second):
            part = loaded9(path, made, kins_type=0)
            part.stock = Heard(part.stock)
            run9(part, [(0, (0,) * 6, 0)] + moves)
            first = sum(name == "set_pose_count" for name, _ in part.stock.told)
            del part.stock.told[:]
            start = (4, (j2[0], j2[1], j2[2], 20, 0, 45), 0)       # the line of the run before still in the status
            run9(part, [start] + (moves if made_in_second else [(n, p, 0) for n, p, _ in moves]))
            return first, sum(name == "set_pose_count" for name, _ in part.stock.told), said(part), types9(part, made, (2, 3, 4))
        first, again, told, types = two_runs(True)
        report("a program with M428 on its first line run twice, the machine put back on type 0 between the runs: in neither "
               "run is a pose exchanged (%d, %d), the lines stay under type 1 (%s) and nothing is said (%d)"
               % (first, again, types, len(told)), (first, again) == (0, 0) and types == {2: 1, 3: 1, 4: 1} and not told)
        first, again, told, types = two_runs(False)
        refuses("a second run in which the machine does not make the change (exchanged: %d, lines under %s, said %d) held "
                "for the one that does" % (again, types, len(told)), not (again == 0 and types == {2: 1, 3: 1, 4: 1} and not told))

        # what a run showed is kept for the program as it was loaded.  The machine does not make the text's M428: loaded
        # and run on type 0, line 4 on stays under type 0, and the program loaded again on type 0 is given that.  Loaded
        # with the machine on type 1 it is another picture: an M428 that is not made leaves the machine on the type it
        # has, and every line is under type 1
        text = "G21 G90 G1 F100 X0 Y0 Z0 A20 C45\nG1 X1\nM428\nG1 X2\nG1 X3\nM2\n"
        path, made = program_in(tmp, "kept.ngc", text), made_record(text)
        part = loaded9(path, made, kins_type=0)
        by_text = types9(part, made, (1, 2, 4, 5))
        run9(part, [(1, (0, 0, 0, 10, 0, 22.5), 0), (1, (0, 0, 0, 20, 0, 45), 0), (2, (1, 0, 0, 20, 0, 45), 0), (4, (1.5, 0, 0, 20, 0, 45), 0),
                    (4, (2, 0, 0, 20, 0, 45), 0), (5, (3, 0, 0, 20, 0, 45), 0)])
        in_run = types9(part, made, (1, 2, 4, 5))
        part._ended_at -= 3.0
        same_start = types9(loaded9(path, made, part=part, kins_type=0), made, (1, 2, 4, 5))
        part._ended_at -= 3.0
        other_start = types9(loaded9(path, made, part=part, kins_type=1), made, (1, 2, 4, 5))
        report("a program with moves in front of its M428, loaded on type 0 (%s by its text) and run on a machine that does "
               "not make the change (%s in the run, message 6: %d): loaded again on type 0 it is given what the run showed "
               "(%s); loaded on type 1 it is not - every line is under type 1 (%s)"
               % (by_text, in_run, len(said(part)), same_start, other_start),
               by_text == {1: 0, 2: 0, 4: 1, 5: 1} and in_run == {1: 0, 2: 0, 4: 0, 5: 0} and same_start == in_run
               and other_start == {1: 1, 2: 1, 4: 1, 5: 1} and said(part) == [SAID_BY_RUN % 4])
        refuses("the load on the type the run began on held for the picture of a load on type 1", not same_start == {1: 1, 2: 1, 4: 1, 5: 1})

        # a stretch whose type the text does not tell is cut during the run (design 4.6), under the type in force when
        # the cut comes to its first move - also where the status never has a line of it: a program's last moves, made
        # between two looks at the status.  The machine stays on type 0; the moves end where LinuxCNC's formula has
        # the tool with the joints at X2 and X3
        text = "G21 G90 G1 F100 X0 Y0 Z0 A20 C45\nG1 X1\nG12.1 P#5399\nG1 X2\nG1 X3\nM2\n"
        path, made = program_in(tmp, "last_moves.ngc", text), made_record(text)
        part = loaded9(path, made, kins_type=0)
        _, _, engine = watched(part)

        def cut_lines(part):
            pose, flags = cp.ends_of(part._poses.vertex), part._poses.flags
            ends = {n: pose[int(np.nonzero(made[2] == n)[0][-1])] for n in (1, 2, 4, 5)}
            return ({n: bool(flags[k] & sim.SIMPOSE_MOVE) for n, k in ends.items()},
                    [np.asarray(part._poses.tips[ends[n]], float) / MM for n in (4, 5)])
        as_loaded = cut_lines(part)[0]
        stat = run9(part, [(1, (0, 0, 0, 10, 0, 22.5), 0), (1, (0, 0, 0, 20, 0, 45), 0), (2, (0.5, 0, 0, 20, 0, 45), 0),
                           (2, (1, 0, 0, 20, 0, 45), 0)], end=False)
        stat.at(0, (3, 0, 0, 20, 0, 45))                       # the program read to its end: no line, the interpreter waits
        stat.interp_state = INTERP_WAITING                     # for the last moves
        part._follow(stat)
        part._follow(stat.at(0, (3, 0, 0, 20, 0, 45), running=False))
        cut, tips = cut_lines(part)
        off = float(np.abs(np.array(tips) - np.array([trt_tip(2, 0, 0, 20, 45), trt_tip(3, 0, 0, 20, 45)])).max())
        report("a G12.1 with a computed P in front of a program's last two moves, which the machine makes between two looks "
               "at the status (its line goes from 2 to none): the moves take the type the machine is on (%s) and are cut "
               "when the run completes (cut: %s, the engine told to cut all: %d), ending where the module's formula has the "
               "tool (off by %.1e mm)" % (types9(part, made, (4, 5)), cut, engine.get("cut_all", 0), off),
               types9(part, made, (4, 5)) == {4: 0, 5: 0} and cut == {1: True, 2: True, 4: True, 5: True}
               and engine.get("cut_all", 0) == 1 and off < 2e-3)
        refuses("the program as it was loaded (cut: %s) held for the one that has run" % as_loaded,
                not as_loaded == {1: True, 2: True, 4: True, 5: True})

        # messages 4 and 5 are said once a PROGRAM (design 3.3): another program in the same session is told its own
        def other_of(name):
            with open(os.path.join(MADE, name)) as f:
                return program_in(tmp, "too_" + name, "(another program)\n" + f.read())
        for what, name, messages in (
                ("message 4", "computed_p.ngc", [SAID_NOT_TOLD % (span, "a G12.1 with a computed P") for span in ("4 to 7", "5 to 8")]),
                ("message 5", "incremental.ngc", [SAID_NOT_FOLLOWED % (span, n, "an incremental move") for span, n in (("6 to 9", 5), ("7 to 10", 6))])):
            part = loaded(os.path.join(MADE, name))[0]
            part._ended_at -= 3.0
            twice = list(loaded(os.path.join(MADE, name), part=part)[1])
            part._ended_at -= 3.0
            told = loaded(other_of(name), part=part)[1]
            report("%s: a program that has a stretch to tell of, and then another one with the same a line further down, "
                   "in one session: each is told its own lines (%d said)" % (what, len(told)), told == messages)
            refuses("%s: the first program loaded twice (said %d time) held for two programs" % (what, len(twice)), not twice == messages)


# ------------------------------------------------------------------------------- 10: the start of a program
OFF = sim.SIMPOSE_OFF


class Given:
    """The engine, and the poses it has: what clear_poses, set_pose_count and add_poses left it
    with.  arrays(): tips, tools, flags, and the tool directions (None where none were given);
    cleared: how often clear_poses was called; counts: what set_pose_count was called with."""

    def __init__(self, engine):
        self.engine, self.rows, self.cleared, self.counts = engine, [], 0, []

    def __getattr__(self, name):
        return getattr(self.engine, name)

    def clear_poses(self):
        self.rows, self.cleared = [], self.cleared + 1
        return self.engine.clear_poses()

    def set_pose_count(self, count):
        del self.rows[count:]
        self.counts.append(int(count))
        return self.engine.set_pose_count(count)

    def add_poses(self, tips, tools, flags, directions=None):
        for i in range(len(tips)):
            self.rows.append((np.array(tips[i]), np.array(tools)[i], np.array(flags)[i], None if directions is None else np.array(directions[i])))
        return self.engine.add_poses(tips, tools, flags, directions)

    def arrays(self):
        upright = all(r[3] is None for r in self.rows)
        return (np.array([r[0] for r in self.rows]), np.array([r[1] for r in self.rows]), np.array([r[2] for r in self.rows]),
                None if upright else np.array([np.float32([0, 0, 1]) if r[3] is None else r[3] for r in self.rows]))


def cut_of(stock, wait=300):
    """The engine's result once it is idle: the volume left, in cubic inches as its lines along Z
    have it, and how many vertices of its surface each kind of cut has, {SIMKIND: count}."""
    t0, quiet = time.time(), 0
    while time.time() - t0 < wait and quiet < 3:
        stock.wait_idle(500)
        quiet = 0 if stock.busy() else quiet + 1
    kinds = {}
    for _, v, _ in stock.take_meshes():
        k = np.frombuffer(np.frombuffer(bytes(v), dtype=np.uint8).reshape(-1, sim.VERTEX_BYTES)[:, 12:16].tobytes(), dtype=np.float32)
        for kind, count in zip(*np.unique(np.round(k).astype(int), return_counts=True)):
            kinds[int(kind)] = kinds.get(int(kind), 0) + int(count)
    return stock.stats()["volume"][2], kinds


def same_bits(a, b):
    """To the bit: arrays of one type, shape and content; lists of such; None for None."""
    if a is None or b is None:
        return a is None and b is None
    if isinstance(a, (list, tuple)):
        return isinstance(b, (list, tuple)) and len(a) == len(b) and all(same_bits(x, y) for x, y in zip(a, b))
    a, b = np.asarray(a), np.asarray(b)
    return a.dtype == b.dtype and a.shape == b.shape and np.array_equal(a, b)


#: the tilting-table demo as the GUI runs of builds 2 to 2c had it (gui-run5b.tsv, build2c-records.npz): its TCP show at X0
#: went through the plate.  The demo runs that show 20 mm off the face now; the tests of those runs keep the old text
TDR_KEY = "xyzab-tdr-stock-2c"


def demo_path(key):
    """The text a key of tests/data/demo-records.npz was recorded from: demos/<key>.ngc, or a program the tests keep
    (demos/record_demos.py, KEPT)."""
    if key == TDR_KEY:
        return os.path.join(DATA, "build2c", "xyzab-tdr-stock.ngc")
    return os.path.join(HERE, "demos", key + ".ngc")


def demo_record(key, spindle=0, at=None):
    """A demo program's record as LinuxCNC master's preview wrote it (tests/data/demo-records.npz,
    made by demos/record_demos.py with master's own gcode module, the machine at X0 Y0 Z100 mm
    and no tool in the spindle): the Geom, the block of its WORKPIECE comment (lo, hi in inches),
    its tool table {number: diameter in mm}, and whether the demo's text is the one the record was
    made of.  Master's GUIs begin a preview with "T<the tool in the spindle> M6"
    (lib/python/rs274/preview_helpers.py, preview_initcodes): that is the record's vertex 0, a
    tool change at the preview's zero, and its tool number is the one in the spindle - spindle
    here, 0 in the file.  at: X Y Z in inches of the point the machine stood at when the program
    was opened, where it is to be another one: the record's vertex 1, the program's own tool
    change, which the renderer writes where the machine stands."""
    import hashlib
    z = np.load(os.path.join(DATA, "demo-records.npz"))
    letters = str(z[key + "/letters"])
    rec = np.array(km.record_nine(z[key + "/axis_positions"], letters))
    if at is not None:
        rec[1, :3] = at
    offsets = [(int(r), tuple(v)) for r, v in zip(z[key + "/offset_rows"], z[key + "/offset_values"])]
    geom = Geom(rec, z[key + "/kinds"], z[key + "/lines"], letters, tool_offsets=offsets)
    geom.tools = z[key + "/tools"].astype(np.int32)
    numbers = [None if n < 0 else int(n) for n in z[key + "/tool_numbers"]]
    numbers[1] = int(spindle)
    geom.tool_numbers = numbers
    points = z[key + "/workpiece"]
    with open(demo_path(key), "rb") as f:
        current = hashlib.sha256(f.read()).hexdigest() == str(z[key + "/sha256"])
    return geom, (tuple(points.min(axis=0)), tuple(points.max(axis=0))), {int(n): float(d) for n, d in z[key + "/diameters"]}, current


MASTER = os.path.join(DATA, "master")
#: a metric machine without a rotary letter, for LinuxCNC master's records of the programs of tests/data/master
MASTER_INI = "[KINS]\nKINEMATICS = trivkins\n[TRAJ]\nCOORDINATES = X Y Z\nLINEAR_UNITS = mm\n[CUT_SIMULATOR]\nSTOCK_RESOLUTION = 0.5\n"


def master_record(name, spindle=0):
    """LinuxCNC master's own record of tests/data/master/<name>.ngc (its preview's parse of the
    file; the README there says how it was made): the Geom, the block of its WORKPIECE comment
    (lo, hi in inches; None: it has none) and its tool table {number: diameter in mm}.
    spindle: the tool in the spindle - the number of the record's first tool change, master's
    own "T<the tool in the spindle> M6" (0 in the files)."""
    with open(os.path.join(MASTER, name + ".json")) as f:
        r = json.load(f)
    letters = r["letters"]
    rec = np.array(km.record_nine(np.array(r["axis_positions"], dtype=np.float32).reshape(r["n"], -1), letters))
    geom = Geom(rec, r["kinds"], r["lines"], letters, axes=len(letters) > 3, tool_offsets=[(int(a), tuple(b)) for a, b in r["tool_offsets"]])
    geom.tools = np.array(r["tools"], dtype=np.int32)
    geom.tool_numbers = [None, int(spindle)] + [int(n) for n in r["tool_numbers"][2:]]
    box = None
    if r["workpieces"]:
        points = np.array(r["workpieces"][0])
        box = (tuple(points.min(axis=0)), tuple(points.max(axis=0)))
    return geom, box, {int(n): float(d) for n, d in r["diameters"].items()}


def tools_at_load(ks, load):
    """The tool number a kmotion_stock's load_program takes for every vertex of the program that
    load() gives a part (-1: the tool in the spindle): what its program_tools answers there."""
    seen, real = [], ks.program_tools

    def watched(geom, text=None):
        seen.append(real(geom, text).tolist())
        return real(geom, text)
    ks.program_tools = watched
    try:
        load()
    finally:
        ks.program_tools = real
    return seen[-1] if seen else None


def master_load(ks, name, spindle=0, text=None, ini=MASTER_INI):
    """master_record(name, spindle) given to a part of a kmotion_stock (the one under test, the
    frozen copy), the machine at X0 Y0 Z100 mm.  text: a file to be read as the program's text in
    place of the record's own.  Returns the part (its engine watched: Given), the tool of every
    vertex (tools_at_load), what the load logged, and the block (inches)."""
    geom, box, diameters = master_record(name, spindle)
    part = ks.StockPart(ks.Settings(Ini(ini), HERE))
    part.stock = Given(part.stock)
    point = (0.0, 0.0, 100.0) + (0.0,) * 6
    stat = Stat(mm=True, tool_in_spindle=spindle, file=text or os.path.join(MASTER, name + ".ngc"), position=point, actual_position=point)
    since = len(LOG.lines)
    tools = tools_at_load(ks, lambda: part.load_program(Canon(geom, [Tool(n, d) for n, d in sorted(diameters.items())], box), stat))
    return part, tools, LOG.lines[since:], box


def laid(vertices, numbers=(None,), unit=1.0):
    """A record laid by hand for a machine without a rotary letter.  vertices: (x, y, z, kind,
    line) or (x, y, z, kind, line, the ordinal of its tool change), lengths in a unit of `unit`
    inches; numbers: the tool of each change, entry 0 None (rs274.glcanon_bake's tool_numbers).
    Kinds: 0 a traverse, 1 a feed, 3 a jump's record, 4 a dwell's, 5 a tool change's."""
    v = [tuple(row) + (0,) * (6 - len(row)) for row in vertices]
    rec = np.zeros((len(v), 9))
    rec[:, :3] = np.array([row[:3] for row in v], dtype=np.float64) * unit
    geom = Geom(rec, [row[3] for row in v], [row[4] for row in v], "XYZ", axes=False)
    geom.tools = np.array([row[5] for row in v], dtype=np.int32)
    geom.tool_numbers = list(numbers)
    return geom


def plain_part(ks, geom, box="0 0 -1 4 2 0", unit=1.0, resolution=0.02, spindle=1, diameter=0.5):
    """A machine without a rotary letter through a kmotion_stock (the one under test, the frozen
    copy): its part with geom given and cut.  The ini file's STOCK_BOX, the resolution and the
    diameter of tool 1 are in machine units (unit: inches per machine unit)."""
    text = ("[KINS]\nKINEMATICS = trivkins\n[TRAJ]\nCOORDINATES = X Y Z\nLINEAR_UNITS = %s\n[CUT_SIMULATOR]\nSTOCK_BOX = %s\n"
            "STOCK_RESOLUTION = %g\n" % ("inch" if unit == 1.0 else "mm", box, resolution))
    part = ks.StockPart(ks.Settings(Ini(text), HERE))
    part.stock = Given(part.stock)
    part.load_program(Canon(geom, [Tool(1, diameter)]), Stat(mm=unit != 1.0, tool_in_spindle=spindle))
    return part


def part10():
    print("10 the start of a program: the tool cuts nothing by standing in front of the first move, nor by a first traverse "
          "that begins inside the block")
    old = frozen_stock()
    if old is None:
        print("  --   the frozen copy is not at hand (%s): the start of a program is not compared" % FROZEN)
        return
    pi = np.pi
    said_standing, said_traverse = "nothing is cut where the tool only stands in front of the first move", "is a traverse: it is not cut"

    def logged(text, since):
        return sum(text in line for line in LOG.lines[since:])

    # (a) the record master's preview makes of the pocket demo for sim.xyzac-trt: vertex 0 is master's own tool change
    # at the preview's zero, which is the middle of the block's bottom; vertex 1 the program's T2 M6, recorded where
    # the machine stands; vertex 2 the jump's record where the first feed begins.  The machine is a module machine
    # whose kinematics change their type: the program goes the typed way, its text walked
    def pocket(ks, spindle, at=None, resolution=0.5):
        geom, box, diameters, current = demo_record("pocket-a90-xyzac", spindle, at)
        part = ks.StockPart(ks.Settings(Ini(TRT_INI + "[CUT_SIMULATOR]\nSTOCK_RESOLUTION = %g\n" % resolution), HERE, TRT_FILE), dict(TRT_PINS))
        part.stock = Given(part.stock)
        point = (0.0, 0.0, 100.0) + (0.0,) * 6
        part.load_program(Canon(geom, [Tool(n, d) for n, d in sorted(diameters.items())], box),
                          Stat(mm=True, kins_type=0, tool_in_spindle=spindle, file=os.path.join(HERE, "demos", "pocket-a90-xyzac.ngc"),
                               position=point, actual_position=point))
        return part, box, current
    since = len(LOG.lines)
    (new2, box, current), (new0, _, _) = pocket(KS, 2), pocket(KS, 0)
    told = logged(said_standing, since)
    (old2, _, _), (old0, _, _) = pocket(old, 2), pocket(old, 0)
    block = float(np.prod(np.array(box[1]) - np.array(box[0])))
    taken = {name: (block - cut_of(p.stock)[0]) / MM ** 3 for name, p in (("new2", new2), ("new0", new0), ("old2", old2), ("old0", old0))}
    hole = pi * 4.0 ** 2 * 30.0                                # tool 2 is 8 mm across, the block 30 mm high: a hole right through
    report("the pocket demo's text is the one its record was made of (tests/data/demo-records.npz; else demos/record_demos.py is to be run)", current)
    report("master's record of the pocket demo on sim.xyzac-trt (the typed way), tool 2 in the spindle: the cut takes %.2f mm3 - "
           "what the frozen copy takes with no tool in the spindle (%.2f), and what this build takes then (%.2f): nothing is cut "
           "at the preview's zero, the middle of the block's bottom; the log says so at either load (%d)"
           % (taken["new2"], taken["old0"], taken["new0"], told),
           new2._typed is not None and abs(taken["new2"] - taken["old0"]) < 1e-6 and abs(taken["new0"] - taken["old0"]) < 1e-6
           and taken["old0"] > 100.0 and told == 2)
    refuses("the frozen copy with tool 2 in the spindle held for the same cut: it takes %.2f mm3 more, the hole of %.0f mm3 that an "
            "8 mm tool standing at the zero makes through 30 mm" % (taken["old2"] - taken["old0"], hole),
            not abs(taken["old2"] - taken["old0"]) < 1e-6 and abs(taken["old2"] - taken["old0"] - hole) < 0.03 * hole)

    def kept(part):
        """Everything a part keeps of a program and gives its engine, the flags apart: (the rest, the part's flags, the engine's)."""
        p, given = part._poses, part.stock.arrays()
        rest = [part._lines, part._tips, given[0], given[1], given[3]]
        rest += [] if p is None else [p.status, p.tips, p.directions, p.vertex, p.follow, p.known, p.switch]
        return rest, part._flags, given[2]
    (rest, flags, engine), (rest_old, flags_old, engine_old) = kept(new2), kept(old2)
    named = np.arange(len(flags)) < 2                          # poses 0 and 1: the two tool changes; pose 2 is where the first feed begins
    report("... and of what the part keeps and the engine is given (line numbers, tips, tools, tool directions, the model's poses: "
           "%d arrays of %d poses) everything is the frozen copy's to the bit - except the flags of poses 0 and 1, the two tool "
           "change records in front of the first move, which are the frozen copy's with SIMPOSE_OFF added; pose 2, where the first "
           "feed begins, keeps its flags (%s -> %s)" % (len(rest), len(flags), flags_old[:4].tolist(), flags[:4].tolist()),
           same_bits(rest, rest_old) and len(rest) == 12 and same_bits(flags, flags_old | np.where(named, OFF, 0).astype(np.int32))
           and same_bits(engine, flags) and same_bits(engine_old, flags_old) and not flags_old[:3].any())
    refuses("the frozen copy's flags held for this build's without that exception", not same_bits(flags, flags_old))
    refuses("the frozen copy's arrays for the record with one X a thousandth of an inch away",
            not same_bits(rest, kept(pocket(old, 2, at=(0.001, 0.0, 100.0 * MM))[0])[0]))
    # ... and the machine inside the block when the program was opened: the program's own tool change is recorded there
    inside = (5.0 * MM, 5.0 * MM, 10.0 * MM)
    new_in, old_in = pocket(KS, 0, inside)[0], pocket(old, 0, inside)[0]
    took, took_old = ((block - cut_of(p.stock)[0]) / MM ** 3 for p in (new_in, old_in))
    stand = pi * 4.0 ** 2 * 20.0                               # tool 2 upright at Z10 in a block 30 high
    report("the same program opened with the machine at X5 Y5 Z10, inside the block (the program's T2 M6 is recorded there) and "
           "no tool in the spindle: %.2f mm3, the cut of the program opened with the machine clear of the block (%.2f)"
           % (took, taken["old0"]), abs(took - taken["old0"]) < 1e-6)
    refuses("the frozen copy's cut of that record: %.2f mm3 more, the %.0f mm3 that tool 2 takes standing there"
            % (took_old - taken["old0"], stand), not abs(took_old - taken["old0"]) < 1e-6 and abs(took_old - taken["old0"] - stand) < 0.03 * stand)

    # (b) a first move that is a traverse - laid by hand: LinuxCNC's renderer writes no traverse in front of a
    # program's first feed (gcode_renderer.cc swallows them: "it repositions the tool, it is not a line").  A
    # machine without a rotary letter, inches; the block 4 x 2 x 1 under Z0; tool 1 is 0.5 across.
    # P inside the block, Q inside, E inside; U above P, clear of the block
    P, Q, E, U = (1.0, 1.0, -0.5), (3.0, 1.0, -0.5), (3.0, 1.6, -0.5), (1.0, 1.0, 0.5)
    whole = 4.0 * 2.0 * 1.0
    slot = (0.5 * 0.6 + pi * 0.25 ** 2) * 0.5                  # the feed Q -> E alone, 0.5 deep

    def cut(ks, vertices, **more):
        part = plain_part(ks, laid(vertices, **{k: more.pop(k) for k in ("numbers",) if k in more}), **more)
        left, kinds = cut_of(part.stock)
        return part, left, kinds
    since = len(LOG.lines)
    part_in, left_in, kinds_in = cut(KS, [P + (3, 1), Q + (0, 2), E + (1, 3)])
    told = logged(said_traverse, since)
    _, left_q, kinds_q = cut(old, [Q + (3, 2), E + (1, 3)])    # the reference: the frozen copy given the program from the traverse's end
    _, left_old, kinds_old = cut(old, [P + (3, 1), Q + (0, 2), E + (1, 3)])
    report("a tool inside the block when the program is given, the first move a traverse through the block to where a feed "
           "begins: %.5f cubic inches are cut - what the frozen copy cuts of the program begun at the traverse's end (%.5f), "
           "the feed's slot (%.5f by its measures) - and nothing of the surface is a rapid's (%d vertices); the log says so (%d)"
           % (whole - left_in, whole - left_q, slot, kinds_in.get(sim.SIMKIND_RAPID, 0), told),
           abs(left_in - left_q) < 1e-9 and abs(whole - left_in - slot) < 0.02 * slot and not kinds_in.get(sim.SIMKIND_RAPID)
           and not kinds_q.get(sim.SIMKIND_RAPID) and kinds_in.get(sim.SIMKIND_FEED, 0) > 100 and told == 1)
    refuses("the frozen copy's cut of that record: %.5f cubic inches, the tool standing at its first point and the traverse "
            "cut as well, %d vertices a rapid's" % (whole - left_old, kinds_old.get(sim.SIMKIND_RAPID, 0)),
            not (abs(left_old - left_q) < 1e-9 and not kinds_old.get(sim.SIMKIND_RAPID)))
    n = len(part_in._flags)
    last = int(np.nonzero(part_in._flags & sim.SIMPOSE_RAPID)[0][-1])       # the traverse's last piece
    flags_old = plain_part(old, laid([P + (3, 1), Q + (0, 2), E + (1, 3)]))._flags
    engine = part_in.stock.arrays()[2]
    report("... by the flags alone: the part keeps the frozen copy's with SIMPOSE_OFF on poses 0 to %d - the pose the tool stands "
           "at and the traverse's pieces but the last - and the engine is given the same, the traverse's end (pose %d, where the "
           "feed begins) without the traverse's bit: what the tool takes standing there is the feed's"
           % (last - 1, last),
           same_bits(part_in._flags, flags_old | np.where(np.arange(n) < last, OFF, 0).astype(np.int32)) and last == 40
           and np.array_equal(np.nonzero(engine != part_in._flags)[0], [last]) and engine[last] == sim.SIMPOSE_MOVE)
    _, left_end, kinds_end = cut(KS, [P + (3, 1), Q + (0, 2)])
    _, left_end_old, _ = cut(old, [P + (3, 1), Q + (0, 2)])
    _, left_dwell, kinds_dwell = cut(KS, [P + (3, 1), Q + (0, 2), Q + (4, 3), E + (1, 4)])
    report("the traverse the program's only move: nothing is cut (%.5f cubic inches); a dwell's record at its end, then the feed: "
           "the feed's slot (%.5f), nothing a rapid's" % (whole - left_end, whole - left_dwell),
           abs(whole - left_end) < 1e-9 and not kinds_end.get(sim.SIMKIND_RAPID) and not kinds_end.get(sim.SIMKIND_FEED)
           and abs(left_dwell - left_q) < 1e-9 and not kinds_dwell.get(sim.SIMKIND_RAPID))
    refuses("the frozen copy's cut of the lone traverse (%.5f cubic inches)" % (whole - left_end_old), not abs(whole - left_end_old) < 1e-9)
    # the tool above the block: everything as before, the traverse through the block cut and shown as a rapid's
    up = [U + (3, 1), Q + (0, 2), E + (1, 3)]
    since = len(LOG.lines)
    (part_up, left_up, kinds_up), (old_up, left_up_old, kinds_up_old) = cut(KS, up), cut(old, up)
    report("the same program with the tool above the block when it is given: the traverse through the block is cut and its "
           "surface a rapid's, as the frozen copy has it - the same %.5f cubic inches, the same %d vertices a rapid's and %d a "
           "feed's, the part's and the engine's arrays the frozen copy's to the bit, the flags with them; nothing is logged"
           % (whole - left_up, kinds_up.get(sim.SIMKIND_RAPID, 0), kinds_up.get(sim.SIMKIND_FEED, 0)),
           left_up == left_up_old and kinds_up == kinds_up_old and kinds_up.get(sim.SIMKIND_RAPID, 0) > 100
           and same_bits(kept(part_up), kept(old_up)) and whole - left_up > slot * 1.2
           and not logged(said_traverse, since) and not logged(said_standing, since))
    refuses("the cut of the tool that stands inside the block held for that of the tool above it",
            not (left_in == left_up_old and kinds_in == kinds_up_old))
    # a first move that is a feed, from inside the block: cut from that point as before - less what the tool took
    # standing at master's own tool change at the preview's zero, here a quarter of an inch under the block's top
    feed = [P + (3, 1), Q + (1, 2), E + (1, 3)]
    deep = dict(box="-1 -1 -1 4 2 0.25", numbers=(None, 1))
    whole_deep = 5.0 * 3.0 * 1.25
    since = len(LOG.lines)
    part_feed, left_feed, kinds_feed = cut(KS, [(0, 0, 0, 5, 0, 1)] + feed, **deep)
    told = logged(said_standing, since)
    _, left_feed_old, _ = cut(old, [(0, 0, 0, 5, 0, 1)] + feed, **deep)
    _, left_feed_ref, kinds_feed_ref = cut(old, feed, box=deep["box"])
    standing = pi * 0.25 ** 2 * 0.25
    report("a first move that is a feed, begun inside the block, behind master's tool change at the preview's zero (inside the "
           "block too): %.5f cubic inches, what the frozen copy cuts of the record without that tool change (%.5f): the feed is "
           "cut from where the tool stands; the frozen copy takes %.5f more with it, the tool standing at the zero (%.5f by its "
           "measures); the log says so (%d)"
           % (whole_deep - left_feed, whole_deep - left_feed_ref, left_feed - left_feed_old, standing, told),
           abs(left_feed - left_feed_ref) < 1e-9 and kinds_feed == kinds_feed_ref and abs(left_feed - left_feed_old - standing) < 0.03 * standing
           and whole_deep - left_feed > 0.5 and told == 1 and not kinds_feed.get(sim.SIMKIND_RAPID))
    refuses("the frozen copy's cut of the record with master's tool change", not abs(left_feed_old - left_feed_ref) < 1e-9)

    # (c) the tip exactly on a face of the block: the faces are the block's.  A thousandth of an inch outside: as before
    def as_begun_at_q(first, **more):
        """(this build's cut of the traverse from `first` is the frozen copy's of the program begun at Q; it is the frozen copy's of the whole record)"""
        record = [tuple(first) + (3, 1), Q + (0, 2), E + (1, 3)]
        _, left, kinds = cut(KS, record, **more)
        _, left_old, kinds_old = cut(old, record, **more)
        return abs(left - left_q) < 1e-9 and not kinds.get(sim.SIMKIND_RAPID), left == left_old and kinds == kinds_old
    on = {"the side X0": (0.0, 1.0, -0.5), "the top": (1.0, 1.0, 0.0), "the corner X0 Y0 Z0": (0.0, 0.0, 0.0), "the bottom": (1.0, 1.0, -1.0)}
    off = {"0.001 beside the side X0": (-0.001, 1.0, -0.5), "0.001 above the top": (1.0, 1.0, 0.001)}
    faces = {name: as_begun_at_q(point) for name, point in on.items()}
    beside = {name: as_begun_at_q(point) for name, point in off.items()}
    report("the tip on a face of the block when the program is given (%s): the first traverse is not cut, the cut is that of the "
           "program begun at the traverse's end; a thousandth of an inch outside (%s): it is cut as the frozen copy cuts it"
           % (", ".join(on), ", ".join(off)),
           all(inside and not as_old for inside, as_old in faces.values()) and all(as_old and not inside for inside, as_old in beside.values()))
    refuses("a tip on the side X0 held for one beside it, and one beside it for one on it",
            not (faces["the side X0"][1] or beside["0.001 beside the side X0"][0]))
    # ... on a metric machine: the block's faces are no round numbers of inches and the tips are float32.  Of the faces
    # tried, the one whose float32 inch lies outside the block's inch: an exact comparison would have the tip outside
    def mm_face(x, exact=False):
        """A metric machine, the block 0..x mm in X; the tool on the face X = x, then the traverse into the block
        and a feed.  exact: with no allowance for the face (ON_FACE 0).  Returns whether the traverse was left uncut."""
        record = laid([(x, 25.0, -12.0, 3, 1), (x - 60.0, 25.0, -12.0, 0, 2), (x - 60.0, 40.0, -12.0, 1, 3)], unit=MM)
        allowance, KS.ON_FACE = KS.ON_FACE, 0.0 if exact else KS.ON_FACE
        try:
            part = plain_part(KS, record, box="0 0 -25 %g 50 0" % x, unit=MM, resolution=1.0, diameter=12.0)
        finally:
            KS.ON_FACE = allowance
        return bool(part._flags[0] & OFF and part._flags[1] & OFF)
    outside = [x for x in (70.0, 80.0, 90.0, 100.0, 110.0, 120.0) if float(np.float32(x * MM)) > x * MM]
    report("a metric machine, the tool on the block's face X%s mm (as float32 inches %.3g inch beyond the face's inches): on the "
           "face, the first traverse not cut" % ("%g" % outside[0] if outside else "?", float(np.float32(outside[0] * MM)) - outside[0] * MM if outside else 0.0),
           bool(outside) and mm_face(outside[0]))
    refuses("the same with no allowance for a face (ON_FACE 0): the tip is held to be outside and the traverse is cut",
            bool(outside) and not mm_face(outside[0], exact=True))

    # (d) a described machine, a table A about X through the machine's origin, turned to A90 when the program is given.
    # The block is the work's: X0..40, Y-10..10, Z0..20 mm.  By ISO 841, as the design has it (design-model.md,
    # "Sense"), the tool is seen from the work turned right-handed about +X by the angle: the machine's point
    # (x, y, z) is the work's (x, -z, y) at A90.  So of the tool at the machine's (20, 15, 5), (20, -15, 5) and
    # (20, 5, 15), the first alone is inside the block at A90 - and the last alone at A0
    table = ini(keys="ROTARY_TABLE = A\nROTARY_A = X 0 0 0\nSTOCK_RESOLUTION = 1")

    def turned(point, a):
        """Whether the first traverse of a program given with the tool at the machine's point (mm) and the table at a
        is left uncut: the pose it begins at and its pieces but the last are off."""
        pts = np.zeros((3, 9))
        pts[:, :3] = np.array([point, (20.0, 0.0, 40.0), (25.0, 0.0, 40.0)]) * MM
        pts[:, 3] = a
        part = stock_part(table)
        part.load_program(Canon(Geom(pts, [3, 0, 1], [1, 2, 3], "XYZA"), [Tool(1, 6.0)], ((0.0, -10.0 * MM, 0.0), (40.0 * MM, 10.0 * MM, 20.0 * MM))),
                          Stat(mm=True, position=tuple(point) + (a,) + (0.0,) * 5, actual_position=tuple(point) + (a,) + (0.0,) * 5))
        traverse = np.nonzero(part._flags & sim.SIMPOSE_RAPID)[0]
        return part.source.kind, bool(part._flags[0] & OFF) and bool(np.all(part._flags[traverse[:-1]] & OFF)) and len(traverse) > 3
    points = ((20.0, 15.0, 5.0), (20.0, -15.0, 5.0), (20.0, 5.0, 15.0))
    at90, at0 = [turned(p, 90.0) for p in points], [turned(p, 0.0) for p in points]
    report("a described table A, turned to A90 when the program is given: the tool at the machine's X20 Y15 Z5 is inside the "
           "block as the engine has it, the work's, and its first traverse is not cut; at Y-15 Z5 and at Y5 Z15 it is outside "
           "and the traverse is cut (%s).  With the table at A0 it is the other way round (%s)"
           % ([u for _, u in at90], [u for _, u in at0]),
           [u for _, u in at90] == [True, False, False] and [u for _, u in at0] == [False, False, True] and at90[0][0] == "described")
    refuses("the answers at A0 held for those at A90", not [u for _, u in at0] == [True, False, False])

    # (f) a machine without a rotary letter and a record as master's preview writes it: its own tool change at the zero,
    # the program's where the machine stands, the jump's record where the first feed begins; long moves, a traverse
    # between two feeds.  The poses and what the engine is given are the frozen copy's to the bit - EXCEPT the flags
    # of the poses in front of the pose the first move begins at, which have SIMPOSE_OFF added (poses 0 and 1 here)
    master = laid([(0, 0, 0, 5, 0, 1), (0.5, 0.5, 1, 5, 2, 2), (1, 1, 0.2, 3, 4), (1, 1, -0.3, 1, 4), (3.2, 1, -0.3, 1, 5), (3.2, 1.7, -0.3, 1, 6),
                   (3.2, 1.7, 0.2, 0, 7), (1, 1.7, 0.2, 0, 8), (1, 1.7, -0.3, 1, 9), (2.4, 1.7, -0.3, 1, 10), (2.4, 1.7, 1, 0, 11)],
                  numbers=(None, 1, 1))

    def arrays(ks, geom):
        given = Recorder()
        back = ks.program_poses(geom, given, NoImages(), {1: 0.5}, 0.0, 0.05, 1, None)
        return [back[0], back[1], given.poses[0], given.poses[1], given.poses[3]], back[2], given.poses[2]
    (rest, flags, engine), (rest_old, flags_old, engine_old) = arrays(KS, master), arrays(old, master)
    named = np.where(np.arange(len(flags)) < 2, OFF, 0).astype(np.int32)
    part_new, part_old = plain_part(KS, master), plain_part(old, master)
    report("a machine without a rotary letter, a record as master writes it (%d vertices, %d poses): the line numbers, the tips "
           "and what the engine is given of tips, tools and tool directions are the frozen copy's to the bit, from program_poses "
           "and in the part - except the flags of poses 0 and 1 (master's tool change at the zero, the program's own where the "
           "machine stands), which are the frozen copy's with SIMPOSE_OFF added, for the part and for the engine alike"
           % (len(master), len(flags)),
           same_bits(rest, rest_old) and same_bits(flags, flags_old | named) and same_bits(engine, engine_old | named)
           and same_bits(kept(part_new)[0], kept(part_old)[0]) and same_bits(kept(part_new)[1], kept(part_old)[1] | named)
           and same_bits(kept(part_new)[2], kept(part_old)[2] | named) and not flags_old[:3].any() and len(flags) > 100)
    refuses("the frozen copy's flags held for this build's without the exception", not same_bits(flags, flags_old))
    nudged = laid([(0, 0, 0, 5, 0, 1), (0.5, 0.5, 1, 5, 2, 2), (1, 1, 0.2, 3, 4), (1, 1, -0.3, 1, 4), (3.201, 1, -0.3, 1, 5)], numbers=(None, 1, 1))
    refuses("the frozen copy's arrays of a record with one X a thousandth of an inch away",
            not same_bits(rest[:3], [a[:len(arrays(old, nudged)[1])] for a in arrays(old, nudged)[0][:3]]))
    released = released_stock()
    if released is not None:
        (rest_rel, flags_rel, engine_rel) = arrays(released, master)
        report("... and release 0.1.2's (git %s), with the same exception" % RELEASE,
               same_bits(rest, rest_rel) and same_bits(flags, flags_rel | named) and same_bits(engine, engine_rel | named))
    else:
        print("  --   release 0.1.2's own file is not at hand (no git, or no history with %s): compared with the frozen copy only" % RELEASE)
    left_new, left_old = cut_of(part_new.stock)[0], cut_of(part_old.stock)[0]
    _, left_ref, _ = cut(old, [(0, 0, 0, 5, 0, 1), (0.5, 0.5, 1, 5, 2, 2), (1, 1, 0.2, 3, 4), (1, 1, -0.3, 1, 4), (3.2, 1, -0.3, 1, 5),
                               (3.2, 1.7, -0.3, 1, 6), (3.2, 1.7, 0.2, 0, 7), (1, 1.7, 0.2, 0, 8), (1, 1.7, -0.3, 1, 9), (2.4, 1.7, -0.3, 1, 10),
                               (2.4, 1.7, 1, 0, 11)], numbers=(None, 0, 1))
    report("... its cut: %.5f cubic inches, the frozen copy's of the same record with no tool at master's tool change (%.5f); "
           "the tool's tip at the zero is on the block's corner there and takes nothing (the frozen copy's cut with the tool: %.5f)"
           % (whole - left_new, whole - left_ref, whole - left_old), abs(left_new - left_ref) < 1e-9 and whole - left_new > 0.3)

    # (g) the follower of a run and the executed path: nothing changes.  A pose that is off is a pose of the path
    calls = run_along(part_new._tips, part_new._lines, speed=1.9, lag=0.35, wander=lambda i: 0.012 * np.sin(0.7 * i) ** 9)
    stat = Stat(mm=False)
    same = 0
    for line, point, pose in calls:
        results = []
        for part in (part_new, part_old):
            part._follow(stat.at(line, tuple(point)))
            results.append((part._done, part._frontier))
        same += results[0] == results[1]
    for part in (part_new, part_old):
        part._follow(stat.at(0, tuple(calls[-1][1]), running=False))
    path, path_old = (ks.done_path_vertices(p._tips, p._flags, (0.75, 0.25, 0.25, 1.0), (0.3, 0.5, 0.5, 1.0)) for ks, p in ((KS, part_new), (old, part_old)))
    after, after_old = cut_of(part_new.stock)[0], cut_of(part_old.stock)[0]
    report("a run of that program, the status's line 0.35 s behind the tool: poses done and frontier are the frozen copy's after "
           "each of %d calls (%d), all %d poses done at the end; the executed path's vertices are the frozen copy's to the bit; "
           "the program was given to either engine once (%d, %d: no new trigger); and the run cuts what the load cut (%.5f cubic "
           "inches, %.5f)" % (len(calls), same, part_new._done, part_new.stock.cleared, part_old.stock.cleared, whole - after, whole - left_new),
           same == len(calls) and part_new._done == len(part_new._lines) == part_old._done and same_bits(path, path_old) and len(path) > 100
           and part_new.stock.cleared == part_old.stock.cleared == 1 and abs(after - left_new) < 1e-9 and abs(after_old - left_old) < 1e-9)
    again = plain_part(KS, master)
    track = []
    for line, point, pose in calls:
        again._follow(stat.at(line, tuple(point)))
        track.append((again._done, again._frontier))
    other = plain_part(old, master)
    differs = 0
    for (line, point, pose), was in zip(calls, track):
        other._follow(stat.at(line, tuple(np.asarray(point) + [0.0, 0.02, 0.0])))
        differs += (other._done, other._frontier) != was
    refuses("the frozen copy's follower of a tool 0.02 inch beside that run's held for this build's of the run (%d of %d calls differ)"
            % (differs, len(calls)), differs > 0)
    # ... and on the module machine: the pocket demo's poses run through, the status at every pose
    run_new, run_old = pocket(KS, 2)[0], pocket(old, 2)[0]
    stat = Stat(mm=True, kins_type=0, tool_in_spindle=2, file=os.path.join(HERE, "demos", "pocket-a90-xyzac.ngc"))
    status = np.c_[run_new._poses.status[:, :3] / MM, run_new._poses.status[:, 3:6]]
    same = 0
    for k in range(len(status)):
        results = []
        for part in (run_new, run_old):
            part._follow(stat.at(int(part._lines[k]), status[k]))
            results.append((part._done, part._frontier))
        same += results[0] == results[1]
    for part in (run_new, run_old):
        part._follow(stat.at(0, status[-1], running=False))
    ran, ran_old = ((block - cut_of(p.stock)[0]) / MM ** 3 for p in (run_new, run_old))
    report("the pocket demo run on sim.xyzac-trt with tool 2 in the spindle, the status at each of its %d poses: poses done and "
           "frontier are the frozen copy's after every call (%d), the program is given once (%d, %d), and the run cuts %.2f mm3, "
           "what the load cut (%.2f); the frozen copy's run cuts the hole again (%.2f)"
           % (len(status), same, run_new.stock.cleared, run_old.stock.cleared, ran, taken["new2"], ran_old),
           same == len(status) and run_new._done == len(status) and run_new.stock.cleared == run_old.stock.cleared == 1
           and abs(ran - taken["old0"]) < 1e-6 and abs(ran_old - taken["old2"]) < 1e-6)

    # (h) a run that maps the program again from in front of its first move (_exchange): the logged run of
    # xyzac_switchkins.ngc on a part that does not find the program's subroutine file, so that nothing of the
    # record is cut at the load and the run gives every move its type.  The record's vertex 0 is the tool change at
    # the preview's zero, vertex 1 the jump's record where the first move begins
    run = logged_run()
    rec, kinds, lines, letters = logged_record()

    def corrected(ks):
        part = ks.StockPart(ks.Settings(Ini(TRT_INI), HERE, None), dict(TRT_PINS))
        part.stock = Given(part.stock)
        part.load_program(Canon(Geom(rec, kinds, lines, letters)), Stat(mm=True, kins_type=0, file=DEMO))
        at_load = np.array(part._flags)
        replay(part, run, 0.0, 0.1, kins=True)
        return part, at_load
    (part, at_load), (part_old, _) = corrected(KS), corrected(old)
    engine = part.stock.arrays()[2]
    report("a run that gives the whole program again, the first move with it (the logged run on a part that does not find the "
           "subroutine's file: all %d poses off at the load, the run exchanges them from pose 0 on): the tool change at the "
           "preview's zero, pose 0, stays off and pose 1, where the first move begins, is on with every pose behind it - in "
           "the part's flags and in the engine's (%s ...); the vertices' kinds %s" % (len(at_load), engine[:4].tolist(), kinds[:3].tolist()),
           bool(np.all(at_load == OFF)) and 0 in part.stock.counts and engine[0] == OFF and not np.any(engine[1:] & OFF)
           and same_bits(engine, part._flags) and kinds[:3].tolist() == [5, 3, 2] and part._done == len(engine))
    refuses("the frozen copy's flags after that run (pose 0: %d)" % part_old._flags[0], not part_old._flags[0] == OFF)

    # (i) a record without a move.  LinuxCNC master's own records of a program of rapids only and of one that is only
    # a tool change (tests/data/master): the renderer writes no traverse in front of a program's first feed, so each
    # is two tool changes' records - master's own at the preview's zero and the program's, where the machine stands,
    # X0 Y0 Z100 - and both points lie inside the block.  With tool 4 (16 mm) in the spindle
    box_ini = MASTER_INI + "STOCK_BOX = -20 -20 -10 60 40 120\n"            # the block of p6's WORKPIECE comment, for p5, which has none
    for name, what in (("p6_rapids", "a program of rapids only"), ("p5_only_tc", "a program that is only a tool change")):
        left = {}
        for label, ks in (("new", KS), ("old", old)):
            part, _, _, box = master_load(ks, name, spindle=4, ini=box_ini)
            if box is None:
                box = tuple(tuple(v * MM for v in corner) for corner in ((-20.0, -20.0, -10.0), (60.0, 40.0, 120.0)))
            left[label] = cut_of(part.stock)[0]
            if label == "new":
                flags = part.stock.arrays()[2]
        block = float(np.prod(np.array(box[1]) - np.array(box[0])))
        report("master's record of %s (%s.ngc: %d poses, none of them a move), tool 4 in the spindle: nothing is cut - every "
               "pose is off, and the block is whole (%.6f of %.6f cubic inches)" % (what, name, len(flags), left["new"], block),
               len(flags) == 2 and bool(np.all(flags & OFF)) and abs(left["new"] - block) < 1e-9)
        refuses("the frozen copy's cut of that record: the tool standing at the two points takes %.4f cubic inches" % (block - left["old"]),
                not abs(left["old"] - block) < 1e-9)


# ------------------------------------------------------------------------------- 11: M61 in the program's text
TDR_FILE = os.path.join(HERE, "tests", "kinscan", "tdr", "xyzab-tdr.ini")   # sim.xyzab-tdr's own ini lines for the walk of a text
TDR_INI = "[KINS]\nKINEMATICS = xyzab_tdr_kins\n[DISPLAY]\nGEOMETRY = XYZA-B\n[TRAJ]\nCOORDINATES = XYZAB\nLINEAR_UNITS = mm\n"
TDR_DEMO = os.path.join(DATA, "build2c", "xyzab-tdr-stock.ngc")      # demo_path(TDR_KEY): the text of the GUI runs

# A program for a machine without a rotary letter, inches: three slots 0.25 deep in a block 4 x 2 x 0.5 under Z0, the
# first with the tool of T1 M6, the second behind %s (line 7), the third with the tool of T3 M6.  Tool 1 is
# 0.25 across, tool 2 0.5, tool 3 0.125
M61_PROGRAM = """G20 G90
T1 M6
G0 X0.5 Y0.5 Z0.2
G1 Z-0.25 F20
G1 X1.5
G0 Z0.2
%s
G0 X2 Y0.5
G1 Z-0.25
G1 X3
G0 Z0.2
T3 M6
G0 X0.5 Y1.5
G1 Z-0.25
G1 X3
G0 Z0.2
M2
"""
M61_TOOLS = {1: 0.25, 2: 0.5, 3: 0.125}


def m61_slots(second):
    """The cubic inches the three slots of M61_PROGRAM take, by their measures; second: the diameter of the tool
    that cuts the second slot (0: none)."""
    def slot(d, length):
        return (d * length + np.pi * d * d / 4.0) * 0.25
    return slot(0.25, 1.0) + (slot(second, 1.0) if second else 0.0) + slot(0.125, 2.5)


def m61_record(spindle, m61=None, more=()):
    """The record of M61_PROGRAM, laid by hand as LinuxCNC's renderer writes one (gcode_renderer.cc): a tool change's
    record where the tool stands; no traverse behind a tool change until the next feed, whose start gets a jump's
    record; behind a feed every traverse.
    m61 None: as master writes it, the machine at X0 Y0 Z1 and tool `spindle` in the spindle - its own "T<spindle>
    M6" at the preview's zero first (line 0), and nothing for the M61 of line 7 (CHANGE_TOOL_NUMBER only sets the
    canon's tool number there).
    m61 a tool number: as linuxcnc-dev with KMotionX's gcodemodule patch writes it - no tool change of its own, and
    the M61 a tool change's record like an M6's (so the traverse of line 8 is not in it, and line 9 begins with a
    jump's record).
    more: tool numbers of further tool changes recorded behind the last one, where the tool then stands (changes
    the main program's text does not have: a subroutine's)."""
    first = [(0, 0, 1, 5, 2, 1), (0.5, 0.5, 0.2, 3, 4, 1), (0.5, 0.5, -0.25, 1, 4, 1), (1.5, 0.5, -0.25, 1, 5, 1), (1.5, 0.5, 0.2, 0, 6, 1)]
    if m61 is None:
        second = [(2, 0.5, 0.2, 0, 8, 1), (2, 0.5, -0.25, 1, 9, 1), (3, 0.5, -0.25, 1, 10, 1), (3, 0.5, 0.2, 0, 11, 1)]
        third, numbers = 2, [1, 3]
    else:
        second = [(1.5, 0.5, 0.2, 5, 7, 2), (2, 0.5, 0.2, 3, 9, 2), (2, 0.5, -0.25, 1, 9, 2), (3, 0.5, -0.25, 1, 10, 2), (3, 0.5, 0.2, 0, 11, 2)]
        third, numbers = 3, [1, int(m61), 3]
    last = [(3, 0.5, 0.2, 5, 12, third), (0.5, 1.5, 0.2, 3, 14, third), (0.5, 1.5, -0.25, 1, 14, third), (3, 1.5, -0.25, 1, 15, third),
            (3, 1.5, 0.2, 0, 16, third)]
    rows = first + second + last + [(3, 1.5, 0.2, 5, 16, third + 1 + k) for k in range(len(more))]
    numbers = numbers + list(more)
    if m61 is None:                                            # master's own tool change in front: every ordinal one higher
        rows = [(0, 0, 0, 5, 0, 1)] + [r[:5] + (r[5] + 1,) for r in rows]
        numbers = [int(spindle)] + numbers
    return laid(rows, numbers=[None] + numbers)


def part11():
    print("11 M61 in the program's text: where the preview's record does not show the change, the text counts - on every machine")
    old = frozen_stock()
    if old is None:
        print("  --   the frozen copy is not at hand (%s): M61 in the text is not compared" % FROZEN)
        return
    tdr_pins = probe("live-tdr.json")[0]["pins"]

    def tdr(ks, spindle, resolution=0.5, m61_line=None):
        """sim.xyzab-tdr with its demo loaded: master's record of it (tests/data/demo-records.npz: the machine's
        own tool change at the preview's zero, with the tool in the spindle; nothing for the demo's M61 Q2 of line
        20).  m61_line: the record as linuxcnc-dev writes it instead - no tool change of its own, the M61 a tool
        change's record with its Q at its line, where the machine stands: the same vertex with that line.
        resolution: mm, None: the Stock's own choice, as in the GUI runs.
        Returns the part, the block's cubic inches, what the load logged, whether the demo's text is the record's."""
        geom, box, diameters, current = demo_record(TDR_KEY, spindle if m61_line is None else 2)
        if m61_line is not None:
            geom.lines[0] = m61_line
        text = TDR_INI + ("" if resolution is None else "[CUT_SIMULATOR]\nSTOCK_RESOLUTION = %g\n" % resolution)
        part = ks.StockPart(ks.Settings(Ini(text), HERE, TDR_FILE), dict(tdr_pins))
        part.stock = Given(part.stock)
        since = len(LOG.lines)
        part.load_program(Canon(geom, [Tool(n, d) for n, d in sorted(diameters.items())], box),
                          Stat(mm=True, kins_type=0, tool_in_spindle=spindle, file=TDR_DEMO))
        return part, float(np.prod(np.array(box[1]) - np.array(box[0]))), LOG.lines[since:], current

    # (1) nothing recorded, the text has M61 Q2, M6 is not remapped: the tdr demo as LinuxCNC master's AXIS had it
    # in the GUI runs of the build before.  run5 (dist/5axis/build2/gui/logs/run5b.stock.log, 12:04:58): "tool
    # changes [0], tool in the spindle 0 ... 800 poses given (pieces of 0.05 inch) with tools [0]", and nothing was
    # cut.  run5b, M61 Q2 by MDI before the load (12:05:19): "tool changes [2], tool in the spindle 2 ... with tools
    # [2]" and "engine idle: 800 poses cut, lattice (61, 806, 806) (step 0.003937), ... volume 2.0041"
    # That was the engine before the tilt sweep (dist/tilt-sweep, 2026-12-10), which still gives those numbers of these
    # poses.  The engine since cuts the ridges its stamps left (at a step of 0.1 mm: 2.00117 left where it left
    # 2.00269), and its lattice, smoother, takes less memory, so that the Stock refines it a little further: 2.0030 at
    # 0.003872.
    logged_left, logged_step = 2.0030, 0.003872
    part, block, lines, current = tdr(KS, 0, None)
    left = cut_of(part.stock)[0]
    step = part.stock.stats()["step"][0]
    with_tools = [line for line in lines if "poses given" in line]
    report("the tdr demo's text is the one its record was made of (tests/data/demo-records.npz; else demos/record_demos.py is to be run)", current)
    report("the tdr demo as master's preview records it, no tool in the spindle (the record's tool changes: [0]; the demo's M61 "
           "Q2, line 20, is not in it; M6 is not remapped on sim.xyzab-tdr): the text counts, tool 2 cuts from line 20 on (%s), "
           "and the engine leaves %.4f cubic inches of the plate's %.4f at a step of %.6f - what it leaves of LinuxCNC's own run "
           "with tool 2 put into the spindle first (%.4f at %.6f; that run logged 2.0041 at 0.003937 with the engine before "
           "the tilt sweep)"
           % (with_tools[0].split(" with ")[1].split(",")[0] + "]" if with_tools else "?", left, block, step, logged_left, logged_step),
           len(with_tools) == 1 and " with tools [0, 2]," in with_tools[0] and abs(left - logged_left) < 6e-5
           and abs(step - logged_step) < 1e-6 and part.stock.nb_poses() == 800 and not any("is remapped" in line for line in lines))
    part_old, _, lines_old, _ = tdr(old, 0, None)
    left_old = cut_of(part_old.stock)[0]
    refuses("the frozen copy's cut of that record: nothing, %.4f cubic inches left, as run5 showed" % left_old,
            not abs(left_old - logged_left) < 6e-5 and abs(left_old - block) < 1e-9)
    engine = part.stock.arrays()[1]
    report("... the engine's tool of pose 0, master's own tool change, is another than that of the %d poses behind it, which is "
           "one tool" % (len(engine) - 1), len(set(engine[1:].tolist())) == 1 and engine[0] != engine[1])

    # (2) the record has the change: as master writes it once the run has put tool 2 into the spindle (its own "T2
    # M6" in front; run5b).  The record wins as it did: the frozen copy's picture.  (The record linuxcnc-dev writes,
    # with the M61 a tool change's record, is under (3).)
    coarse = {}
    for name, ks, spindle in (("the text", KS, 0), ("the record", KS, 2), ("the record, frozen", old, 2), ("frozen", old, 0)):
        p, _, lines, _ = tdr(ks, spindle, 0.5)
        coarse[name] = (cut_of(p.stock)[0], p.stock.arrays(), [line for line in lines if "program:" in line])
    took = {name: block - c[0] for name, c in coarse.items()}
    report("the same demo as master records it with tool 2 in the spindle (the record's tool changes: [2]): the record wins, the "
           "engine is given the frozen copy's tools and cuts what it cuts (%.5f cubic inches at 0.5 mm) - the picture of the "
           "text's M61 on the record without it (%.5f)" % (took["the record"], took["the text"]),
           took["the record"] == took["the record, frozen"] and abs(took["the record"] - took["the text"]) < 1e-9
           and took["the record"] > 0.3 and same_bits(coarse["the record"][1][1], coarse["the record, frozen"][1][1]))
    refuses("the frozen copy's cut of master's record with no tool in the spindle (%.5f cubic inches)" % took["frozen"],
            not abs(took["frozen"] - took["the text"]) < 1e-9)
    said_text = [line for line in coarse["the text"][2] if "M61" in line]
    report("... the log says which: for the record without it %r; for the other that its tool changes are those of the text's M6 and M61 "
           "together, and the record is taken" % (said_text[0][:150] if said_text else "",),
           len(said_text) == 1 and "record does not show" in said_text[0] and "(line, tool) [(20, 2)]" in said_text[0]
           and sum("M61" in line and "the record is taken" in line for line in coarse["the record"][2]) == 1
           and not any("remapped" in line for name in coarse for line in coarse[name][2]))

    # (3) M6 changes recorded and an M61 in the text that the record lacks, on a machine without a rotary letter:
    # M61_PROGRAM and its record as master writes it
    with tempfile.TemporaryDirectory() as tmp:
        def machine(ks, geom, path, spindle=0, remap=""):
            text = ("[KINS]\nKINEMATICS = trivkins\n[TRAJ]\nCOORDINATES = X Y Z\nLINEAR_UNITS = inch\n[RS274NGC]\n%s\n[CUT_SIMULATOR]\n"
                    "STOCK_BOX = 0 0 -0.5 4 2 0\nSTOCK_RESOLUTION = 0.005\n" % remap)
            part = ks.StockPart(ks.Settings(Ini(text), HERE))
            part.stock = Given(part.stock)
            since = len(LOG.lines)
            part.load_program(Canon(geom, [Tool(n, d) for n, d in M61_TOOLS.items()]), Stat(mm=False, tool_in_spindle=spindle, file=path))
            return part, LOG.lines[since:]

        def tools_by_vertex(ks, geom, path, spindle=0):
            text = ks.text_tool_changes(path)
            return ks.vertex_tools(geom, spindle, text).tolist(), text
        whole, near = 4.0 * 2.0 * 0.5, 0.015                   # the engine's volume of these slots is within 1.5 % of their measures
        path = program_in(tmp, "slots.ngc", M61_PROGRAM % "M61 Q2")
        master, dev = m61_record(0), m61_record(0, m61=2)
        # by the program: vertex 0 master's own tool change; five vertices of lines 2 to 6 with tool 1; four of lines 8
        # to 11 behind the M61 Q2 of line 7; five of lines 12 to 16 behind T3 M6
        want = [0] + [1] * 5 + [2] * 4 + [3] * 5
        got, _ = tools_by_vertex(KS, master, path)
        part, lines = machine(KS, master, path)
        left = cut_of(part.stock)[0]
        part_dev, _ = machine(old, dev, path)
        left_dev = cut_of(part_dev.stock)[0]
        part_old, _ = machine(old, master, path)
        left_old = cut_of(part_old.stock)[0]
        report("a program with T1 M6, M61 Q2 and T3 M6, its record as master writes it (tool changes [0, 1, 3]: its own and the two "
               "M6): the tools of the vertices are the program's, %s - the record's, and from line 7 to the next M6 the text's; "
               "the three slots take %.5f cubic inches, %.5f by their measures with tool 2 in the second, and what the frozen "
               "copy cuts of the record linuxcnc-dev writes, which has the M61 (%.5f)" % (got, whole - left, m61_slots(0.5), whole - left_dev),
               got == want and abs(whole - left - m61_slots(0.5)) < near * m61_slots(0.5) and abs(left - left_dev) < 1e-9)
        refuses("the frozen copy's cut of master's record: %.5f cubic inches, the second slot cut with tool 1 (%.5f by its measures)"
                % (whole - left_old, m61_slots(0.25)),
                not abs(left_old - left_dev) < 1e-9 and abs(whole - left_old - m61_slots(0.25)) < near * m61_slots(0.25))
        # tool 2 in the spindle when master parses: its own tool change has the number of ... nothing in the text; the
        # record's numbers are still the text's M6 behind one of its own
        got, _ = tools_by_vertex(KS, m61_record(2), path, 2)
        got_dev, _ = tools_by_vertex(KS, dev, path, 2)
        part_dev_new, lines_dev = machine(KS, dev, path)
        report("... the same with tool 2 in the spindle (the record's changes [2, 1, 3]): %s; and the record linuxcnc-dev writes "
               "(changes [1, 2, 3], the text's three): the record wins, %s, the engine is given what the frozen copy gives it, "
               "and the log says that the record's changes are those of the text's M6 and M61 together" % (got, got_dev),
               got == [2] + want[1:] and got_dev == [1] * 5 + [2] * 5 + [3] * 5 and got_dev == old.vertex_tools(dev, 2).tolist()
               and same_bits(part_dev_new.stock.arrays()[:2], part_dev.stock.arrays()[:2])
               and sum("M61" in line and "the record is taken" in line for line in lines_dev) == 1)
        # where it cannot be told: a tool change more in the record than the text has outside its subroutines
        odd = m61_record(0, more=(4,))
        since = len(LOG.lines)
        part_odd, lines_odd = machine(KS, odd, path)
        got, _ = tools_by_vertex(KS, odd, path)
        untold = [line for line in lines_odd if "cannot be told" in line]
        report("the record with a tool change that the main program's text does not have (changes [0, 1, 3, 4]: neither the text's M6 "
               "alone nor its M6 and M61): whether it has the M61 cannot be told, the record is kept - the frozen copy's tools, %s - "
               "and the log says so: %r" % (got, untold[0][:150] if untold else ""),
               got == old.vertex_tools(odd, 0).tolist() == [0] + [1] * 9 + [3] * 5 + [4] and len(untold) == 1
               and same_bits(part_odd.stock.arrays()[1], machine(old, odd, path)[0].stock.arrays()[1]))
        refuses("the log of the record that fits (no such line: %d)" % sum("cannot be told" in line for line in lines), not any("cannot be told" in line for line in lines))
        told_odd, told_fit = [m for m in part_odd._notices if "M61" in m], [m for m in part._notices if "M61" in m]
        report("... and the user is told, once: %r" % told_odd,
               told_odd == ["the M61 in the program's text (line 7) is not followed: the preview's record does not show it, and the tool "
                            "changes the preview recorded are not the ones the program's text shows"])
        refuses("the same said of the record that fits (%r)" % told_fit, not told_fit == told_odd)

        # (4) as the rules for a remapped M6 in the text have it: an M61 in a subroutine is not followed and the user is
        # told its line; a Q that is not a plain number: the tool in the spindle is taken there, and the log says so;
        # M61 Q0: no tool; a line that begins with the block delete slash counts
        results = {}
        for name, line, spindle in (("Q0", "M61 Q0", 0), ("slash", "/M61 Q2", 0), ("computed", "M61 Q[1+1]", 3), ("parameter", "#<t> = 2\nM61 Q#<t>", 3)):
            p = program_in(tmp, name + ".ngc", M61_PROGRAM % line if "\n" not in line else (M61_PROGRAM % line.split("\n")[1]).replace("G20 G90", "G20 G90 " + line.split("\n")[0], 1))
            rec = m61_record(spindle)
            part, lines = machine(KS, rec, p, spindle)
            results[name] = (tools_by_vertex(KS, rec, p, spindle)[0], whole - cut_of(part.stock)[0], lines, part)
        report("M61 Q0: no tool from its line to the next M6 (%s), the second slot is not cut (%.5f cubic inches, %.5f by the "
               "measures of the two others); a line \"/M61 Q2\" counts (%s, %.5f)"
               % (results["Q0"][0], results["Q0"][1], m61_slots(0), results["slash"][0], results["slash"][1]),
               results["Q0"][0] == [0] + [1] * 5 + [0] * 4 + [3] * 5 and abs(results["Q0"][1] - m61_slots(0)) < near * m61_slots(0)
               and results["slash"][0] == want and abs(results["slash"][1] - m61_slots(0.5)) < near * m61_slots(0.5))
        warned = [line for line in results["computed"][2] if "no plain tool number" in line]
        report("M61 Q[1+1], tool 3 in the spindle: the Q is no plain number, the tool in the spindle is taken there (%s) and the log "
               "says so (%r); a Q that is a parameter set to a number above is that number (%s)"
               % (results["computed"][0], warned[0][:110] if warned else "", results["parameter"][0]),
               results["computed"][0] == [3] + [1] * 5 + [3] * 4 + [3] * 5 and len(warned) == 1 and "lines [7]" in warned[0]
               and results["parameter"][0] == [3] + want[1:] and not any("no plain tool number" in line for line in results["parameter"][2]))
        # a Q no tool can have, twenty digits: no plain number either (the laying of such a number raised, and the
        # program was not given).  The second slot is then cut with the tool in the spindle, tool 3 of 0.125 inch
        huge = []
        for name, first, line in (("number", "", "M61 Q99999999999999999999"), ("parameter", " #<t> = 99999999999999999999", "M61 Q#<t>")):
            p = program_in(tmp, "huge-" + name + ".ngc", (M61_PROGRAM % line).replace("G20 G90", "G20 G90" + first, 1))
            part, lines = machine(KS, m61_record(3), p, 3)
            huge.append((whole - cut_of(part.stock)[0], sum("no plain tool number" in entry and "lines [7]" in entry for entry in lines),
                         sum("could not be given" in entry for entry in lines)))
        report("M61 with a Q of twenty digits, a number no tool has - written out, and as a parameter set above -, tool 3 in the "
               "spindle: the program is given, the second slot is cut with the tool in the spindle (%.5f and %.5f cubic inches, "
               "%.5f by the measures), and the log says that the Q is no plain number" % (huge[0][0], huge[1][0], m61_slots(0.125)),
               all(abs(left - m61_slots(0.125)) < near * m61_slots(0.125) and said == 1 and not failed for left, said, failed in huge))
        refuses("the same held for what a tool 2 cuts there (%.5f by the measures)" % m61_slots(0.5),
                not all(abs(left - m61_slots(0.5)) < near * m61_slots(0.5) for left, _, _ in huge))
        sub = program_in(tmp, "sub.ngc", "o<two> sub\n  M61 Q2\no<two> endsub\n" + M61_PROGRAM % "o<two> call")
        shifted = m61_record(0)
        shifted.lines = np.where(shifted.lines > 0, shifted.lines + 3, 0).astype(np.int32)     # three lines of subroutine above the program
        part, lines = machine(KS, shifted, sub)
        got, _ = tools_by_vertex(KS, shifted, sub)
        told = [m for m in part._notices if "M61" in m]
        report("an M61 inside a subroutine of the program is not followed (the record's tools: %s) and the user is told, once: %r"
               % (got, told), got == [0] + [1] * 9 + [3] * 5
               and told == ["the M61 inside the program's subroutines (line 2) is not followed: the preview's record does not show it, and "
                            "the program's text is read for it outside its subroutines, conditions and loops only"])
        refuses("the same held for the program whose M61 is in its main text", not got == want)
        # ... also where the record is kept because its tool changes are not the text's
        odd_shifted = m61_record(0, more=(4,))
        odd_shifted.lines = np.where(odd_shifted.lines > 0, odd_shifted.lines + 3, 0).astype(np.int32)
        told_sub = [m for m in machine(KS, odd_shifted, sub)[0]._notices if "M61" in m]
        report("... and with a tool change more in the record than the text has: the record is kept, and the user is told the same (%d)"
               % len(told_sub), told_sub == told)
        refuses("the same held for what is said of that record and the program whose M61 is in its main text (%r)" % told_odd,
                not told_odd == told)

        # (4b) beside an M61 in the main text (the reviews of build 2b): an M6 inside a subroutine says nothing of an
        # M61 there; "M 61" is M61, as LinuxCNC reads a line without its blanks; a T whose number is computed is any
        # tool where the record is fitted to the text, and its M6 keeps the record's tool
        def loaded(ks, geom, path, spindle=0, remap=""):
            """(the tool of every vertex as load_program takes it, the part, what the load logged)"""
            out = {}
            tools = tools_at_load(ks, lambda: out.update(zip(("part", "lines"), machine(ks, geom, path, spindle, remap))))
            return tools, out["part"], out["lines"]
        beside = program_in(tmp, "beside.ngc", "o<one> sub\n  T1 M6\no<one> endsub\n" + M61_PROGRAM % "M61 Q2")
        got_beside, part_beside, _ = loaded(KS, shifted, beside)
        report("an M6 inside a subroutine of the program (never called: the record has no change of it) and the M61 Q2 in the main "
               "text: the M61 counts (%s), and nothing is said of an M61 in a subroutine (%r)" % (got_beside, part_beside._notices),
               got_beside == want and not any("M61" in m for m in part_beside._notices))
        refuses("nothing said of an M61, held for the program whose subroutine has the M61 (%d said)" % len(told), not len(told) == 0)
        got_blank, _, _ = loaded(KS, m61_record(0), program_in(tmp, "blank.ngc", M61_PROGRAM % "M 61 Q2"))
        report("\"M 61 Q2\", a blank inside the word: it is M61 Q2 (%s)" % got_blank, got_blank == want)
        refuses("the frozen copy's tools of that record (%s)" % old.vertex_tools(m61_record(0), 0).tolist(),
                not old.vertex_tools(m61_record(0), 0).tolist() == want)
        computed = program_in(tmp, "computed.ngc", "#1 = [1 + 2]\nT#1 M6\nG1 X1 F10\nM61 Q2\nG1 X2\nT#1 M6\nG1 X3\nM2\n")
        # as master records it with no tool in the spindle: its own tool change; the M6 of line 2, tool 3; a jump's
        # record and the feed of line 3; the feed of line 5; the M6 of line 6; a jump's record and the feed of line 7
        rec3 = laid([(0, 0, 0, 5, 0, 1), (0, 0, 0, 5, 2, 2), (0, 0, 0, 3, 3, 2), (1, 0, 0, 1, 3, 2), (2, 0, 0, 1, 5, 2), (2, 0, 0, 5, 6, 3),
                     (2, 0, 0, 3, 7, 3), (3, 0, 0, 1, 7, 3)], numbers=[None, 0, 3, 3])
        want3 = [0, 3, 3, 3, 2, 3, 3, 3]
        got3, _, _ = loaded(KS, rec3, computed)
        report("T#1 M6 with a computed #1 (the record has tool 3 for it), M61 Q2, T#1 M6 again: the M61 counts from its line to the "
               "record's next tool change, and each M6 keeps the record's tool: %s" % got3, got3 == want3)
        refuses("the frozen copy's tools of that record (%s)" % old.vertex_tools(rec3, 0).tolist(), not old.vertex_tools(rec3, 0).tolist() == want3)
        # ... and with the two M6 recorded at a line of another file - what the body of a remapped M6 that ends in
        # LinuxCNC's own M6 may give (laid by hand: no such record was taken from a LinuxCNC).  The text's M6 are
        # not laid on the record there either, only its M61
        rec3r = laid([(0, 0, 0, 5, 0, 1), (0, 0, 0, 5, 1, 2), (0, 0, 0, 3, 3, 2), (1, 0, 0, 1, 3, 2), (2, 0, 0, 1, 5, 2), (2, 0, 0, 5, 1, 3),
                      (2, 0, 0, 3, 7, 3), (3, 0, 0, 1, 7, 3)], numbers=[None, 0, 3, 3])
        got3r, _, _ = loaded(KS, rec3r, computed)
        report("... the same with the record's two M6 at line 1, a line of another file (a remapped M6 whose body ends in "
               "LinuxCNC's own): %s" % got3r, got3r == want3)
        refuses("the frozen copy's tools of that record (%s)" % old.vertex_tools(rec3r, 0).tolist(), not old.vertex_tools(rec3r, 0).tolist() == want3)

        # (4c) what the reading of a text for its M61 does not follow: a tool change behind an O-word's condition or
        # in a loop (the text does not tell whether, or how often, it is executed), and where a subroutine of another
        # file is called.  Lines 1 to 24; by hand: the changes outside count - T1 M6 (1), M61 Q5 (9), Q7 (13), Q11
        # (23), and the M6 of line 24, whose tool is not known behind the T3 of line 5
        flow = program_in(tmp, "flow.ngc", "\n".join([
            "T1 M6", "o1 if [#1 GT 0]", "  M61 Q2", "o1 elseif [#1 LT 0]", "  T3 M6", "o1 else", "  M61 Q4", "o1 endif", "M61 Q5",
            "o2 do", "  M61 Q6", "o2 while [#2 LT 3]", "M61 Q7", "o3 while [#3 LT 2]", "  M61 Q8", "o3 endwhile", "o4 repeat [2]",
            "  o5 if [1]", "    M61 Q9", "  o5 endif", "  M61 Q10", "o4 endrepeat", "M61 Q11", "M6", "M2"]) + "\n")
        read, read_whole, read_old = KS.text_tool_changes(flow, m61_only=True), KS.text_tool_changes(flow), old.text_tool_changes(flow)
        calls = program_in(tmp, "calls.ngc", "o<a> sub\no<a> endsub\no100 sub\no100 endsub\no<a> call\no<b> call\no100 call\n"
                           "o0100 call\no200 call [1] [2]\nM61 Q2\nM2\n")
        report("a text with tool changes behind conditions and in loops (if - elseif - else, do - while, while, repeat, one inside "
               "another), read for its M61: the changes outside them count, (line, tool) %s; those inside are set apart (lines "
               "%s, with an M61: %s).  Read whole, for a machine whose M6 is remapped: as the frozen copy reads it (%d changes).  "
               "And of a text's calls, those of subroutines that are not in the file are known: lines %s"
               % (read.changes, read.in_flow, read.m61_in_flow, len(read_whole.changes), KS.text_tool_changes(calls, m61_only=True).files),
               read.changes == [(1, 1), (9, 5), (13, 7), (23, 11), (24, -1)] and read.m61 == [9, 13, 23]
               and read.in_flow == [3, 5, 7, 11, 15, 19, 21] and read.m61_in_flow == [3, 7, 11, 15, 19, 21] and not read.files
               and read_whole.changes == read_old.changes and read_whole.unknown == read_old.unknown and len(read_whole.changes) == 12
               and not read_whole.in_flow and KS.text_tool_changes(calls, m61_only=True).files == [6, 9])
        refuses("the reading for the M61 alone held for the whole reading", not read.changes == read_whole.changes)

        # LinuxCNC master's own records of such programs (tests/data/master), no tool in the spindle
        def text_of(name, change):
            """The program's text with its lines changed by change(line), as a file."""
            with open(os.path.join(MASTER, name + ".ngc")) as f:
                return program_in(tmp, name + "-changed.ngc", "\n".join(change(line) for line in f.read().splitlines()) + "\n")

        def m61_told(part):
            return [m for m in part._notices if "M61" in m]
        # p2: T1 M6; "o100 if [0]" / M61 Q4 / "o100 endif"; "o110 if [1]" / M61 Q5 / "o110 endif"
        part, got, _, box = master_load(KS, "p2_cond")
        part_old, got_old, _, _ = master_load(old, "p2_cond")
        left, left_old = cut_of(part.stock)[0], cut_of(part_old.stock)[0]
        plain = text_of("p2_cond", lambda line: "; " + line if line.startswith("o1") else line)
        report("master's record of a program with an M61 Q4 behind a condition that is false and an M61 Q5 behind one that is "
               "true: neither counts, the tools of the vertices are the record's (%s), the engine cuts what the frozen copy "
               "cuts (%.4f cubic inches left), and the user is told once: %r" % (got, left, m61_told(part)),
               got == got_old == [0] + [1] * 8 and abs(left - left_old) < 1e-9
               and m61_told(part) == ["the M61 behind a condition or in a loop of the program (line 9, 14) is not followed: the preview's "
                                      "record does not show it, and the program's text is read for it outside its subroutines, "
                                      "conditions and loops only"])
        refuses("the same record with the four O-word lines made comments held for the same tools (%s: there the text's M61 count)"
                % master_load(KS, "p2_cond", text=plain)[1], not master_load(KS, "p2_cond", text=plain)[1] == got_old)
        # p1: M61 Q4 (line 12) in front of the call of a subroutine file (line 13), whose moves are on its lines 2 to 6
        part, got, _, _ = master_load(KS, "p1_main")
        part_old, got_old, _, _ = master_load(old, "p1_main")
        left, left_old = cut_of(part.stock)[0], cut_of(part_old.stock)[0]
        alone = text_of("p1_main", lambda line: "; a call" if "call" in line else line)
        report("master's record of a program whose M61 Q4 stands in front of a call of a subroutine file (the record's lines: "
               "%s - the subroutine's moves carry its own line numbers): the text's M61 is not laid on such a record, the "
               "record is kept (%s; %.4f cubic inches left, the frozen copy's), and the user is told once: %r"
               % (master_record("p1_main")[0].lines.tolist(), got, left, m61_told(part)),
               got == got_old == [0] * 11 and abs(left - left_old) < 1e-9
               and m61_told(part) == ["the M61 in the program's text (line 12) is not followed: the preview's record does not show it, and "
                                      "the program calls subroutines of other files (line 13), whose moves the text cannot be laid on"])
        refuses("the same record read with the call's line a comment, held for the same tools (%s: the M61 laid by line numbers "
                "misses the subroutine's moves)" % master_load(KS, "p1_main", text=alone)[1],
                not master_load(KS, "p1_main", text=alone)[1] == got_old)
        # p11: M61 Q4 (line 7) in the main text; T1 M6 inside a subroutine of the file (line 3), called at line 12.  By
        # the program the moves in front of the call have tool 4 and those behind it tool 1: what the frozen copy cuts
        # of the record as master writes it with tool 4 in the spindle (its own "T4 M6" in front)
        part, got, _, box = master_load(KS, "p11_tc_in_sub")
        left = cut_of(part.stock)[0]
        left_run = cut_of(master_load(old, "p11_tc_in_sub", spindle=4)[0].stock)[0]
        left_old = cut_of(master_load(old, "p11_tc_in_sub")[0].stock)[0]
        block = float(np.prod(np.array(box[1]) - np.array(box[0])))
        report("master's record of a program with M61 Q4 in its main text and a T1 M6 inside a subroutine of the file, called "
               "later (the record's changes: master's own and the subroutine's M6, at its line 3): the M61 counts up to that "
               "change, %s, nothing is said of an M61 (%r), and the cut takes %.4f cubic inches - what the frozen copy takes "
               "with tool 4 put into the spindle first (%.4f)" % (got, m61_told(part), block - left, block - left_run),
               got == [0, 4, 4, 4, 4, 1, 1, 1, 1, 1] and not m61_told(part) and abs(left - left_run) < 1e-9 and block - left > 0.1)
        refuses("the frozen copy's cut of that record with no tool in the spindle (%.4f cubic inches)" % (block - left_old),
                not abs(left_old - left_run) < 1e-9)
        # p3: "#1 = 3" / M61 Q#1 (line 5); T2 (9) and M6 (11); M61 Q[2+2] (13); "#<tool> = 5" / M61 Q#<tool> (16)
        part, got, _, _ = master_load(KS, "p3_param")
        part7, got7, _, _ = master_load(KS, "p3_param", spindle=7)
        report("master's record of a program whose M61 take a parameter set above (lines 5 and 16), and a computed Q (line 13): "
               "the tools are %s (-1: the tool in the spindle).  With no tool there the user is told of the move behind line "
               "13 - %r - and with tool 7 there nothing (%s, %r)" % (got, part._notices, got7, part7._notices),
               got == [0, 3, 3, 3, 3, 2, 2, -1, 5, 5] and got7 == [7] + got[1:] and not part7._notices
               and part._notices == ["the program's moves behind its tool change at line 13 cut nothing: that line gives no plain "
                                     "tool number, and no tool is in the spindle"])
        refuses("the words for moves in front of a program's first tool change, held for what is said of this one",
                not part._notices == ["the program's moves before its first tool change cut nothing: no tool is in the spindle"])

        # what is said of a remap is true: where the ini file remaps M6 and the preview recorded no change, the whole
        # text counts, as before, and the log says that M6 is remapped; where it remaps M61 alone it says M61.  Where
        # it remaps neither and the record still has none of the text's M6, it cannot be told what the record has
        plain_record = m61_record(0)
        plain_record.tools[:] = 0
        plain_record.tool_numbers = [None]                     # the preview was told of no change at all (gmoccapy's remap)
        said_remap = {}
        for name, remap in (("M6", "REMAP = M6 modalgroup=6 ngc=change"), ("M61", "REMAP = M61 modalgroup=6 ngc=settool"), ("none", "")):
            part, lines = machine(KS, plain_record, path, 0, remap)
            given = part.stock.arrays()[1]
            said_remap[name] = ([line for line in lines if "is remapped here" in line], len(set(given.tolist())),
                                same_bits(given, machine(old, plain_record, path, 0, remap)[0].stock.arrays()[1]),
                                sum("cannot be told" in line for line in lines))
        report("no tool change in the record at all, the ini file remaps M6: the whole text counts as in the frozen copy (%d tools "
               "in the engine: none, 1, 2 and 3) and the log says \"%s\"; it remaps M61 alone: the same tools, and the log says "
               "\"%s\"; it remaps neither: the record is kept as in the frozen copy (%d tool), nothing is said of a remap, and "
               "the log says that it cannot be told (%d)"
               % (said_remap["M6"][1], said_remap["M6"][0][0][:28] if said_remap["M6"][0] else "",
                  said_remap["M61"][0][0][:29] if said_remap["M61"][0] else "", said_remap["none"][1], said_remap["none"][3]),
               said_remap["M6"][1] == 4 and said_remap["M61"][1] == 4 and all(s[2] for s in said_remap.values()) and said_remap["none"][1] == 1
               and len(said_remap["M6"][0]) == 1 and said_remap["M6"][0][0].startswith("program: M6 is remapped here")
               and len(said_remap["M61"][0]) == 1 and said_remap["M61"][0][0].startswith("program: M61 is remapped here")
               and not said_remap["none"][0] and said_remap["none"][3] == 1 and not said_remap["M6"][3])
        # ... and where it remaps both, the two codes "are" remapped (build 2b's GUI run 6c read "M6 and M61 is remapped
        # here"): the log's line, and what the user is told of a tool change inside a subroutine.  A program of this
        # test's own for that: T1 M6 inside a subroutine, called before a feed; no tool change in the record
        both = "REMAP = M6 modalgroup=6 ngc=change\nREMAP = M61 modalgroup=6 ngc=settool"
        in_both = program_in(tmp, "remap-both.ngc", "o100 sub\nT1 M6\no100 endsub\nT2 M6\nG1 X1 F10\no100 call\nG1 X2\nM2\n")
        no_change = laid([(0, 0, 0, 3, 5), (1, 0, 0, 1, 5), (2, 0, 0, 1, 7)])
        said_both = {}
        was = before_stock()
        for name, ks, remap in (("both", KS, both), ("M6", KS, "REMAP = M6 modalgroup=6 ngc=change"), ("before", was, both)):
            if ks is None:
                print("  --   the tree as it was before build 2c is not at hand (%s): its words are not compared" % cp.BEFORE)
                continue
            part_both, lines_both = machine(ks, no_change, in_both, 0, remap)
            said_both[name] = ([line[:line.index(" here") + 5] for line in lines_both if "remapped here" in line],
                               [m[m.index("followed: ") + 10:] for m in part_both._notices if "subroutines" in m])
        report("the ini file remaps M6 and M61: the log says %r, and of a tool change inside a subroutine the user is told \"... %s\"; "
               "with M6 alone remapped the words are %r and \"... %s\"" % (said_both["both"][0], " / ".join(said_both["both"][1]),
                                                                           said_both["M6"][0], " / ".join(said_both["M6"][1])),
               said_both["both"] == (["program: M6 and M61 are remapped here"],
                                     ["M6 and M61 are remapped on this machine, and the preview is not told of a tool change"])
               and said_both["M6"] == (["program: M6 is remapped here"],
                                       ["M6 is remapped on this machine, and the preview is not told of a tool change"]))
        if was is not None:
            refuses("the words of the tree as it was for both codes (%r, \"... %s\")" % (said_both["before"][0], " / ".join(said_both["before"][1])),
                    said_both["before"] == (["program: M6 and M61 is remapped here"],
                                            ["M6 and M61 is remapped on this machine, and the preview is not told of a tool change"]))
        # ... and where the record of such a machine has the changes (a remap that ends in LinuxCNC's own M6), the text
        # is not read in its place: nothing is said of tool changes in subroutines.  The record: master's own tool
        # change, the feed of line 4, the subroutine's M6 (its line 2) at the call of line 5, the feed of line 6
        remap = "REMAP = M6 modalgroup=6 ngc=change"
        in_sub = program_in(tmp, "remap-sub.ngc", "o100 sub\nT1 M6\no100 endsub\nG1 X1 F10\no100 call\nG1 X2\nM2\n")
        with_change = laid([(0, 0, 0, 5, 0, 1), (0, 0, 0, 3, 4, 1), (1, 0, 0, 1, 4, 1), (1, 0, 0, 5, 2, 2), (2, 0, 0, 1, 6, 2)], numbers=[None, 0, 1])
        without = laid([(0, 0, 0, 3, 4), (1, 0, 0, 1, 4), (2, 0, 0, 1, 6)])
        (part_with, lines_with), (part_without, _) = machine(KS, with_change, in_sub, 0, remap), machine(KS, without, in_sub, 0, remap)
        report("M6 remapped and the record has the program's tool change, made in a subroutine: nothing is said of tool changes in "
               "subroutines (%r), and the log does not say that the preview recorded none"
               % ([m for m in part_with._notices if "subroutines" in m],),
               not any("subroutines" in m for m in part_with._notices) and not any("is remapped here" in line for line in lines_with))
        refuses("the same of the record without a tool change (said: %r)" % ([m for m in part_without._notices if "subroutines" in m],),
                not (not any("subroutines" in m for m in part_without._notices)))
        # ... and what is said of a program that cuts nothing for want of a tool keeps its two wordings there
        no_tool = program_in(tmp, "no-tool.ngc", "G20 G90\nG1 X1 Z-0.1 F10\nG1 X2\nM2\n")
        tool_later = program_in(tmp, "tool-later.ngc", "G20 G90\nG1 X1 Z-0.1 F10\nG1 X2\nT1 M6\nG1 X3\nM2\n")
        part_none, _ = machine(KS, laid([(0, 0, 0, 3, 2), (1, 0, -0.1, 1, 2), (2, 0, -0.1, 1, 3)]), no_tool, 0, remap)
        part_later, _ = machine(KS, laid([(0, 0, 0, 3, 2), (1, 0, -0.1, 1, 2), (2, 0, -0.1, 1, 3), (2, 0, -0.1, 5, 4, 1), (2, 0, -0.1, 3, 5, 1),
                                          (3, 0, -0.1, 1, 5, 1)], numbers=[None, 1]), tool_later, 0, remap)
        report("M6 remapped, no tool in the spindle: of a program without a tool change the user is told %r, of one that changes "
               "a tool behind its first moves %r" % (part_none._notices, part_later._notices),
               part_none._notices == ["the program cuts nothing: it changes no tool and none is in the spindle"]
               and part_later._notices == ["the program's moves before its first tool change cut nothing: no tool is in the spindle"])
        refuses("the words for the one held for the other's", not part_none._notices == part_later._notices)
        # ... and what the reading of a text raises does not reach the GUI: the load goes on with the record alone

        def read_raising(ks, geom, text_path, remap=""):
            """loaded() with the reading of the program's text raising; or what the load raised."""
            keep = ks.text_tool_changes

            def broken(*a, **k):
                raise IndexError("made up")
            ks.text_tool_changes = broken
            try:
                return loaded(ks, geom, text_path, 0, remap)
            except IndexError as e:
                return e
            finally:
                ks.text_tool_changes = keep
        raised = read_raising(KS, m61_record(0), path), read_raising(KS, without, in_sub, remap)
        raised_old = read_raising(old, without, in_sub, remap)
        report("the reading of the program's text raising an exception, for an M61 and on a machine whose M6 is remapped: the "
               "load does not raise, the tools are the record's (%s), and the log says so"
               % (raised[0][0] if not isinstance(raised[0], Exception) else raised[0],),
               not any(isinstance(r, Exception) for r in raised) and raised[0][0] == old.vertex_tools(m61_record(0), 0).tolist()
               and raised[1][0] == [-1, -1, -1]
               and all(sum("the program's text read for its tool changes" in line for line in r[2]) == 1 for r in raised))
        refuses("the same of the frozen copy on the remapped machine (%r)" % (raised_old,), not not isinstance(raised_old, Exception))

    # (5) the run.  After the demo's M61 Q2 has been executed the status has tool 2 in the spindle.  A load with no tool
    # in the spindle, the run, its end, the timer while the program waits, and the next load, of the record master
    # then writes: the program is given at the two loads and at no other time
    def story(ks, spindle_matters=False):
        """spindle_matters: the story of a program whose moves take the tool in the spindle instead - a record with no
        tool change and a text that cannot be read - and without the second load."""
        geom0, box, diameters, _ = demo_record(TDR_KEY, 0)
        geom2 = demo_record(TDR_KEY, 2)[0]
        path = TDR_DEMO
        if spindle_matters:
            geom0.tools[:] = 0
            geom0.tool_numbers = [None]
            path = os.path.join(HERE, "demos", "no-such-program.ngc")
        part = ks.StockPart(ks.Settings(Ini(TDR_INI + "[CUT_SIMULATOR]\nSTOCK_RESOLUTION = 1\n"), HERE, TDR_FILE), dict(tdr_pins))
        given, loads, calls = watched(part)
        tools = [Tool(n, d) for n, d in sorted(diameters.items())]
        stat = Stat(mm=True, kins_type=0, tool_in_spindle=0, file=path)
        part.load_program(Canon(geom0, tools, box), stat)
        status, lines = np.c_[part._poses.status[:, :3] / MM, part._poses.status[:, 3:6]], np.array(part._lines)
        counts = [len(loads)]
        tcp = 0 if spindle_matters else 1                      # (the text that cannot be read is mapped under the one type, 0)
        for k in range(len(status)):
            stat.tool_in_spindle = 0 if k == 0 else 2          # the M61 of line 20 is executed before the first move,
            stat.kins_type = 0 if k == 0 else tcp              # and so is the M428 of line 22; the demo ends on that type
            part._follow(stat.at(int(lines[k]), status[k]))
        counts.append(len(loads))
        part._follow(stat.at(0, status[-1], running=False))
        done = part._done
        part._stat = stat
        for _ in range(25):
            part.tick()
        counts.append(len(loads))
        if not spindle_matters:
            part._ended_at -= 3.0                              # later: the user's reload
            part.load_program(Canon(geom2, tools, box), stat)
            for _ in range(25):
                part.tick()
        counts.append(len(loads))
        stat2 = Stat(mm=True, kins_type=tcp, tool_in_spindle=2, file=path)
        part._follow(stat2.at(int(lines[0]), status[0]))       # the next run's start
        counts.append(len(loads))
        return counts, loads, given, calls.get("clear_poses", 0), done, len(status)
    counts, loads, given, cleared, done, n = story(KS)
    report("the tdr demo loaded with no tool in the spindle, run (the status has tool 2 in the spindle from the run's second call "
           "on), ended, the timer called 25 times, loaded again as master records it then, the timer again, and run again: the "
           "program is given %s times after each of these (the two loads alone: again %s), the engine's poses are cleared %d "
           "times, nothing is given again for another reason (%s); the run did all %d poses"
           % (counts, loads, cleared, given, n), counts == [1, 1, 1, 2, 2] and loads == [False, False] and cleared == 2 and not given and done == n)
    counts_m, loads_m, _, _, _, _ = story(KS, spindle_matters=True)
    refuses("the story of a program whose moves take the tool in the spindle, not loaded a second time: the next run's start gives "
            "it again (%s; again %s)" % (counts_m, loads_m), not (counts_m == [1, 1, 1, 2, 2] and loads_m == [False, False]))


# ------------------------------------------------------------------------------- 12: the cut and the tool
BC_INI = "[KINS]\nKINEMATICS = xyzbc-trt-kins sparm=identityfirst\n[DISPLAY]\nGEOMETRY = XYZB\n[TRAJ]\nCOORDINATES = XYZBC\nLINEAR_UNITS = mm\n"
#: the pins xyzbc-trt-kins had in the GUI's run 4 (the model record of dist/5axis/build2/gui/logs/run4.probe.jsonl; "halcmd
#: show pin: the same", gui/progress.md)
BC_PINS = {"xyzbc-trt-kins." + name: value for name, value in (
    ("x-rot-point", 0.0), ("y-rot-point", 0.0), ("z-rot-point", 0.0), ("x-offset", -20.0), ("z-offset", -15.0), ("conventional-directions", 0.0))}
#: The GUI runs of the build before, replayed in part 12: what the Stock's own log of each run says of its load and its
#: end (dist/5axis/build2/gui/logs/<run>.stock.log) - the record's vertices, the poses made of them, the poses done when
#: the run ended, and whether it ran to its end (then the whole program is cut) or was stopped
GUI_RUNS = {"run1": (13756, 16704, 15693, False), "run2b": (1623, 1974, 1974, True), "run4": (16061, 17551, 997, False),
            "run5b": (122, 800, 800, True), "run8a": (583, 2974, 2974, True)}


def gui_run(name):
    """A run in the GUI as its probe logged it (tests/data/gui-<name>.tsv, whose first lines say where it is from): per
    snap the time, the status (motion_line, current_line, the interpreter's state, the queue, paused, the kinematics
    type, the position X Y Z A B C in mm and degrees, the tool offset's Z), whether the Stock of that GUI had a run on
    (the status then in auto mode), and how many poses it had done."""
    with open(os.path.join(DATA, "gui-%s.tsv" % name)) as f:
        rows = [line.rstrip("\n").split("\t") for line in f if line.strip() and not line.startswith("#")]
    col = {head: np.array([float(r[k]) for r in rows[1:]]) for k, head in enumerate(rows[0])}
    run = {key: col[key].astype(int) for key in ("ml", "cl", "interp", "queue", "paused", "run", "type", "done")}
    run.update(t=col["t"], pos=np.stack([col[c] for c in "XYZABC"], axis=1), tz=col["tz"])
    return run


def bar_record():
    """The record of demos/bar-helix-xyza.ngc as LinuxCNC master's AXIS had it in the GUI's run 8a, laid by hand (no
    record of it was kept): master's own tool change at the preview's zero; the program's T1 M6 (line 20), written where
    the machine stood - unhomed, at zero; a jump's record where the first feed begins (the traverses in front of it are
    not written); the helix of 13 turns (line 27) and the one of 3 (line 33) in vertices of 10 degrees; the moves between
    them.  X Y Z in machine mm (G54 at X100 Y50 Z30), the tool's tip.  583 vertices, as that GUI's log has it.
    Returns the Geom and the block of its WORKPIECE comment (inches)."""
    origin = np.array(G54)
    prog = [(-6, 18, 0, 1, 27), (46, 18, 4680, 1, 27), (46, 40, 4680, 0, 29), (5, 40, 4680, 0, 31), (5, 15, 4680, 1, 32),
            (35, 15, 5760, 1, 33), (35, 40, 5760, 0, 35)]
    pts = np.zeros((len(prog), 9))
    pts[:, :3] = [((origin[0] + x) * MM, origin[1] * MM, (origin[2] + z) * MM) for x, z, _, _, _ in prog]
    pts[:, 3] = [a for _, _, a, _, _ in prog]
    rec, kinds, lines, _ = cp.renderer(pts, np.array([p[3] for p in prog]), np.array([p[4] for p in prog]))
    geom = Geom(np.vstack([np.zeros((2, 9)), rec]), np.r_[5, 5, kinds], np.r_[0, 20, lines], "XYZA")
    geom.tools = np.r_[1, np.full(len(rec) + 1, 2)].astype(np.int32)
    geom.tool_numbers = [None, 0, 1]
    return geom, ((origin + [0.0, -20.0, -20.0]) * MM, (origin + [40.0, 20.0, 20.0]) * MM)


def gui_machine(ks, name):
    """The machine and the program of a GUI run through a kmotion_stock (the one under test, the frozen copy): the part
    with the program given as that GUI had it, the status of the load, and how many vertices the record has.  The
    engine's step is coarse: the follower is what is looked at."""
    coarse = "[CUT_SIMULATOR]\nSTOCK_RESOLUTION = 3\n"
    if name == "run8a":                                        # sim.xyza-wrapped: trivkins with an A table, described in the ini file
        geom, box = bar_record()
        part = ks.StockPart(ks.Settings(Ini(ini(kins="trivkins coordinates=xyza kinstype=BOTH", keys="ROTARY_TABLE = A\nSTOCK_RESOLUTION = 3")), HERE))
        stat = Stat(mm=True, g5x_offset=G54 + (0.0,) * 6, tool_in_spindle=0, file=os.path.join(HERE, "demos", "bar-helix-xyza.ngc"))
        part.load_program(Canon(geom, [Tool(1, 8.0)], box), stat)
        return part, stat, len(geom)
    key, text, file, pins, spindle = {
        "run1": ("boat-xyzac-stock", TRT_INI, TRT_FILE, TRT_PINS, 0),
        "run2b": ("xyzac_switchkins_cut", TRT_INI, TRT_FILE, TRT_PINS, 0),
        "run4": ("boat-xyzbc-stock", BC_INI, TRT_FILE, BC_PINS, 0),         # the same folder's other ini file: the same remaps
        "run5b": (TDR_KEY, TDR_INI, TDR_FILE, probe("live-tdr.json")[0]["pins"], 2)}[name]
    geom, box, diameters, _ = demo_record(key, spindle)
    part = ks.StockPart(ks.Settings(Ini(text + coarse), HERE, file), dict(pins))
    point = (0.0, 0.0, 100.0) + (0.0,) * 6
    stat = Stat(mm=True, kins_type=0, tool_in_spindle=spindle, file=demo_path(key), position=point, actual_position=point)
    part.load_program(Canon(geom, [Tool(n, d) for n, d in sorted(diameters.items())], box), stat)
    return part, stat, len(geom)


def gui_replay(part, stat, run, clock=True, stop=None):
    """A logged run through part._follow, snap by snap.  clock: the part's clock (StockPart._now, which the reach rule
    reads) is the probe's.  The status's speed was not logged: stat.current_vel is the way the machine went in X Y Z
    since the snap before (machine units) by the time between the two.  Nor was stat.read_line: stat.current_line
    stands in (the follower reads it where a program has been read to its end, and there both are 0).
    Returns per snap the poses done, the frontier, the tool's point in the space the run is followed in, and the
    seconds the calls took."""
    now = [0.0]
    if clock:
        part._now = lambda: now[0]
    done, front, tips, spent = [], [], [], 0.0
    for i in range(len(run["t"]) if stop is None else stop):
        now[0] = float(run["t"][i])
        stat.task_mode = MODE_AUTO if run["run"][i] else MODE_MANUAL
        stat.interp_state, stat.queue, stat.paused = int(run["interp"][i]), int(run["queue"][i]), bool(run["paused"][i])
        stat.motion_line, stat.read_line, stat.kins_type = int(run["ml"][i]), int(run["cl"][i]), int(run["type"][i])
        stat.actual_position = stat.position = tuple(run["pos"][i]) + (0.0, 0.0, 0.0)
        stat.tool_offset = (0.0, 0.0, float(run["tz"][i])) + (0.0,) * 6
        gone = float(run["t"][i] - run["t"][i - 1]) if i else 0.0
        stat.current_vel = float(np.linalg.norm(run["pos"][i, :3] - run["pos"][i - 1, :3])) / gone if gone > 0 else 0.0
        began = time.perf_counter()
        part._follow(stat)
        spent += time.perf_counter() - began
        done.append(part._done)
        front.append(part._frontier)
        tips.append(part._tip(stat))
    return np.array(done), front, tips, spent


def tool_place(path, tip, lo, hi):
    """Where the tool is on the pieces from pose lo to pose hi of a path of the space a run is followed in (piece i joins
    pose i to pose i + 1), by the test's own arithmetic: (the piece - of those as near as the nearest, a ten thousandth
    of an inch apart, the first -, how far along it, how far beside it)."""
    a = np.asarray(path[lo:hi], dtype=np.float64)
    ab = np.asarray(path[lo + 1:hi + 1], dtype=np.float64) - a
    rel = km.follow_difference(np.asarray(tip, dtype=np.float64) - a)
    ab2 = np.einsum("ij,ij->i", ab, ab)
    u = np.clip(np.einsum("ij,ij->i", rel, ab) / np.where(ab2 > 0, ab2, 1.0), 0.0, 1.0)
    off = np.linalg.norm(ab * u[:, None] - rel, axis=1)
    k = int(np.argmax(off <= off.min() + 1e-4))
    return lo + k, float(u[k]), float(off[k])


def past_the_tool(part, run, done, tips, around=None):
    """How far the cut is ahead of the tool in each snap of a replayed run: the way along the path (inches of the space
    the run is followed in) from where the tool is to the last pose done - nan where it is not measured: no run, no
    line, the tool on none of the pieces looked at.  And what the cut may be ahead by there: the piece that ends at the
    last pose done, and the tolerance of 0.01 inch within which a tool counts as on a piece.
    Where the tool is: on the pieces of the status's line, of the line before it and of the line behind it (a record
    whose line numbers do not come twice); or, with around (poses done as a log has them), on the pieces of the 40
    poses in front of and behind that pose - for a record whose line numbers come again.
    Also returns per snap: the poses done past the end of the piece the tool is on (0: that piece is the last one
    done; less: the cut is behind it), how many poses the status's line has, and how far the tool is beside its piece."""
    lines, path = part._lines, np.asarray(part._path(), dtype=np.float64)
    n = len(lines)
    seg = np.linalg.norm(np.diff(path, axis=0), axis=1)
    along = np.r_[0.0, np.cumsum(seg)]
    starts = np.flatnonzero(np.r_[True, lines[1:] != lines[:-1]])          # the first pose of every line of the record
    ahead, may, poses, pieces, beside = (np.full(len(done), np.nan) for _ in range(5))
    for i in range(len(done)):
        if not run["run"][i] or run["ml"][i] <= 0 or tips[i] is None or not done[i]:
            continue
        if around is None:
            idx = np.flatnonzero(lines == run["ml"][i])
            if not len(idx):
                continue
            g = int(np.searchsorted(starts, idx[0], side="right")) - 1
            lo = max(int(starts[max(g - 1, 0)]) - 1, 0)
            hi = int(starts[g + 2]) - 1 if g + 2 < len(starts) else n - 1
            pieces[i] = len(idx)
        elif around[i] > 0:
            lo, hi = max(int(around[i]) - 40, 0), min(int(around[i]) + 40, n - 1)
        else:
            continue
        k, u, off = tool_place(path, tips[i], lo, hi)
        if off > 0.01:
            continue
        last = int(done[i]) - 1
        ahead[i] = along[last] - (along[k] + u * seg[k])
        may[i] = 0.01 + (seg[last - 1] if last > 0 else 0.0)
        poses[i] = done[i] - k - 2
        beside[i] = off
    return ahead, may, poses, pieces, beside


def past_the_nearest_pose(part, run, done, tips):
    """The same as a count of poses: how many the last pose done is past the pose nearest the tool among the poses of the
    status's line, of the line before it and of the line behind it, in each snap of a replayed run (nan where there is
    no run, no line or no pose of that line).  For a record whose line numbers do not come twice."""
    lines, path = part._lines, np.asarray(part._path(), dtype=np.float64)
    starts = np.flatnonzero(np.r_[True, lines[1:] != lines[:-1]])
    past = np.full(len(done), np.nan)
    for i in range(len(done)):
        idx = np.flatnonzero(lines == run["ml"][i]) if run["run"][i] and run["ml"][i] > 0 and tips[i] is not None and done[i] else ()
        if not len(idx):
            continue
        g = int(np.searchsorted(starts, idx[0], side="right")) - 1
        lo = int(starts[max(g - 1, 0)])
        hi = int(starts[g + 2]) if g + 2 < len(starts) else len(lines)
        off = np.linalg.norm(km.follow_difference(path[lo:hi] - np.asarray(tips[i], dtype=np.float64)), axis=1)
        past[i] = done[i] - 1 - (lo + int(np.argmin(off)))
    return past


def part12():
    print("12 the cut does not run ahead of the tool: in the look-ahead a piece is taken only where the machine can have come")
    old = frozen_stock()
    if old is None:
        print("  --   the frozen copy is not at hand (%s): the follower is not compared" % FROZEN)
        return

    def stretches(wrong):
        """The first index of every stretch of True in a row of booleans."""
        wrong = np.asarray(wrong, dtype=bool)
        return np.flatnonzero(wrong & ~np.r_[False, wrong[:-1]])

    # (a) run 1 of the GUI runs: boat-xyzac-stock.ngc on sim.xyzac-trt, LinuxCNC master.  The program roughs level by
    # level: strokes to and fro that end on the hull's outline, then a pass along that outline - over the very segments
    # the strokes' ends lie on, 250 to 590 poses later.  And LinuxCNC's status names a line while the tool is still on
    # the last of the one before (its planner blends into the next move).  The Stock of that GUI then looked for the
    # tool from the status's line on, found the later pass there, and its cut ran ahead three times
    run = gui_run("run1")
    vertices, poses, end, _ = GUI_RUNS["run1"]
    part, stat, n = gui_machine(KS, "run1")
    lines = part._lines
    on = (run["run"] == 1) & (run["ml"] > 0)                   # the snaps of the run that show a line
    report("run 1 of the GUI runs, LinuxCNC master's own record of the boat demo (tests/data/demo-records.npz) on sim.xyzac-trt: "
           "%d vertices, %d poses, as that GUI's log has them (%d, %d); %d snaps of its status, %d of them in the run with a line"
           % (n, len(lines), vertices, poses, len(run["t"]), int(on.sum())), n == vertices and len(lines) == poses and on.sum() > 1000)
    refuses("the numbers that log has of the boat for xyzbc-trt (run 4: %d, %d), held for this record's" % GUI_RUNS["run4"][:2],
            not (n, len(lines)) == GUI_RUNS["run4"][:2])

    def line_past(done):
        """In which snaps the line of the last pose done is past the status's line + 1."""
        return on & (done > 0) & (lines[np.maximum(done - 1, 0)] > run["ml"] + 1)
    # what the GUI's own Stock had done, as its probe logged it: past the status's line + 1 from three places on
    logged = stretches(line_past(run["done"]))
    refuses("what the Stock of that GUI had done, held for a cut whose line is never past the status's line + 1 (past it in %d snaps)"
            % int(line_past(run["done"]).sum()), bool(line_past(run["done"]).any()))
    report("... from three places on, the ones the GUI run's notes name: the status at lines %s, %s poses done, the last of "
           "them on lines %s" % (run["ml"][logged].tolist(), run["done"][logged].tolist(), lines[run["done"][logged] - 1].tolist()),
           run["ml"][logged].tolist() == [55, 198, 256] and run["done"][logged].tolist() == [694, 1347, 1860]
           and lines[run["done"][logged] - 1].tolist() == [127, 242, 321])
    # ... and the frozen copy's follower, replayed on these snaps, does the same thing where the probe's snaps fall
    part_old, stat_old, _ = gui_machine(old, "run1")
    done_old, front_old, tips_old, spent_old = gui_replay(part_old, stat_old, run, clock=False)
    places = stretches(line_past(done_old))
    jump = [(int(run["ml"][i]), int(done_old[i - 1]), int(done_old[i])) for i in places]
    ahead_old, may_old, _, _, _ = past_the_tool(part_old, run, done_old, tips_old)
    refuses("the frozen copy's follower replayed on these snaps, held for the same: the line of its last pose done is past the "
            "status's line + 1 in %d snaps, from three places on (the status's line, the poses done before and after: %s), and "
            "its cut is up to %.2f inches of path ahead of the tool" % (int(line_past(done_old).sum()), jump, float(np.nanmax(ahead_old))),
            len(places) == 3 and all(after - before > 200 for _, before, after in jump) and float(np.nanmax(ahead_old)) > 5.0)

    refuses("the status's lines at which the replayed cut first passes the status's line + 1 (%s), held for the three of the "
            "GUI's own follower: the probe looked at the status at its own moments, five times a second" % [j[0] for j in jump],
            not [j[0] for j in jump] == [55, 198, 256])

    def at_jump(i):
        """Snap i, where the frozen copy's cut jumps: how far the tool is in front of the pose the status's line begins at;
        the line of the piece it is on, among the six in front of that pose; how far it is beside the piece the cut jumps
        to; and how far it is beside the nearest piece of the status's own line."""
        path, tip = np.asarray(part_old._path(), dtype=np.float64), np.asarray(tips_old[i], dtype=np.float64)
        own = np.flatnonzero(lines == run["ml"][i])
        first = int(own[0])
        k, _, _ = tool_place(path, tip, max(first - 7, 0), first - 1)
        return (float(np.linalg.norm(km.follow_difference(path[first - 1] - tip))), int(lines[k + 1]),
                tool_place(path, tip, int(done_old[i]) - 2, int(done_old[i]) - 1)[2], tool_place(path, tip, first - 1, int(own[-1]))[2])

    def is_cause(found, status_line):
        lead, line, beside, off_own = found
        return 0.01 < lead < 0.06 and line < status_line and beside < 1e-3 and off_own > 0.01
    cause = [at_jump(i) for i in places]
    report("... the cause, in each of the three: the status's line is ahead of the tool.  The tool is on a piece of the line "
           "before (lines %s under the status's %s), %s inch in front of the pose the status's line begins at and %s inch from "
           "that line's nearest piece - more than the tolerance of 0.01, so it is not found on that line - and the later piece "
           "the cut jumps to is one the tool is on as well (%s inch beside it): the outline's pass over the stroke's end"
           % ([c[1] for c in cause], [j[0] for j in jump], ["%.4f" % c[0] for c in cause], ["%.4f" % c[3] for c in cause],
              ["%.5f" % c[2] for c in cause]),
           len(cause) == 3 and all(is_cause(c, ml) for c, (ml, _, _) in zip(cause, jump)))
    calm = [at_jump(i - 1) for i in places]
    refuses("the snap before each of the three, held for the same: the tool is within the tolerance of the status's own line "
            "there (%s inch from its nearest piece)" % ["%.4f" % c[3] for c in calm],
            not any(is_cause(c, int(run["ml"][i - 1])) for c, i in zip(calm, places)))

    # the follower under test on the same snaps, its clock the probe's
    done, front, tips, spent = gui_replay(part, stat, run)
    ahead, may, by_poses, pieces, beside = past_the_tool(part, run, done, tips)
    seen = ~np.isnan(ahead)
    report("(i) this build's follower on the same snaps at the logged times: the poses done never go back (%d snaps, %d done "
           "at the last)" % (len(done), int(done[-1])), bool(np.all(np.diff(done) >= 0)) and done[-1] > 10000)
    worse = done.copy()
    worse[700] = worse[699] - 1
    refuses("the same poses with one snap's count one less than the snap before it", not np.all(np.diff(worse) >= 0))
    report("(ii) in every snap of the run the line of the last pose done is not past the status's line + 1 (%d snaps; the "
           "frozen copy's is, above)" % int(on.sum()), not line_past(done).any())
    over = seen & (ahead > may + 1e-6)
    over_old = ~np.isnan(ahead_old) & (ahead_old > may_old + 1e-6)
    report("(iii) the cut is never ahead of the tool by more than the piece it has just taken and the tolerance: the tool is "
           "found on the pieces of the status's line and its two neighbours in every snap of a line that has poses (%d; it "
           "is never more than %.4f inch beside the record's path), and the way along the path from the tool to the last "
           "pose done is %.4f inch at most (a piece is 0.05 and what its turning adds, the tolerance 0.01).  Counted in "
           "poses the cut is up to %d past the end of the piece the tool is on: where pieces are thousandths of a millimetre"
           % (int(seen.sum()), float(np.nanmax(beside)), float(np.nanmax(ahead)), int(np.nanmax(by_poses))),
           int(seen.sum()) == int((on & (pieces > 0)).sum()) and seen.sum() > 1000 and not over.any() and float(np.nanmax(ahead)) < 0.07)
    refuses("the frozen copy's cut held to the same (ahead by more in %d snaps)" % int(over_old.sum()), bool(over_old.any()))
    count, count_old = past_the_nearest_pose(part, run, done, tips), past_the_nearest_pose(part_old, run, done_old, tips_old)
    more = np.flatnonzero(count > 2)
    report("... and as a count of poses: the last pose done is more than 2 past the pose nearest the tool, among the poses of "
           "the status's line and its two neighbours, in %d of these snaps (%s past it, the status at lines %s: the stroke "
           "beside the tool's has a pose nearer to it than the ends of its own piece, and a line ends in pieces of a "
           "thousandth of a millimetre), and each of them is within the measure above"
           % (len(more), count[more].astype(int).tolist(), run["ml"][more].tolist()),
           int((~np.isnan(count)).sum()) == int(seen.sum()) and len(more) <= 2 and not over[more].any())
    refuses("the frozen copy's cut held to that count (more than 2 poses past in %d snaps)" % int((count_old > 2).sum()),
            not (count_old > 2).sum() <= 2)
    last = int(np.flatnonzero(seen)[-1])
    k_last = int(done[last] - by_poses[last] - 2)              # the piece the tool is on in the run's last snap
    report("(iv) at the run's end the cut is not behind the tool: in the last snap of the run the piece the tool is on is done "
           "(the cut is %d poses short of its end; the status's line has %d), and after the abort %d poses are done - what that "
           "GUI's log says its run stopped at (%d)" % (max(-int(by_poses[last]), 0), int(pieces[last]), int(done[-1]), end),
           -by_poses[last] <= pieces[last] and done[-1] == end and not run["run"][-1])
    refuses("the poses done twenty snaps earlier, held for the cut at that last snap (%d poses short of the tool's piece)"
            % (k_last + 2 - int(done[last - 20])), not k_last + 2 - done[last - 20] <= pieces[last])
    report("... nor is it behind the tool anywhere in the run: the piece the tool is on is done in every one of these %d snaps"
           % int(seen.sum()), float(np.nanmin(by_poses)) >= 0)
    _, _, by_late, _, _ = past_the_tool(part, run, np.r_[done[0], done[:-1]], tips)
    refuses("the poses done a snap late (each snap given those of the snap before it), held for that: the tool's piece is "
            "not done in %d snaps" % int((by_late < 0).sum()), not float(np.nanmin(by_late)) >= 0)

    # (b) the switch: the reach rule is on where the guard on line numbers is, a machine with a rotary letter; turned
    # off, the follower is the frozen copy's to the bit - here on run 1, with its three jumps
    off, stat_off, _ = gui_machine(KS, "run1")
    off._reach = False
    done_off, front_off, _, _ = gui_replay(off, stat_off, run)
    no_rotary = "[KINS]\nKINEMATICS = trivkins\n[TRAJ]\nCOORDINATES = X Y Z\nLINEAR_UNITS = inch\n"
    plain = stock_part(no_rotary)
    KS.REACH_ON_EVERY_MACHINE = True
    try:
        everywhere = stock_part(no_rotary)
    finally:
        KS.REACH_ON_EVERY_MACHINE = False
    report("the one switch (StockPart._reach): on with the guard on sim.xyzac-trt (%s, %s), off on a machine without a rotary "
           "letter (%s, %s) - and on there too with kmotion_stock.REACH_ON_EVERY_MACHINE (%s, the guard still %s); turned off "
           "on sim.xyzac-trt the follower gives the frozen copy's poses done and its frontier in every snap of run 1"
           % (part._reach, part._guard, plain._reach, plain._guard, everywhere._reach, everywhere._guard),
           part._reach is True and part._guard is True and plain._reach is False and plain._guard is False
           and everywhere._reach is True and everywhere._guard is False
           and np.array_equal(done_off, done_old) and front_off == front_old)
    refuses("the follower with the rule on, held for the frozen copy's in run 1 (%d snaps differ)" % int((done != done_old).sum()),
            not np.array_equal(done, done_old))
    report("the rule costs little: a call of the follower took %.0f microseconds on average in this replay, the frozen "
           "copy's %.0f" % (1e6 * spent / len(done), 1e6 * spent_old / len(done)), spent / len(done) < 3 * spent_old / len(done) + 2e-4)
    slow, stat_slow, _ = gui_machine(KS, "run1")
    progress = slow._progress
    slow._progress = lambda status: (time.sleep(0.002), progress(status))[1]
    _, _, _, spent_slow = gui_replay(slow, stat_slow, run, stop=400)
    refuses("a follower that takes two milliseconds more in every call of a run, held to that (%.0f microseconds a call)"
            % (1e6 * spent_slow / 400), not spent_slow / 400 < 3 * spent_old / len(done) + 2e-4)

    # (c) the other runs of the GUI that their logs let replay: the switching demo and the tdr demo to their ends, the
    # xyzbc boat to its abort, the bar on the wrapped A table.  The cut is where the frozen copy's was - which was never
    # ahead there - and ends where that GUI's log says the run ended
    for name, what in (("run2b", "xyzac_switchkins_cut.ngc on sim.xyzac-trt"), ("run4", "boat-xyzbc-stock.ngc on xyzbc-trt.ini"),
                       ("run5b", "xyzab-tdr-stock.ngc on sim.xyzab-tdr"), ("run8a", "bar-helix-xyza.ngc on sim.xyza-wrapped")):
        other = gui_run(name)
        vertices, poses, end, complete = GUI_RUNS[name]
        p, st, n = gui_machine(KS, name)
        d, f, tp, _ = gui_replay(p, st, other)
        q, st_old, _ = gui_machine(old, name)
        d_old, f_old, _, _ = gui_replay(q, st_old, other, clock=False)
        a, m, _, _, _ = past_the_tool(p, other, d, tp, around=other["done"])
        measured = ~np.isnan(a)
        differ = np.flatnonzero(d != d_old)
        report("%s, %s: %d vertices and %d poses as its log has them (%d, %d); the poses done never go back and end at %d, where "
               "the log says the run %s (%d); the cut is never ahead of the tool by more than the piece it has just taken and "
               "the tolerance (%.4f inch at most, the tool found near the pose that GUI had done in %d snaps of %d); and it is "
               "the frozen copy's in every snap%s"
               % (name, what, n, len(p._lines), vertices, poses, int(d[-1]), "was complete" if complete else "stopped", end,
                  float(np.nanmax(a)), int(measured.sum()), int(((other["run"] == 1) & (other["ml"] > 0)).sum()),
                  "" if not len(differ) else " but %d, where it is %d pose behind it" % (len(differ), int((d_old - d)[differ].max()))),
               n == vertices and len(p._lines) == poses and bool(np.all(np.diff(d) >= 0)) and d[-1] == end
               and measured.sum() > 150 and not np.any(a[measured] > m[measured] + 1e-6)
               and len(differ) <= 2 and bool(np.all(d <= d_old)) and bool(np.all(d_old - d <= 1))
               and sum(x != y for x, y in zip(f, f_old)) == len(differ))
        early = int(np.flatnonzero(other["run"])[-1]) - 3      # three snaps before that GUI's run ended
        refuses("%s: the poses done three snaps before that GUI's run ended, held for its end (%d of %d)" % (name, int(d[early]), end),
                not d[early] == end)
    refuses("run 1 held to the same: the frozen copy's cut is ahead of this build's by up to %d poses there" % int((done_old - done).max()),
            not np.all(done_old - done <= 1))

    # (d) made up, on a machine with one rotary letter (inch): the fault small, and the rule's parts one by one
    rotary = "[KINS]\nKINEMATICS = trivkins coordinates=xyza\n[TRAJ]\nCOORDINATES = X Y Z A\nLINEAR_UNITS = inch\n"
    plain_ini = "[KINS]\nKINEMATICS = trivkins\n[TRAJ]\nCOORDINATES = X Y Z\nLINEAR_UNITS = inch\n"

    def record(points):
        """(rec, kinds, lines) of points (x, y, z, kind, line), inches."""
        p = np.array(points, dtype=np.float64)
        rec = np.zeros((len(p), 9))
        rec[:, :3] = p[:, :3]
        return rec, p[:, 3].astype(int), p[:, 4].astype(int)

    def along(ks, program, lag, text=rotary, reach=None, period=0.02, speed=1.0, clock=True, shown=True, again=None, late=False,
              named=None, speeds=None):
        """A tool going along a program's own poses at `speed` inches a second, seen every `period` seconds; the status's
        line is the one the tool was on `lag` seconds before (less than 0: the one it will be on then) - or, with
        named, what that function makes of it.  clock: the
        part's clock runs with the calls; shown: the status shows the speed.  again: every status is shown to the
        follower a second time, this part of the period later (the GUI's timer between two redraws); late: ... and is
        then taken as first seen at that second look (what the reach rule must not do).  speeds: the speed the status
        of call i shows, where it is not the tool's.
        Returns the poses, the most poses done past the end of the piece the tool is on, the poses done at the end, and
        (poses done, frontier) after every status."""
        rec, kinds, lines = program
        letters = "XYZA" if "xyza" in text else "XYZ"
        part = ks.StockPart(ks.Settings(Ini(text), HERE))
        part.load_program(Canon(Geom(rec, kinds, lines, letters)), Stat(mm=False))
        if reach is not None:
            part._reach = reach
        now = [0.0]
        if clock:
            part._now = lambda: now[0]
        stat = Stat(mm=False)
        if shown:
            stat.current_vel = speed
        ahead, results = 0, []
        for i, (line, point, pose) in enumerate(run_along(part._tips, part._lines, speed=speed, lag=lag, wander=lambda i: 0.0, period=period)):
            now[0] = i * period
            if speeds is not None:
                stat.current_vel = speeds(i)
            part._follow(stat.at(line if named is None else named(line), tuple(point) + (0.0,) * (len(letters) - 3)))
            if again is not None:
                now[0] = (i + again) * period
                part._follow(stat)
                if late and getattr(part, "_seen", None) is not None:
                    part._seen = (part._seen[0], now[0]) + tuple(part._seen[2:])
            ahead = max(ahead, part._done - 1 - pose)
            results.append((part._done, part._frontier))
        return len(part._lines), ahead, part._done, results
    # two strokes that end on a slanted outline, a short line along it between them (line 13), and then the pass along
    # the outline (line 20), which lies on line 13.  The status's line is the one the tool will be on 0.05 inch further on
    strokes = record([(0, 0, 1, 0, 10), (0, 0, -0.1, 1, 11), (2.0, 0, -0.1, 1, 12), (2.2, 0.3, -0.1, 1, 13), (0, 0.3, -0.1, 1, 14),
                      (0, 0.6, -0.1, 1, 15), (2.4, 0.6, -0.1, 1, 16), (2.4, 0.6, 1, 0, 17), (2.0, 0, 1, 0, 18), (2.0, 0, -0.1, 1, 19),
                      (2.4, 0.6, -0.1, 1, 20), (2.4, 0.6, 1, 0, 21)])
    n, most, at_end, _ = along(KS, strokes, lag=-0.05)
    n_old, most_old, _, results_old = along(old, strokes, lag=-0.05)
    report("made up: strokes that end on an outline and the pass along it, the status's line 0.05 inch ahead of the tool, a "
           "machine with a rotary letter: of %d poses none is done more than one past the end of the piece the tool is on "
           "(%d at most: the tolerance, where a line begins), and all are done at the end (%d)" % (n, most, at_end),
           most <= 1 and at_end == n)
    refuses("the frozen copy's follower on the same calls: %d poses ahead of the tool, at the outline's pass" % most_old, not most_old <= 1)
    _, _, _, results_off = along(KS, strokes, lag=-0.05, reach=False)
    _, most_plain, _, results_plain = along(KS, strokes, lag=-0.05, text=plain_ini)
    _, _, _, results_plain_old = along(old, strokes, lag=-0.05, text=plain_ini)
    _, most_on, end_on, _ = along(KS, strokes, lag=-0.05, text=plain_ini, reach=True)
    report("... with the rule turned off, the frozen copy's poses done and frontier in every call (%d calls).  On a machine "
           "without a rotary letter the follower is the frozen copy's to the bit as it is - there the cut still runs ahead on "
           "this program (%d poses) - and with the one switch turned on it does not (%d at most, %d of %d done at the end)"
           % (len(results_off), most_plain, most_on, end_on, n),
           results_off == results_old and results_plain == results_plain_old and most_plain > 100 and most_on <= 1 and end_on == n)
    refuses("the plain machine's follower with the switch on, held for the frozen copy's",
            not along(KS, strokes, lag=-0.05, text=plain_ini, reach=True)[3] == results_plain_old)

    # a path that crosses itself: along X (line 1), up (2), back (3), and down across line 1 at X0.5 (line 4), 2.2 inches
    # of path further on.  The tool is found on line 1 at X0.3, and seen again at X0.5 a little beside line 1: on line 4
    cross = record([(0, 0, -0.1, 1, 1), (1, 0, -0.1, 1, 1), (1, 0.5, -0.1, 1, 2), (0.5, 0.5, -0.1, 1, 3), (0.5, -0.5, -0.1, 1, 4)])

    def crossing(ks, beside, wait, speed, line=1, stand=0.0, standing=0.0, first=None, held=False, turn=0.0, mm=False):
        """The line of the last pose done when the tool, found at X0.3 on line 1, is seen `wait` seconds later at X0.5,
        `beside` inches beside line 1, the status at `line` and showing `speed` inches a second.
        stand: in between the machine stands at X0.3 for so many seconds, the follower called ten times a second and
        the status showing `standing` inches a second (0: at rest); held: the run is held then, the GUI in manual.
        first: the speed the first status shows, where it is another.  turn: the status's A at the second place, in
        degrees (the record has no turn).  mm: the same on a metric machine, the status in mm and mm a second."""
        rec, kinds, lines = cross
        unit = 25.4 if mm else 1.0
        part = ks.StockPart(ks.Settings(Ini(rotary.replace("= inch", "= mm") if mm else rotary), HERE))
        part.load_program(Canon(Geom(rec, kinds, lines, "XYZA")), Stat(mm=mm))
        now = [0.0]
        part._now = lambda: now[0]
        stat = Stat(mm=mm, current_vel=(speed if first is None else first) * unit)
        part._follow(stat.at(1, (0.3 * unit, 0.0, -0.1 * unit, 0.0)))
        for _ in range(int(round(stand * 10))):
            now[0] += 0.1
            stat.at(1, (0.3 * unit, 0.0, -0.1 * unit, 0.0)).current_vel = standing * unit
            if held:
                stat.task_mode, stat.interp_state = MODE_MANUAL, INTERP_IDLE       # ... its moves still queued (Stat.at)
            part._follow(stat)
        now[0] += wait
        stat.current_vel = speed * unit
        part._follow(stat.at(line, (0.5 * unit, beside * unit, -0.1 * unit, turn)))
        return int(part._lines[part._done - 1])
    slow, waited, fast = crossing(KS, 0.02, 0.1, 1.0), crossing(KS, 0.02, 2.0, 1.0), crossing(KS, 0.02, 0.1, 30.0)
    report("made up: a path that crosses itself 2.2 inches of path further on, the tool 0.02 inch beside its line and on the "
           "crossing one.  A tenth of a second after it was found, at 1 inch a second: the crossing line is not taken (the "
           "cut stays on line %d); two seconds after, or at 30 inches a second: the machine can have come there, and it is "
           "(lines %d and %d)" % (slow, waited, fast), slow == 1 and waited == 4 and fast == 4)
    refuses("the frozen copy's follower, a tenth of a second after at 1 inch a second: it takes the crossing line (line %d)"
            % crossing(old, 0.02, 0.1, 1.0), not crossing(old, 0.02, 0.1, 1.0) == 1)
    first_place, nearest = crossing(KS, 0.008, 5.0, 1.0, line=2), crossing(KS, 0.02, 5.0, 1.0, line=2)
    report("... the tool within the tolerance of line 1 (0.008 inch beside it) and right on the crossing line, both within "
           "reach, the status a line ahead: the first place along the path is taken, line %d; 0.02 inch beside line 1 it is "
           "the crossing line, %d" % (first_place, nearest), first_place == 1 and nearest == 4)
    refuses("the frozen copy's choice there, the nearest piece of the window (line %d)" % crossing(old, 0.008, 5.0, 1.0, line=2),
            not crossing(old, 0.008, 5.0, 1.0, line=2) == 1)
    # a machine that stands has not travelled: a feed hold of a minute at X0.3 (the same place, and the status shows no
    # speed), a machine first seen at rest there, a run held with the GUI in manual - then a tenth of a second of motion
    stood = [crossing(KS, 0.02, 0.1, 1.0, stand=60.0), crossing(KS, 0.02, 0.1, 1.0, stand=60.0, first=0.0),
             crossing(KS, 0.02, 0.1, 1.0, stand=60.0, standing=1.0, held=True)]
    moving = crossing(KS, 0.02, 0.1, 1.0, stand=60.0, standing=1.0)
    report("... the machine stands at X0.3 for a minute before that tenth of a second - a feed hold, the status showing no "
           "speed; the same first seen at rest; a run held with the GUI in manual: the time it stood is no way, the crossing "
           "line is not taken (the cut stays on lines %s)" % stood, stood == [1, 1, 1])
    refuses("the same minute with the status showing 1 inch a second all the time, held for a stand (line %d: by the clock and "
            "the speed the machine can have come there)" % moving, not moving == 1)
    # ... on a metric machine the status's speed is mm a second; and a rotary axis that the status shows a whole turn
    # further (A360 for the record's A0) has not gone 1.8 inches of the path's space
    metric = [crossing(KS, 0.02, 0.1, 1.0, mm=True), crossing(KS, 0.02, 0.1, 30.0, mm=True)]
    wound = [crossing(KS, 0.02, 0.1, 1.0, turn=360.0), crossing(KS, 0.02, 0.1, 30.0, turn=360.0)]
    report("... on a metric machine, the status in mm and mm a second: at 25.4 mm a second the cut stays on line %d, at 762 it "
           "takes the crossing line (%d); and with the status's A a whole turn further at the second place: line %d at 1 "
           "inch a second, line %d at 30" % (metric[0], metric[1], wound[0], wound[1]), metric == [1, 4] and wound == [1, 4])
    refuses("the lines at the higher speed held for those at the lower (%d, %d)" % (metric[1], wound[1]),
            not (metric[1] == 1 and wound[1] == 1))
    # ... and how far the reach goes: twice the way and 0.02 inch, counted from the tool's place on the piece it was found
    # on.  The tool was found at X0.3, the end of the piece from X0.25.  Line 4 comes down X0.5 from Y0.5, two inches of
    # path from the start, and its piece from Y0.05 to Y0, where the tool is seen at Y0.02, begins 2.45 inches along
    # the path: 2.15 from X0.3.  A tenth of a second at 10.7 inches a second reaches 0.02 + 2 * 1.07 = 2.16 inches,
    # at 10.6 it reaches 2.14
    just = [crossing(KS, 0.02, 0.1, 10.7), crossing(KS, 0.02, 0.1, 10.6)]
    report("... the reach is twice the way and 0.02 inch, from the tool's place on its piece: the crossing line's piece begins "
           "2.15 inches of path from there; a tenth of a second at 10.7 inches a second reaches 2.16 and takes it (line %d), "
           "at 10.6, 2.14 inches, it does not (line %d)" % (just[0], just[1]), just == [4, 1])
    refuses("the line at the one speed held for the line at the other", not just[0] == just[1])

    # a row of feeds in one straight line.  Under G64 P.. LinuxCNC's task sends them to the planner as ONE move, with the
    # number of the row's last line (emccanon.cc: see_segment chains them, flush_segments sends chained_points.back()'s
    # line number): the status names that line from the row's start on.  Line 1 comes down Y to the row's start; lines
    # 2 to 6 are five feeds of an inch along X; line 7 goes on up Y
    row = record([(0, -1, -0.1, 1, 1), (0, 0, -0.1, 1, 1)] + [(k, 0, -0.1, 1, k + 1) for k in range(1, 6)] + [(5, 1, -0.1, 1, 7)])
    n, most, at_end, _ = along(KS, row, lag=0.0, period=0.05, named=lambda line: 6 if 2 <= line <= 6 else line)
    _, most_old, _, _ = along(old, row, lag=0.0, period=0.05, named=lambda line: 6 if 2 <= line <= 6 else line)
    report("made up: five feeds in one straight line, the status naming the last of them from the row's start on (as task "
           "sends such a row under G64 P): of %d poses none is done more than one past the end of the piece the tool is on "
           "(%d at most), and all are done at the end (%d)" % (n, most, at_end), most <= 1 and at_end == n)
    refuses("the frozen copy's follower on the same calls: %d poses ahead of the tool, four of the five feeds" % most_old, not most_old <= 1)

    def into_the_row(ks, shown=True):
        """The poses done after each of four statuses a tenth of a second apart, at 1 inch a second: on line 1 at Y-0.2
        and at Y-0.1; rounding the corner into the row, 0.03 inch from line 1 and from the row, the status naming the
        row's last line; on the row at X0.1.  shown: the status shows the speed."""
        rec, kinds, lines = row
        part = ks.StockPart(ks.Settings(Ini(rotary), HERE))
        part.load_program(Canon(Geom(rec, kinds, lines, "XYZA")), Stat(mm=False))
        now = [0.0]
        part._now = lambda: now[0]
        stat, done = Stat(mm=False, current_vel=1.0 if shown else 0.0), []
        for i, (line, x, y) in enumerate(((1, 0.0, -0.2), (1, 0.0, -0.1), (6, 0.03, -0.03), (6, 0.1, 0.0))):
            now[0] = 0.1 * i
            part._follow(stat.at(line, (x, y, -0.1, 0.0)))
            done.append(part._done)
        return done
    corner, corner_old, corner_blind = into_the_row(KS), into_the_row(old), into_the_row(KS, shown=False)
    # (a piece is 0.05 inch: Y-0.2 is the end of piece 15, pose 16; Y-0.1 pose 18; X0.1 on the row pose 22; the row's
    # last line begins at pose 100)
    report("... the tool rounding the corner into that row 0.03 inch beside both lines, the status at the row's last line: it "
           "is on no piece, and the machine cannot be at that line yet: the cut waits where it was and goes on with the "
           "tool (poses done %s).  With a status that shows no speed the way is not known so, and the line number is "
           "followed as in the frozen copy (%s)" % (corner, corner_blind),
           corner == [17, 19, 19, 23] and corner_blind == corner_old)
    refuses("the frozen copy's poses done there (%s: at the corner the row is done up to its last line)" % corner_old,
            not corner_old == [17, 19, 19, 23])

    # a lead-in that meets a full circle 15 degrees off its tangent: the circle (line 12, radius 1, 72 chords) ends where
    # it begins, and its last pieces come in beside the lead-in's end.  The status names the circle while the tool is
    # still 0.03 inch in front of it, within the tolerance of the circle's last piece
    slant = np.radians(15.0)
    start = (-0.5 * np.cos(slant), 0.5 * np.sin(slant))
    circle = record([(start[0], start[1], 1, 0, 10), (start[0], start[1], -0.1, 1, 10), (0, 0, -0.1, 1, 11)]
                    + [(np.sin(np.radians(a)), 1.0 - np.cos(np.radians(a)), -0.1, 2, 12) for a in range(5, 361, 5)]
                    + [(0, 0, 1, 0, 13)])
    n, most, at_end, _ = along(KS, circle, lag=-0.03)
    _, most_old, _, _ = along(old, circle, lag=-0.03)
    report("made up: a lead-in into a full circle, the status naming the circle 0.03 inch before the tool is on it: of %d "
           "poses none is done more than one past the end of the piece the tool is on (%d at most; the circle's end lies "
           "within the tolerance of the tool there, and is not within its reach), and all are done at the end (%d)"
           % (n, most, at_end), most <= 1 and at_end == n)
    refuses("the frozen copy's follower on the same calls: %d poses ahead of the tool, the whole circle" % most_old, not most_old <= 1)

    # a helix of five turns on ONE line, its turns 0.004 inch apart - closer together than the tolerance - behind a status
    # that trails the tool by a second (KMotion's planner).  While the status still names the line before, the cut
    # waits (the guard), and the way the machine can have come grows to more than a turn; when the status then names
    # the helix, the turn before the tool's is within the tolerance and within that reach.  On the status's own line the
    # nearest piece counts, as in release 0.1.2: the cut is on the tool's turn, not a turn behind it for the rest
    turns = np.radians(np.arange(5, 360 * 5 + 1, 5))
    helix = record([(0.5, 0, 1, 0, 10), (0.5, 0, -0.1, 1, 11)]
                   + [(0.5 * np.cos(a), 0.5 * np.sin(a), -0.1 - 0.004 * a / (2 * np.pi), 2, 12) for a in turns]
                   + [(1.5, 0, -0.12, 1, 13), (1.5, 0, 1, 0, 14)])
    n, most, at_end, on_helix = along(KS, helix, lag=1.0, period=0.1, speed=4.0)
    _, _, _, on_helix_old = along(old, helix, lag=1.0, period=0.1, speed=4.0)
    _, _, _, on_helix_late = along(old, helix, lag=1.5, period=0.1, speed=4.0)
    report("made up: a helix of five turns on one line, its turns 0.004 inch apart, the status a second behind at 4 inches a "
           "second: no pose is done before the tool is there (%d ahead at most), all are done at the end (%d of %d), and the "
           "poses done and the frontier are the frozen copy's in every call (%d calls): the cut is on the tool's own turn"
           % (most, at_end, n, len(on_helix)), most == 0 and at_end == n and on_helix == on_helix_old and len(on_helix) > 50)
    refuses("... the frozen copy's with the status a second and a half behind, held for the same",
            not on_helix_late[:len(on_helix)] == on_helix)

    # a program that is one pose (a tool change and nothing else): the tool is found at it, and the next status asks how
    # far the machine can have come from a place that no piece begins at
    def one_pose(ks, away=0.0):
        """The poses done after three statuses at the program's one pose (away: so far beside it); or what was raised."""
        rec, kinds, lines = record([(0, 0, 0, 5, 1)])
        part = ks.StockPart(ks.Settings(Ini(rotary), HERE))
        part.load_program(Canon(Geom(rec, kinds, lines, "XYZA")), Stat(mm=False))
        now = [0.0]
        part._now = lambda: now[0]
        stat = Stat(mm=False, current_vel=1.0)
        try:
            for i in range(3):
                now[0] = 0.1 * i
                part._follow(stat.at(1, (away + 0.001 * i, 0.0, 0.0, 0.0)))
        except Exception as e:
            return e
        return part._done
    report("made up: a program of one pose, the tool at it in three statuses: followed without an exception, the pose done "
           "(%r) as in the frozen copy (%r)" % (one_pose(KS), one_pose(old)), one_pose(KS) == 1 == one_pose(old))
    refuses("the same with the tool an inch beside the pose (%r)" % (one_pose(KS, away=1.0),), not one_pose(KS, away=1.0) == 1)

    # the follower is called by the GUI's redraws and by a timer, more often than the status changes: the way the
    # machine can have gone counts from status to status, whenever the calls come.  A zigzag of twelve strokes 0.03
    # inch apart that end on a slanted outline, and the pass along that outline; the status 0.3 s behind the tool
    points, line = [(0, 0, 1, 0, 10), (0, 0, -0.1, 1, 11)], 12
    for k in range(12):
        x = 0.0 if k % 2 else 1.0 + 0.015 * k
        points += [(x, 0.03 * k, -0.1, 1, line), (x + (0.0 if k % 2 else 0.015), 0.03 * (k + 1), -0.1, 1, line + 1)]
        line += 2
    zigzag = record(points + [(1.0, 0, 1, 0, line), (1.0, 0, -0.1, 1, line + 1), (1.18, 0.36, -0.1, 1, line + 2), (1.2, 0.36, 1, 0, line + 3)])
    n, most, at_end, once = along(KS, zigzag, lag=0.3, period=0.1)
    _, most2, at_end2, twice = along(KS, zigzag, lag=0.3, period=0.1, again=0.99)
    report("made up: a zigzag with the outline's pass over its ends, the status's line 0.3 s behind, and every status shown to "
           "the follower a second time just before the next one: the poses done and the frontier after every status are "
           "those of one call a status (%d statuses; no pose done before the tool is there, %d and %d; all %d done at the "
           "end, %d and %d)" % (len(once), most, most2, n, at_end, at_end2),
           twice == once and most == 0 and most2 == 0 and at_end == n and at_end2 == n and len(once) > 150)
    # (at an inch a second the straight step from one status to the next is the way as well, whatever the time; at
    # ten, a stroke a status, the way round a stroke's end is the speed's alone)
    _, most10, end10, once10 = along(KS, zigzag, lag=0.3, period=0.1, speed=10.0)
    _, _, _, twice10 = along(KS, zigzag, lag=0.3, period=0.1, speed=10.0, again=0.99)
    _, _, _, late10 = along(KS, zigzag, lag=0.3, period=0.1, speed=10.0, again=0.99, late=True)
    report("... and at ten inches a second, a stroke a status: the same (%d statuses, %d ahead at most, %d done at the end)"
           % (len(once10), most10, end10), twice10 == once10 and most10 == 0 and end10 == n and len(once10) > 15)
    refuses("the same with every status taken as first seen at its second look - the way then counts a hundredth of the "
            "time - held for the same (%d statuses differ)" % sum(x != y for x, y in zip(late10, once10)), not late10 == once10)
    # ... a status is a moment of the machine: of the two speeds that an interval's statuses show the faster counts
    _, _, _, uneven10 = along(KS, zigzag, lag=0.3, period=0.1, speed=10.0, speeds=lambda i: 10.0 if i % 2 else 2.0)
    _, _, _, slow10 = along(KS, zigzag, lag=0.3, period=0.1, speed=10.0, speeds=lambda i: 2.0)
    report("... and with every other status showing a fifth of the speed: the same (the faster of an interval's two speeds counts)",
           uneven10 == once10)
    refuses("the same with every status showing a fifth of the speed, held for the same (%d statuses differ)"
            % sum(x != y for x, y in zip(slow10, once10)), not slow10 == once10)

    # a status line that trails the tool, as with a planner in front of the machine (part 1 has 0.2 to 0.8 s without
    # a clock; here with the clock and the speed, a second and more): followed as the frozen copy follows it
    subroutine = subroutine_program()
    for lag in (0.35, 1.0, 1.5):
        n, most, at_end, results = along(KS, subroutine, lag=lag, period=0.1, speed=1.9)
        _, _, _, results_old = along(old, subroutine, lag=lag, period=0.1, speed=1.9)
        report("made up: a subroutine file called three times, the status's line %.2f s behind the tool, the clock running and "
               "the status showing the speed: no pose is done before the tool is there (%d ahead at most), all %d are done at "
               "the end (%d), and the poses done and the frontier are the frozen copy's in every call (%d calls)"
               % (lag, most, n, at_end, len(results)), most == 0 and at_end == n and results == results_old)
    _, most, at_end, blind = along(KS, subroutine, lag=1.0, period=0.1, speed=1.9, clock=False, shown=False)
    _, _, _, results_old = along(old, subroutine, lag=1.0, period=0.1, speed=1.9)
    _, _, _, results_15 = along(old, subroutine, lag=1.5, period=0.1, speed=1.9)
    report("made up: the same a second behind with no time passing between the calls and no speed in the status - the straight "
           "steps from status to status are all the reach then: no pose is done before the tool is there (%d ahead at most), "
           "all are done at the end (%d of %d), and the poses done and the frontier are the frozen copy's in every call (%d calls)"
           % (most, at_end, n, len(blind)), most == 0 and at_end == n and blind == results_old)
    refuses("... the frozen copy's with the status a second and a half behind, held for the same", not results_15[:len(blind)] == blind)
    refuses("... its poses done thirty calls before the end, held for all of them (%d of %d)" % (blind[-30][0], n), not blind[-30][0] == n)


# ------------------------------------------------------------------------------- 13: build 2c, through the Stock
def part13():
    print("13 build 2c: a program opened while the machine is on tip coordinates (R1) and linuxcnc-dev's record of an M61 (R2), "
          "from what AXIS had at each load of the probe through the Stock to the engine")
    was = before_stock()
    z = np.load(os.path.join(DATA, "build2c-records.npz"))
    program = os.path.join(DATA, "build2c", "xyzab-tdr-stock.ngc")      # the demo as that probe had it: the records' lines are its
    tdr_pins = probe("live-tdr.json")[0]["pins"]

    def opened(ks, name, resolution=0.5):
        """One load of build 2c's probe (tests/data/build2c-records.npz; dist/5axis/build2c/records/README.md) given to
        a Stock as AXIS gave it: the record of the preview, the WORKPIECE block, the tool table, the status - on
        linuxcnc-dev without a kinematics type, which HAL's kinstype.is-N pins say there.  resolution: mm, None: the
        Stock's own choice, as in the GUI.  Returns the part, the block's cubic inches, what the load logged, the
        status and the canon."""
        letters = str(z[name + "/letters"])
        geom = Geom(np.array(km.record_nine(z[name + "/axis_positions"], letters)), z[name + "/kinds"], z[name + "/lines"], letters,
                    tool_offsets=[(int(r), tuple(v)) for r, v in zip(z[name + "/offset_rows"], z[name + "/offset_values"])])
        geom.tools = z[name + "/tools"].astype(np.int32)
        geom.tool_numbers = [None if n < 0 else int(n) for n in z[name + "/tool_numbers"]]
        points = z[name + "/workpiece"]
        box = (tuple(points.min(axis=0)), tuple(points.max(axis=0)))
        status, number = json.loads(str(z[name + "/status"])), int(z[name + "/kins_type"])
        pins, more = dict(tdr_pins), {}
        if status["kins_type"] == "ABSENT":
            pins.update({"kinstype.is-0": number == 0, "kinstype.is-1": number == 1})
        else:
            more["kins_type"] = number
        text = TDR_INI + ("" if resolution is None else "[CUT_SIMULATOR]\nSTOCK_RESOLUTION = %g\n" % resolution)
        part = ks.StockPart(ks.Settings(Ini(text), HERE, TDR_FILE), pins)
        part.stock = Given(part.stock)
        stat = Stat(mm=True, position=tuple(status["position"]), actual_position=tuple(status["position"]),
                    tool_offset=tuple(status["tool_offset"]), tool_in_spindle=int(status["tool_in_spindle"]), file=program, **more)
        canon = Canon(geom, [Tool(int(n), float(d)) for n, d in dict(z[name + "/diameters"].tolist()).items()], box)
        since = len(LOG.lines)
        part.load_program(canon, stat)
        return part, float(np.prod(np.array(box[1]) - np.array(box[0]))), LOG.lines[since:], stat, canon

    def uncut(lines):
        """The message the user gets of lines that are not cut."""
        return [line for line in lines if line.startswith("lines ") and "are not cut" in line]

    # ---- R1: what the GUI logged on the tree as it was (the dumps' own log), and the numbers of its engine
    on0, on1, after_run = "tdr-master-ii-then-m429-type0", "tdr-master-ii-m61q2-m428-type1", "tdr-master-iii-after-run-type1"
    words = ("lines 39 to 56 are not cut: after the change of kinematics at line 22 the preview's X Y Z are not the machine's, and "
             "the program goes on from them (G10 L20)")
    # (the GUI logged 2.0041 with the engine before the tilt sweep; this engine leaves 2.0030 of those poses: see part 11)
    logged_left, logged_block = 2.0030, 2.3433
    import hashlib
    with open(program, "rb") as f:
        digest = hashlib.sha256(f.read()).hexdigest()
    report("the program of tests/data/build2c is the one the probe's records of the tdr demo were made of",
           all(digest == str(z[k]) for k in z.files if k.startswith("tdr-") and k.endswith("/sha256")))
    report("the probe's GUI, the tree as it was: xyzab-tdr-stock.ngc opened on type 0 is cut (800 poses of 122 vertices), opened "
           "on type 1 it is not (122 poses, %r)" % words,
           "800 poses of 122 vertices" in str(z[on0 + "/log"]) and "(0 changes, 1 stretches not cut)" in str(z[on1 + "/log"])
           and "WARNING " + words in str(z[on1 + "/log"]) and "122 poses of 122 vertices" in str(z[on1 + "/log"]))
    part0, block, lines0, _, _ = opened(KS, on0, None)
    left0 = cut_of(part0.stock)[0]
    part1, _, lines1, stat1, canon1 = opened(KS, on1, None)
    left1 = cut_of(part1.stock)[0]
    tips0, tips1 = part0.stock.arrays(), part1.stock.arrays()
    report("opened on type 0 (tool 2 in the spindle): the engine leaves %.4f cubic inches of the block's %.4f, as it does of the "
           "GUI's poses (%.4f of %.4f; the GUI logged 2.0041 with the engine before the tilt sweep)" % (left0, block, logged_left, logged_block),
           abs(left0 - logged_left) < 6e-5 and abs(block - logged_block) < 6e-5 and part0.stock.nb_poses() == 800 and not uncut(lines0))
    report("opened on type 1: the engine leaves the same %.4f cubic inches; it is given %d poses, those of the load on type 0 from "
           "the second on but for the pose that load's change to tip coordinates adds, to the bit; nothing is said of lines "
           "not cut" % (left1, part1.stock.nb_poses()),
           left1 == left0 and part1.stock.nb_poses() == 799 and same_bits([a[1:] for a in tips1[:3]], [a[2:] for a in tips0[:3]])
           and not uncut(lines1) and not said(part1, "not cut"))
    if was is None:
        print("  --   the tree as it was before build 2c is not at hand: its twins are not shown")
    else:
        old1, _, lines_old, _, _ = opened(was, on1)
        left_old = cut_of(old1.stock)[0]
        refuses("the tree as it was, opened on type 1: nothing cut (%.4f cubic inches left), and it says %r" % (left_old, uncut(lines_old)),
                abs(left_old - block) < 1e-9 and uncut(lines_old) == [words])
    # at one resolution: the two loads on type 1, the three on type 0, and dev's
    coarse = {name: opened(KS, name) for name in (on0, on1, after_run, "tdr-master-i-start-type0", "tdr-master-iv-m429-type0",
                                                  "tdr-dev-ii-m428-type1", "tdr-dev-iii-after-run-type1", "tdr-dev-i-start-type0")}
    left = {name: cut_of(c[0].stock)[0] for name, c in coarse.items()}
    took = block - left[on0]
    report("at 0.5 mm: opened on type 1 after a run too (tool offset Z30) the engine takes what it takes of the load on type 0 "
           "(%.5f cubic inches), and so it does of that load with the tool offset of a run" % took,
           took > 0.3 and left[on1] == left[on0] and left[after_run] == left[on0] and left["tdr-master-iv-m429-type0"] == left[on0])
    # ---- R2: dev's preview writes a tool change record for the M61 Q2 of line 20
    report("linuxcnc-dev's records of the demo, the machine on type 1 (no kinematics type in its status; a tool change record at "
           "line 20): the engine takes what it takes of master's (%.5f cubic inches), nothing is said of lines not cut"
           % (block - left["tdr-dev-ii-m428-type1"]),
           left["tdr-dev-ii-m428-type1"] == left[on0] and left["tdr-dev-iii-after-run-type1"] == left[on0]
           and not any(uncut(coarse[n][2]) for n in ("tdr-dev-ii-m428-type1", "tdr-dev-iii-after-run-type1")))
    dev_block = coarse["tdr-dev-i-start-type0"][1]
    report("dev's record of the load at the start, whose block and moves stand 50, 50, 100 mm off (the preview had read the pivot's "
           "pins as 0): the same cut in that block within the lattice's grain, %.5f cubic inches against %.5f, and nothing said "
           "of lines not cut" % (dev_block - left["tdr-dev-i-start-type0"], took),
           abs(dev_block - block) < 1e-9 and abs(dev_block - left["tdr-dev-i-start-type0"] - took) < 0.02 * took
           and not uncut(coarse["tdr-dev-i-start-type0"][2]))
    if was is not None:
        gone = {}
        for name in ("tdr-dev-ii-m428-type1", "tdr-dev-i-start-type0"):
            old, _, lines_old, _, _ = opened(was, name)
            gone[name] = (cut_of(old.stock)[0], uncut(lines_old))
        refuses("the tree as it was, dev's records on type 1 and on type 0: nothing cut, %r" % (gone["tdr-dev-ii-m428-type1"][1],),
                all(abs(g[0] - block) < 1e-9 and g[1] == [words] for g in gone.values()))
    # ---- the trigger of design 5.5: this program's poses do not depend on the type it is opened on, so a change of the
    # type while it waits does not give it again; and what the engine has is right for the other type too (above)
    part = KS.StockPart(KS.Settings(Ini(TDR_INI + "[CUT_SIMULATOR]\nSTOCK_RESOLUTION = 0.5\n"), HERE, TDR_FILE), dict(tdr_pins))
    part.sync(seen(stat1, canon1))
    given, loads, engine = watched(part)
    for number in (1, 0, 1):
        stat1.kins_type = number
        part._stat = stat1
        for _ in range(30):
            part.tick()
    report("the demo waits, opened on type 1; the machine is put on type 0 and on type 1 again (30 calls of the timer each): it is "
           "not given again (the walk says its poses do not depend on the starting type: %s) - and need not be, its picture "
           "being the one of either type" % (not part._start_matters,),
           part._start_matters is False and given == [] and loads == [] and not engine.get("clear_poses", 0))
    # ---- Tom's session of 2026-12-09 (sim.xyzab-tdr from the frozen copy of build 2c): the demo opened again after a run,
    # the machine on tip coordinates, and run.  The run's first call finds the machine on type 1 still, the next ones on
    # type 0 (the program's M429 at line 4; its G10 L20 is set there), then on type 1 again (its M428 at line 22) - all in
    # front of the first move the record holds (line 39).  The text says just that (kmotion_machine.Timeline.through).
    # His Stock took the type 0 for a change the text did not show, laid it over the program and said message 5 of every
    # line; at the M428 it took that back, and the run was cut all the same
    gui = gui_run("run5b")                                     # the same demo run in the GUI, opened on type 0: from its first
    k = int(np.argmax(gui["run"] == 1))                        # running snap on the machine is on type 1, at line 23
    tom = {key: np.array(value, copy=True) for key, value in gui.items()}
    tom["type"][:k] = 1                                        # idle on type 1, as the run before left it
    extra = [(0, 1), (4, 0), (8, 0)]                           # running: (the status's line, the type)
    for key in tom:
        rows = [tom[key][k]] * len(extra)
        if key == "t":
            rows = [tom["t"][k] - 0.05 * (len(extra) - i) for i in range(len(extra))]
        elif key == "ml":
            rows = [line for line, _ in extra]
        elif key == "type":
            rows = [number for _, number in extra]
        tom[key] = np.concatenate([tom[key][:k], np.array(rows, dtype=tom[key].dtype), tom[key][k:]])

    def tom_run(ks):
        part, _, _, stat, _ = opened(ks, on1)
        since = len(LOG.lines)
        gui_replay(part, stat, tom)
        lines = LOG.lines[since:]
        corrected = [line for line in lines if line.startswith("run: the machine is on kinematics type")]
        kept = sum(len(v) for v in part._learned.values())
        return uncut(lines) + said(part, "not cut"), corrected, kept, any("run complete: cut all" in line for line in lines)
    told, corrected, kept, complete = tom_run(KS)
    report("Tom's run: the demo opened on type 1 and run - the machine on type 1, on type 0 (M429, line 4), on type 1 again "
           "(M428, line 22) before line 39: nothing is corrected (%d), kept (%d) or said of lines not cut (%r); the run ends "
           "cut all (%s)" % (len(corrected), kept, told, complete), not corrected and not kept and not told and complete)
    with open(os.path.join(HERE, "kmotion_stock.py")) as f:
        text = f.read()
    rule = "            if any(number in passed(m) for m in range(move, behind + 1)):\n                return False\n"
    if text.count(rule) == 1:
        told, corrected, kept, complete = tom_run(load_stock(os.path.join(HERE, "kmotion_stock.py"), "kmotion_stock_no_passed",
                                                             text.replace(rule, "")))
        refuses("the same run on the tree without the rule of the types passed through: it lays type 0 over the program "
                "(%d corrections) and says %r - what Tom's Stock said" % (len(corrected), told),
                len(corrected) >= 1 and any("lines 39 to 56 are not cut" in t for t in told))
    else:
        report("the rule of the types passed through is in kmotion_stock.py once (for its twin)", False)


def main():
    sys.stdout.reconfigure(line_buffering=True)
    which = sys.argv[1:] or ["1", "2", "3", "4", "5", "6", "7", "8", "9", "10", "11", "12", "13"]
    for name, part in (("1", part1), ("1", part1_types), ("2", part2), ("3", part3), ("4", part4), ("5", part5), ("6", part6), ("7", part7),
                       ("7", part7_modules), ("7", part7_frozen), ("8", part8), ("9", part9), ("10", part10), ("11", part11),
                       ("12", part12), ("13", part13)):
        if name in which:
            part()
    if FAILS:
        print("\ncheck-follow FAILED (%d):" % len(FAILS))
        for f in FAILS:
            print("  " + f)
        return 1
    print("\ncheck-follow passed (parts %s)" % " ".join(which))
    return 0


if __name__ == "__main__":
    sys.exit(main())
