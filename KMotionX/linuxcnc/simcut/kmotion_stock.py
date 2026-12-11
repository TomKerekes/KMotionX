# kmotion_stock.py : the Stock (material removal) in a LinuxCNC preview, cut by KMotionCNC's engine
# Copyright (c) 2026 DynoMotion Incorporated.  SPDX-License-Identifier: MIT (see SimCut-LICENSE.txt
# beside SimCut.cpp)
"""The Stock of KMotionCNC's G Code Viewer for LinuxCNC's preview: a block of material that the
program cuts, drawn in the preview of AXIS, gmoccapy or any GUI that draws through
rs274.glcanon (the shared GL 3.3 core / ES 3.0 renderer).  The cutting is KMotionCNC's engine,
SimCut.cpp, through the kmotion_simcut module (simcut_module.cc); this file feeds it and draws
what it hands over.

    import kmotion_stock
    part = kmotion_stock.install(gremlin_widget, inifile)

install() adds a StockPart to the widget's scene, before the program lines, and times redraws
while the engine cuts.  stock_rc.py does that from [DISPLAY] USER_COMMAND_FILE; README.md has the
ini keys (STOCK, STOCK_RESOLUTION, STOCK_BOX, STOCK_FILE, STOCK_FOLLOW, TOOL_IMAGES,
TOOL_IMAGE_DIR, STOCK_LINE_WIDTH, STOCK_DEFAULT_DIAMETER, STOCK_PIECE, STOCK_TOOL_SHAPE,
STOCK_DONE_PATH, and for a machine with rotary axes ROTARY_TABLE, ROTARY_HEAD, ROTARY_A,
ROTARY_B, ROTARY_C, ROTARY_XYZ, STOCK_ANGLE; in [CUT_SIMULATOR], or in [KMOTION] with a KMotionX
configuration's other keys).
It needs nothing of KMotion at run time: LinuxCNC's own motion controller serves as well.

What the Stock is cut with
  - The block: the program's (WORKPIECE,...) comments, every one of them (LinuxCNC adds them up),
    each a box, a cylinder or a tube exactly, turned and placed as LinuxCNC placed its outline (the
    work offset, G92 and the rotation of the comment's line; stock_box), else the ini file's
    STOCK_BOX, else a Stock file (STOCK_FILE), else nothing is drawn.  Machine coordinates, as the
    preview draws them; on a machine with rotary axes the Stock as it stands on the machine with
    every rotary axis at zero.  That is the frame of the work, and the engine cuts in it.
  - The path: the preview's vertices as poses, the tool tip in machine coordinates (the preview
    draws the tip), a move longer than STOCK_PIECE (0.05 inch) in pieces of that length so that the
    cut can follow the tool along it (KMotionCNC plots long moves in pieces of 0.05 s).  A traverse
    cuts as a rapid (red), a feed or arc as a feed (blue); dwell and tool change markers are poses
    without a move.  Arcs come already segmented.
    The start of a program cuts nothing by the tool merely standing there: not at LinuxCNC's own
    tool change at the preview's zero, not at the point the machine stood at when the program
    was opened, not at the program's tool change in front of its first move.  And where the
    tool's tip stands inside the block when the program is given, a first move that is a
    traverse is not cut either (start_flags; those poses are off, they keep their places).
  - The tool of each vertex: the tool the preview recorded there (its tool changes, M6; with the
    gcodemodule patch of KMotionX/linuxcnc/patches also M61; the M6 remap ends in an M6); before
    the program's first change, the tool in the spindle (another one there later: the program is
    given again); after a T0 M6, none.  Where the ini file remaps M6 or M61 and the preview
    recorded no change (gmoccapy's remap does not tell it), the changes are read from the
    program's text (text_tool_changes).  And on every machine an M61 in the program's text
    counts from its line to the next tool change where the record does not show that change
    (LinuxCNC's preview is told of no M61); where the record has the change the record is
    taken (text_counts).  That reading stops at the file's subroutines, conditions and loops,
    at a program that calls subroutines of other files - their moves cannot be laid on the
    text - and at a record whose tool changes are not the text's: the record is taken there
    too, and the user is told of the M61 that is not followed.
    Its shape is the tool image named for it (the tool table,
    TOOL_IMAGES; KMotionCNC's VRML tool images, at scale 1), else a flat end mill of the tool
    table's diameter.
  - Rotary axes (4 to 6 axis machines): a model of the machine (kmotion_machine.py; MachineSource
    chooses it) says which axes turn the work and which the spindle, and what the X Y Z of the
    program and of the DRO are: the tool tip on the work, or the machine's slides.  The X Y Z A B C
    (U V W) the renderer recorded at each vertex are cut into pieces by length and by angle
    (STOCK_ANGLE, 2 degrees) and mapped through the model to the tip and the tool direction as the
    work sees them: that is what the engine cuts with.  The X Y Z of the status's frame are kept
    beside them, pose for pose, for following a run and for the executed path.
    Which machine: the one the ini file describes (ROTARY_TABLE, ROTARY_HEAD, ROTARY_A ..,
    ROTARY_XYZ).  With nothing described: on LinuxCNC's kinematics modules with rotary tables
    (PIN_MODULES) the machine of the module, its axes where the module's HAL pins put them; a
    machine with one rotary axis on trivkins is a rotary table about that axis through the work
    origin, X Y Z the slides; every other machine - and every lathe and foam cutter - is shown by
    KMotionCNC's rule, the Stock of release 0.1.2: X Y Z the tip on a part that stands still, the
    tool turned about X by A, then about Y by B, then about Z by C.
    On a kinematics module that can change its type (G12.1, G13.1, M428 .. M430) what X Y Z are
    goes by the type the machine is on (MachineSource.live): the picture follows it frame by
    frame.  A loaded program has its own types, stretch by stretch: its text is walked for the
    changes, through its subroutine files and the ini file's remaps (kmotion_kinscan.py), the
    walk is laid on the record, and the record's X Y Z are put right behind every change, where
    the preview goes on from the numbers it had (kmotion_machine.timeline).  What the text
    cannot tell - a type from a parameter or under a condition, a subroutine file that is not
    found - is left out of the cut and said; a run gives it its type (the lines of a file that
    is not found are then cut as plain moves that word X, Y and Z).  A run also puts right
    what the text had wrong: where the machine shows another type than the program has there,
    the poses behind the cut are mapped again from the boundary between two moves and
    exchanged, nothing is cut twice (StockPart._correct), and what the run showed is kept for
    the program's next load in the session.  A program too long to be walked while the GUI
    waits (SCAN_LINES, SCAN_VERTICES), or whose file cannot be read, is mapped under the one
    type the machine is on at its load.
    A machine without a rotary axis comes to none of this, nor does one whose X Y Z do not go
    by the kinematics type.

Units
  The preview counts in inches on every machine: LinuxCNC's gcode module hands it a metric
  program's lengths divided by 25.4, and the GUI brings the status's positions to inches before it
  draws them.  The engine and KMotionCNC's tool images count in inches too, so the Stock does.
  What comes in the machine's units - the ini file's STOCK_BOX, STOCK_RESOLUTION, STOCK_PIECE and
  STOCK_DEFAULT_DIAMETER, the tool table's diameters, the status's position and tool offset - is
  brought to inches with Settings.scale: 1 on an inch machine, 1/25.4 on a metric one.

When the Stock is cut
  - A program loaded: the whole program is cut at once, the finished part is shown.
  - A run (STOCK_FOLLOW = 1, the default): when the program starts the Stock goes back to uncut
    and is cut as far as the tool has come: every vertex of the lines before the executing line
    (stat.motion_line), and on that line the piece the tool is on.  At the end the whole program
    is cut; a run that is stopped leaves the cut, and the executed path, where the tool stopped.
    On a machine with rotary axes the tool is looked for in X Y Z and the rotary positions
    together, so a move that only turns is followed too; and a line number that the record has
    more than once (subroutine files, loops) is believed only when the tool stands on that line,
    and not at all while it is the number of a line the cut has already passed (the guard on
    line numbers, StockPart._progress).
    The status's line is not where the tool is: KMotion's planner is about a second ahead of
    the machine, LinuxCNC's own names the next line while the tool is still on the one before,
    and a row of feeds in one straight line under G64 P.. has the number of its last line from
    its start on.  So on a machine with rotary axes the tool is looked for first where the
    machine can have come since it was last found on the path - by the clock and the speed the
    status shows, or the straight step from one status to the next: on the status's line the
    piece it is nearest to, and then on any piece, where of two passes over one place the first
    along the path counts - a roughing's strokes end where its contour pass runs later, which
    must not be cut then.  A tool that is on no piece is followed by the line number, but not
    to a line the machine cannot have come to yet (the reach rule: StockPart._progress,
    _travelled, _ahead).
    Where the program changes the kinematics type the path has a pose at which the tool only
    stands, on the X Y Z the DRO jumps to: the cut goes through it with the next move, and the
    executed path has no line there.
  - Jogging and MDI do not cut.

What it says (StockPart.notify, the GUI's own messages; each once)
  No Stock for a program (no WORKPIECE comment, no STOCK_BOX), moves that cut nothing (no tool in
  the spindle, a tool with neither a diameter nor an image), tool changes in subroutines that the
  reading of the text does not follow (on a machine whose M6 or M61 is remapped), an M61 of the
  program's text that is not followed where the record does not show it (in a subroutine, behind
  a condition or in a loop; in a program that calls subroutines of other files; beside tool
  changes that are not the text's), an ini value that cannot be taken, and at the first
  program that turns a rotary axis how the rotary axes are shown where the ini file does not say,
  or which rotary letter ROTARY_TABLE and ROTARY_HEAD leave out; a kinematics module whose pins
  cannot be read, and a kinematics type the Cut Simulator does not know; the lines of a program
  that are not cut before it runs because its text does not tell their kinematics type, those
  that are not cut because the preview's X Y Z cannot be followed behind a change of type, and
  a change of type in a run that the text did not show; and a program that is
  cut as release 0.1.2 cut it, the Stock standing still, because its record has no axis positions
  (AXIS read it before the Cut Simulator was started) or could not be laid on the machine model.

The executed path (STOCK_DONE_PATH = 1, the default)
  The part of the program's path a run has executed is drawn over the program's lines: from the
  first move to the piece being executed, and along that piece as far as the tool, feeds in the
  live plot's feed colour (glcanon's backplotfeed) and rapids in its traverse colour, a little wider
  than the program's lines.  It is taken from the program's own path - the poses above, and the
  progress that feeds the engine - and never from samples of the position: the board executes the
  trajectory the PC planned, so one status read gives the right picture, and a stall of the status
  pauses the frontier where gmoccapy's live plot (the pencil toggle), drawn from the samples, draws
  a straight line across the segments it missed.  Cleared when a run starts; it stays after the run
  ends, until the next start or a program load, or until the GUI's clear-plot button (AXIS's broom,
  gmoccapy's) hides what is drawn so far.  DonePathPart draws it, after the program's lines, and only
  while they are shown (AXIS's View > Show program, the Paths toggle in gmoccapy).

Drawing
  The engine hands the surface over in blocks (meshes) of 20 byte vertices (position, kind,
  direction) and 16 bit indices; each lives in a VBO and EBO of its own, and is drawn with a
  shader that colours by kind (grey uncut, blue feed, red rapid) and shades by the surface
  direction, as KMotionCNC's Stock3d.cpp does.  The Stock is pushed back in depth by the width of
  the path lines so that the lines show on the cut surface (KMotionCNC pulls the lines nearer
  instead; the result is the same), and drawn with glPolygonOffset(0, 1), a slope factor of 0 -
  a slope factor made a Stock seen from afar look speckled.
  Where the work turns on a table and X Y Z are the slides, the Stock is drawn turned as the
  table stands (StockPart.stock_matrix, from one sample of the live pose a frame, the position
  logger's newest point), LinuxCNC's WORKPIECE outline with it (TurnedPart), under a tool drawn
  as the machine holds it (ImageToolPart); LinuxCNC's program lines, its live plot and the
  executed path stay in the frame of the DRO, where they are the path of the slides.
"""
import copy
import ctypes
import logging
import re
from contextlib import contextmanager
import math
import os
import time

import numpy as np
from OpenGL.GL import *  # noqa: F401,F403 - the renderer is PyOpenGL

import linuxcnc
import rs274.glcanon
from rs274 import glcanon_bake, glcanon_gl, glcanon_scene

import kmotion_simcut as sim
import kmotion_machine as km
try:
    import kmotion_kinscan as ks        # the walk of a program's text for its changes of the kinematics type
except ImportError:                     # an installation without it: a program is mapped under the type in force
    ks = None

log = logging.getLogger("kmotion_stock")
#: The part's own log, /tmp/kmotion-stock.log (KMOTION_STOCK_LOG names another file, an empty
#: value none): what it did with each program and run, and its errors, whatever the GUI does
#: with Python's logging.
_log_file = os.environ.get("KMOTION_STOCK_LOG", "/tmp/kmotion-stock.log")
if _log_file and not any(getattr(h, "_kmotion_stock", False) for h in log.handlers):
    try:
        _h = logging.FileHandler(_log_file)
        _h.setFormatter(logging.Formatter("%(asctime)s %(levelname)s %(message)s", "%H:%M:%S"))
        _h._kmotion_stock = True
        log.addHandler(_h)
        log.setLevel(logging.INFO)
    except OSError:
        pass

_debug_file = os.environ.get("KMOTION_STOCK_DEBUG")


def _debug(text):
    if _debug_file:
        with open(_debug_file, "a") as f:
            f.write(text + "\n")

#: Colours of the surface by what made it (Stock3d.cpp)
GREY = (0.62, 0.64, 0.67)
BLUE = (0.25, 0.56, 0.92)
RED = (0.92, 0.26, 0.22)
#: The light, fixed in view space (Stock3d.cpp)
LIGHT = (0.408, 0.408, 0.816)
#: The executed path: the live plot's colours (glcanon's backplotfeed and backplottraverse, these
#: when the GUI's colour table has no others) and its width in pixels, a little more than the
#: program's lines (1) so that it reads on top of them
DONE_FEED = (0.75, 0.25, 0.25)
DONE_RAPID = (0.30, 0.50, 0.50)
DONE_PATH_WIDTH = 2.0
#: How near the tool has to come to a piece of the path for that piece to count as cut, in
#: inches (KMotionCNC's TOOL_ON_PATH_TOL)
TOOL_ON_PATH_TOL_INCH = 0.01
LOOKAHEAD_POSES = 600                   # how far past the executing line the tool is looked for on the path (the
                                        # status's line trails the tool by about a second here; a piece is 0.05 inch)
#: ... and under the reach rule (StockPart._reach, a machine with rotary axes) only as far along
#: the path as the machine can have come since the tool was last found on it: the speed the
#: status shows (stat.current_vel) times the time, from one status to the next, or the straight
#: step between the two where that is more (StockPart._travelled) - REACH_FACTOR times over (a
#: status is a moment of the machine, the clock is the GUI's, and the path between two statuses
#: is longer than the straight step where it turns a corner); and REACH_ALLOWANCE_INCH besides,
#: so that a tool that stands is still found where one piece ends and the next begins.  Inches
#: of the space a run is followed in
REACH_FACTOR = 2.0
REACH_ALLOWANCE_INCH = 0.02
#: The reach rule on a machine without a rotary axis too.  False: such a machine follows as
#: release 0.1.2 does, to the bit.  (StockPart._reach is the one switch: the guard's, or this)
REACH_ON_EVERY_MACHINE = False
#: How near a face of the block a tool tip counts as standing on it (tip_in_block): this part of
#: an inch, and of the face's coordinate where that is more than an inch.  The tips are float32
#: and a face given in mm is no round number of inches: a tip on a face is rarely on it to the bit
ON_FACE = 1e-6
#: On a machine with rotary axes, pieces of the path this near to being equally near the tool (in
#: inches of the space a run is followed in) count as equally near, and the first of them is the
#: one the tool is on: a whole turn later an axis stands where it stood (StockPart._nearest)
FOLLOW_TIE = 1e-4

# The shaders.  No #version line: rs274.glcanon_gl.compile_shader prepends the one of the live
# API (GLSL 330 core, or GLSL ES 3.00 with precision statements).  A port of Stock3d.cpp's: the
# face normal comes from the derivatives of the eye space position, turned toward the viewer, and
# the direction the engine gives each point is blended in by its interpolated length (a centroid
# varying), so near a fixed point - an edge, a corner, a face of the Stock - the triangle shows
# its own face and edges stay sharp.  The eye space here is the modelview's alone: glnav folds the
# camera's distance into the projection, so a face is turned toward the viewer by its eye space Z
# and the Stock is pushed back in world space, along the view direction (see push_distance).
VERTEX_SHADER = """
layout(location = 0) in vec3 a_pos;
layout(location = 1) in float a_kind;
layout(location = 2) in vec4 a_dir;
uniform mat4 u_mvp;
uniform mat4 u_mv;
uniform mat3 u_normal;
uniform vec3 u_away;        // the view direction in world space, away from the viewer
uniform float u_push;       // how far back the Stock goes along it (world units)
out vec3 v_eye;
centroid out vec3 v_dir;
out float v_kind;
void main() {
    vec3 p = a_pos + u_away * u_push;
    v_eye = (u_mv * vec4(p, 1.0)).xyz;
    v_dir = u_normal * a_dir.xyz;
    v_kind = a_kind;
    gl_Position = u_mvp * vec4(p, 1.0);
}
"""

FRAGMENT_SHADER = """
in vec3 v_eye;
centroid in vec3 v_dir;
in float v_kind;
uniform vec3 u_light;
uniform vec3 u_grey;
uniform vec3 u_blue;
uniform vec3 u_red;
out vec4 frag;
void main() {
    vec3 face = cross(dFdx(v_eye), dFdy(v_eye));
    float fl = length(face);
    face = fl > 0.0 ? face / fl : vec3(0.0, 0.0, 1.0);
    if (face.z < 0.0) face = -face;                  // toward the viewer, which looks along -Z
    float dl = length(v_dir);
    vec3 n = normalize(mix(face, v_dir / max(dl, 1e-6), clamp(dl, 0.0, 1.0)));
    vec3 c = v_kind < 1.0 ? mix(u_grey, u_blue, clamp(v_kind, 0.0, 1.0))
                          : mix(u_blue, u_red, clamp(v_kind - 1.0, 0.0, 1.0));
    vec3 l = normalize(u_light);
    float diff = 0.3 + 0.7 * max(dot(n, l), 0.0);
    vec3 h = normalize(l + vec3(0.0, 0.0, 1.0));
    float spec = pow(max(dot(n, h), 0.0), 24.0) * 0.15;
    frag = vec4(c * diff + vec3(spec), 1.0);
}
"""

VERTEX_BYTES = 20


# ---------------------------------------------------------------------------- settings

#: The ini file's sections with the Stock's keys: [CUT_SIMULATOR] (the Dynomotion Cut Simulator
#: package, for any LinuxCNC machine) before [KMOTION] (a KMotionX configuration, which has its
#: other keys there too)
INI_SECTIONS = ("CUT_SIMULATOR", "KMOTION")
#: [TRAJ] LINEAR_UNITS, the words LinuxCNC takes, as inches - the preview's unit - per machine unit
LINEAR_UNITS = {"mm": 1 / 25.4, "metric": 1 / 25.4, "in": 1.0, "inch": 1.0, "imperial": 1.0}
#: an [RS274NGC] REMAP of M6 or M61 (Settings.m6_remapped; group 1: it is M61)
M6_REMAP = re.compile(r"\s*M0*6(1?)(?:\s|$)", re.IGNORECASE)
#: the programs AXIS opens by itself when it starts: nothing is said about them (StockPart._tell)
SPLASH_FILES = ("axis.ngc", "axis_mm.ngc")
#: a comment behind an ini value on its line ("STOCK_BOX = 0 0 -1 9 6 0   ; the block"): LinuxCNC's
#: ini reader gives it along with the value (Settings)
INI_COMMENT = re.compile(r"(?:^|\s)\s*[;#].*$")
#: STOCK_ANGLE, the largest turn of a rotary axis within one piece of a move: the degrees it takes
STOCK_ANGLE_RANGE = (0.25, 10.0)
#: What is said once a session, at the first program that turns a rotary axis, where the ini file
#: does not say what the machine's rotary axes do (MachineSource.hint).  KMotionCNC's rule: the
#: machine's rotary letters, twice.  One rotary axis, taken as a table: its letter, the direction
#: it turns about, the point its axis goes through, its letter
HINT_KMOTIONCNC = ("the rotary axes %s are shown as KMotionCNC shows them: X Y Z is the tool tip on the part, the tool leans and "
                   "the Stock stands still. If an axis turns a table, describe the machine in the ini file, for example "
                   "[CUT_SIMULATOR] ROTARY_TABLE = %s (the guide has the rest under \"Rotary axes\")")
HINT_ONE_TABLE = ("the rotary axis %s is shown as a table that turns the part about %s through %s, under an upright tool. "
                  "If the axis lies elsewhere, turns the other way or tilts the tool, describe it in the ini file "
                  "([CUT_SIMULATOR] ROTARY_%s = a direction and a point of the axis, ROTARY_TABLE, ROTARY_HEAD); "
                  "ROTARY_XYZ = TIP gives KMotionCNC's picture, in which the tool leans and the Stock stands still "
                  "(the guide has the rest under \"Rotary axes\")")
#: A description that does not name every rotary letter of the machine, said once a session at the
#: first program that turns such a letter (MachineSource.left_out): the letters, three times
HINT_LEFT_OUT = ("ROTARY_TABLE and ROTARY_HEAD in the ini file leave out %s, which is in [TRAJ] COORDINATES and turns in this "
                 "program: a turn of %s is not shown, neither in the cut nor in the drawing. Add %s to ROTARY_TABLE or ROTARY_HEAD")
#: A program on a machine with rotary axes that could only be cut as release 0.1.2 cut it, said
#: once for a program file (StockPart.load_program).  NO_AXES: its record has no axis positions,
#: so no tool direction either.  NOT_MAPPED: the model's path failed; the released path leans the
#: tool by the record's A B C, KMotionCNC's rule
NO_AXES = ("this program was read before the Cut Simulator was started, without its rotary positions: it is cut with the "
           "tool upright and the Stock standing still. Load it again")
NOT_MAPPED = ("this program could not be laid on the machine's rotary axes (the log has the error): it is cut as KMotionCNC "
              "shows it, the tool leaning and the Stock standing still")
#: LinuxCNC's kinematics modules whose machine is shown from the module's HAL pins when the ini
#: file describes nothing (MachineSource.choose): the three with rotary tables, the bridge mill's
#: head (5axiskins), max5's head and table (maxkins) and the two with a table and a nutating head
#: (xyzacb_trsrn, xyzbca_trsrn).  A module that kmotion_machine.from_module() can make becomes one
#: of them by its name here
PIN_MODULES = ("xyzac-trt-kins", "xyzbc-trt-kins", "xyzab_tdr_kins", "5axiskins", "maxkins", "xyzacb_trsrn", "xyzbca_trsrn")
#: how many reads in a row must find a module's pins as they were before a loaded program is
#: mapped again with them: they are read once a second and at every load (MachineSource.settled),
#: so a pin the user drags, or one a panel sets at the start, gives one new cut and not a row
STILL_READS = 2
#: What is said of the machine itself, each once a session (MachineSource.says).  PINS_UNREAD: the
#: module and why.  TYPE_UNKNOWN: the kinematics type and the module, once for each such type.
#: SLIDES_UNSHOWN: ROTARY_XYZ = SLIDES on a machine with nothing to show the slides of
PINS_UNREAD = ("the pins of %s cannot be read (%s): its axes are taken through the machine's origin, and a cut made in slide "
               "coordinates is drawn in the wrong place. The axes can be given in the ini file (ROTARY_TABLE, ROTARY_A ...)")
TYPE_UNKNOWN = ("kinematics type %d of %s is not one the Cut Simulator knows (a user's own or tool kinematics): what the machine "
                "does under it is not cut")
SLIDES_UNSHOWN = ("ROTARY_XYZ in the ini file is SLIDES: the machine's slides can be shown where the ini file says which rotary "
                  "axes turn the part and which the tool (ROTARY_TABLE, ROTARY_HEAD). The rotary axes are shown as with AUTO")
#: A program on a machine whose kinematics can change their type: its text is walked for the
#: changes (kmotion_kinscan) unless that is more than a GUI should wait for - a program file of
#: more than SCAN_LINES lines, a walk of more (a subroutine's lines count each time it is called),
#: a record of more than SCAN_VERTICES vertices.  The walk and its laying take about 55
#: microseconds a line and 5 a vertex; the renderer writes ten vertices or more for a move that
#: turns, so 40000 lines of five axis moves reach the second limit (3.6 s to load against 1.7).
#: A program beyond them is mapped under the type in force at its load, like one whose file
#: cannot be read, and its runs correct the picture.  If one pass over its text shows that nothing
#: in it changes the type (kmotion_kinscan.one_type), that is all there is to know of it;
#: otherwise TEXT_NOT_READ is said, once a program.
SCAN_LINES = 50000
SCAN_VERTICES = 400000
#: What is said of a program on such a machine, each once a program.  TYPE_NOT_TOLD: the lines
#: whose type the text does not tell, and why.  XYZ_NOT_FOLLOWED: the lines behind a change of
#: type where the preview's X Y Z are not the machine's, where that change is, and what the
#: program does with them.  TYPE_BY_RUN: a run showed a change the text does not have; the line of
#: the first move behind it
TYPE_NOT_TOLD = ("lines %s are not cut yet: the program changes the kinematics type where its text does not show it (%s). "
                 "They are cut when the program runs")
XYZ_NOT_FOLLOWED = ("lines %s are not cut: after the change of kinematics %s the preview's X Y Z are not the machine's, and "
                    "the program goes on from them (%s)")
TYPE_BY_RUN = ("the machine changed its kinematics type at line %d where the program's text did not show it: the cut from "
               "there on follows the machine")
#: A program whose text was not read for its changes of the type and may have some: why, and the type in force
TEXT_NOT_READ = ("this program's text was not read for changes of the kinematics type (%s): all of it is cut under the type "
                 "the machine is on now, %d. Where the program changes the type, the cut is right only when it runs")


def inches_per_unit(stat, default=1.0):
    """How many inches one machine unit is, from the status (its linear_units is machine units per
    mm; the preview's own to_internal_linear_unit divides by the same): 1 on an inch machine,
    1/25.4 on a metric one.  default for a status that does not say."""
    try:
        lu = float(getattr(stat, "linear_units", 0) or 0)
    except (TypeError, ValueError):
        lu = 0.0
    return 1.0 / (25.4 * lu) if lu > 0 else default


class Settings:
    """The keys of the ini file that concern the Stock, in [CUT_SIMULATOR] or [KMOTION] (README.md).
    The lengths among them are given in the machine's units: given_box, given_resolution,
    given_default_diameter and given_piece keep them so, and box, resolution, default_diameter and
    piece are the same in inches, as the preview and the engine count (set_scale).  A comment
    behind a value on its line is not the value's (INI_COMMENT); a value that cannot be taken is
    left at its default and said in problems (the StockPart gives them to the GUI's messages).

    What the machine's rotary axes do (README.md, "Rotary axes"; MachineSource makes the model):
      ROTARY_TABLE   the letters of the rotary axes that turn the work, from the machine to the work
      ROTARY_HEAD    those that turn the spindle, from the ram to the spindle
      ROTARY_A, _B, _C   an axis: its direction (X, Y, Z, -X, -Y, -Z or three numbers) and then, if
                     wanted, a point of its line (three numbers in machine units, or ORIGIN)
      ROTARY_XYZ     what X Y Z are: TIP (the tool tip on the work), SLIDES (the machine's slides),
                     or AUTO: by the kinematics type where the module has types, else the slides
                     on a machine with tables or heads, the tip under KMotionCNC's rule
      STOCK_ANGLE    the largest turn within one piece of a move, degrees (0.25 to 10, default 2)
    description is ROTARY_TABLE, ROTARY_HEAD and their axes' lines as kmotion_machine.described()
    takes them, lengths in machine units as written (MachineSource scales the model), or None when
    the ini file describes nothing or what it has cannot be taken.
    ini_file: the ini file's own path, for the walk of a program's text, which reads the
    subroutine folders and the remapped codes from it (kmotion_kinscan.read_ini): the one given,
    else the one LinuxCNC's launcher names in INI_FILE_NAME, else None."""

    def __init__(self, ini, ini_dir, ini_file=None):
        self.ini_dir = ini_dir
        ini_file = ini_file or os.environ.get("INI_FILE_NAME")
        self.ini_file = os.path.join(ini_dir, ini_file) if ini_file else None
        self.problems = []

        def get(key, default=None):
            for section in INI_SECTIONS:
                v = ini.find(section, key)
                if v is not None:
                    v = INI_COMMENT.sub("", v).strip()
                if v not in (None, ""):
                    return v
            return default

        def path(key, default=None):
            v = get(key, default)
            if not v:
                return None
            return os.path.normpath(os.path.join(ini_dir, os.path.expanduser(v)))

        def number(key, default):
            v = get(key)
            if v is None:
                return default
            try:
                return float(v)
            except ValueError:
                self.problems.append("%s in the ini file is not a number: %r" % (key, v))
                return default

        self.enabled = get("STOCK", "1").strip() not in ("0", "no", "off")
        self.given_resolution = number("STOCK_RESOLUTION", 0.0)
        box = get("STOCK_BOX")
        self.given_box = None
        if box:
            try:
                vals = [float(v) for v in box.replace(",", " ").split()]
            except ValueError:
                vals = []
            if len(vals) == 6:
                self.given_box = (tuple(vals[:3]), tuple(vals[3:]))
            else:
                self.problems.append("STOCK_BOX in the ini file needs six numbers (xmin ymin zmin xmax ymax zmax), "
                                     "not %r" % box)
        self.stock_file = path("STOCK_FILE")
        self.follow = get("STOCK_FOLLOW", "1").strip() not in ("0", "no", "off")
        self.tool_images = path("TOOL_IMAGES")
        tt = ini.find("EMCIO", "TOOL_TABLE")
        self.tool_table = os.path.normpath(os.path.join(ini_dir, os.path.expanduser(tt))) if tt else None
        # the tool images that come with it (KMotionCNC's): beside this file in an installed
        # package, else KMotionX's. New images go to TOOL_IMAGE_DIR; without one, in with the ones
        # that came when that folder can be written (a KMotionX checkout), else into ToolImages
        # beside the ini file (an installed package's folder is root's). A name is looked for in
        # the folder for new images first, then among the ones that came (ToolImages.path)
        here = os.path.dirname(os.path.abspath(__file__))
        packaged = os.path.join(here, "ToolImages")
        self.tool_image_library = packaged if os.path.isdir(packaged) else os.path.normpath(
            os.path.join(here, "..", "..", "..", "KMotion", "Data", "ToolImages"))
        self.tool_image_dir = path("TOOL_IMAGE_DIR") or (
            self.tool_image_library if os.access(self.tool_image_library, os.W_OK)
            else os.path.join(ini_dir, "ToolImages"))
        self.line_width = number("STOCK_LINE_WIDTH", 1.5)
        self.given_default_diameter = number("STOCK_DEFAULT_DIAMETER", 0.0)
        self.tool_shape = get("STOCK_TOOL_SHAPE", "1").strip() not in ("0", "no", "off")
        self.done_path = get("STOCK_DONE_PATH", "1").strip() not in ("0", "no", "off")
        self.given_piece = number("STOCK_PIECE", None)       # None: 0.05 inch
        coords = (ini.find("TRAJ", "COORDINATES") or "XYZ").upper()
        self.rotary = any(a in coords for a in "ABC")

        def plain(section, key):
            return INI_COMMENT.sub("", ini.find(section, key) or "").strip()
        # a lathe or a foam cutter ([DISPLAY] LATHE, BACK_TOOL_LATHE, FOAM, as LinuxCNC's GUIs read
        # them): its rotary axes keep the picture of release 0.1.2 unless the ini file describes them
        self.lathe_or_foam = any(plain("DISPLAY", key).lower() not in ("", "0", "no", "false", "off")
                                 for key in ("LATHE", "BACK_TOOL_LATHE", "FOAM"))
        self._rotary_keys(ini, get, number, coords)
        # a GEOMETRY that moves what LinuxCNC draws: a "!" turns the drawn path with its rotary
        # letters, a "-" before X, Y or Z mirrors, a missing letter is not drawn.  Rotary letters
        # alone move nothing.  A lathe and a foam cutter have such a string by their nature and
        # are told nothing, as before
        geometry = plain("DISPLAY", "GEOMETRY")
        if geometry and ("!" in geometry or re.search(r"-\s*[XYZ]", geometry.upper())
                         or any(a not in geometry.upper() for a in "XYZ")):
            said = ("[DISPLAY] GEOMETRY = %s turns or mirrors what LinuxCNC draws: the Stock is cut and drawn in plain X Y Z "
                    "and does not lie on LinuxCNC's lines" % geometry)
            if self.lathe_or_foam:
                log.warning("%s", said)
            else:
                self.problems.append(said)
        # an M6 or M61 the ini file remaps to a program of the machine's own: the preview is then told
        # of a tool change only if that remap tells it (gmoccapy's does not), and the Stock reads the
        # program's text for them (text_tool_changes)
        findall = getattr(ini, "findall", None)
        try:
            remaps = list(findall("RS274NGC", "REMAP") or ()) if callable(findall) else [ini.find("RS274NGC", "REMAP")]
        except Exception:
            remaps = []
        found = [M6_REMAP.match(r) for r in remaps if r]
        self.m6_remapped = any(found)
        #: ... and which of the two, in words for the log and the messages: "M6", "M61", "M6 and M61" ("": neither),
        #: and the same with its verb: "M6 is", "M61 is", "M6 and M61 are"
        self.remapped_codes = " and ".join(code for code, m61 in (("M6", ""), ("M61", "1")) if any(m and m.group(1) == m61 for m in found))
        self.remapped_said = "%s %s" % (self.remapped_codes, "are" if " and " in self.remapped_codes else "is")
        units = (ini.find("TRAJ", "LINEAR_UNITS") or "").strip().lower()
        self.set_scale(LINEAR_UNITS.get(units, 1.0))             # until a status says (StockPart._units)

    def _rotary_keys(self, ini, get, number, coords):
        """The keys that say what the rotary axes do, and what the ini file tells of the machine
        without them (the class's docstring).  A ROTARY_ value that cannot be taken is said, and
        the description is then not used."""
        def plain(section, key):
            return INI_COMMENT.sub("", ini.find(section, key) or "").strip()
        self.rotary_letters = "".join(a for a in "ABC" if a in coords)     # the rotary axes the machine has
        self.stroke_letters = "".join(a for a in "UVW" if a in coords)     # ... and its U V W (a stroke where the model has one)
        kins = plain("KINS", "KINEMATICS").split()
        self.kins_module = kins[0] if kins else ""                         # LinuxCNC's kinematics module
        self.kins_sparm = next((w.split("=", 1)[1] for w in kins[1:] if w.lower().startswith("sparm=")), "")
        self.kmotion = bool(plain("KMOTION", "MODE"))                      # a KMotion machine
        self.kmotion_kinematics = plain("KMOTION", "KINEMATICS")           # ... whose kinematics run on the KMotion side
        low, high = STOCK_ANGLE_RANGE
        self.angle = number("STOCK_ANGLE", km.STOCK_ANGLE)
        if not low <= self.angle <= high:
            taken = min(max(self.angle, low), high) if self.angle == self.angle else km.STOCK_ANGLE
            self.problems.append("STOCK_ANGLE in the ini file is %g: it takes %g to %g degrees, and %g is used"
                                 % (self.angle, low, high, taken))
            self.angle = taken
        self.rotary_xyz = get("ROTARY_XYZ", "AUTO").upper()
        if self.rotary_xyz not in ("AUTO", "TIP", "SLIDES"):
            self.problems.append("ROTARY_XYZ in the ini file is %r: it takes AUTO, TIP or SLIDES" % get("ROTARY_XYZ"))
            self.rotary_xyz = "AUTO"
        usable = True
        self.rotary_axis = dict.fromkeys("ABC", "")                        # ROTARY_<letter> as written, of the axes the machine has
        for letter in self.rotary_letters:
            value = get("ROTARY_%s" % letter, "")
            try:
                km.parse_axis(letter, value)
                self.rotary_axis[letter] = value
            except ValueError:
                usable = False
                self.problems.append("ROTARY_%s in the ini file is %r: it takes a direction (X, Y, Z, -X, -Y, -Z or three numbers) "
                                     "and then, if wanted, a point of the axis (three numbers or the word ORIGIN). "
                                     "The description is not used" % (letter, value))
        named, seen = {}, set()
        for key, way in (("ROTARY_TABLE", "from the machine to the work"), ("ROTARY_HEAD", "from the ram to the spindle")):
            value = get(key, "")
            letters = [a for a in value.upper() if a not in " ,\t"]
            if any(a not in self.rotary_letters or a in seen or letters.count(a) > 1 for a in letters):
                usable = False
                self.problems.append("%s in the ini file names %r: it takes the letters A, B and C that are in [TRAJ] COORDINATES (%s), "
                                     "each once, %s. The description is not used"
                                     % (key, value, " ".join(self.rotary_letters) or "none", way))
            seen.update(letters)
            named[key] = " ".join(letters)
        self.description = None
        if usable and (named["ROTARY_TABLE"] or named["ROTARY_HEAD"]):
            self.description = dict(named, **{"ROTARY_%s" % a: self.rotary_axis[a] for a in seen})

    def set_scale(self, scale):
        """The machine's unit in inches (1, or 1/25.4 on a metric machine): the ini file's lengths as
        the preview and the engine count them."""
        self.scale = float(scale)
        self.metric = abs(self.scale * 25.4 - 1.0) < 1e-6
        self.resolution = self.given_resolution * self.scale
        self.box = self.given_box and tuple(tuple(v * self.scale for v in corner) for corner in self.given_box)
        self.default_diameter = self.given_default_diameter * self.scale
        self.piece = 0.05 if self.given_piece is None else self.given_piece * self.scale


def work_origin(stat):
    """Where the program's origin is on the machine, X Y Z in machine units and less the tool
    offset: the g5x offset, then the g92 offset turned with the program (rotation_xy).  Zero for a
    status that does not say."""
    g5x = [float(v) for v in (getattr(stat, "g5x_offset", None) or (0.0,) * 9)[:3]]
    g92 = [float(v) for v in (getattr(stat, "g92_offset", None) or (0.0,) * 9)[:3]]
    a = math.radians(float(getattr(stat, "rotation_xy", 0.0) or 0.0))
    return (g5x[0] + math.cos(a) * g92[0] - math.sin(a) * g92[1], g5x[1] + math.sin(a) * g92[0] + math.cos(a) * g92[1],
            g5x[2] + g92[2])


_hal = None                                                # LinuxCNC's hal module, once a pin was asked for; a text: why it cannot be used


def hal_pin(name):
    """A HAL pin's value now (a parameter's or a signal's too), as LinuxCNC's hal.get_value(name)
    gives it.  That needs no HAL component of the caller's own and takes a few microseconds.  The
    hal module is imported at the first call, and only on a machine whose pins are asked for.
    RuntimeError for a pin that is not there; ImportError where the module cannot be used."""
    global _hal
    if _hal is None:
        try:
            import hal
            hal.get_value                                      # a hal module without it is none
            _hal = hal
        except Exception as e:                                 # asked once: it will not be there the next time either
            _hal = "LinuxCNC's hal module cannot be used: %s" % e
    if isinstance(_hal, str):
        raise ImportError(_hal)
    return _hal.get_value(name)


def _pins_of(values):
    """A dictionary {pin name: value} read as HAL is (a test's stand-in for hal_pin): a name it
    does not have is a pin that is not there."""
    def read(name):
        if name not in values:
            raise RuntimeError("%s: not found" % name)
        return values[name]
    return read


class MachineSource:
    """Which machine the Stock shows.
    machine: the model, a kmotion_machine.Machine with its lengths in inches;
    kind: where the model is from: "described" (ROTARY_TABLE or ROTARY_HEAD in the ini file),
    "module" (one of LinuxCNC's kinematics modules of PIN_MODULES, its axes from its HAL pins),
    "one table" (a machine with one rotary axis and nothing said about it) or "KMotionCNC"
    (KMotionCNC's rule, the Stock of release 0.1.2);
    mode: what the X Y Z of the program and of the DRO are on it NOW: kmotion_machine.TIP (the
    tool tip on the work), SLIDES (the machine's slides) or UNKNOWN (the machine is on a
    kinematics type the model has no meaning for: what it does there is not cut);
    type: the kinematics type the machine was last found on (live); type_read: the status or
    HAL told it then (False: neither does, and it is taken as 0);
    types: {kinematics type: TIP / SLIDES / UNKNOWN} where what X Y Z are goes by the kinematics
    type; {} where it does not (then mode is xyz, and stays);
    origin: the work origin in force when the program was loaded, in machine units: a table axis
    whose ROTARY_<letter> gives no point goes through it.
    choose() is the one place where the kind is decided.  refresh() makes the model, a module's
    from its pins as they are at that moment (settled(): they have stood still since they last
    changed); live() reads the kinematics type in force; switches() says whether a program can
    change what X Y Z are as it runs; says() has what the user should be told of the machine.
    read_pin: how a HAL pin is read, name -> value, an exception for a pin that cannot be read:
    None for LinuxCNC's own (hal_pin), or a dictionary {name: value} (the tests hand in one);
    reads counts the pins asked for."""

    def __init__(self, settings, read_pin=None):
        self.settings = settings
        self.read_pin = hal_pin if read_pin is None else _pins_of(read_pin) if isinstance(read_pin, dict) else read_pin
        self.reads = 0
        self.origin = (0.0, 0.0, 0.0)
        self._made = None
        self.kind, self.machine, self.mode = "KMotionCNC", km.kmotioncnc(), km.TIP
        self.xyz, self.types, self.type, self.type_read = km.TIP, {}, 0, False
        self.unread = None                                     # why the module's pins could not be read, the last time (None: they were)
        self.unknown = []                                      # the kinematics types met that the model has no meaning for
        self._pins = None                                      # the module's pins as last read ...
        self._still = 0                                        # ... and how many reads in a row have found them so
        self._flags = None                                     # the status's kins_type_flags (LinuxCNC master), as last seen
        self._crossed = False                                  # the flags were held against the module's own table (logged once)
        try:
            self.refresh()
        except Exception:                                      # the Stock is installed all the same
            log.exception("the machine model (KMotionCNC's rule is used)")

    def choose(self):
        """(kind, description, what X Y Z are where the kinematics type does not say): what the
        machine is taken to be.

        A description in the ini file wins, over a kinematics module's pins too: its tables and
        heads, X Y Z the slides unless ROTARY_XYZ = TIP says they are the tip or the kinematics
        type says (_types).
        Nothing described, on a lathe or a foam cutter ([DISPLAY] LATHE, BACK_TOOL_LATHE, FOAM) and
        on a machine whose kinematics run on the KMotion side ([KMOTION] KINEMATICS): KMotionCNC's
        rule, the picture of release 0.1.2.
        Else one of LinuxCNC's kinematics modules of PIN_MODULES: the machine of that module, its
        axes where the module's HAL pins put them, X Y Z by the kinematics type in force unless
        ROTARY_XYZ = TIP or SLIDES says what they are whatever the type.
        Else a machine with exactly one rotary letter on trivkins, ROTARY_XYZ not TIP: that axis is
        a rotary table, exactly as ROTARY_TABLE = <letter> would describe it (its ROTARY_<letter>
        line, if there is one, counts), X Y Z the slides.  Such a machine is nearly always a table
        under an upright spindle.
        Everything else - two or more rotary letters, another kinematics module, ROTARY_XYZ = TIP -
        is shown by KMotionCNC's rule: X Y Z the tool tip on the work, the tool turned about X by
        A, then about Y by B, then about Z by C.  ROTARY_XYZ = SLIDES cannot be shown there (the
        slides of which machine?): it is said (says) and the machine is shown as with AUTO."""
        s = self.settings
        said = {"TIP": km.TIP, "SLIDES": km.SLIDES}.get(s.rotary_xyz)
        if s.description:
            return "described", s.description, said or km.SLIDES
        if not (s.lathe_or_foam or s.kmotion_kinematics):
            if s.kins_module in PIN_MODULES and s.rotary_letters:
                return "module", None, said or km.switch_types(s.kins_module, s.kins_sparm).get(0, km.TIP)
            if len(s.rotary_letters) == 1 and s.kins_module == "trivkins" and said != km.TIP:
                letter = s.rotary_letters
                return "one table", {"ROTARY_TABLE": letter, "ROTARY_%s" % letter: s.rotary_axis[letter]}, km.SLIDES
        return "KMotionCNC", None, km.TIP

    def refresh(self, stat=None, origin=None):
        """The model as it is to be now; True when it is another than before (a program is then to
        be mapped again, once settled() says the pins stand).  A kinematics module's pins are read
        here, at every call: they are not final when the GUI's user command file runs (a panel
        sets them once its own loop runs), and the user can move them at any time.
        origin: the work origin that was in force when the program now mapped was loaded
        (work_origin), from now on the point of every table axis the ini file gives no point for;
        None: as it was.  It is the origin of a load and of no other moment: a program's record
        and its axes belong to one load, and an origin that moves afterwards (the program selects
        another work offset as it runs) moves neither the record nor the block."""
        if origin is not None:
            self.origin = tuple(float(v) for v in origin)
        s = self.settings
        kind, description, xyz = self.choose()
        if kind == "module":
            pins, self.unread = self._module_pins()
            self._still = self._still + 1 if pins == self._pins else 0
            self._pins = pins
            machine = km.from_module(s.kins_module, pins, sparm=s.kins_sparm).scaled(s.scale)
        elif description is None:
            machine = km.kmotioncnc()
        else:
            machine = km.described(description, name="the machine of the ini file" if kind == "described" else
                                   "one rotary axis, %s: a table" % s.rotary_letters, origin=self.origin).scaled(s.scale)
        types = self._types(kind, machine, stat)
        made = (kind, xyz, [(a.letter, tuple(a.direction), tuple(a.point), a.sense) for a in machine.table],
                [(a.letter, tuple(a.direction), tuple(a.point), a.sense) for a in machine.head], sorted(types.items()))
        if made == self._made:
            return False
        changed = self._made is not None
        self.kind, self.machine, self.xyz, self.types, self._made = kind, machine, xyz, types, made
        self.live(stat)
        if s.rotary:
            where = {"module": "LinuxCNC's %s, %s" % (s.kins_module, "its HAL pins not read: every axis through the machine's origin"
                                                      if self.unread else "from its HAL pins %s" % self._pins),
                     "described": "described in the ini file%s" % (", which stands in place of the pins of %s" % s.kins_module
                                                                  if s.kins_module in PIN_MODULES else "")}.get(kind, kind)
            log.info("the machine's rotary axes (%s; lengths in inches; X Y Z are %s): %s", where,
                     "by the kinematics type, %s" % types if types else
                     "the tool tip on the work" if xyz == km.TIP else "the machine's slides", machine.describe())
        return changed

    def _module_pins(self):
        """The pins the module's machine is made from as they are now, {name without the module's
        prefix: value}, and why they could not be read (None: they were).  When one of them
        cannot be read none is taken: the module's own defaults stand in, every axis through the
        machine's origin, as says() tells."""
        prefix, names = km.MODULE_PINS[self.settings.kins_module]
        pins = {}
        for name in names:
            full = "%s.%s" % (prefix, name)
            self.reads += 1
            try:
                pins[name] = float(self.read_pin(full))
            except Exception as e:
                return {}, str(e) if isinstance(e, ImportError) or full in str(e) else "%s: %s" % (full, e)
        return pins, None

    def settled(self):
        """Whether a module's pins have stood still long enough for a program to be mapped again
        with them: read with the same values STILL_READS times in a row since they last changed.
        True where the model has no pins."""
        return self.kind != "module" or self._still >= STILL_READS

    def _flag_types(self):
        """{kinematics type: TIP / SLIDES / UNKNOWN} as the module itself declares its types in
        LinuxCNC master's status (stat.kins_type_flags, one entry a type: 1 the identity, 2 the
        primary kinematics, 4 the machine's frame, -1 no such type): the identity is the slides,
        the primary kinematics the tool tip, a type that is neither is not known.  {} for a status
        without the field, and for a module that declares neither of any type (trivkins)."""
        declared = {n: f for n, f in enumerate(self._flags or ()) if f >= 0}
        if not any(f & 3 for f in declared.values()):
            return {}
        return {n: km.SLIDES if f & 1 else km.TIP if f & 2 else km.UNKNOWN for n, f in declared.items()}

    def _types(self, kind, machine, stat):
        """types for the machine as it is taken now.  {} where ROTARY_XYZ says what X Y Z are, and
        for KMotionCNC's rule and the one table.  A module of PIN_MODULES: the model's own table,
        by the module's name and its sparm.  A described machine: on a module the model knows by
        name that module's table, on any other what the module declares (_flag_types; {} where it
        declares nothing: X Y Z are then the slides, as described)."""
        s = self.settings
        flags = getattr(stat, "kins_type_flags", None)
        if flags is not None:
            try:
                self._flags = tuple(int(f) for f in flags)
            except (TypeError, ValueError):
                pass
        if s.rotary_xyz != "AUTO" or kind not in ("module", "described"):
            return {}
        declared = self._flag_types()
        if kind == "described" and s.kins_module not in km.MODULES:
            return declared
        named = dict(machine.types) if kind == "module" else km.switch_types(s.kins_module, s.kins_sparm)
        if declared and not self._crossed:                     # the name decides; what the module declares is only held against it
            self._crossed = True
            if any(declared.get(n, mode) != mode for n, mode in named.items()):
                log.warning("the kinematics types of %s: %s by its name, %s by what the module declares to LinuxCNC; the name is taken",
                            s.kins_module, named, declared)
        return named

    def switches(self):
        """Whether what X Y Z are depends on the kinematics type the machine is on, so that a
        program can change it as it runs (G12.1, G13.1, a remapped M code) and an MDI command
        while it waits: the types have more than one meaning."""
        return len(set(self.types.values())) > 1

    def _pin(self, name):
        """A HAL pin's value now, or None where it cannot be read."""
        self.reads += 1
        try:
            return self.read_pin(name)
        except Exception:
            return None

    def _type_pins(self):
        """The kinematics type by HAL, for a status that does not have it: the first N whose pin
        kinstype.is-N is true (a switchable module has one such pin for each of its types, so the
        first that is not there ends the search), else motion.kins-type, else None."""
        for number in range(9):
            value = self._pin("kinstype.is-%d" % number)
            if value is None:
                break
            if value:
                return number
        return self._pin("motion.kins-type")

    def live(self, stat=None):
        """(the kinematics type in force, what X Y Z are under it), for a frame, a call of the
        timer or the load of a program; kept as type and mode.
        The type: the status's kins_type where it has one (LinuxCNC master); else, where X Y Z go
        by it, HAL's (_type_pins); else 0.  What X Y Z are: by types, a type that is not in it
        UNKNOWN (and kept in unknown, to be said once); xyz where they do not go by the type."""
        number = getattr(stat, "kins_type", None)
        if number is None and self.types:
            number = self._type_pins()
        self.type_read = number is not None
        try:
            number = int(round(float(number or 0)))
        except (TypeError, ValueError):
            number = 0
        mode = self.types.get(number, km.UNKNOWN) if self.types else self.xyz
        if mode == km.UNKNOWN and number not in self.unknown:
            self.unknown.append(number)
        if self.types and (number, mode) != (self.type, self.mode):
            log.info("kinematics type %d: X Y Z are %s", number, {km.TIP: "the tool tip on the work", km.SLIDES: "the machine's slides"}
                     .get(mode, "not known to the Cut Simulator"))
        self.type, self.mode = number, mode
        return number, mode

    def says(self):
        """What the user should be told of the machine as it is now, [(key, text)], each to be
        said once (StockPart._say_machine): a module's pins cannot be read; the machine is, or
        was, on a kinematics type the model has no meaning for; ROTARY_XYZ = SLIDES with no
        machine to show the slides of."""
        s, out = self.settings, []
        if self.kind == "KMotionCNC" and s.rotary_xyz == "SLIDES" and s.rotary_letters:
            out.append(("slides", SLIDES_UNSHOWN))
        if self.kind == "module" and self.unread:
            out.append(("pins", PINS_UNREAD % (s.kins_module, self.unread)))
        out += [(("type", number), TYPE_UNKNOWN % (number, s.kins_module)) for number in self.unknown]
        return out

    def left_out(self):
        """The machine's rotary letters that the ini file's description does not name ("" for none,
        and where nothing is described): the model has no axis for them, so what they turn is
        neither cut nor drawn."""
        s = self.settings
        if self.kind != "described" or not s.description:
            return ""
        named = s.description.get("ROTARY_TABLE", "") + s.description.get("ROTARY_HEAD", "")
        return "".join(a for a in s.rotary_letters if a not in named)

    def hint(self):
        """What to say at the first program that turns a rotary axis, or None: on a machine shown
        by KMotionCNC's rule because nothing says otherwise (not on a KMotion machine, whose
        kinematics that rule is right for, and not on a lathe or a foam cutter, which are told
        nothing about rotary axes), and on the machine whose one rotary axis is taken as a table
        (HINT_KMOTIONCNC, HINT_ONE_TABLE)."""
        s = self.settings
        if self.kind == "one table":
            letter = s.rotary_letters
            words = s.rotary_axis[letter].replace(",", " ").split()
            named = bool(words) and words[0].upper().lstrip("+-") in ("X", "Y", "Z")
            about = (words[0].upper() if named else " ".join(words[:3])) if words else {"A": "X", "B": "Y", "C": "Z"}[letter]
            point = words[1:] if named else words[3:]
            through = "the point %s" % " ".join(point) if len(point) == 3 else "the origin of the work offset"
            return HINT_ONE_TABLE % (letter, about, through, letter)
        if self.kind == "KMotionCNC" and s.rotary_letters and s.rotary_xyz != "TIP" and not s.kmotion and not s.lathe_or_foam:
            return HINT_KMOTIONCNC % (" ".join(s.rotary_letters), " ".join(s.rotary_letters))
        return None


IMAGE_TAG = re.compile(r"\[([^\[\]]*\.wrl)\]", re.IGNORECASE)


def image_in_comment(comment):
    """The tool image named in a tool table comment, as "... [EndMill-z 1in .125.wrl]" names one; "" if none."""
    found = IMAGE_TAG.findall(comment or "")
    return found[-1].strip() if found else ""


def comment_with_image(comment, name):
    """The comment with [name] as its tool image (in place of one it had); name "" takes it out."""
    base = IMAGE_TAG.sub("", comment or "").rstrip()
    if not name:
        return base
    return (base + " " if base else "") + "[%s]" % name


def tool_number(line):
    """The T word of a tool table line (its part before the comment), or None."""
    for word in line.split():
        if word[:1] in "Tt":
            try:
                return int(word[1:])
            except ValueError:
                return None
    return None


def table_file_with_image(file, tool, name):
    """Give tool number tool the image name in a LinuxCNC tool table file ("" takes it away): its
    line's comment gets [name], the other lines stay as they are.  True when the tool was there."""
    tool = int(tool)
    out, found = [], False
    with open(file, encoding="utf-8", errors="surrogateescape") as f:
        for raw in f:
            text = raw.rstrip("\r\n")
            eol = raw[len(text):]
            line, sep, comment = text.partition(";")
            if tool_number(line) == tool:
                found = True
                new = comment_with_image(comment, name)
                raw = (line + ";" + new if sep else line.rstrip() + (" ;" + new if new else "")) + eol
            out.append(raw)
    if found:
        with open(file, "w", encoding="utf-8", errors="surrogateescape") as f:
            f.writelines(out)
    return found


def read_tool_table_images(file):
    """{tool number: image name} from the comments of a LinuxCNC tool table file."""
    out = {}
    if not file:
        return out
    try:
        with open(file, encoding="utf-8", errors="replace") as f:
            for raw in f:
                line, _, comment = raw.partition(";")
                name = image_in_comment(comment)
                if not name:
                    continue
                for word in line.split():
                    if word[:1] in "Tt":
                        try:
                            out[int(word[1:])] = name
                        except ValueError:
                            pass
                        break
    except OSError as e:
        log.error("tool table: %s", e)
    return out


def read_tool_table_diameters(file):
    """{tool number: diameter} from the D words of a LinuxCNC tool table file, in the machine's units."""
    out = {}
    if not file:
        return out
    try:
        with open(file, encoding="utf-8", errors="replace") as f:
            for raw in f:
                line = raw.partition(";")[0]
                number = tool_number(line)
                if number is None:
                    continue
                for word in line.split():
                    if word[:1] in "Dd":
                        try:
                            out[number] = float(word[1:])
                        except ValueError:
                            pass
                        break
    except OSError as e:
        log.error("tool table: %s", e)
    return out


class ToolImages:
    """Which tool image (KMotionCNC VRML) each tool number has, from two places: the tool table's
    comments ("[name.wrl]" in a tool's comment, which gmoccapy's tool table page edits: the Tool
    image and Create tool buttons of gmoccapy_stock.py put it there), and the ini file's TOOL_IMAGES,
    one tool a line: the tool number (T1 or 1) and then the file name, which may have blanks.  A name
    without a folder is looked for in image_dir (TOOL_IMAGE_DIR, where new images go) and then in
    library_dir (the images that came with the Stock), when that is another folder.  # starts a
    comment.  The table's comment wins.  changed() says whether either file has changed since reload().
    The table's diameters are read along with the images (diameters()): the file is what the user last
    saved, while LinuxCNC's status keeps the table as last loaded (AXIS: File > Reload Tool Table; its
    tool editor saves the file and no more), so the Stock cuts with the file's."""

    def __init__(self, file, image_dir, tool_table=None, library_dir=None):
        self.file = file
        self.tool_table = tool_table
        self.image_dir = image_dir
        self.library_dir = library_dir if library_dir and os.path.normpath(library_dir) != os.path.normpath(image_dir) else None
        self.by_number = {}
        self.from_table = {}
        self._missing = set()
        self._mtimes = None
        self.reload()

    def diameters(self, scale=1.0):
        """{tool number: diameter} as the tool table file has it now, times scale (machine units to inches)."""
        return {n: d * scale for n, d in self.table_diameters.items()}

    @staticmethod
    def _mtime(path):
        try:
            return os.path.getmtime(path) if path else None
        except OSError:
            return None

    def changed(self):
        return (self._mtime(self.file), self._mtime(self.tool_table)) != self._mtimes

    def reload(self):
        self._mtimes = (self._mtime(self.file), self._mtime(self.tool_table))
        self._missing = set()
        self.from_table = read_tool_table_images(self.tool_table)
        self.table_diameters = read_tool_table_diameters(self.tool_table)
        self.by_number = {}
        if not self.file:
            return
        try:
            with open(self.file, encoding="utf-8") as f:
                for n, raw in enumerate(f, 1):
                    line = raw.split("#", 1)[0].strip()
                    if not line:
                        continue
                    parts = line.split(None, 1)
                    try:
                        number = int(parts[0].lstrip("Tt"))
                        name = parts[1].strip()
                    except (ValueError, IndexError):
                        log.error("%s line %d: expected a tool number and a file name, not %r", self.file, n, raw.rstrip())
                        continue
                    self.by_number[number] = name
        except OSError as e:
            log.error("tool images: %s", e)

    def name(self, number):
        """The image's name as the tables give it, "" for none."""
        number = int(number)
        return self.from_table.get(number) or self.by_number.get(number) or ""

    def path(self, name):
        """The file of an image's name: as given with a folder, else in image_dir, else (when it is
        not there) among the images that came with the Stock."""
        if os.path.isabs(name):
            return name
        path = os.path.join(self.image_dir, name)
        if self.library_dir and not os.path.exists(path):
            library = os.path.join(self.library_dir, name)
            if os.path.exists(library):
                return library
        return path

    def short_name(self, path):
        """What to write into a tool table for an image file: its bare name when path() finds this
        file by it (the file is in one of the two folders), else the whole path."""
        full = os.path.normpath(os.path.abspath(path))
        name = os.path.basename(full)
        return name if os.path.normpath(os.path.abspath(self.path(name))) == full else full

    def browse_dir(self):
        """Where a file chooser for a tool image starts: the folder for new images once it has
        some, else the images that came with the Stock."""
        try:
            own = any(f.lower().endswith(".wrl") for f in os.listdir(self.image_dir))
        except OSError:
            own = False
        return self.image_dir if own or not self.library_dir else self.library_dir

    def image(self, number):
        """The file of the tool's image, or "" when it has none (or the file is missing)."""
        name = self.name(number)
        if not name:
            return ""
        path = self.path(name)
        if not os.path.exists(path):
            if path not in self._missing:
                self._missing.add(path)
                log.error("tool %d: no tool image %s (a flat end mill of the tool table diameter is used)", number, path)
            return ""
        return path


# ---------------------------------------------------------------------------- the path as poses

def tool_direction(a, b, c):
    """Which way the tool points for A, B, C in degrees, as KMotionCNC's viewer turns it:
    (0, 0, 1) turned about X by A, then about Y by B, then about Z by C.  Arrays in, (n, 3) out."""
    ra, rb, rc = np.radians(a), np.radians(b), np.radians(c)
    x0 = np.cos(ra) * np.sin(rb)
    y0 = -np.sin(ra)
    z0 = np.cos(ra) * np.cos(rb)
    x = x0 * np.cos(rc) - y0 * np.sin(rc)
    y = x0 * np.sin(rc) + y0 * np.cos(rc)
    return np.stack([x, y, z0], axis=1).astype(np.float32)


def tip_positions(geom):
    """The tool tip at every vertex, (n, 3) float32.  The preview draws the tip: the renderer takes
    the tool length offset out of the positions (check_feed.py checks that against a program with
    a length offset), so this is a copy of them and nothing else."""
    return np.array(geom.positions(0), dtype=np.float32)


def record_axes(geom):
    """The program's record on a machine with rotary axes, (N, 9) float64: X Y Z A B C U V W of
    every vertex as the renderer recorded them (geom.axis_positions by geom.axis_letters, a letter
    the machine does not have 0).  They are the position less the tool offset, in inches and
    degrees, and unlike the drawn points they have not gone through [DISPLAY] GEOMETRY.  None for
    a record without them (the parse was not asked to keep them)."""
    axis_pos = getattr(geom, "axis_positions", None)
    letters = getattr(geom, "axis_letters", "") or ""
    if (axis_pos is None or getattr(axis_pos, "ndim", 0) != 2 or axis_pos.shape[0] != len(geom)
            or axis_pos.shape[1] == 0 or axis_pos.shape[1] < len(letters)):
        return None
    return km.record_nine(axis_pos, letters)


def record_offsets(geom):
    """The tool offset in force at every vertex, (N, 9) float64: its x y z a b c u v w in inches
    and degrees (geom.tool_offsets: the vertex each offset takes effect at and its nine values, as
    geom.tool_offset_at reads them).  Zero before the first, and for a record that keeps none."""
    n = len(geom)
    entries = sorted(((int(row), tuple(offsets)[:9]) for row, offsets in (getattr(geom, "tool_offsets", None) or ())),
                     key=lambda entry: entry[0])
    if not entries:
        return np.zeros((n, 9))
    values = np.zeros((len(entries) + 1, 9))                   # row 0: none yet
    for k, (_, offsets) in enumerate(entries):
        values[k + 1, :len(offsets)] = offsets
    return values[np.searchsorted([row for row, _ in entries], np.arange(n), side="right")]


def pose_flags(kinds):
    """SIMPOSE flags from the preview's vertex kinds: a drawn segment ending at the vertex is a
    move (a traverse at the rapid rate); an event marker is a pose the tool only appears at."""
    kinds = np.asarray(kinds)
    drawn = kinds <= glcanon_bake.LAST_DRAWN_KIND
    flags = np.where(drawn, sim.SIMPOSE_MOVE, 0)
    flags = np.where(drawn & (kinds == glcanon_bake.KIND_TRAVERSE), flags | sim.SIMPOSE_RAPID, flags)
    flags = flags.astype(np.int32)
    if len(flags):
        flags[0] = 0                                           # nothing travels to the first vertex
    return flags


def first_move(flags):
    """The first vertex of a record that a move ends at (flags: pose_flags), None for a record
    without a move."""
    moving = np.nonzero((np.asarray(flags) & sim.SIMPOSE_MOVE) != 0)[0]
    return int(moving[0]) if len(moving) else None


def tip_in_block(tip, box):
    """Whether a tool tip stands inside the Stock, its faces included.  tip: x y z as the engine is
    given them; box: (lo, hi) as the engine is given them (StockPart._box), None: no Stock.  A
    StockShape of solids: inside one of them (a tip in a tube's bore is not in the Stock)."""
    if box is None:
        return False
    tip, lo, hi = (np.asarray(v, dtype=np.float64) for v in (tip, box[0], box[1]))
    near = ON_FACE * np.maximum(1.0, np.maximum(np.abs(lo), np.abs(hi)))
    if not (np.all(tip >= lo - near) and np.all(tip <= hi + near)):
        return False
    solids = getattr(box, "solids", None)
    return not solids or any(tip_in_solid(tip, s, float(np.max(near))) for s in solids)


def start_flags(flags, vertex, first, tips, box=None, switch=None, last=None):
    """The rule for the start of a program, laid on the SIMPOSE flags of its poses.  Returns the
    flags (a copy, SIMPOSE_OFF added where the rule says), how many poses rule 1 switched off,
    and the (first, last) pose of a first move that rule 2 leaves uncut, else None.

    1  Nothing is cut by the tool merely standing at a record in front of the program's first
       move: LinuxCNC's own tool change at the preview's zero (the GUIs of 2.10 send "T<the tool
       in the spindle> M6" before they say where the machine stands), the point the machine
       stood at when the program was opened, the program's own tool change.  Those poses get
       SIMPOSE_OFF - all but the one the first move begins at: the engine sweeps no move from a
       pose that is off (SimCut.cpp lets the tool appear at the move's end), and the tool
       standing where a move starts is the first instant of that move's own sweep.  Where the
       first move is not swept (its coordinates are not known), that pose is off too.
    2  Where the tool's tip stands inside the block, its faces included, when the program is
       given, and the first move is a traverse, that move is not cut either: the pose it begins
       at is off and so are its pieces.  Its last piece, the end of the traverse, stays on where
       the next move begins there: the engine takes it as a pose the tool appears at and sweeps
       that move from it (engine_flags).  The tip and the block are the engine's own
       (tip_in_block), so a table that is turned and the machine's unit are in it.  A first
       move that is a feed is cut from where the tool stands, and so is the first traverse of a
       tool that stands outside the block.
    Nothing but this flag changes: a pose that is off keeps its place and its number in the path,
    for the follower of a run and for the executed path.

    flags, vertex, tips: of every pose - its flags as made, the record's vertex it belongs to and
    the tip the engine is given; first: the record's first vertex a move ends at (first_move);
    box: the block; switch: of every pose, whether it is the one a change of coordinates adds in
    front of its vertex's pieces (kmotion_machine.Poses.switch), None: there are none; last: a
    function that gives the last vertex of the first move, None: that move is one vertex."""
    flags = np.array(flags, dtype=np.int32)
    n = len(flags)
    if first is None:                                          # no move at all: every pose is a record the tool stands at
        standing = int(np.count_nonzero((flags & sim.SIMPOSE_OFF) == 0))
        flags |= sim.SIMPOSE_OFF
        return flags, standing, None

    def swept(i):                                              # pose i is a piece of a move that the engine sweeps
        return 0 < i < n and (flags[i] & (sim.SIMPOSE_MOVE | sim.SIMPOSE_OFF)) == sim.SIMPOSE_MOVE \
            and not flags[i - 1] & sim.SIMPOSE_OFF
    m = int(np.searchsorted(vertex, first))                    # the first move's first piece ...
    if switch is not None and m < n and switch[m]:
        m += 1                                                 # ... behind the pose a change of coordinates puts in front of it
    keep, uncut = (m - 1 if swept(m) else min(m, n)), None
    if swept(m) and flags[m] & sim.SIMPOSE_RAPID and tip_in_block(tips[m - 1], box):
        end = first if last is None else int(last())
        e = int(np.searchsorted(vertex, end, side="right")) - 1
        flags[m:e if swept(e + 1) else e + 1] |= sim.SIMPOSE_OFF
        keep, uncut = m, (m, e)
    standing = int(np.count_nonzero((flags[:keep] & sim.SIMPOSE_OFF) == 0))
    flags[:keep] |= sim.SIMPOSE_OFF
    return flags, standing, uncut


def engine_flags(flags, uncut):
    """The flags the engine is given: those of start_flags, which the follower of a run and the
    executed path keep - but for one bit of one pose.  Behind a first traverse that is not cut
    (uncut, start_flags' rule 2) the tool appears at the traverse's end because the next move
    begins there, and what it takes standing there is that move's: where that is a feed, the
    engine is given the pose without the traverse's bit, or it would colour the place a rapid's."""
    if uncut is not None:
        e = uncut[1]
        if not flags[e] & sim.SIMPOSE_OFF and e + 1 < len(flags) and not flags[e + 1] & sim.SIMPOSE_RAPID:
            flags = np.array(flags, dtype=np.int32)
            flags[e] &= ~sim.SIMPOSE_RAPID
    return flags


def tool_axes(geom):
    """(n, 3) tool directions from the recorded A, B, C positions, or None when the machine has
    none, they were not recorded, or the tool stands upright throughout."""
    axis_pos = getattr(geom, "axis_positions", None)
    letters = getattr(geom, "axis_letters", "") or ""
    if axis_pos is None or axis_pos.shape[1] == 0:
        return None
    cols = {}
    for letter in "ABC":
        k = letters.find(letter)
        cols[letter] = axis_pos[:, k] if k >= 0 else None
    if all(v is None for v in cols.values()):
        return None
    n = axis_pos.shape[0]
    a = cols["A"] if cols["A"] is not None else np.zeros(n, np.float32)
    b = cols["B"] if cols["B"] is not None else np.zeros(n, np.float32)
    c = cols["C"] if cols["C"] is not None else np.zeros(n, np.float32)
    if not (np.any(a) or np.any(b) or np.any(c)):
        return None
    return tool_direction(a, b, c)


def split_moves(tips, lines, tools, flags, axis, piece):
    """The same path with every move longer than piece given in pieces of at most that length (the
    tool direction turned evenly along the move), so that the cut can follow the tool along a long
    move instead of taking the whole move at once.  piece <= 0: as it is."""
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


def table_diameters(canon, scale=1.0):
    """{tool number: diameter} of the preview's tool table, canon.tools: a list of the status's entries
    in LinuxCNC up to November 2026 (the spindle's a bare tuple after a tool change), since then
    {tool number: Tool}.  The table is in the machine's units; scale (Settings.scale) gives inches."""
    tools = getattr(canon, "tools", ()) or ()
    if isinstance(tools, dict):
        tools = tools.values()
    out = {}
    for t in tools:
        try:
            if t.id > 0:
                out[int(t.id)] = float(t.diameter) * scale
        except AttributeError:
            pass
    return out


#: how the tool changes of a program's text count beside the preview's record (text_counts)
TEXT_ALL, TEXT_M61, TEXT_NONE, TEXT_UNTOLD, TEXT_FILES = "all", "m61", "none", "untold", "files"


def recorded_changes(geom):
    """The tool changes of a preview's record, in its order: (tool number, line) of each - the
    line its record stands at (None: no vertex has the change).  The renderer gives each vertex
    an ordinal into its list of tool changes, geom.tool_numbers, whose entry 0 is "none yet"."""
    numbers = list(getattr(geom, "tool_numbers", None) or [None])
    ordinals, first = np.unique(np.asarray(geom.tools, dtype=np.int64), return_index=True)
    at = dict(zip(ordinals.tolist(), first.tolist()))
    return [(int(n) if n is not None else 0, int(geom.lines[at[k]]) if k in at else None) for k, n in enumerate(numbers) if k]


def text_counts(geom, text):
    """How the tool changes of a program's text (a TextTools, None: none) count beside the ones
    the preview recorded (recorded_changes):

    TEXT_ALL     every change of the text, in place of the record: the preview recorded no tool
                 change, or tool 0 only, on a machine whose M6 or M61 is remapped (text.whole)
    TEXT_M61     the record, and laid over it the text's M61 (TextTools.over): the record does
                 not show them.  Its numbers are the tools of the text's M6 alone, in their order
    TEXT_NONE    the record alone: the text has no M61, or the record has them - its numbers are
                 the tools of the text's M6 and M61 together, in their order (linuxcnc-dev with
                 KMotionX's gcodemodule patch records an M61 as it records an M6)
    TEXT_FILES   the record alone: the text has M61 and calls subroutines that are not in its
                 file.  The moves made there carry that file's line numbers, and by a line
                 number is how the text's M61 are laid on the record (TextTools.over)
    TEXT_UNTOLD  the record alone, because it cannot be told whether it has the text's M61: its
                 numbers are neither (changes made in a subroutine of another file, by a remap)

    One number more in front of the record's counts as LinuxCNC's own: the GUIs of 2.10 begin a
    preview with "T<the tool in the spindle> M6".  A tool the text does not know (-1) is any.
    Where the record fits both ways the M61 sets the tool that was there already, and the
    record is the same picture.
    The text's tool changes inside a subroutine, behind a condition or in a loop are not among
    its changes - the reading does not follow them - and the record has each as often as it was
    executed.  So the record is taken without the changes it has at those lines first, and then
    as it is (a remap's own tool change may stand at a line of the remap's file)."""
    if text is None:
        return TEXT_NONE
    recorded = recorded_changes(geom)
    if text.whole and not any(number for number, _ in recorded):
        return TEXT_ALL if text.changes else TEXT_NONE
    if not (text.m61 or text.m61_in_subs or text.m61_in_flow):
        return TEXT_NONE
    if text.m61 and text.files:
        return TEXT_FILES
    aside = set(text.in_subs) | set(text.in_flow)
    for have in ([number for number, line in recorded if line not in aside], [number for number, _ in recorded]):
        def fits(want):
            return any(len(h) == len(want) and all(w < 0 or w == n for n, w in zip(h, want)) for h in (have, have[1:]))
        if text.m61 and fits([tool for _, tool in text.changes]):
            return TEXT_NONE
        if fits([tool for line, tool in text.changes if line not in text.m61]):
            return TEXT_M61
    return TEXT_UNTOLD


def program_tools(geom, text=None):
    """The tool number the program gives every vertex, (n,) int64; -1 where it has changed none
    yet (the tool in the spindle counts there).  The renderer records at each vertex an ordinal
    into its list of tool changes (geom.tool_numbers: entry 0 is "none yet"), not the number
    itself.  text: the tool changes of the program's text (a TextTools), taken as far as they
    count (text_counts): all of them when the renderer recorded none on a machine whose remapped
    M6 does not tell the preview, and on every machine the M61 that the record does not show."""
    ordinals = np.asarray(geom.tools, dtype=np.int64)
    numbers = list(getattr(geom, "tool_numbers", None) or [None])
    table = np.array([int(n) if n is not None else 0 for n in numbers] or [0], dtype=np.int64)
    counts = text_counts(geom, text)
    if counts == TEXT_ALL:
        return text.at(geom.lines)
    changed = (ordinals > 0) & (ordinals < len(table))
    recorded = np.where(changed, table[np.where(changed, ordinals, 0)], -1)
    return text.over(geom.lines, recorded, ordinals) if counts == TEXT_M61 else recorded


def vertex_tools(geom, spindle_tool=0, text=None):
    """The tool number at every vertex, (n,) int64: the program's (program_tools), and where it
    has changed none yet the one in the spindle - a program that changes no tool cuts with it,
    and so do the moves before its first change."""
    tools = program_tools(geom, text)
    return np.where(tools < 0, int(spindle_tool or 0), tools)


def program_poses(geom, stock, images, diameters, default_diameter=0.0, piece=0.0, spindle_tool=0, text=None, plan=None,
                  box=None):
    """Feed the program's vertices to the engine as poses.  Returns the per-pose line numbers
    (int64), tip positions and SIMPOSE flags, or None when the program has no vertices.
    The flags are the record's (pose_flags) with the rule for the start of a program laid on them
    (start_flags): the tool cuts nothing by standing in front of the first move; box: the block
    as the engine has it (None: none), for that rule's first traverse.

    plan: None on a machine without rotary axes, which gets the poses of release 0.1.2 to the bit.
    On a machine with them a kmotion_machine.Plan: the machine model, what X Y Z are, the size of
    a piece.  The record (record_axes) is then cut into pieces and mapped through the model
    (kmotion_machine.map_poses), and two sets of arrays with the same pose indices come of it:
    the tip and the tool direction in the frame of the work for the engine, and what is returned,
    which is for the run and the executed path: the line numbers, the X Y Z of the STATUS's frame
    (the DRO's, which LinuxCNC's program lines are drawn in), the flags and, fourth, the
    kmotion_machine.Poses with the rest (follow: what a run is followed in; vertex: the record's
    vertex of each pose; and, put there for a run that maps the program's tail again, tool_index:
    the engine's tool of each VERTEX).

    geom: rs274.glcanon_bake.ProgramGeometry; stock: kmotion_simcut.Stock; images: ToolImages;
    diameters: {tool number: diameter} from the tool table, in inches as the positions are
    (table_diameters); default_diameter for a tool
    number that is not in it (0: such a tool cuts nothing); piece: a move longer than this is given in
    pieces (split_moves), 0 for none; spindle_tool: the tool in the spindle, for vertices before any
    tool change, and text: the tool changes of the program's text (vertex_tools)."""
    if geom is None or getattr(geom, "is_empty", True) or len(geom) == 0:
        return None
    kinds = geom.kinds
    tools = vertex_tools(geom, spindle_tool, text)
    index_of = {}
    for number in np.unique(tools):
        number = int(number)
        dia = float(diameters.get(number, default_diameter) or 0.0)
        index_of[number] = stock.add_tool_image(images.image(number), 1.0, (0.0, 0.0, 0.0), dia)
    tool_index = np.vectorize(index_of.__getitem__, otypes=[np.int32])(tools)
    rec = record_axes(geom) if plan is not None else None
    lines = np.asarray(geom.lines, dtype=np.int64)
    made = pose_flags(kinds)
    first = first_move(made)
    if rec is not None:
        poses = km.map_poses(plan, rec, made, tools=record_offsets(geom), lines=lines, kinds=kinds)
        poses.made = poses.flags                               # as mapped: a run that maps a tail again lays the rule anew (_exchange)
        poses.flags, standing, uncut = start_flags(poses.made, poses.vertex, first, poses.tips, box, poses.switch,
                                                   lambda: move_end(km.move_numbers(rec, lines, kinds), first))
        _log_start(lines[poses.vertex], poses.vertex, poses.tips, poses.flags, first, standing, uncut)
        stock.add_poses(np.ascontiguousarray(poses.tips), np.ascontiguousarray(tool_index[poses.vertex]),
                        engine_flags(poses.flags, uncut), poses.directions)
        poses.tool_index = tool_index
        return lines[poses.vertex], poses.status_tips(), poses.flags, poses
    # the vertex of every pose goes through split_moves in the place of its tool, which is then the tool of that vertex
    tips, lines, vertex, flags, axis = split_moves(tip_positions(geom), lines, np.arange(len(lines), dtype=np.int32), made,
                                                    tool_axes(geom), piece)
    flags, standing, uncut = start_flags(flags, vertex, first, tips, box)
    _log_start(lines, vertex, tips, flags, first, standing, uncut)
    stock.add_poses(np.ascontiguousarray(tips), tool_index[vertex], engine_flags(flags, uncut), axis)
    return lines, tips, flags


def move_end(moves, first):
    """The last vertex of the program move that vertex first belongs to (moves:
    kmotion_machine.move_numbers - the renderer's cut of a turning move is one move)."""
    last = first
    while last + 1 < len(moves) and moves[last + 1] == moves[first]:
        last += 1
    return last


def _log_start(lines, vertex, tips, flags, first, standing, uncut):
    """What the rule for the start of a program did (start_flags), for the Stock's log.  lines,
    vertex, tips, flags: of every pose."""
    if uncut is not None:
        m, e = uncut
        on = not flags[e] & sim.SIMPOSE_OFF
        log.info("program: the tool's tip stands inside the block when the program is given (%s inch, as the engine has it) and "
                 "the first move, line %d, is a traverse: it is not cut, nor is the tool standing in front of it (poses 0 to %d "
                 "are off%s)", " ".join("%.4f" % v for v in tips[m - 1]), int(lines[m]), e - 1 if on else e,
                 "; the next move begins at the traverse's end, pose %d, and is cut from there" % e if on else "")
    elif standing:
        log.info("program: nothing is cut where the tool only stands in front of the first move%s: %d pose%s off (the preview's "
                 "own tool change at its zero, the point the machine stood at when the program was opened, the program's tool "
                 "change)", "" if first is None else " (line %d)" % int(lines[np.searchsorted(vertex, first)]),
                 standing, " is" if standing == 1 else "s are")


def done_path_vertices(tips, flags, feed, rapid):
    """The path as the executed path is drawn from: GL_LINES in the renderer's per-vertex-colour
    layout, (2 (n - 1), 8) float32 - position, rgba, a spare - segment i joining pose i to pose
    i + 1, in rapid (rgba) for a traverse and feed for any other move.  A pose the tool only appears
    at (a dwell, a tool change, a jump) gets a segment of no length, so that segment i stays the
    move into pose i + 1 whatever comes before."""
    n = len(tips)
    out = np.zeros((2 * max(n - 1, 0), 8), dtype=np.float32)
    if n < 2:
        return out
    moving = (flags[1:] & sim.SIMPOSE_MOVE) != 0
    traverse = (flags[1:] & sim.SIMPOSE_RAPID) != 0
    out[0::2, :3] = np.where(moving[:, None], tips[:-1], tips[1:])
    out[1::2, :3] = tips[1:]
    colour = np.where(traverse[:, None], np.asarray(rapid, np.float32), np.asarray(feed, np.float32))
    out[0::2, 3:7] = colour
    out[1::2, 3:7] = colour
    return out


UNIT_WORD = re.compile(r"(?<![A-Z0-9._#<\[])G0*2([01])(?![0-9.])", re.IGNORECASE)   # a G20 or G21 word
AXIS_WORD = re.compile(r"(?<![A-Z0-9_])[XYZABCUVW]\s*[-+\[#.0-9]", re.IGNORECASE)      # a move's (or a G10's) coordinate
NAMED_PARAM = re.compile(r"#<[^>]*>")                                                # #<name>: its letters are not words


def _without_comments(line):
    """A G-code line without its ( ) and ; comments."""
    out, depth = [], 0
    for ch in line:
        if ch == "(":
            depth += 1
        elif ch == ")":
            depth = max(0, depth - 1)
        elif depth == 0:
            if ch == ";":
                break
            out.append(ch)
    return "".join(out)


#: an o-word's line, blanks out, upper case: its name (group 1) and its word (group 2)
O_WORD = re.compile(r"(?:N[0-9.]+)?O(<[^>]*>|[0-9]+)"
                    r"(ENDSUB|SUB|CALL|ENDIF|IF|ELSEIF|ELSE|ENDWHILE|WHILE|DO|ENDREPEAT|REPEAT|BREAK|CONTINUE|RETURN)?")
PARAM_SET = re.compile(r"(#<[0-9]+>|#[0-9]+)=")                                       # a parameter given a value
NUMBER = re.compile(r"[-+]?(?:[0-9]+\.?[0-9]*|\.[0-9]+)(?![0-9.])")
_TOOL_VALUE = r"(#<[0-9]+>|#[0-9]+|[0-9]+\.?[0-9]*)"                                   # a number or a parameter
T_WORD = re.compile(r"(?<![A-Z_])T" + _TOOL_VALUE + "?")       # no value: an expression, T[#1+1]
Q_WORD = re.compile(r"(?<![A-Z_])Q" + _TOOL_VALUE + "?")
M6_WORD = re.compile(r"(?<![A-Z_])M0*6(1?)(?![0-9.])")                                # M6, or M61 (group 1)
M61_ANYWHERE = re.compile(r"M0*61(?![0-9.])", re.IGNORECASE)                           # an M61 in a text without blanks, comments and all


class TextTools:
    """A program's tool changes as its text has them (text_tool_changes)."""

    def __init__(self):
        self.changes = []                                      # (line, tool number; -1: not known), in the file's order
        self.subs = []                                         # (first, last line) of each subroutine in the file
        self.calls = []                                        # the lines outside a subroutine that call one
        self.in_subs = []                                      # the lines of tool changes inside a subroutine: not followed
        self.unknown = []                                      # the lines of changes whose tool is not a plain number
        self.m61 = []                                          # the lines of changes that are an M61's (the others are an M6's)
        self.m61_in_subs = []                                  # the lines of in_subs that have an M61
        #: read for its M61 alone (text_tool_changes, m61_only), a text's tool changes behind a condition or in a loop
        #: of the main program are not followed either: their lines, and those of them that have an M61
        self.in_flow = []
        self.m61_in_flow = []
        self.files = []                                        # the lines that call a subroutine which is not in the file
        #: with no tool change in the preview's record every change of the text counts, the M6 too: so on a machine
        #: whose M6 or M61 is remapped (the remap may not tell the preview).  False: the M61 alone (text_counts)
        self.whole = True

    def _last(self, lines):
        """For vertices labelled with these lines, in the order they are executed: one more than the
        index in changes of the last change at or above the line in the file, 0 before the first.
        A vertex inside a subroutine counts at the line it was called from: the first call below
        the last vertex outside one (that vertex's own line when no call follows it)."""
        lines = np.asarray(lines, dtype=np.int64)
        at = lines
        if self.subs and len(lines):
            first = np.array([a for a, _ in self.subs], dtype=np.int64)
            last = np.array([b for _, b in self.subs], dtype=np.int64)
            i = np.maximum(np.searchsorted(first, lines, side="right") - 1, 0)
            inside = (lines >= first[i]) & (lines <= last[i])
            if inside.any():
                outside = np.maximum.accumulate(np.where(inside, -1, np.arange(len(lines))))
                above = np.where(outside >= 0, lines[np.maximum(outside, 0)], 0)
                calls = np.array(sorted(self.calls) or [0], dtype=np.int64)
                j = np.searchsorted(calls, above, side="right")
                called = np.where(j < len(calls), calls[np.minimum(j, len(calls) - 1)], above)
                at = np.where(inside, np.maximum(called, above), lines)
        change_lines = np.array([c[0] for c in self.changes], dtype=np.int64)
        return np.searchsorted(change_lines, at, side="right")

    def at(self, lines):
        """The tool number at vertices labelled with these lines: that of the last change at or
        above the line (_last), -1 before the first."""
        tools = np.array([-1] + [c[1] for c in self.changes], dtype=np.int64)
        return tools[self._last(lines)]

    def over(self, lines, recorded, ordinals):
        """The tool numbers the preview recorded for vertices labelled with these lines, with the
        text's M61 laid over them: where the last change at or above a vertex's line is an M61,
        its tool (-1: no plain number) - up to the record's next tool change, behind which the
        record counts again: the text's next M6, or one the text does not show (a subroutine's).
        ordinals: of every vertex, which of the record's tool changes is in force there."""
        last = self._last(lines)
        ordinals = np.asarray(ordinals, dtype=np.int64)
        out = np.array(recorded, dtype=np.int64)
        for k, (line, tool) in enumerate(self.changes, 1):
            if line in self.m61:
                behind = np.nonzero(last == k)[0]
                if len(behind):                                # ... as long as the record's change in force is the one of the M61's place
                    here = ordinals[behind[0] - 1] if behind[0] else 0
                    out[behind[ordinals[behind] == here]] = tool
        return out

    def behind(self, lines):
        """Of vertices labelled with these lines: the line of the text's change whose tool is
        not known (-1) that each stands behind, 0 for the others."""
        at = np.array([0] + [c[0] if c[1] < 0 else 0 for c in self.changes], dtype=np.int64)
        return at[self._last(lines)]


def text_tool_changes(path, m61_only=False):
    """The tool changes in a program's text.  The preview is told of a tool change by the
    interpreter's own M6 only: a remap that does not pass it on there (gmoccapy's change_g43.ngc
    returns before its M6 in the preview) leaves the whole program with the tool in the spindle,
    and of an M61 LinuxCNC's preview is not told at all (KMotionX's gcodemodule patch tells it).
    Read here as far as text goes: each M6 with the last T word at or above it, each M61 with its
    Q word - a number, or a parameter the text set to a number above (T#<tool>).  Not the changes
    inside a subroutine, and not a tool number that is computed.  A TextTools, or None when the
    file cannot be read.
    m61_only: the text is wanted for its M61 alone, to be laid over a record that has the M6
    (every program's load asks, but where a remap left the record without a change).  A text
    without that word is not read line by line - the TextTools is empty - and a file that
    cannot be read is nothing to speak of.  And a tool change between an O-word's if, while, do
    or repeat and its end is then not followed (in_flow): the text does not tell whether, or how
    often, it is executed - the record does, for an M6; nor is a T word or a parameter set
    there known behind it."""
    try:
        with open(path, encoding="utf-8", errors="replace") as f:
            text = f.read()
    except (OSError, TypeError) as e:
        if not m61_only:
            log.warning("%s: not read for its tool changes (%s)", path, e)
        return None
    out = TextTools()
    out.whole = not m61_only
    if m61_only and not M61_ANYWHERE.search(text.replace(" ", "").replace("\t", "")):
        return out
    text = text.splitlines()
    names, params = {}, {}
    selected, sub_from = None, None                            # the tool of the last T word (None: not known)
    defined, called, flow = set(), [], []                      # the subroutines of the file, every call, the open if / while / do / repeat

    def value(word):
        if not word:
            return None
        v = params.get(word) if word[0] == "#" else float(word)
        if v is None or not abs(v) < 2 ** 31:                  # (a number no tool can have - twenty digits - is no plain number)
            return None
        return int(round(v))

    for n, raw in enumerate(text, 1):
        code = re.sub(r"\s+", "", _without_comments(raw)).upper().lstrip("/")
        code = NAMED_PARAM.sub(lambda m: "#<%d>" % names.setdefault(m.group(0), len(names)), code)
        o = O_WORD.match(code)
        if o:
            name, word = o.group(1).lstrip("0") or "0", o.group(2)
            if word == "SUB":
                sub_from = n
                defined.add(name)
            elif word == "ENDSUB" and sub_from is not None:
                out.subs.append((sub_from, n))
                sub_from = None
            elif word == "CALL":
                called.append((n, name))
                if sub_from is None:
                    out.calls.append(n)
            elif sub_from is None and (word in ("IF", "DO", "REPEAT") or (word == "WHILE" and (name, "DO") not in flow)):
                flow.append((name, word))
            elif sub_from is None and word in ("ENDIF", "ENDWHILE", "ENDREPEAT", "WHILE"):
                opened = [k for k, (other, _) in enumerate(flow) if other == name]
                del flow[opened[-1] if opened else len(flow):]    # ... and what was opened inside it
            continue
        if sub_from is not None:
            words = [m.group(1) for m in M6_WORD.finditer(code)]
            if words:
                out.in_subs.append(n)
            if any(words):
                out.m61_in_subs.append(n)
            continue
        if m61_only and flow:
            words = [m.group(1) for m in M6_WORD.finditer(code)]
            if words:
                out.in_flow.append(n)
            if any(words):
                out.m61_in_flow.append(n)
            if T_WORD.search(code):
                selected = None
            for m in PARAM_SET.finditer(code):
                params.pop(m.group(1), None)
            continue
        t = T_WORD.search(code)
        if t:
            selected = value(t.group(1))
        for m in M6_WORD.finditer(code):                       # a line's T word counts before its M6
            if m.group(1):                                     # M61 Q: the tool it says is in the spindle
                q = Q_WORD.search(code)
                tool = value(q.group(1)) if q else None
                out.m61.append(n)
            else:
                tool = selected
            out.changes.append((n, -1 if tool is None else tool))
            if tool is None:
                out.unknown.append(n)
        for m in PARAM_SET.finditer(code):                     # a line's parameters are set after its words are read
            number = NUMBER.match(code, m.end())
            if number:
                params[m.group(1)] = float(number.group(0))
            else:
                params.pop(m.group(1), None)                   # computed: not known
    if sub_from is not None:
        out.subs.append((sub_from, len(text)))
    out.files = [n for n, name in called if name not in defined]
    return out


def workpiece_units(canon, stat, geom):
    """The program's (WORKPIECE,...) comments in the program's units.

    The preview parses a program in the machine's units (G20 on an inch machine) and reads a
    WORKPIECE comment's numbers in the units in force at its line.  A metric program usually has
    its G21 below the comment, so on an inch machine a 50 mm block came out as 50 inches.  Here a
    comment with no G20/G21 above it in the file and no UNITS key of its own gets the units the
    program moves in (its last G20/G21 at or before the first move): its points are scaled about
    the frame's origin, in place, so the preview's own stock outline follows.  Nothing changes
    for a comment below the program's unit word, one saying UNITS=MM or UNITS=INCH, or a
    program that never says.  Returns the comments changed."""
    path = getattr(stat, "file", None)
    wps = list(getattr(canon, "workpieces", None) or ())
    if not path or not wps or geom is None or getattr(geom, "is_empty", True):
        return 0
    try:
        with open(path, encoding="utf-8", errors="replace") as f:
            text = f.read().splitlines()
    except OSError as e:
        log.warning("%s: not read for its G20/G21 (%s)", path, e)
        return 0
    code = [NAMED_PARAM.sub("#", _without_comments(line)) for line in text]
    words = [(n, m.group(1) == "1") for n, line in enumerate(code, 1) for m in UNIT_WORD.finditer(line)]
    # the first move's line, from the text: the first line with a coordinate word (the geometry's
    # line labels are not the file's lines for every file, so they are not used for this)
    first_move = next((n for n, line in enumerate(code, 1) if AXIS_WORD.search(line)), len(code))
    before_move = [w for w in words if w[0] <= first_move]
    if not before_move:
        log.info("WORKPIECE: the program says no G20/G21 before its first move (line %d): its comments as the parse read them", first_move)
        return 0
    at_line, program_mm = before_move[-1]
    lu = float(getattr(stat, "linear_units", 1 / 25.4) or 1 / 25.4) * 25.4    # machine units per inch
    machine_mm = abs(lu - 25.4) < 1e-6
    if program_mm == machine_mm:
        log.info("WORKPIECE: the program moves in %s (G2%d at line %d, the first move at line %d), as the parse began: its comments as read",
                 "mm" if program_mm else "inches", 1 if program_mm else 0, at_line, first_move)
        return 0
    r = (1 / 25.4 if program_mm else 1.0) / (1 / 25.4 if machine_mm else 1.0)
    # where the program's origin is on the machine: the g5x offset, then the g92 offset rotated with
    # the program (what the preview's transform did to the comment's points, from the status)
    g5x = np.asarray((getattr(stat, "g5x_offset", None) or (0.0,) * 9)[:3], dtype=float)
    g92 = np.asarray((getattr(stat, "g92_offset", None) or (0.0,) * 9)[:3], dtype=float)
    a = math.radians(float(getattr(stat, "rotation_xy", 0.0) or 0.0))
    rot = np.array([[math.cos(a), -math.sin(a), 0.0], [math.sin(a), math.cos(a), 0.0], [0.0, 0.0, 1.0]])
    origin = (g5x + rot @ g92) / lu
    if getattr(canon, "kmotion_units_done", False):
        return 0                                                # this parse's comments are corrected already (another part loaded it)
    try:
        canon.kmotion_units_done = True                         # the scaling is in place: once per parse, whoever loads it
    except AttributeError:
        pass
    changed = 0
    for wp in wps:
        lineno = int(getattr(wp, "lineno", -1))
        if any(n < lineno for n, _ in words):
            continue                                            # the program set its units above the comment
        if 0 < lineno <= len(text) and "UNITS" in text[lineno - 1].upper():
            continue                                            # the comment says
        m = np.asarray(wp.machine_points, dtype=np.float64)
        p = np.asarray(wp.points, dtype=np.float64)
        m2 = origin + r * (m - origin)
        centre = p.mean(axis=0)
        wp.points = m2 + (p - m) if p.shape == m.shape else centre + r * (p - centre)
        wp.machine_points = m2
        mesh = getattr(wp, "mesh", None)                        # the solid's surface (LinuxCNC of late 2026 on): the same
        if mesh is not None and len(mesh):                      # scaling about the same point, its normals as they are
            q = np.array(mesh, dtype=np.float32)
            q[:, :3] = np.asarray(wp.points, dtype=np.float64).mean(axis=0) + r * (q[:, :3].astype(np.float64) - centre)
            wp.mesh = q
        for k, v in list(wp.params.items()):
            if isinstance(v, (int, float)) and not isinstance(v, bool):
                wp.params[k] = v * r
        changed += 1
        log.info("WORKPIECE at line %d: read in %s (the parse begins in the machine's units) but the program moves in %s (G2%d at line %d, "
                 "the first move at line %d): its numbers taken as %s", lineno, "mm" if machine_mm else "inches", "mm" if program_mm else "inches",
                 1 if program_mm else 0, at_line, first_move, "mm" if program_mm else "inches")
    return changed


def program_key(path, geom):
    """What tells one loaded program from another: its path, its vertex count, its line numbers and
    a checksum of its vertices from the fourth on (the same file edited and loaded again differs;
    the display reloaded does not). The first vertices are left out: the path begins where the
    machine stood when the program was loaded, and a first move that gives only some axes ends
    there too, so they change from one load to the next."""
    if geom is None or getattr(geom, "is_empty", True):
        return (path, -1, 0.0)
    try:
        p = np.asarray(geom.positions(0), dtype=np.float64)[3:]
        lines = np.asarray(geom.lines, dtype=np.float64)
        digest = float(np.round(p.sum() + (p[:, 0] * np.arange(1, len(p) + 1)).sum() * 1e-3
                                + (lines * np.arange(1, len(lines) + 1)).sum() * 1e-6, 6)) if len(p) else 0.0
    except Exception:
        digest = 0.0
    return (path, int(len(geom)), digest)


class StockShape(tuple):
    """The Stock a program declares: (lo, hi), the box around it as the engine is given it, which
    is what every user of a box takes (tip_in_block, the log), and what it is made of:

    solids  None: the box itself is the Stock (Stock.define: a block, as release 0.1.2 made every
            Stock); else the engine's solids (Stock.define_solids: (shape, o, (e0, e1, e2), lo,
            hi, r, rin) each), and the Stock is the union of them
    about   the pieces in words, for the log

    Two are equal where both their box and their solids are (a plain (lo, hi) has none)."""

    def __new__(cls, lo, hi, solids=None, about=""):
        self = tuple.__new__(cls, (tuple(float(v) for v in lo), tuple(float(v) for v in hi)))
        self.solids, self.about = solids, about
        return self

    def __eq__(self, other):
        return isinstance(other, tuple) and tuple(self) == tuple(other) and getattr(other, "solids", None) == self.solids

    def __ne__(self, other):
        return not self.__eq__(other)

    __hash__ = tuple.__hash__


def rigid_fit(a, b):
    """The turn and shift that lay the points a on the points b, point for point (Kabsch): (R, t,
    the largest distance left between them), b ~ a @ R.T + t.  R is a turn, never a mirror."""
    a, b = np.asarray(a, dtype=np.float64), np.asarray(b, dtype=np.float64)
    ca, cb = a.mean(axis=0), b.mean(axis=0)
    u, _, vt = np.linalg.svd((a - ca).T @ (b - cb))
    d = 1.0 if np.linalg.det(vt.T @ u.T) >= 0.0 else -1.0
    rot = vt.T @ np.diag((1.0, 1.0, d)) @ u.T
    t = cb - rot @ ca
    return rot, t, float(np.max(np.linalg.norm(a @ rot.T + t - b, axis=1)))


WORKPIECE_FIT = 1e-6          # how far LinuxCNC's outline of a WORKPIECE may lie from the piece laid on it, for each inch of its size
                              # (the C++ preview of late 2026 gives the outline in float precision: 1e-8 of an inch at 1 inch)


def workpiece_solid(wp):
    """One (WORKPIECE,...) comment as the engine's solid: (solid, None), else (None, why).

    The piece is made in the frame its comment was written in, from the comment's numbers as
    LinuxCNC read them (wp.params: inches, the optional keys filled in), by LinuxCNC's own outline
    of them (Workpiece.box_edges, cylinder_edges, tube_bore_edges), and laid where the preview put
    that outline on the machine (wp.machine_points: the offsets of the comment's line - the work
    offset, G92, the rotation of G10 L2 R) by the turn and shift that fit the two, point for
    point (rigid_fit).  So the work offset is LinuxCNC's own, whatever it was made of.  A
    cylinder's or tube's diameters are taken under either name: OD and ID (LinuxCNC master),
    DIAMETER and INNER_DIAMETER (the first form of the comments)."""
    W, p = type(wp), dict(getattr(wp, "params", None) or {})
    shape = str(getattr(wp, "shape", "")).upper()

    def num(*names):
        for name in names:
            v = p.get(name)
            if isinstance(v, (int, float, np.floating)) and not isinstance(v, bool):
                return float(v)
        raise KeyError("/".join(names))
    try:
        if shape == "BOX":
            lo, hi = [num(c + "MIN") for c in "XYZ"], [num(c + "MAX") for c in "XYZ"]
            local = W.box_edges(*lo, *hi)
        elif shape in ("CYLINDER", "TUBE"):
            word = str(p.get("AXIS", "Z")).upper()
            ax = "XYZ".index(word)
            i1, i2 = [i for i in range(3) if i != ax]
            amin, amax, c1, c2 = num(word + "MIN"), num(word + "MAX"), num("XYZ"[i1]), num("XYZ"[i2])
            r, rin = num("OD", "DIAMETER") / 2.0, (num("ID", "INNER_DIAMETER") / 2.0 if shape == "TUBE" else 0.0)
            local = W.cylinder_edges(ax, c1, c2, amin, amax, r)
            if shape == "TUBE":
                local = np.vstack((local, W.tube_bore_edges(ax, c1, c2, amin, amax, rin)))
        else:
            return None, "a shape the Stock does not know (%s)" % (shape or "none")
    except (KeyError, ValueError, AttributeError, TypeError) as e:
        return None, "its numbers are not as LinuxCNC gives them (%s)" % e
    local = np.asarray(local, dtype=np.float64)
    m = np.asarray(getattr(wp, "machine_points", None), dtype=np.float64)
    if m.ndim != 2 or m.shape != local.shape:
        return None, "LinuxCNC's outline of it is not the one its numbers make (%s points, %s)" % (m.shape[:1], local.shape[:1])
    rot, t, off = rigid_fit(local, m)
    size = max(1.0, float(np.max(np.abs(m))), float(np.max(np.abs(local))))
    if not off <= WORKPIECE_FIT * size:
        return None, "LinuxCNC put it where no turn and shift of it lies (%.3g inch off)" % off
    e = [tuple(float(v) for v in rot[:, i]) for i in range(3)]     # the comment's X Y Z on the machine
    if shape == "BOX":
        if not all(h > l for l, h in zip(lo, hi)):
            return None, "it is flat"
        return (sim.SIMSOLID_BOX, tuple(float(v) for v in t), tuple(e), tuple(lo), tuple(hi), 0.0, 0.0), None
    if not (amax > amin and r > 0.0 and 0.0 <= rin < r):
        return None, "it is flat, or its bore is not inside it"
    centre = np.zeros(3)
    centre[i1], centre[i2] = c1, c2
    o = rot @ centre + t
    return (sim.SIMSOLID_CYLINDER, tuple(float(v) for v in o), (e[i1], e[i2], e[ax]), (0.0, 0.0, amin), (0.0, 0.0, amax),
            r, rin), None


def solid_bounds(solid):
    """(lo, hi): the box around one of the engine's solids (workpiece_solid), as arrays."""
    shape, o, e, lo, hi, r, _ = solid
    o, e = np.asarray(o, dtype=np.float64), np.asarray(e, dtype=np.float64)
    if shape == sim.SIMSOLID_BOX:
        corners = np.array([(x, y, z) for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
        pts = o + corners @ e
        return pts.min(axis=0), pts.max(axis=0)
    ends = o + np.outer((lo[2], hi[2]), e[2])
    spread = r * np.sqrt(np.maximum(0.0, 1.0 - e[2] ** 2))
    return ends.min(axis=0) - spread, ends.max(axis=0) + spread


def tip_in_solid(tip, solid, near):
    """Whether a point lies in one of the engine's solids, or within near of it."""
    shape, o, e, lo, hi, r, rin = solid
    q = np.asarray(e, dtype=np.float64) @ (np.asarray(tip, dtype=np.float64) - np.asarray(o, dtype=np.float64))
    if shape == sim.SIMSOLID_BOX:
        return bool(np.all(q >= np.asarray(lo) - near) and np.all(q <= np.asarray(hi) + near))
    rho = math.hypot(q[0], q[1])
    return bool(lo[2] - near <= q[2] <= hi[2] + near and rin - near <= rho <= r + near)


def stock_box(canon, settings):
    """The Stock of a program: its (WORKPIECE,...) comments, every one of them (LinuxCNC adds them
    up: a box, a cylinder or a tube each, each in its own place), else the ini file's STOCK_BOX.
    Returns a StockShape, else settings.box (a plain (lo, hi), or None).

    Machine coordinates with every rotary axis at zero (LinuxCNC places a WORKPIECE comment by the
    offsets of its line and takes the rotary values as zero): the Stock in the frame of the work,
    which on a machine whose table turns it is drawn through StockPart.stock_matrix.  One box
    square to the machine's axes is a block, made as release 0.1.2 made it (Stock.define, its box
    the outline's); anything else is the union of its pieces (Stock.define_solids), each exactly
    its shape, turned as LinuxCNC turned it.  A comment that cannot be laid on LinuxCNC's outline
    of it (workpiece_solid) is taken by the box around that outline, and the log says why."""
    solids, about, bounds, outline = [], [], [], None
    for wp in getattr(canon, "workpieces", ()) or ():
        pts = getattr(wp, "machine_points", None)
        pts = np.asarray(pts if pts is not None else (), dtype=np.float64)
        if pts.ndim != 2 or not len(pts):
            continue
        line = int(getattr(wp, "lineno", -1))
        solid, why = workpiece_solid(wp)
        if solid is None:
            lo, hi = pts.min(axis=0), pts.max(axis=0)
            if not np.all(hi > lo):
                log.warning("WORKPIECE at line %d: %s, and the box around LinuxCNC's outline of it is flat: no Stock of it", line, why)
                continue
            log.warning("WORKPIECE at line %d: %s - it is taken by the box around LinuxCNC's outline of it", line, why)
            solid = (sim.SIMSOLID_BOX, (0.0, 0.0, 0.0), ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)),
                     tuple(float(v) for v in lo), tuple(float(v) for v in hi), 0.0, 0.0)
        solids.append(solid)
        bounds.append(solid_bounds(solid))
        about.append("%s at line %d" % (str(getattr(wp, "shape", "?")).upper(), line))
        outline = pts
    if not solids:
        return settings.box
    if len(solids) == 1 and solids[0][0] == sim.SIMSOLID_BOX \
            and np.all(np.isclose(np.abs(np.asarray(solids[0][2])), np.round(np.abs(np.asarray(solids[0][2]))), rtol=0.0, atol=1e-12)):
        return StockShape(outline.min(axis=0), outline.max(axis=0), None, about[0])
    lo = np.min([b[0] for b in bounds], axis=0)
    hi = np.max([b[1] for b in bounds], axis=0)
    return StockShape(lo, hi, tuple(solids), ", ".join(about))


# ---------------------------------------------------------------------------- the part

def machine_point(stat, scale):
    """Where the machine stands by the status, as a kmotion_machine.Plan's start and the mapping of
    a tail take it: (the nine values of stat.position less stat.tool_offset, the nine of the tool
    offset), lengths in inches as a record has them (scale: inches per machine unit), angles in
    degrees."""
    def nine(values):
        out = np.zeros(9)
        values = [float(v) for v in (values or ())][:9]
        out[:len(values)] = values
        return out
    k = np.array([scale] * 3 + [1.0] * 3 + [scale] * 3)
    position, offset = nine(getattr(stat, "position", None)), nine(getattr(stat, "tool_offset", None))
    return (position - offset) * k, offset * k


def line_spans(lines, most=6):
    """The line numbers of a row of vertices in words: "12 to 20"; where they go back (another
    subroutine file, a loop) a span for each rise, "16 to 19, 13 to 17", at most `most` of them."""
    lines = [int(x) for x in lines]
    spans, first = [], 0
    for k in range(1, len(lines) + 1):
        if k == len(lines) or lines[k] < lines[k - 1]:
            a, b = lines[first], lines[k - 1]
            spans.append("%d" % a if a == b else "%d to %d" % (a, b))
            first = k
    return ", ".join(spans[:most]) + (" ..." if len(spans) > most else "")


class TypedProgram:
    """A loaded program on a machine whose kinematics can change their type, as far as a run needs
    it to correct the picture (StockPart._correct; design-model.md, 4.5):

    plan       the kmotion_machine.Plan it was mapped with; plan.learned follows learned
    timeline   the walk of its text laid on the record (a kmotion_machine.Timeline); None where the
               text was not walked: the whole program is then of the type in force at its load
    rec, flags, offsets, lines, kinds   the record as the mapping takes it
    moves      the program move each vertex belongs to (kmotion_machine.move_numbers); drawn: the
               vertices of moves - not a jump, dwell or tool change record
    tool_index the engine's tool of each vertex
    learned    {vertex: kinematics type}: what runs showed - from the boundary in front of that
               vertex the machine was on that type; key: what it is kept under for the next load
    once       the vertices of learned that are this run's alone (a run that began behind a
               change of the text): not kept for the next load (kept())
    missing    the walk did not find a subroutine's file: the text lacks that file's lines
    unread     why the text was not walked although it may change the type (said at the load:
               TEXT_NOT_READ); None for a text that was walked, or that has nothing to find
    live       the type in force at the follower's call before (None: none yet in this run)
    unsaid     {vertex: line}: changes this run showed that message 6 has still to tell of"""

    def __init__(self, plan, timeline, rec, flags, offsets, lines, kinds, key):
        self.plan, self.timeline, self.key = plan, timeline, key
        self.rec, self.flags, self.offsets, self.lines, self.kinds = rec, flags, offsets, lines, kinds
        self.drawn = np.asarray(kinds) <= glcanon_bake.LAST_DRAWN_KIND
        self._moves = None
        self.tool_index = None
        self.learned, self.unsaid, self.live, self.missing = {}, {}, None, False
        self.once, self.unread = set(), None

    def kept(self):
        """What of learned the program's next load in this session is given."""
        return {v: number for v, number in self.learned.items() if v not in self.once}

    @property
    def moves(self):
        if self._moves is None:
            self._moves = km.move_numbers(self.rec, self.lines, self.kinds)
        return self._moves

    def first_drawn(self, v):
        """The first vertex from v on that is a move's: the records in front of a move are behind its boundary too."""
        while v < len(self.drawn) - 1 and not self.drawn[v]:
            v += 1
        return v

    def unsure(self, v):
        """The text has a change of type on the way to vertex v that it could not be sure of."""
        return self.timeline is not None and bool(self.timeline.mark[v] & 2)

    def number_at(self, v, start):
        """The kinematics type of vertex v by the text and what was learned (-1: not told); start:
        the type in force at the load, which a program whose text was not walked is of."""
        tl = self.plan.timeline_of(len(self.lines))
        number = int(tl.numbers[v]) if tl is not None else -1
        return start if number < 0 and self.timeline is None else number


class LivePose:
    """Where the machine stands, sampled once a frame (StockPart.live).
    logger: the position logger's x y z rx ry rz as LinuxCNC's tool marker is handed them (machine
    units; the position less the tool offset; A, MINUS B, C), None when the sample is the status's
    own position; angles: the joints' angles {"A", "B", "C"} in degrees; strokes: the status's
    {"U", "V", "W"} in inches; offset: the tool offset's x y z in inches; type, mode: the
    kinematics type in force and what X Y Z are under it (MachineSource.live)."""
    __slots__ = ("logger", "angles", "strokes", "offset", "type", "mode")

    def __init__(self, logger, angles, strokes, offset, type, mode):
        self.logger, self.angles, self.strokes, self.offset, self.type, self.mode = logger, angles, strokes, offset, type, mode


class StockPart(glcanon_scene.Part):
    """The Stock as a part of the preview's scene (rs274.glcanon_scene)."""

    def __init__(self, settings, read_pin=None):
        """read_pin: how a HAL pin is read (MachineSource); None: LinuxCNC's own way."""
        self.settings = settings
        self.visible = settings.enabled
        self.images = ToolImages(settings.tool_images, settings.tool_image_dir, settings.tool_table,
                                 getattr(settings, "tool_image_library", None))
        self._ticks = 0
        self.stock = sim.Stock()
        self._canon = None
        self._program_key = None                               # (file, vertices) of the program loaded: the same one again is known
        self._lines = None
        self._tips = None                                      # X Y Z of every pose in the status's frame (the DRO's)
        self._flags = None
        self.source = MachineSource(settings, read_pin)        # which machine: the model, and what X Y Z are on it
        self._mapped = None                                    # (kinematics type, what X Y Z are) the program was mapped under
        self._start_matters = True                             # ... and whether its poses depend on that (a scan of its text may say no)
        self._type_at_tick = None                              # (type, what X Y Z are) as tick() last found them
        self._machine_said = set()                             # what the model had to say and has said (_say_machine)
        self._poses = None                                     # on a machine with rotary axes: the kmotion_machine.Poses
        self._typed = None                                     # ... whose kinematics can change their type: the TypedProgram
        self._learned = {}                                     # what runs showed of the programs of this session (TypedProgram.learned)
        self._unread = None                                    # why the text of the program being loaded is not walked (_unscanned)
        self._follow_path = None                               # ... and what a run is followed in there (None: _tips)
        self._follow_letters = ""                              # ... the rotary letters that are its columns after X Y Z
        self._guard = bool(settings.rotary)                    # line numbers that go back are believed only with the tool on them
        self._off_path = False                                 # the run had to go by a line number alone: the tool is on no piece
        self._line_at = 0                                      # the pose where the status's line was last found (the guard)
        self._line_seen = False                                # ... and whether it has been found at all in this run
        #: the reach rule of the look-ahead (_ahead), the one switch: on wherever the guard is, and with
        #: REACH_ON_EVERY_MACHINE on a machine without a rotary axis too, which otherwise follows as release 0.1.2 does
        self._reach = self._guard or REACH_ON_EVERY_MACHINE
        self._found = None                                     # where the tool was last found on the path in this run: (piece, fraction)
        self._way = 0.0                                        # how far the machine can have gone since, by the statuses (inches)
        self._untimed = False                                  # ... and whether a part of that way had no speed to count by (_travelled)
        self._seen = None                                      # the status last seen with the tool at a new place: (the place's bytes, when, its speed, the place)
        self._lengths = None                                   # (the path, the way along it to each of its poses), made when asked (_way_to)
        self._now = time.monotonic                             # the clock of the reach rule (a replay of a logged run sets its own)
        self._live = None                                      # the frame's sample of the live pose (live)
        self._live_frame = None                                # ... the frame it was taken in
        self._live_at = 0.0
        self._origin = None                                    # the work origin in force when the canon was loaded (machine units)
        self._logged = set()                                   # what went wrong in a frame, logged once each
        self._model_changed = False                            # the model changed (tick): the program is to be given again
        self._frontier = (0, 0.0)                              # the executed path: whole segments, how far along the next
        self._clear_from = 0                                   # ... drawn from this segment on (the GUI's clear button)
        self._path_version = 0                                 # counts the programs given (DonePathPart's buffer follows)
        self._box = None
        self._running = False
        self._eof = False                                      # the run read its program to the end: its last moves in flight
        self._ignore_line = None                               # the status's executing line at a run's start: the last run's, until it changes
        self._ended_at = 0.0                                   # when the last run ended (a reload right after is gmoccapy's own)
        self._done = 0
        self._shader = None
        self._slots = {}
        self._generation = None
        self._was_busy = False
        self._stat = None                                      # the GUI's status, as last drawn with (tick)
        self._spindle_tool = 0                                 # the tool in the spindle when the program was given
        self._spindle_matters = False                          # ... and whether moves of the program take it
        self._ran = False                                      # a run has started since the program was given
        self.notify = None                                     # notify(text): the GUI's own messages (stock_rc.py)
        self._notices = []                                     # waiting for tick() to give them
        self._told = set()                                     # said already
        self._hush = False                                     # the program is one AXIS opened by itself
        for problem in getattr(settings, "problems", ()):      # what the ini file has wrong
            self._tell(problem)
        self._say_machine()
        self._loaded = False
        if settings.stock_file:
            err, lo, hi, res = self.stock.load(settings.stock_file)
            if err:
                log.error("%s: %s", settings.stock_file, err)
            else:
                self._loaded = True
                self._box = (lo, hi)
                log.info("Stock file %s: %s to %s, resolution %g", settings.stock_file, lo, hi, res)

    # -- the program and the run --------------------------------------------

    def _define(self, box):
        if self._loaded:
            return                                             # the file's Stock is the Stock
        if box is None:
            if self._box is not None:
                self.stock.remove()
                self._box = None
            return
        if box != self._box:
            solids = getattr(box, "solids", None)
            if solids and self.stock.define_solids(list(solids), self.settings.resolution):
                log.info("the Stock: %s, the union of them (within %s to %s)", getattr(box, "about", ""), box[0], box[1])
            else:
                if solids:
                    log.error("the Stock: the engine took none of the pieces (%s): it is the box around them", getattr(box, "about", ""))
                self.stock.define(box[0], box[1], self.settings.resolution)
            self._box = box

    def _units(self, stat):
        """The machine's unit as the status has it, should the ini file's [TRAJ] LINEAR_UNITS have
        said otherwise (or nothing): the ini file's lengths follow, and a program given before is
        given again."""
        scale = inches_per_unit(stat, self.settings.scale)
        if abs(scale - self.settings.scale) > 1e-9:
            log.info("the machine's unit is %g inch by the status (%g by the ini file): the ini file's lengths taken so",
                     scale, self.settings.scale)
            self.settings.set_scale(scale)
            self._canon = self._program_key = None

    def _tell(self, message, key=None):
        """Something the user should know about the program loaded (it has no Stock, a tool cuts
        nothing) or the ini file (a value that cannot be taken): logged, and given once to the GUI's
        own messages (notify, from tick(): not from inside a frame's drawing).  Nothing is said about
        the program AXIS opens by itself."""
        log.warning("%s", message)
        key = key or message
        if self._hush or key in self._told or len(self._notices) >= 20:
            return
        self._told.add(key)
        self._notices.append(message)

    def _model_at_load(self, stat):
        """The machine model for the canon now loaded: its table axes without a point of their own
        go through the work origin of this load (a machine without rotary axes has no model)."""
        if not self.settings.rotary:
            return
        try:
            self.source.refresh(stat, origin=self._origin)
            self.source.live(stat)                             # what X Y Z are at this moment: the program is mapped so
            self._model_changed = False
        except Exception:
            log.exception("the machine model (kept as it was)")
        self._say_machine()

    def _say_machine(self):
        """What the machine model has to say (MachineSource.says): each thing once a session, and
        not while the program AXIS opens by itself is the one loaded (it is said after it)."""
        try:
            for key, text in self.source.says():
                if key not in self._machine_said and not self._hush:
                    self._machine_said.add(key)
                    self._tell(text, key)
        except Exception:
            self._log_once("says", "what the machine model has to say")

    def _type_changed(self, stat, mode=None):
        """The machine is on another kind of coordinates (mode; None: as the status and HAL have
        it now) than the loaded program was mapped under, and its poses depend on that."""
        if self._poses is None or self._mapped is None or not self._start_matters:
            return False
        return (self.source.live(stat)[1] if mode is None else mode) != self._mapped[1]

    @classmethod
    def stands(cls, stat):
        """The interpreter is idle and nothing is queued: no program runs or waits, and no MDI command."""
        return getattr(stat, "interp_state", None) == linuxcnc.INTERP_IDLE and not cls._motion_pending(stat)

    def _spindle_changed(self, stat):
        """The tool in the spindle is another than the program was given with, and moves of the
        program take it (the ones before its first tool change)."""
        return (self._lines is not None and self._spindle_matters
                and int(getattr(stat, "tool_in_spindle", 0) or 0) != self._spindle_tool)

    # -- the kinematics type of every stretch of a program (design-model.md, 4) ----

    def _unscanned(self, why, one_type=False, short=None):
        """The program's text is not walked, and why.  one_type: one pass over it showed that nothing
        in it changes the type; otherwise it may, and _unread keeps the reason for the user (short:
        in fewer words than the log gets)."""
        self._unread = None if one_type else short or why
        log.info("program: its text is not walked for changes of the kinematics type (%s)%s: the whole program is mapped under "
                 "the type in force, %d", why, ", and nothing in it changes the type or calls other text" if one_type else "",
                 self.source.type)
        return None

    def _scan_cfg(self):
        """What the walk needs of the ini file: its subroutine folders and remapped codes
        (kmotion_kinscan.read_ini); the ini file's folder alone where the file is not known."""
        path = self.settings.ini_file
        try:
            if path:
                return ks.read_ini(path)
            if "no ini" not in self._logged:
                self._logged.add("no ini")
                log.warning("the ini file's path is not known (INI_FILE_NAME is not set): a program's subroutines are looked "
                            "for beside it and in the ini file's folder only, and remapped codes are not followed")
        except Exception:
            self._log_once("ini", "the ini file %s could not be read for its subroutine folders and remaps" % path)
        return {"config_dir": self.settings.ini_dir}

    def _scan(self, path, vertices, stat):
        """The program's text walked for its changes of the kinematics type (kmotion_kinscan.scan;
        design-model.md, 4.2), from the type in force now.  None, with a line in the log, for a
        program that is too long for a GUI to wait for (SCAN_LINES, SCAN_VERTICES), whose file
        cannot be read, or whose walk does not come to its end.  A program that is too long gets
        one pass over its text instead (kmotion_kinscan.one_type)."""
        self._unread = None
        if ks is None:
            return self._unscanned("kmotion_kinscan.py is not installed")
        count = 0
        try:
            with open(path, "rb") as f:
                for block in iter(lambda: f.read(1 << 20), b""):
                    count += block.count(b"\n")
                    if count > SCAN_LINES:
                        break
        except (OSError, TypeError, ValueError) as e:
            return self._unscanned("its file cannot be read: %s" % e, short="its file cannot be read")
        g434 = hasattr(stat, "kins_type")                      # G43.4 changes the type where the status has one (master)
        if vertices > SCAN_VERTICES or count > SCAN_LINES:
            return self._unscanned("its record has %d vertices, more than %d" % (vertices, SCAN_VERTICES) if vertices > SCAN_VERTICES
                                   else "it has more than %d lines" % SCAN_LINES, ks.one_type(path, self._scan_cfg(), g434))
        types = sorted(self.source.types.items())
        slides = [number for number, mode in types if mode == km.SLIDES]
        tip = [number for number, mode in types if mode == km.TIP]
        limit, ks.LIMIT = ks.LIMIT, min(ks.LIMIT, SCAN_LINES)
        try:
            delete = getattr(stat, "block_delete", None)       # the preview's interpreter asks the same status
            scan = ks.scan(path, self._scan_cfg(), start_type=self.source.type, g13_type=slides[0] if slides else 0,
                           tip_type=tip[0] if tip else None, g434=g434,
                           block_delete=None if delete is None else bool(delete))
        finally:
            ks.LIMIT = limit
        if not scan.files:
            return self._unscanned("; ".join(scan.notes) or "its file cannot be read", short="its file cannot be read")
        if any(why == ks.WHY_LONG for _, _, _, why in scan.unknown):
            return self._unscanned("; ".join(scan.notes) or ks.WHY_LONG,
                                   short="with its subroutines and loops it has more than %d lines" % SCAN_LINES)
        return scan

    def _plan_letters(self, machine):
        """The letters a run is followed in beside X Y Z (kmotion_machine.follow_space): the rotary letters of
        [TRAJ] COORDINATES, and those of its U V W that are strokes of the machine (5axiskins' W: the head goes
        along the tool while X Y Z stand still, and the run is followed along it)."""
        strokes = "".join(st.letter for st in getattr(machine, "strokes", ()))
        return self.settings.rotary_letters + "".join(a for a in getattr(self.settings, "stroke_letters", "") if a in strokes)

    def _typed_plan(self, geom, rec, stat, path):
        """(the plan, the TypedProgram) for a program on a machine whose kinematics can change
        their type.  The program's text is walked for its changes (_scan) and laid on the record
        (kmotion_machine.timeline: design-model.md, 4.2 to 4.4), the machine's own point at this
        moment given with it; a program that is not walked is of the type in force.  What earlier
        runs of the program showed is laid over either (4.5, step 6)."""
        number, mode = self._mapped
        machine = copy.copy(self.source.machine)
        machine.types = dict(self.source.types)                # what X Y Z are under each type, as the source has it
        lines, kinds = np.asarray(geom.lines, dtype=np.int64), np.asarray(geom.kinds)
        timeline, missing, self._unread = None, False, None
        try:
            scan = self._scan(path, len(rec), stat)
            if scan is not None:
                timeline = km.timeline(machine, scan, rec, lines, kinds)
                missing = any(why == ks.WHY_FILE for _, _, _, why in scan.unknown)
                # a vertex whose line the text lacks (the lines of a file the walk did not find): what the line
                # words is not known.  It is taken as a plain move that words X, Y and Z, as every line of a
                # program that is not walked is; the run that shows the type of such lines can then cut them
                timeline.own[np.array([why == ks.WHY_TEXT for why in timeline.why], dtype=bool)] = True
        except Exception:
            log.exception("program: the walk of its text for changes of the kinematics type failed: the whole program is "
                          "mapped under the type in force, %d", number)
            timeline, self._unread = None, "the walk of it failed, the log has the error"
        sizes = dict(piece=self.settings.piece, angle=self.settings.angle, letters=self._plan_letters(machine))
        if timeline is None:
            plan = km.Plan(machine, modes=mode, **sizes)
        else:
            position, offset = machine_point(stat, self.settings.scale)
            plan = km.Plan(machine, timeline=timeline, start=(position, offset, mode), **sizes)
            self._start_matters = bool(timeline.start_matters)
            for note in timeline.notes:
                log.info("program: the walk of its text: %s", note)
        key = (self._program_key, number if self._start_matters else None)
        typed = TypedProgram(plan, timeline, rec, pose_flags(kinds), record_offsets(geom), lines, kinds, key)
        typed.missing, typed.unread = missing, self._unread
        if typed.unread:
            self._tell(TEXT_NOT_READ % (typed.unread, number), ("text not read", path))
        typed.learned = dict(self._learned.get(key, ()))
        plan.learned = sorted(typed.learned.items()) or None
        if typed.learned:
            log.info("program: its runs in this session showed changes of the kinematics type its text does not have, "
                     "(vertex, type) %s: laid over the text", plan.learned)
        return plan, typed

    def _say_stretches(self, path, behind=0):
        """The stretches of the loaded program that are not cut (kmotion_machine.Poses.stretches):
        each in the log, and said once a program - the lines whose kinematics type the text does
        not tell (design-model.md, 3.3: message 4) and the lines where the preview's X Y Z are not
        the machine's after a change of type (message 5).  A stretch the program puts under a
        type the model does not know is said as the machine on that type is (message 3, once a
        type).  behind: only the stretches that reach this vertex or further (the tail a run
        has mapped again)."""
        lines = self._typed.lines
        told = {4: [], 5: []}
        for s in self._poses.stretches:
            if s.last < behind:
                continue
            if s.message == 3 and ("type", s.number) not in self._machine_said and not self._hush:
                self._machine_said.add(("type", s.number))
                self._tell(TYPE_UNKNOWN % (s.number, self.settings.kins_module), ("type", s.number))
            span = line_spans(lines[s.first:s.last + 1])
            log.info("program: vertices %d to %d (lines %s) are not cut: %s", s.first, s.last, span,
                     "kinematics type %s is not known to the Cut Simulator" % s.number if s.message == 3 else
                     "the text does not tell their kinematics type (%s)" % s.reason if s.message == 4 else
                     "the preview's X Y Z are not the machine's after the change of kinematics at line %d (%s)" % (s.line, s.reason))
            if s.message in told:
                told[s.message].append((span, s))
        if told[4]:
            reasons = []
            for _, s in told[4]:
                reason = s.reason or ks.WHY_TEXT
                if reason == ks.WHY_TEXT and self._typed.missing:
                    reason = ks.WHY_FILE                       # the preview has lines the text lacks: those of the file not found
                if reason not in reasons:
                    reasons.append(reason)
            self._tell(TYPE_NOT_TOLD % ("; ".join(span for span, _ in told[4][:4]) + (" ..." if len(told[4]) > 4 else ""),
                                        "; ".join(reasons)), ("type not told", path))
        if told[5]:
            s = told[5][0][1]
            self._tell(XYZ_NOT_FOLLOWED % ("; ".join(span for span, _ in told[5][:4]) + (" ..." if len(told[5]) > 4 else ""),
                                           "at line %d" % s.line if s.line > 0 else "in front of them",
                                           s.reason or km.WHY_RECORD), ("xyz not followed", path))

    def _text_tools(self, path, geom, recorded):
        """The tool changes of a program's text as far as they count beside the preview's record
        (text_counts; recorded: the record's tool numbers): a TextTools, or None where the record
        alone counts.  Says and logs what there is to say of them."""
        whole = self.settings.m6_remapped and not any(recorded)
        text = text_tool_changes(path, m61_only=not whole)
        if text is not None and not (text.changes or text.in_subs or text.in_flow):
            text = None
        if text is not None and whole:
            log.info("program: %s remapped here and the preview recorded no tool change: from the program's text, (line, tool) %s%s",
                     self.settings.remapped_said, text.changes[:40], " ..." if len(text.changes) > 40 else "")
            if text.unknown:
                log.warning("program: the tool changes at lines %s give no plain tool number: the tool in the spindle is taken there",
                            text.unknown[:20])
            if text.in_subs:
                self._tell("the tool changes inside the program's subroutines (line %s) are not followed: %s remapped on this "
                           "machine, and the preview is not told of a tool change"
                           % (", ".join(str(n) for n in text.in_subs[:5]), self.settings.remapped_said), ("in-subs", path))
        elif text is not None:
            text.whole = False
            counts = text_counts(geom, text)
            m61 = [c for c in text.changes if c[0] in text.m61]
            shown = {line for _, line in recorded_changes(geom)}       # the lines the record has a tool change at
            unshown = [n for n in text.m61 if n not in shown]

            def spans(lines):
                return ", ".join(str(n) for n in lines[:5])
            # an M61 of the text that does not count, where the record does not show it either, is said to the user:
            # one that the reading of the text does not follow (where it stands; its lines), and one that cannot be
            # laid on the record (its lines; why).  "The preview's record does not show it" is so on every LinuxCNC:
            # one whose preview is told of no M61, and one whose preview is, of an M61 that was not executed
            not_read = ("the M61 %s (line %s) is not followed: the preview's record does not show it, and the program's text "
                        "is read for it outside its subroutines, conditions and loops only")
            not_laid = "the M61 in the program's text (line %s) is not followed: the preview's record does not show it, and %s"
            if counts != TEXT_NONE:
                # the M61 that the reading of the text does not follow - where the record does not show them either
                for key, where, lines in (("m61-in-subs", "inside the program's subroutines", text.m61_in_subs),
                                          ("m61-in-flow", "behind a condition or in a loop of the program", text.m61_in_flow)):
                    lines = [n for n in lines if n not in shown]
                    if lines:
                        self._tell(not_read % (where, spans(lines)), (key, path))
            if counts == TEXT_M61:
                if m61:
                    log.info("program: its text has M61 at (line, tool) %s%s and the preview's record does not show it (LinuxCNC's "
                             "preview is told of no M61): from there to the next tool change the tool is the text's",
                             m61[:40], " ..." if len(m61) > 40 else "")
                unknown = [n for n in text.unknown if n in text.m61]
                if unknown:
                    log.warning("program: the M61 at lines %s give no plain tool number: the tool in the spindle is taken there", unknown[:20])
            else:
                if counts == TEXT_FILES:
                    log.info("program: its text has M61 (lines %s) and calls subroutines that are not in its file (lines %s): the "
                             "moves made there carry that file's line numbers, the text's M61 cannot be laid on the record, and "
                             "the record is kept", text.m61[:20], text.files[:20])
                    if unshown:
                        self._tell(not_laid % (spans(unshown), "the program calls subroutines of other files (line %s), whose "
                                                   "moves the text cannot be laid on" % spans(text.files)), ("m61-files", path))
                elif counts == TEXT_UNTOLD:
                    log.info("program: its text has M61 (lines %s) and the preview recorded the tool changes %s, which are neither "
                             "the tools of the text's M6 alone nor those of its M6 and M61 together (a change in a subroutine of "
                             "another file, a remap's): whether the record has the M61 cannot be told, and the record is kept",
                             (text.m61 + text.m61_in_subs + text.m61_in_flow)[:20], recorded[:40])
                    if unshown:
                        self._tell(not_laid % (spans(unshown), "the tool changes the preview recorded are not the ones the "
                                                   "program's text shows"), ("m61-untold", path))
                elif text.m61:
                    log.info("program: its text has M61 (lines %s) and the tool changes the preview recorded, %s, are those of "
                             "the text's M6 and M61 together: the record is taken", text.m61[:20], recorded[:40])
                text = None
        return text

    def load_program(self, canon, stat, again=False):
        """A program was loaded in the widget: its path is the path to cut with.  again: the one
        that is loaded is given once more (another tool in the spindle)."""
        self._units(stat)
        new = canon is not self._canon
        if new and self.settings.rotary:
            try:                                               # ... of this canon, whenever its record is mapped
                self._origin = work_origin(stat)
            except Exception:
                log.exception("the work origin (taken as it was)")
        geom = getattr(canon, "program_geometry", None)
        empty = geom is None or getattr(geom, "is_empty", True)
        key = program_key(getattr(stat, "file", None), geom)
        # the same program loaded again while its run stands (paused, the GUI gone to manual for a
        # jog; gmoccapy reloads the display then): the run goes on, nothing is cut again. Loaded
        # again as its run ends (an abort: the interpreter idle, gmoccapy reloads at once): the
        # run ends as it would have in _follow, stopped or complete
        # the same program again, during its run or within moments of its end: gmoccapy reloads
        # the display whenever the interpreter goes idle (a pause, an abort, the end). Loaded
        # again later, while idle, it is the user's reload: a fresh load, the whole program cut
        same = (not again and key == self._program_key and self._lines is not None
                and (self._running or time.time() - self._ended_at < 2.0))
        self._program_key = key
        if same:
            # the engine keeps its poses and its cut, as it would have shown the block whole and
            # then cut it again; the new canon's comments get their units; a run goes on, or ends
            # as it would have in _follow
            if new:
                try:
                    workpiece_units(canon, stat, geom)
                except Exception:
                    log.exception("the WORKPIECE comments' units")
            self._canon = canon
            if not self._running:
                log.info("the same program loaded again while idle: the Stock kept as it is")
            elif self._run_held(stat):
                log.info("the program loaded again while its run stands (line %s): it goes on from %d poses",
                         getattr(stat, "motion_line", "?"), self._done)
            elif self._run_on(stat):
                log.info("the program loaded again during its run (line %s): it goes on from %d poses",
                         getattr(stat, "motion_line", "?"), self._done)
                self._follow(stat)
            else:
                log.info("the program loaded again as its run ended")
                self._end_run(stat)
            return
        if new:
            self._frontier = (0, 0.0)                          # a new program: none of it is executed
            self._clear_from = 0
        self._canon = canon
        self._running = False
        self._ran = False
        self._done = 0
        self._spindle_matters = False
        path = getattr(stat, "file", None) or ""
        self._hush = (os.path.basename(path) in SPLASH_FILES
                      and os.path.basename(os.path.dirname(path)) == "images")
        self.stock.clear_poses()
        self._lines = self._tips = self._flags = None
        self._poses = self._follow_path = self._typed = None
        self._follow_letters = ""
        self._off_path = False
        self._line_at, self._line_seen = 0, False
        self._found, self._way, self._seen, self._untimed = None, 0.0, None, False
        self._path_version += 1
        if empty:
            self._model_at_load(stat)                          # the ini's block turns about the axes of this load too
            log.info("program: none or empty (canon %s); the Stock is %s", type(canon).__name__,
                     "the ini's box" if self.settings.box else "not defined")
            self._define(self.settings.box)
            return
        if new:
            try:
                workpiece_units(canon, stat, geom)             # once per program: it scales the comments in place
            except Exception:
                log.exception("the WORKPIECE comments' units")
        box = stock_box(canon, self.settings)
        spindle = int(getattr(stat, "tool_in_spindle", 0) or 0)
        recorded = list(getattr(geom, "tool_numbers", []))[1:]
        log.info("program: %d vertices, lines %s..%s, tool changes %s, tool in the spindle %d, box %s", len(geom),
                 int(geom.lines.min()), int(geom.lines.max()), recorded, spindle, box)
        # the tool changes of the program's text, as far as they count beside the record (text_counts): all of
        # them where M6 or M61 is remapped and the preview recorded none; on every machine an M61 that the record
        # does not show (LinuxCNC's preview is told of none)
        try:
            text = self._text_tools(path, geom, recorded)
        except Exception:                                      # the load goes on with the record alone
            log.exception("the program's text read for its tool changes (the preview's record is taken)")
            text = None
        self._define(box)
        # the diameters: the status's table as the preview has it, and over it the tool table file as it
        # is now (an edit in AXIS's tool editor reaches the status only at File > Reload Tool Table)
        diameters = table_diameters(canon, self.settings.scale)
        diameters.update(self.images.diameters(self.settings.scale))
        # a machine with rotary axes: the poses come through the machine model, whose axes may
        # go through the work origin of this load. One without keeps the released path.  So does
        # a record that has no axis positions, and a program the model's path fails on: those are
        # cut as release 0.1.2 cut them (plain: why), and the Stock then stands still (stock_matrix)
        # The whole program is mapped under ONE kind of coordinates, the one the machine is on at
        # this load (_mapped) - unless the machine's kinematics can change their type: there every
        # stretch of the program gets its own, from a walk of its text (_typed_plan), and a run
        # corrects what the text could not tell (_correct).
        plan = plain = typed = None
        self._mapped, self._start_matters = None, True
        if self.settings.rotary:
            self._model_at_load(stat)
            try:
                rec = record_axes(geom)
                if rec is not None:
                    self._mapped = (self.source.type, self.source.mode)
                    if self.source.switches():
                        plan, typed = self._typed_plan(geom, rec, stat, path)
                    else:
                        plan = km.Plan(self.source.machine, modes=self.source.mode, piece=self.settings.piece,
                                       angle=self.settings.angle, letters=self._plan_letters(self.source.machine))
                else:
                    plain = NO_AXES
            except Exception:
                log.exception("the record's axis positions (the program is given as release 0.1.2 gave it)")
                plan, typed, plain = None, None, NOT_MAPPED
        fed = None
        if plan is not None:
            try:
                fed = program_poses(geom, self.stock, self.images, diameters, self.settings.default_diameter,
                                    self.settings.piece, spindle, text, plan, box=self._box)
            except Exception:
                log.exception("the program could not be laid on the machine model (it is given as release 0.1.2 gave it)")
                self.stock.clear_poses()                       # what of it had reached the engine
                plan, typed, plain = None, None, NOT_MAPPED
        if plan is None:
            try:
                fed = program_poses(geom, self.stock, self.images, diameters, self.settings.default_diameter,
                                    self.settings.piece, spindle, text, box=self._box)
            except Exception:
                log.exception("the program could not be given to the Stock")
                self.stock.clear_poses()
                fed = None
        if fed is None:
            log.info("program: nothing given to the Stock")
            return
        self._lines, self._tips, self._flags = fed[:3]
        if plain:
            self._tell(plain, ("as released", path))
        if len(fed) > 3:
            self._poses = fed[3]
            self._follow_path, self._follow_letters = self._poses.follow, plan.letters
            xyz = plan.modes
            if plan.timeline_of(len(geom)) is not None:
                xyz = "by the kinematics type of each stretch (%d changes, %d stretches not cut)" % (
                    int(self._poses.switch.sum()), len(self._poses.stretches))
            log.info("program: mapped as %s, X Y Z %s, a turning move in pieces of %g degrees: %d poses of %d vertices, "
                     "%s, followed in X Y Z %s", plan.machine.name,
                     {km.TIP: "the tool tip on the work", km.SLIDES: "the machine's slides",
                      km.UNKNOWN: "not known under kinematics type %d (nothing is cut)" % self.source.type}.get(xyz, xyz), plan.angle,
                     len(self._poses), len(geom), "the tool upright throughout" if self._poses.directions is None else "the tool tilted",
                     " ".join(plan.letters))
            if typed is not None:
                typed.tool_index = self._poses.tool_index
                self._typed = typed
                try:
                    typed.moves                                # numbered here, not at the first call of a run
                    self._say_stretches(path)
                except Exception:
                    log.exception("what is to be said of the program's stretches that are not cut")
            hint = self.source.hint()
            if hint and np.any(self._poses.status[:, 3:6]):    # the program turns a rotary axis
                self._tell(hint, "rotary axes")
            left = " ".join(a for a in self.source.left_out() if np.any(self._poses.status[:, 3 + "ABC".index(a)]))
            if left:                                           # ... one that the description does not name
                self._tell(HINT_LEFT_OUT % (left, left, left), "left out")
        own = program_tools(geom, text)                        # -1: the tool in the spindle
        tools = np.where(own < 0, spindle, own)
        log.info("program: %d poses given (pieces of %.3g inch) with tools %s, tool table diameters %s inch%s, defined %s",
                 self.stock.nb_poses(), self.settings.piece, sorted(set(tools.tolist())),
                 {k: round(v, 5) for k, v in diameters.items()}, " (a metric machine)" if self.settings.metric else "",
                 self.stock.defined())
        # the moves that take the tool in the spindle (another one there later: given again), and
        # what there is to say: no Stock, or feeds with a tool that cuts nothing
        flags = pose_flags(geom.kinds)
        moves = (flags & sim.SIMPOSE_MOVE) != 0
        self._spindle_tool = spindle
        self._spindle_matters = bool((moves & (own < 0)).any())
        if box is None and not self._loaded:
            self._tell("no Stock is drawn: the program has no (WORKPIECE,...) comment and the ini file no [CUT_SIMULATOR] STOCK_BOX",
                       "no-stock")
        else:
            feeds = moves & ((flags & sim.SIMPOSE_RAPID) == 0)
            blunt = [n for n in sorted(set(tools[feeds].tolist()))
                     if not (float(diameters.get(n, self.settings.default_diameter) or 0.0) > 0 or self.images.image(n))]
            bare = feeds & (own < 0)                           # feeds with the tool in the spindle, and none is there ...
            if 0 in blunt and bare.any():                      # (not after a T0 M6: the program says so itself)
                # ... in front of the program's first tool change, or behind one of its text whose number is not plain
                behind = text.behind(geom.lines)[bare] if text is not None else np.zeros(1, dtype=np.int64)
                if not behind.all():
                    self._tell("the program's moves before its first tool change cut nothing: no tool is in the spindle"
                               if any(recorded) or text is not None else
                               "the program cuts nothing: it changes no tool and none is in the spindle", ("no-tool", path))
                if behind.any():
                    self._tell("the program's moves behind its tool change at line %s cut nothing: that line gives no plain "
                               "tool number, and no tool is in the spindle"
                               % ", ".join(str(n) for n in sorted(set(behind[behind > 0].tolist()))[:5]), ("no-tool-behind", path))
            named = [n for n in blunt if n]
            if named:
                self._tell("tool%s %s cut%s nothing: no diameter in the tool table and no tool image"
                           % ("s" if len(named) > 1 else "", ", ".join(str(n) for n in named), "" if len(named) > 1 else "s"),
                           ("blunt", path, tuple(named)))
        if self.settings.follow and self._run_on(stat):
            log.info("a run is on: following it")
            self._start_run(stat)
            self._follow(stat)
        else:
            self.stock.cut_all()
            log.info("cut all")

    @staticmethod
    def _motion_pending(stat):
        """Moves of a program still queued, or a feed hold: the run is not over (an abort empties
        the queue; the executing line number is no sign, it keeps its last value after an abort)."""
        try:
            return int(getattr(stat, "queue", 0) or 0) > 0 or bool(getattr(stat, "paused", False))
        except (TypeError, ValueError):
            return False

    @classmethod
    def _run_on(cls, stat):
        """A program is executing, or paused in auto: task in MODE_AUTO with the interpreter not
        idle, or with its moves still queued (task reports the interpreter idle for long stretches
        of a run here)."""
        try:
            return stat.task_mode == linuxcnc.MODE_AUTO and (stat.interp_state != linuxcnc.INTERP_IDLE or cls._motion_pending(stat))
        except AttributeError:
            return False

    @classmethod
    def _run_held(cls, stat):
        """A run standing outside auto: paused with the GUI gone to manual for a jog (task then
        reports MODE_MANUAL and the interpreter idle), its moves still queued."""
        try:
            return stat.task_mode != linuxcnc.MODE_AUTO and cls._motion_pending(stat)
        except AttributeError:
            return False

    _is_running = _run_on

    def _start_run(self, stat=None):
        self._running = True
        self._ran = True
        self._eof = False
        self._done = 0
        self._frontier = (0, 0.0)
        self._clear_from = 0
        self._off_path = False
        self._line_at, self._line_seen = 0, False
        self._found, self._way, self._seen, self._untimed = None, 0.0, None, False
        if self._typed is not None:
            self._typed.live, self._typed.unsaid = None, {}    # the type is compared from this run's first call on
        # task reports the last run's executing line until the new run's first move: not progress
        self._ignore_line = (int(getattr(stat, "motion_line", 0) or 0) or None) if stat is not None else None
        self.stock.uncut_from(0)

    def _end_run(self, stat=None):
        """The run is over: complete (the program read to its end, or the path at its last
        segments) and the whole program is cut; stopped otherwise, and the cut and the executed
        path stay where they are - after a last look at where the tool came to rest, since the
        status's line and the tool's position catch up with each other only once it stands."""
        self._running = False
        self._ended_at = time.time()
        if stat is not None and self._lines is not None:
            try:
                done, front = self._progress(stat)
                self._frontier = max(self._frontier, front)
                if done > self._done:
                    self._done = done
                    self.stock.cut_to(done)
            except Exception:
                log.exception("the last look at the run")
        n = len(self._tips) if self._tips is not None else 0
        if self._eof or (n and self._frontier[0] >= n - 2):
            self.stock.cut_all()                               # the moves after the last line seen are cut too
            log.info("run complete: cut all (it had come to %d poses of %d)", self._done, n)
        else:
            log.info("run stopped at %d poses of %d: left as cut, the executed path to there", self._done, n)

    def clear_executed(self):
        """The GUI's clear-plot button: the executed path drawn so far is hidden (a run that goes
        on draws from here), the cut stays as it is."""
        if self._clear_from != self._frontier[0]:
            self._clear_from = self._frontier[0]
            log.info("the executed path cleared (hidden up to segment %d)", self._clear_from)
            return True
        return False

    def executed_range(self):
        """What of the executed path is drawn: (from segment, segments, fraction of the next)."""
        segments, fraction = self._frontier
        return min(self._clear_from, segments), segments, fraction

    def _path(self):
        """What a run is followed in, a row per pose: the poses' X Y Z in the status's frame and,
        on a machine with rotary axes, its rotary positions beside them
        (kmotion_machine.follow_space: 0.005 inch a degree), so that a move that only turns has a
        length and the cut can follow the tool along it."""
        return self._tips if self._follow_path is None else self._follow_path

    def _tip(self, stat):
        """The tool by the status, as a point of the space the run is followed in (_path): the tip
        in inches as the path's poses are, and the rotary positions where the path has them; None
        for a status without it."""
        try:
            pos, off, k = stat.actual_position, stat.tool_offset, self.settings.scale
            if self._follow_path is not None:
                return km.follow_point(pos, off, self._follow_letters, k)
            return np.array([(pos[0] - off[0]) * k, (pos[1] - off[1]) * k, (pos[2] - off[2]) * k], dtype=np.float32)
        except (AttributeError, TypeError, IndexError):
            return None

    def _nearest(self, lo, hi, tip):
        """The tool and the pieces from pose lo to pose hi (piece i joins pose i to pose i + 1):
        (distance, k, t) of the nearest, which is piece lo + k, the tool a fraction t along it.
        Where the path has rotary positions the difference tool less pose is first reduced by
        whole turns (the status counts a wrapped axis modulo 360 while the record counts on), and
        of pieces equally near the first is taken (FOLLOW_TIE)."""
        path = self._path()
        a, b = path[lo:hi], path[lo + 1:hi + 1]
        ab = b - a
        ab2 = np.einsum("ij,ij->i", ab, ab)
        if path.shape[1] <= 3:                                 # X Y Z alone: the arithmetic of release 0.1.2
            t = np.clip(np.einsum("ij,ij->i", tip - a, ab) / np.where(ab2 > 0, ab2, 1), 0, 1)
            dist = np.linalg.norm(a + ab * t[:, None] - tip, axis=1)
            k = int(np.argmin(dist))
        else:
            rel = km.follow_difference(tip - a, rotary=km.follow_rotary(self._follow_letters))
            t = np.clip(np.einsum("ij,ij->i", rel, ab) / np.where(ab2 > 0, ab2, 1), 0, 1)
            dist = np.linalg.norm(ab * t[:, None] - rel, axis=1)
            k = int(np.argmax(dist <= dist.min() + FOLLOW_TIE))
        return dist[k], k, float(t[k])

    def _off(self, i, tip):
        """How far the tool is from pose i (rotary positions less whole turns)."""
        d = self._path()[i] - tip
        return np.linalg.norm(d if d.shape[-1] <= 3 else km.follow_difference(d, rotary=km.follow_rotary(self._follow_letters)))

    def _tool_on(self, lo, hi, tip):
        """Whether the tool stands on one of the pieces from pose lo to pose hi (within the tolerance)."""
        if hi <= lo:
            return float(self._off(hi, tip)) <= TOOL_ON_PATH_TOL_INCH
        return float(self._nearest(lo, hi, tip)[0]) <= TOOL_ON_PATH_TOL_INCH

    def _tool_on_line(self, stat, ml):
        """Whether the tool tip stands on one of the pieces of line ml (within the tolerance)."""
        tip = self._tip(stat)
        if tip is None:
            return False
        idx = np.nonzero(self._lines == ml)[0]
        if not len(idx):
            return False
        return self._tool_on(max(int(idx[0]) - 1, 0), int(idx[-1]), tip)

    def _progress(self, stat):
        """How far the run has come, from the status: (poses, frontier).  poses: how many poses the
        run has cut - all of the lines before the executing one, and on it the piece that the tool
        is on.  frontier: how far along the path the tool is, for the executed path - (segments,
        fraction), the whole segments behind it (segment i joins pose i to pose i + 1) and how far
        along the next one it is.  Neither goes back: a line number seen again (a loop, a late
        status) takes nothing away.

        The guard on line numbers (a machine with rotary axes; _guard): the status's line is looked
        for among the poses from the frontier on.  Where the record's line numbers go back between
        the two - another subroutine file, a loop, a second call of a subroutine - the number does
        not say which of the record's lines with that number the status means, and the line is
        taken only when the tool stands on its pieces; otherwise the call changes nothing.  And
        the status's line trails the tool: in a loop or a subroutine called again its number may
        be the one of a line the tool has left behind, while the record has that number again
        further on.  So the guard remembers the pose where the status's line was last found
        (_line_at; the status does not go back) and looks from there first: a line found between
        there and the frontier is behind the tool and says nothing new, and the call changes
        nothing - unless the frontier's own line has that number, when the tool is looked for
        from the frontier on as on any line it is on.  A tool that is off the path for good
        (another work offset than at the load) is still followed by its line numbers: once the
        run has had to advance on a number alone the guard rests until the tool is found on the
        path again (_off_path).

        The reach rule (_reach: on where the guard is): once the tool has been found on the path
        in a run, it is looked for first where the machine can have come since (_reachable): on
        the status's line, where the nearest piece counts as in release 0.1.2, and then on any
        piece of that stretch, where of the places within the tolerance the first one along the
        path is taken (_ahead).  A tool found in front of the
        status's line decides: the cut ends at the piece the tool is on, not at that line's
        start.  LinuxCNC names the next line while the tool is still on the one before, and under
        G64 P.. a row of feeds in one straight line by its last line from its start on (task
        sends them as one move).  Only where that stretch has no place for the tool is the whole
        of the status's line looked at, as without the rule (the way may count short: _travelled).
        And a tool that is found nowhere is followed by the line number as before - but not to a
        line the machine cannot have come to yet, where the statuses showed its speed all the
        way (_untimed): there the cut waits.  Without the rule (a machine without a rotary axis)
        the nearest piece of the status's line, or else of the next LOOKAHEAD_POSES, is taken, as
        in release 0.1.2."""
        lines = self._lines
        n = len(lines)
        done, front = self._done, self._frontier
        reach = self._reach
        tip = self._tip(stat) if reach else None
        if tip is not None:
            self._travelled(tip, stat)                         # in every call: also one that changes nothing below
        ml = int(getattr(stat, "motion_line", 0) or 0)
        if ml <= 0:
            return done, front
        if self._ignore_line is not None:
            if ml != self._ignore_line:
                self._ignore_line = None
            elif not self._tool_on_line(stat, ml):
                return done, front                             # the last run's line, still reported, the tool elsewhere
            else:
                self._ignore_line = None                       # the same line again, and the tool on it: a real one
        # the executing line's poses, from the piece the tool was last on (done - 1 is its end):
        # the tool may still be on it
        d = max(done - 1, 0)
        if not reach:
            tip = self._tip(stat)                              # (without the rule: read here, as release 0.1.2 reads it)
        guard = self._guard and not self._off_path and tip is not None
        trails = False
        if guard:
            at = min(self._line_at, d)
            behind = np.nonzero(lines[at:d] == ml)[0]
            if len(behind):
                self._line_at, self._line_seen = at + int(behind[0]), True     # the status's line is behind the frontier: it trails the tool
                if lines[d] != ml:
                    return done, front
                trails = True
        hits = np.nonzero(lines[d:] == ml)[0]
        if not len(hits):
            return done, front                                 # not reached, or already past
        first = d + int(hits[0])
        last = first
        while last + 1 < n and lines[last + 1] == ml:
            last += 1
        if guard and km.lines_go_back(lines, d, first) and not self._tool_on(max(first - 1, 0), last, tip):
            return done, front                                 # a line number that may mean another place: not believed
        if not trails:
            self._line_at, self._line_seen = first, True
        count = first                                          # the lines before are done ...
        before = front
        front = max(front, (max(first - 1, 0), 0.0))           # ... and the path up to this line's start
        if tip is None:
            return max(done, count), front
        # the pieces of the line: from the vertex before its first one to its last
        found, on = False, None                                # ... and the piece the tool is found on, how far along it
        ahead = None                                           # ... or the piece off the status's line that it is found on
        lo = max(first - 1, 0)
        within = self._reachable(tip) if reach else None       # under the reach rule, once the tool has been found in this run:
        if within is not None:                                 # a place within the tolerance that the machine can be at -
            on = self._first_near(within, lo, last, nearest=True)      # on the status's line the nearest,
            if on is not None:
                count, front, found = on[0] + 2, max(front, on), True
            else:
                ahead = self._ahead(first, tip, within)        # else the first on any piece, in front of that line or behind it
        if found or ahead is not None:
            pass
        elif last > lo:
            dist, k, t = self._nearest(lo, last, tip)
            if dist <= TOOL_ON_PATH_TOL_INCH:
                count = lo + k + 2                             # the piece the tool is on is done
                front = max(front, (lo + k, t))                # the path is executed as far as the tool
                found, on = True, (lo + k, t)
        elif self._off(first, tip) <= TOOL_ON_PATH_TOL_INCH:
            count = first + 1
            found, on = True, (lo, 1.0)
        # the status's executing line trails the tool (about a second here, with the planner's
        # knots): a tool not on that line but on a piece a little further along the path has
        # executed the path to there - the nearest piece within the tolerance among the next ones,
        # or, under the reach rule, the first one that the machine can have come to
        lo = max(count - 1, 0)
        hi = min(lo + LOOKAHEAD_POSES, n - 1)
        if reach and not found:
            if ahead is None and within is None:
                ahead = self._ahead(first, tip, None)          # the tool not found yet in this run
            if ahead is None:
                if within is not None and not self._untimed and first - 1 > within[3]:
                    count, front = done, before                # the tool is found nowhere, and the machine cannot be at that line yet
            elif ahead[0] + 2 < first:
                # the tool is still in front of the status's line (LinuxCNC names the next line
                # while the tool is on the one before): the cut is where the tool is, not at that line yet
                count, front, found, on = ahead[0] + 2, max(before, ahead), True, ahead
            else:
                count, front, found, on = max(count, ahead[0] + 2), max(front, ahead), True, ahead
        elif not found and hi > lo:
            dist, k, t = self._nearest(lo, hi, tip)
            if dist <= TOOL_ON_PATH_TOL_INCH:
                count = max(count, lo + k + 2)
                front = max(front, (lo + k, t))
                found = True
        count = max(done, min(count, n))
        if found:
            self._off_path = False
            if reach:
                self._found, self._way, self._untimed = (on[0], on[1]), 0.0, False
        elif count > done:
            self._off_path = True                              # advanced on the line number alone, the tool on no piece
        return count, front

    def _speed(self, stat):
        """The speed the status shows (stat.current_vel, machine units a second), in inches a
        second; 0 for a status without one."""
        try:
            return abs(float(getattr(stat, "current_vel", 0.0) or 0.0)) * self.settings.scale
        except (TypeError, ValueError):
            return 0.0

    def _travelled(self, tip, stat):
        """The reach rule's count of the way: adds to _way how far the machine can have gone
        from the status before this one - the faster of the two speeds they show times the time
        between them, or the straight step from the one's place to the other's where that is
        more (the speed of a move that turns is not in inches, and a status may show none; whole
        turns are taken out of the step, as the status counts a wrapped axis).  A status is one
        that has the tool at another place than the one before, and its time is when it was
        first seen: the follower is called by the GUI's redraws and by a timer, more often than
        the status changes, and a call that sees the same status again counts nothing.  A
        machine that stands - the same place, and the status shows no speed: a feed hold, a
        dwell, a tool change - counts nothing either: its time goes on with every call, so that
        the stand is not taken for travel at the next status's speed.
        Where the two statuses show no speed the straight step is all there is, and the path
        between them may be longer than twice that (a turn-around, a small circle): _untimed
        says so, until the tool is found again."""
        seen, place = self._seen, tip.tobytes()
        now, speed = self._now(), self._speed(stat)
        if seen is not None and seen[0] == place:
            if speed == 0.0:
                self._seen = (place, now, 0.0, seen[3])
            return
        if seen is not None:
            d = tip - seen[3]
            step = float(np.linalg.norm(d if d.shape[-1] <= 3 else km.follow_difference(d, rotary=km.follow_rotary(self._follow_letters))))
            timed = max(seen[2], speed) * max(now - seen[1], 0.0)
            if not timed > 0.0:
                self._untimed = True                           # no speed in the two statuses: the straight step is all there is
            self._way += max(timed, step)
        self._seen = (place, now, speed, np.array(tip))

    def _way_to(self):
        """The way along the path to each of its poses, inches of the space a run is followed in
        (_path); made once a path."""
        path = self._path()
        if self._lengths is None or self._lengths[0] is not path:
            step = np.diff(np.asarray(path, dtype=np.float64), axis=0)
            self._lengths = (path, np.concatenate(([0.0], np.cumsum(np.sqrt(np.einsum("ij,ij->i", step, step))))))
        return self._lengths[1]

    def _window(self, tip, a, start, far):
        """The pieces from piece a on that begin within far inches of path behind start (a way
        along the path, _way_to), LOOKAHEAD_POSES of them at most, and the tool: (a, how far the
        tool is from each, how far along each it is, the last pose within far); None: no piece.
        The difference tool less pose is reduced by whole turns where the path has rotary
        positions, as in _nearest."""
        way, path = self._way_to(), self._path()
        end = int(np.searchsorted(way, start + far, side="right")) - 1
        b = min(max(end, a) + 1, a + LOOKAHEAD_POSES, len(way) - 1)
        if b <= a:
            return None
        A = path[a:b]
        ab = path[a + 1:b + 1] - A
        ab2 = np.einsum("ij,ij->i", ab, ab)
        if path.shape[1] <= 3:
            t = np.clip(np.einsum("ij,ij->i", tip - A, ab) / np.where(ab2 > 0, ab2, 1), 0, 1)
            dist = np.linalg.norm(A + ab * t[:, None] - tip, axis=1)
        else:
            rel = km.follow_difference(tip - A, rotary=km.follow_rotary(self._follow_letters))
            t = np.clip(np.einsum("ij,ij->i", rel, ab) / np.where(ab2 > 0, ab2, 1), 0, 1)
            dist = np.linalg.norm(ab * t[:, None] - rel, axis=1)
        return a, dist, t, end

    @staticmethod
    def _first_near(window, lo=None, hi=None, nearest=False):
        """Of a window's pieces (_window) - of those from pose lo to pose hi where given - the
        first place along the path that the tool is at within the tolerance: the first stretch
        of such pieces, and in it the nearest (of equally near ones the first, FOLLOW_TIE).
        nearest: the nearest of all of them instead, as release 0.1.2 takes the nearest piece
        of the status's line - a helix whose turns lie closer together than the tolerance is one
        line, and the tool is on the turn it is nearest to.
        (piece, fraction along it), or None."""
        if window is None:
            return None
        a, dist, t, _ = window
        i0 = 0 if lo is None else max(lo - a, 0)
        i1 = len(dist) if hi is None else min(hi - a, len(dist))
        near = dist[i0:i1] <= TOOL_ON_PATH_TOL_INCH
        if not near.any():
            return None
        i, j = i0, i1
        if not nearest:
            i = i0 + int(np.argmax(near))
            j = i + int(np.argmin(near[i - i0:])) if not near[i - i0:].all() else i1
        k = i + int(np.argmax(dist[i:j] <= dist[i:j].min() + FOLLOW_TIE))
        return a + k, float(t[k])

    def _reach_of(self):
        """How far along the path from the place the tool was last found at (_found) the machine
        can have come: (that place as a way along the path, the inches from there) - the way
        the statuses since show (_travelled), REACH_FACTOR times over, and REACH_ALLOWANCE_INCH."""
        piece, fraction = self._found
        way = self._way_to()
        end = min(piece + 1, len(way) - 1)                     # (a path of one pose has no piece)
        return way[piece] + fraction * (way[end] - way[piece]), REACH_ALLOWANCE_INCH + REACH_FACTOR * self._way

    def _reachable(self, tip):
        """Under the reach rule: the pieces the tool can be on (_window) - from the one it was
        last found on in this run (_found; the tool does not go back along the path) as far as
        the machine can have come since (_reach_of).  None before the tool has been found."""
        if self._found is None:
            return None
        return self._window(tip, self._found[0], *self._reach_of())

    def _ahead(self, first, tip, within):
        """The look-ahead under the reach rule (_reach): the piece the tool is on when it is not
        on the status's line, whose first pose is first - (piece, fraction along it), or None.
        within: the pieces it can be on (_reachable).
        The released look-ahead takes the nearest piece within the tolerance among the 600 poses
        from the status's line on.  A program that passes a place twice - a roughing's strokes
        and the contour that joins their ends - has two pieces there, and when the status's line
        runs ahead of the tool (LinuxCNC names the next line while the tool is on the one
        before) the piece the tool is on lies in front of that window and the later one inside
        it: the cut ran ahead to the later pass.  So here a piece is taken only where the tool
        can be: from the place it was last found at on, no further along the path than the
        machine can have come since, and of the pieces within the tolerance the first place
        along the path (_first_near).
        Before the tool has been found in a run, the pieces begin at the line before the
        status's line, and the way counts from the run's first status.  And where the machine
        can have come further than LOOKAHEAD_POSES from where the tool was found - a tool that
        was off the path for long - the pieces from that line on are looked at too, as far as
        it can be."""
        lines = self._lines
        start = max(first - 1, 0)                              # the pose the status's line begins at
        back = max(start - LOOKAHEAD_POSES, 0)
        other = np.nonzero(lines[back:start] != lines[start])[0]
        a = back + int(other[-1]) if len(other) else back      # ... and the one the line before it begins at
        if within is None:
            return self._first_near(self._window(tip, a, self._way_to()[a], REACH_ALLOWANCE_INCH + REACH_FACTOR * self._way))
        on = self._first_near(within)
        if on is None and within[3] >= within[0] + LOOKAHEAD_POSES:
            on = self._first_near(self._window(tip, max(a, within[0] + LOOKAHEAD_POSES), *self._reach_of()))
        return on

    # -- a run corrects the kinematics types (design-model.md, 4.5) ---------------

    def _moves_done(self, done):
        """done, less the poses at its end that the tool only stands at in front of a move (the
        pose a change of type adds, a jump, dwell or tool change record) while that move has not
        begun: on a machine whose kinematics can change their type such poses are done with the
        move's first piece.  A change that only the machine shows is laid in front of them, and
        what is mapped again from there (_exchange) is then never a pose the engine has cut."""
        typed, poses = self._typed, self._poses
        n = len(poses)
        while self._done < done < n and (poses.switch[done - 1] or not typed.drawn[poses.vertex[done - 1]]):
            done -= 1
        return done

    def _unbegun(self):
        """(the first move of the program the machine had not begun at the follower's last call,
        the vertex its boundary lies in front of: its own first one, or the first record in front
        of it).  Not begun: no piece of it is done, and it is behind the move the status's line
        was last found in - where the tool is on no piece (another work offset than at the load)
        the cut stands at that line's first pose while the machine makes its move."""
        typed, poses = self._typed, self._poses
        i = self._done - 1
        while i >= 0 and (poses.switch[i] or not typed.drawn[poses.vertex[i]]):
            i -= 1
        move = int(typed.moves[poses.vertex[i]]) + 1 if i >= 0 else 0
        if self._line_seen:
            move = max(move, int(typed.moves[poses.vertex[min(self._line_at, len(poses) - 1)]]) + 1)
        return move, int(np.searchsorted(typed.moves, move))

    def _told_type(self, v):
        """The kinematics type vertex v is mapped under now; -1 where the text does not tell it."""
        numbers = self._poses.numbers
        number = int(numbers[v]) if numbers is not None else -1
        return self._mapped[0] if number < 0 and self._typed.timeline is None else number

    def _line_move(self, stat, k):
        """The move the machine is in by the status's line, looked for among the poses from k on
        under the guard on line numbers: where they go back on the way there the line is believed
        only with the tool on its pieces.  None where it is not found so, and while the status
        still has the line of the run before."""
        lines, n = self._lines, len(self._lines)
        ml = int(getattr(stat, "motion_line", 0) or 0)
        if ml <= 0 or ml == self._ignore_line:
            return None
        hits = np.nonzero(lines[k:] == ml)[0]
        if not len(hits):
            return None
        first = last = k + int(hits[0])
        while last + 1 < n and lines[last + 1] == ml:
            last += 1
        tip = self._tip(stat)
        if km.lines_go_back(lines, max(self._done - 1, 0), first) and (
                tip is None or not self._tool_on(max(first - 1, 0), last, tip)):
            return None
        return int(self._typed.moves[self._poses.vertex[first]])

    def _by_text(self, d):
        """The kinematics type the program's text tells for vertex d (-1: it does not); a program
        whose text was not walked is of the type in force at its load."""
        timeline = self._typed.timeline
        return self._mapped[0] if timeline is None else int(timeline.numbers[d])

    def _correct(self, stat):
        """A run corrects what the program's text could not tell of the kinematics type
        (design-model.md, 4.5), on a machine whose kinematics can change it.  Called before the
        run is followed; True when poses were exchanged.

        The machine changes its type between two moves, and the candidates are the moves from
        the first one no piece of which is done (_unbegun) to the one the status's line is in
        (_line_move; the first alone where the line does not say).
        - The type in force is another than at the call before: the change lies in front of one
          of the candidates, or behind the last of them - the status has a move's line until the
          next move begins, so the machine may stand at that move's end with the change made.
          If the program is mapped under the new type at one of these places, the text had it
          right.  Otherwise the change is laid behind the move of the status's line where the
          machine stands there (the status's queue is empty); else in front of the only
          candidate; of several, in front of the one where the text has a change it could not
          be sure of, else of the first - the moves between that place and the true one, at
          most what the machine does between two calls, are then cut under the neighbouring type.
        - No change was seen, and the status's line is in a move the program has under another
          type, or under none: the text (or an earlier run, _learn) has a change there that the
          machine did not make.  The machine's type is laid in front of the first candidate
          from which the program is mapped so.  Where nothing of the run is cut yet, the run may
          have begun behind that change (a run from a line): the picture follows the machine,
          but it is this run's alone - not kept for the program's next load, and not said.
        - A stretch whose type the text does not tell takes the type in force when the cut
          comes to its first move, whatever an earlier run showed there; should the machine
          change its type at that place, that is a change as above.
        From the place found the program takes the machine's type (_learn).  Where neither the
        status nor HAL tells the type in force, the program's text is all there is: nothing is
        corrected."""
        typed, keep = self._typed, True
        number = self.source.live(stat)[0]
        if not self.source.type_read:
            typed.live = None
            return False
        was, typed.live = typed.live, number
        move, b = self._unbegun()
        if b >= len(typed.lines):
            return False                                       # the program's last move is under way

        def boundary(m):
            return int(np.searchsorted(typed.moves, m))

        def told(m):
            return self._told_type(typed.first_drawn(boundary(m)))

        def passed(m):
            """The types the text's sure switches put the machine on, one after the other, on the way into move m
            (kmotion_machine.Timeline.through, of the records in front of the move and of its first vertex)."""
            through = getattr(typed.timeline, "through", None)
            if not through:
                return ()
            first = boundary(m)
            return [t for v in range(first, min(typed.first_drawn(first), len(through) - 1) + 1) for t in through[v]]
        at = self._line_move(stat, self._poses.first_pose(b))
        if at is not None and at < move:
            at = None
        if was is not None and number != was:
            candidates = range(move, (move if at is None else at) + 1)
            # behind the last candidate too, also where the status's line names no move: the first move that has not
            # begun may be made already (a short one, between two polls of the status) or be none the machine makes
            behind = min(candidates[-1] + 1, int(typed.moves[-1]))
            if any(told(m) == number for m in range(move, behind + 1)):
                return False
            # the machine is on a type the text passes through on the way into one of these moves, between two of its
            # switches (xyzab-tdr-demo.ngc opened on tip coordinates: M429, G10 L20, M428 before the first move): the
            # text has it right; the next call sees the type the move is made on
            if any(number in passed(m) for m in range(move, behind + 1)):
                return False
            if at is not None and int(getattr(stat, "queue", 1) or 0) == 0:
                if behind == at:
                    return False                               # behind the program's last move
                m = behind
            else:
                unsure = [m for m in candidates if told(m) < 0 or typed.unsure(typed.first_drawn(boundary(m)))]
                m = unsure[0] if unsure else move
        elif at is not None and told(at) != number:
            m, other = at, told(at)
            while m > move and told(m - 1) == other:
                m -= 1
            # nothing of this run is cut yet: it may have begun behind the change (a run from a line, where LinuxCNC
            # throws away what the main program's lines in front of it produce).  That is no change of the program's
            keep = self._done > 0 or other < 0
        elif told(move) != number and self._by_text(typed.first_drawn(b)) < 0:
            m = move
        else:
            return False
        b = boundary(m)
        return self._learn(b, typed.first_drawn(b), number, stat, keep)

    def _learn(self, b, d, number, stat, keep=True):
        """From the boundary in front of vertex b the machine is on kinematics type `number` (d: the
        first vertex of the move behind it): the program takes it from there to the text's next
        plain change (kmotion_machine.Timeline.learn), its poses from there on are mapped again
        (_exchange), and it is kept for the program's next load in this session.  What is learned
        at a boundary takes the place of what was learned there before; if the text and the rest
        say the same of that place by themselves, nothing is kept for it.  Message 6 waits until
        the cut goes into the move (_say_learned): for an instant between two changes the
        machine may be on a type under which it does not move.
        keep False: it is this run's alone (TypedProgram.once) - neither kept for the next load
        nor said."""
        typed = self._typed
        was, kept = self._told_type(d), (dict(typed.learned), dict(typed.unsaid), set(typed.once))
        typed.learned.pop(b, None)
        typed.unsaid.pop(b, None)
        typed.once.discard(b)
        typed.plan.learned = sorted(typed.learned.items()) or None
        if typed.number_at(d, self._mapped[0]) != number:
            typed.learned[b] = number
            typed.plan.learned = sorted(typed.learned.items())
            if not keep:
                typed.once.add(b)
        self._learned[typed.key] = typed.kept()
        line = int(typed.lines[d])
        if keep and not typed.unread and self._by_text(d) >= 0 and b in typed.learned:
            typed.unsaid[b] = line                             # not where the text told no type: that was said at the load
        log.info("run: the machine is on kinematics type %d in front of line %d (vertex %d), where the program was mapped under %s: "
                 "from there on it is mapped again (learned: %s)%s", number, line, b,
                 "type %d" % was if was >= 0 else "none, the text not telling it", sorted(typed.learned.items()),
                 "" if keep else "; nothing of this run is cut yet, it may have begun behind a change of the text: this run's alone")
        try:
            self._exchange(b, stat)
        except Exception:                                      # the poses stay as they were: so does what is kept of them
            typed.learned, typed.unsaid, typed.once = kept
            typed.plan.learned = sorted(typed.learned.items()) or None
            self._learned[typed.key] = typed.kept()
            raise
        return True

    def _exchange(self, b, stat):
        """The poses of the vertices from b on mapped again under the plan as it is now
        (kmotion_machine.map_tail) and exchanged for the ones there were: in the engine, which has
        cut none of them (_moves_done) and so cuts nothing again, and in the arrays the run is
        followed with and the executed path is drawn from.  The pose indices before them stay."""
        typed, old = self._typed, self._poses
        tail = km.map_tail(typed.plan, typed.rec, typed.flags, typed.offsets, typed.lines, typed.kinds, b,
                           status=machine_point(stat, self.settings.scale)[0])
        k = old.first_pose(b)

        def join(before, behind):
            return np.concatenate([before[:k], behind])

        def directions(poses):
            return np.tile(np.float32([0.0, 0.0, 1.0]), (len(poses), 1)) if poses.directions is None else poses.directions
        tilted = old.directions is not None or tail.directions is not None
        poses = km.Poses(join(old.status, tail.status), join(old.tips, tail.tips),
                         join(directions(old), directions(tail)) if tilted else None, join(old.made, tail.flags),
                         join(old.vertex, tail.vertex), join(old.follow, tail.follow),
                         np.concatenate([old.known[:b], tail.known[b:]]), join(old.switch, tail.switch),
                         tail.stretches, tail.modes, tail.numbers)
        poses.tool_index = typed.tool_index
        # the rule for the start of a program (start_flags) is laid on the poses as they are now.  A tail begins
        # behind a move (kmotion_machine.move_numbers) or is the whole program: with the first move in it, its start
        # is in it too, and the tool's tip there may be another under these coordinates.  The poses in front of the
        # tail keep the flags the engine has for them
        first = first_move(typed.flags)
        poses.made = poses.flags
        poses.flags, standing, uncut = start_flags(poses.made, poses.vertex, first, poses.tips, self._box, poses.switch,
                                                   lambda: move_end(typed.moves, first))
        poses.flags[:k] = old.flags[:k]
        tips, tools = np.ascontiguousarray(tail.tips), np.ascontiguousarray(typed.tool_index[tail.vertex])
        self.stock.set_pose_count(k)                           # the arrays are made: now the engine, then the follower
        self.stock.add_poses(tips, tools, np.ascontiguousarray(engine_flags(poses.flags, uncut)[k:]), tail.directions)
        if first is not None and old.first_pose(first) >= k:
            _log_start(typed.lines[poses.vertex], poses.vertex, poses.tips, poses.flags, first, standing, uncut)
        self._poses = poses
        self._lines, self._tips, self._flags = typed.lines[poses.vertex], poses.status_tips(), poses.flags
        self._follow_path = poses.follow
        self._frontier = min(self._frontier, (max(k - 1, 0), 0.0))
        self._line_at = min(self._line_at, k)
        if self._found is not None and self._found[0] >= max(k - 1, 0):
            self._found = None                                 # found on a piece that is another one now
        self._path_version += 1                                # the executed path's buffer is made again
        log.info("run: %d poses from pose %d on exchanged for %d (vertices %d to %d), %d done", len(old) - k, k, len(tail), b,
                 len(typed.lines) - 1, self._done)
        try:
            self._say_stretches(self._program_key[0], b)
        except Exception:
            self._log_once("stretches", "what is to be said of the stretches that are not cut")

    def _say_learned(self):
        """Message 6 (design-model.md, 3.3), once a program: the cut has gone into a move behind a
        change of the kinematics type that only the machine showed."""
        typed = self._typed
        for b, line in sorted(typed.unsaid.items()):
            if self._done > self._poses.first_pose(typed.first_drawn(b)):
                del typed.unsaid[b]
                self._tell(TYPE_BY_RUN % line, ("type by run", self._program_key[0]))

    @property
    def frontier(self):
        """How far along the path the run has come: (segments, fraction) - the whole segments
        executed (segment i joins pose i to pose i + 1) and how far along the next one the tool is."""
        return self._frontier

    def frontier_point(self):
        """Where on the path the run has come to - the end of the executed path - or None before it
        has moved."""
        segments, f = self._frontier
        tips = self._tips
        if tips is None or len(tips) == 0 or (segments == 0 and f <= 0):
            return None
        if segments + 1 >= len(tips):
            return tips[-1]
        a, b = tips[segments], tips[segments + 1]
        return a + f * (b - a)

    def _follow(self, stat):
        """The run as the status tells it: True when the engine was told something."""
        if not self.settings.follow or self._lines is None:
            return False
        told = False
        running = self._run_on(stat)
        if running and not self._running and self._canon is not None and self._spindle_changed(stat):
            # the run begins with another tool in the spindle than the program was given with
            log.info("run started with tool %s in the spindle (%d when the program was given): given again",
                     getattr(stat, "tool_in_spindle", "?"), self._spindle_tool)
            self.load_program(self._canon, stat, again=True)   # ... which starts the run and follows it
            return True
        if running and not self._running and self._canon is not None and self._type_changed(stat):
            # ... or with the machine on another kind of coordinates (a run before it left it there)
            log.info("run started on kinematics type %d (%s when the program was given): given again",
                     self.source.type, self._mapped[0])
            self.load_program(self._canon, stat, again=True)
            return True
        if running and not self._running:
            self._start_run(stat)
            log.info("run started (the status still at line %s): the Stock is uncut again", getattr(stat, "motion_line", "?"))
            told = True
        if running:
            if self._typed is not None:                        # the kinematics type in force, before the run is followed
                try:
                    told = self._correct(stat) or told
                except Exception:
                    self._log_once("correct", "a run's correction of the kinematics types (the run is followed as the program is mapped)")
            done, front = self._progress(stat)
            if self._typed is not None:
                done = self._moves_done(done)
            if front != self._frontier:
                self._frontier = front                         # the executed path grew: draw again
                told = True
            if done > self._done:
                self._done = done
                self.stock.cut_to(done)
                told = True
            if self._typed is not None and self._typed.unsaid:
                self._say_learned()
            # the program read to its end (task clears the line numbers there and reports the
            # interpreter waiting for the last moves): the run that ends now has completed, not been
            # stopped. An abort clears the lines too, with the interpreter idle
            if (self._done > 0 and not self._eof and int(getattr(stat, "motion_line", 0) or 0) == 0
                    and int(getattr(stat, "read_line", 1) or 0) == 0
                    and getattr(stat, "interp_state", None) == linuxcnc.INTERP_WAITING):
                self._eof = True
        elif self._running and self._run_held(stat):
            self._seen = None                                  # paused, the GUI in manual (a jog): the run stands, and its time is no way
        elif self._running:
            self._end_run(stat)
            told = True
        return told

    def tick(self):
        """Called on a timer by install(): True when the picture should be drawn again (the
        engine is cutting, has meshes waiting to be drawn, or the run changed).  The run is followed here
        too, not only when the GUI redraws: a run that ends, or is refused before it moves,
        changes nothing a GUI redraws on, and the Stock would stay as it was."""
        told = False
        self._ticks += 1
        if self._ticks % 10 == 0 and self.images.changed():
            told = self.refeed("the tool table or the tool images table changed") or told
        if self.settings.rotary and self._stat is not None:
            told = self._watch_machine(self._stat) or told
        if self._stat is not None:
            # another tool put in the spindle while the program waits (an MDI M6): what it cuts
            # before its first tool change is cut with that one.  After a run the Stock stays as the
            # run left it, and the next start gives the program again (_follow)
            if (self._canon is not None and not self._running and not self._ran and not self._run_on(self._stat)
                    and self._spindle_changed(self._stat)):
                log.info("tool %s in the spindle (%d when the program was given): given again",
                         getattr(self._stat, "tool_in_spindle", "?"), self._spindle_tool)
                self.load_program(self._canon, self._stat, again=True)
                told = True
            told = self._follow(self._stat) or told
        while self._notices and self.notify is not None:
            message = self._notices.pop(0)
            try:
                self.notify(message)
            except Exception:
                log.exception("the notice %r", message)
        busy = self.stock.busy()
        pending = self.stock.pending() > 0                     # meshes handed over since the last frame
        if self._was_busy and not busy:
            try:
                st = self.stock.stats()
                log.info("engine idle: %d poses cut, lattice %s (step %.4g), %.0f triangles, %.1f MB, volume %.4f, failed %s, %d meshes waiting",
                         st["applied"], st["nodes"], st["step"][0], st["triangles"], st["bytes"] / 1e6, st["volume"][2],
                         self.stock.failed(), self.stock.pending())
            except Exception:
                log.exception("stats")
        again = busy or self._was_busy or told or pending
        self._was_busy = busy
        return again

    def _watch_machine(self, stat):
        """The machine model and the kinematics type between frames (tick); True when the picture
        is to be drawn again.
        Every tenth call - once a second - the model is made again, a kinematics module's from
        its pins as they are then.  When it has changed the program is given again, once the pins
        stand (MachineSource.settled); a run and the moments after it are left alone (load_program
        keeps the poses then), so a change during a run takes effect at its end.
        Every call the kinematics type in force is read, and a change is drawn at once.  A
        program that waits for its first run and was mapped under the other kind of coordinates
        is given again once the machine stands on the new type; one that has run stays as its run
        left it and is given again at its next start (_follow), as with another tool in the
        spindle."""
        told = False
        if self._ticks % 10 == 0:
            try:
                if self.source.refresh(stat):
                    self._model_changed = told = True
            except Exception:
                self._log_once("model", "the machine model (kept as it was)")
        idle = not self._running and time.time() - self._ended_at >= 2.0
        if self._model_changed and idle and self.source.settled():
            self._model_changed = False
            told = self.refeed("the machine model changed") or told
        try:
            now = self.source.live(stat)
        except Exception:
            self._log_once("type", "the kinematics type in force (taken as it was)")
            return told
        stood, self._type_at_tick = now == self._type_at_tick, now
        if not stood:
            told = True                                        # the Stock and the tool stand otherwise now
        elif (idle and not self._ran and self._canon is not None and not self._run_on(stat) and self.stands(stat)
              and self._type_changed(stat, now[1])):
            told = self.refeed("the kinematics type is %d now, %s when the program was given" % (now[0], self._mapped[0])) or told
        self._say_machine()
        return told

    # -- drawing --------------------------------------------------------------

    @contextmanager
    def scope(self, ctx):
        glEnable(GL_POLYGON_OFFSET_FILL)
        glPolygonOffset(0.0, 1.0)
        glDisable(GL_CULL_FACE)
        try:
            yield
        finally:
            glEnable(GL_CULL_FACE)
            glDisable(GL_POLYGON_OFFSET_FILL)

    def invalidate(self):
        """The GL context is new: forget the buffers and ask for the surface again."""
        self._delete_slots()
        self._shader = None
        self._generation = None
        self.stock.republish()

    def _ensure_shader(self, caps):
        if self._shader is None:
            self._shader = glcanon_gl.ShaderProgram(VERTEX_SHADER, FRAGMENT_SHADER, caps)
        return self._shader

    def _delete_slots(self):
        for slot in list(self._slots.values()):
            self._delete_slot(slot)
        self._slots.clear()

    @staticmethod
    def _delete_slot(slot):
        vao, vbo, ebo, _count = slot
        try:
            glDeleteVertexArrays(1, [vao])
            glDeleteBuffers(2, [vbo, ebo])
        except Exception:
            pass

    def _upload(self):
        """Take the meshes the engine has changed since the last frame into GL buffers.  Raw GL
        calls: the renderer's buffer helper takes a plain array as float32, and these are 20 byte
        records and 16 bit indices."""
        gen = self.stock.generation()
        if gen != self._generation:
            self._delete_slots()
            self._generation = gen
        taken = 0
        for index, verts, tris in self.stock.take_meshes():
            taken += 1
            old = self._slots.pop(index, None)
            if old is not None:
                self._delete_slot(old)
            if len(tris) == 0:
                continue
            vbytes = np.ascontiguousarray(verts, dtype=np.uint8)
            ibytes = np.ascontiguousarray(tris, dtype=np.uint16)
            vao = glGenVertexArrays(1)
            vbo, ebo = glGenBuffers(2)
            glBindVertexArray(vao)
            glBindBuffer(GL_ARRAY_BUFFER, vbo)
            glBufferData(GL_ARRAY_BUFFER, vbytes.nbytes, vbytes, GL_STATIC_DRAW)
            glEnableVertexAttribArray(0)
            glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, VERTEX_BYTES, ctypes.c_void_p(0))
            glEnableVertexAttribArray(1)
            glVertexAttribPointer(1, 1, GL_FLOAT, GL_FALSE, VERTEX_BYTES, ctypes.c_void_p(12))
            glEnableVertexAttribArray(2)
            glVertexAttribPointer(2, 4, GL_INT_2_10_10_10_REV, GL_TRUE, VERTEX_BYTES, ctypes.c_void_p(16))
            glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, ebo)
            glBufferData(GL_ELEMENT_ARRAY_BUFFER, ibytes.nbytes, ibytes, GL_STATIC_DRAW)
            glBindVertexArray(0)
            glBindBuffer(GL_ARRAY_BUFFER, 0)
            glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0)
            self._slots[index] = (vao, vbo, ebo, len(ibytes))
            if _debug_file:
                v = np.frombuffer(vbytes.tobytes(), dtype=np.dtype([("xyz", np.float32, 3), ("kind", np.float32), ("dir", np.uint32)]))
                _debug("slot %d: %d vertices, %d indices (max %d), xyz min %s max %s, kinds %s" % (
                    index, len(v), len(ibytes), int(ibytes.max()), v["xyz"].min(axis=0), v["xyz"].max(axis=0),
                    sorted(set(np.round(v["kind"]).astype(int).tolist()))))

    @staticmethod
    def push_distance(projection, modelview, height, line_width):
        """How far back the Stock goes, in world units, so that path lines of this width drawn at
        the surface show on it: 1.5 line widths, as a distance at the Stock.  KMotionCNC pulls the
        lines nearer by the same amount (Path3d.cpp)."""
        p = np.asarray(projection, dtype=np.float64)
        mv = np.asarray(modelview, dtype=np.float64)
        height = max(float(height), 1.0)
        if abs(p[3, 2]) > 0.5:                                 # perspective: units per pixel grow with the distance
            dist = abs(p[3, 3]) + abs(mv[2, 3])                # (glnav folds the eye's distance into the projection)
            per_pixel = 2.0 * max(dist, 1e-6) / (abs(p[1, 1]) * height)
        else:                                                  # orthographic
            per_pixel = 2.0 / (abs(p[1, 1]) * height)
        return 1.5 * line_width * per_pixel

    def sync(self, ctx):
        """The program and the run as the frame has them, and the frame's sample of the live pose.
        draw() does this, and so does DonePathPart's: with the Stock hidden by its toggle the run
        is still followed."""
        self._stat = ctx.stat
        self._units(ctx.stat)
        if ctx.canon is not self._canon:
            self.load_program(ctx.canon, ctx.stat)
        try:
            self._follow(ctx.stat)
        except Exception:                                      # a frame is drawn all the same
            self._log_once("follow", "following the run")
        self.live(ctx)

    def stock_matrix(self):
        """Where the Stock stands in the drawn frame, by the frame's sample of the live pose: the
        4x4 (inches) that takes a point of the frame of the work, in which the engine cuts and
        the block is a box, to where the table has turned it on the machine.  None where the
        Stock stands still: X Y Z are the tool tip on the work, the machine has no table, the
        status does not say where the machine stands, or the program loaded was cut without the
        machine model, as release 0.1.2 cut it (load_program): its cut was made standing still
        and lies on LinuxCNC's lines only so."""
        live = self._live
        try:
            machine = self.source.machine
            if live is None or live.mode != km.SLIDES or not machine.table or (self._lines is not None and self._poses is None):
                return None
            return machine.work_to_machine(live.angles)
        except Exception:
            self._log_once("matrix", "the Stock's place on the table (drawn as it stands with the table at zero)")
            return None

    def _log_once(self, key, what):
        """An exception inside a frame: logged, once for each place (a frame comes many times a second)."""
        if key not in self._logged:
            self._logged.add(key)
            log.exception("%s", what)

    def live(self, ctx):
        """The frame's one sample of where the machine stands (a LivePose, or None for a status
        that does not say).  The Stock, LinuxCNC's WORKPIECE outline and the tool are all drawn
        from it, whichever of their parts asks first, so they cannot disagree by a step of the
        position logger.  A frame is known by its context: LinuxCNC makes a new one for every
        redraw (should one be used again, the sample is taken anew after a fifth of a second).
        None on a machine without rotary axes: nothing turns there."""
        if not self.settings.rotary:
            return None
        now = time.monotonic()
        if ctx is self._live_frame and now - self._live_at < 0.2:
            return self._live
        self._live_frame, self._live_at, self._live = ctx, now, None
        try:
            self._live = self._sample(ctx)
        except Exception:
            self._log_once("live", "the live pose")
        return self._live

    def _sample(self, ctx):
        """The live pose.  From the position logger where the frame has one, as LinuxCNC's tool
        marker is: x y z rx ry rz are the commanded position less the tool offset with A, MINUS B
        and C, so the joints' angles are rx, -ry and rz plus the tool offset's a b c.  Else from
        the status's position; None where it has neither.
        The logger's NEWEST point is taken, last(False).  LinuxCNC's own marker asks for the last
        point the backplot has drawn (last(True)), and it draws after the backplot; the Stock's
        parts draw before it, where that point is still the one of the redraw before - a whole
        redraw behind the trail wherever the path is not straight."""
        stat = ctx.stat
        k = self.settings.scale
        offset = [float(v) for v in (getattr(stat, "tool_offset", None) or ())][:9]
        offset += [0.0] * (9 - len(offset))
        position = getattr(stat, "position", None)
        position = None if position is None else [float(v) for v in position][:9]
        lp = getattr(ctx, "lp", None)
        last = lp.last(False) if lp is not None else None
        if last is not None and len(last) >= 6:
            logger = tuple(float(v) for v in last[:6])
            angles = {"A": logger[3] + offset[3], "B": -logger[4] + offset[4], "C": logger[5] + offset[5]}
        elif position is not None and len(position) >= 6:
            logger = None
            angles = dict(zip("ABC", position[3:6]))
        else:
            return None
        strokes = dict(zip("UVW", [v * k for v in position[6:9]] if position is not None and len(position) >= 9 else [0.0] * 3))
        kins_type, mode = self.source.live(stat)
        return LivePose(logger, angles, strokes, tuple(v * k for v in offset[:3]), kins_type, mode)

    def draw(self, ctx):
        self.sync(ctx)
        before = len(self._slots)
        self._upload()
        self._frames = getattr(self, "_frames", 0) + 1
        if len(self._slots) != before or self._frames in (1, 10, 100):
            log.info("frame %d: %d meshes drawn (generation %s)", self._frames, len(self._slots), self._generation)
        if not self._slots:
            return
        shader = self._ensure_shader(ctx.caps)
        cam = np.asarray(ctx.mv.top(), dtype=np.float64)
        proj = np.asarray(ctx.mv.projection, dtype=np.float64)
        push = self.push_distance(proj, cam, ctx.height, self.settings.line_width)    # by the camera alone
        # the meshes stay in the frame of the work, as the engine made them: where the work turns
        # on a table the Stock is drawn turned with it, and nothing is uploaded again
        placed = self.stock_matrix()
        mv = cam if placed is None else cam @ placed
        m3 = mv[:3, :3]
        try:
            normal = np.linalg.inv(m3).T
        except np.linalg.LinAlgError:
            normal = np.identity(3)
        away = -mv[2, :3]
        away = away / (np.linalg.norm(away) or 1.0)
        if _debug_file and not getattr(self, "_debug_frames", 0) % 50:
            _debug("frame: height %s, push %g along %s\n  mv %s\n  proj %s" % (ctx.height, push, away.round(3).tolist(), mv.tolist(), proj.tolist()))
        if _debug_file and not getattr(self, "_debug_frames", 0) % 10:
            _debug("state %.1f: generation %s, %d slots, poses %d, running %s, done %d, busy %s" % (
                time.time() % 1000, self._generation, len(self._slots), self.stock.nb_poses(), self._running, self._done, self.stock.busy()))
        self._debug_frames = getattr(self, "_debug_frames", 0) + 1
        shader.use()
        shader.set_mat4("u_mvp", proj @ mv)
        shader.set_mat4("u_mv", mv)
        glUniformMatrix3fv(shader.uniform("u_normal"), 1, GL_TRUE, np.ascontiguousarray(normal, dtype=np.float32))
        glUniform3f(shader.uniform("u_away"), *away)
        glUniform1f(shader.uniform("u_push"), float(push))
        glUniform3f(shader.uniform("u_light"), *LIGHT)
        glUniform3f(shader.uniform("u_grey"), *GREY)
        glUniform3f(shader.uniform("u_blue"), *BLUE)
        glUniform3f(shader.uniform("u_red"), *RED)
        for vao, _vbo, _ebo, count in self._slots.values():
            glBindVertexArray(vao)
            glDrawElements(GL_TRIANGLES, count, GL_UNSIGNED_SHORT, None)
        glBindVertexArray(0)
        glUseProgram(0)

    def refeed(self, why=""):
        """The tool images may have changed: read the tables again, forget the image files the engine
        has read, and give the program to the engine once more.  True when a program was given."""
        self.images.reload()
        self.stock.forget_tool_images()
        log.info("tools read again (%s): table %s, TOOL_IMAGES %s", why, self.images.from_table, self.images.by_number)
        if self._canon is None or self._stat is None:
            return False
        self.load_program(self._canon, self._stat)
        return True

    # -- for a GUI's buttons -----------------------------------------------------

    def set_visible(self, on):
        self.visible = bool(on)

    def save(self, file, wait=6):
        """Save the Stock as it is cut now (None, or what went wrong)."""
        return self.stock.save(file, wait)

    def load(self, file):
        """A Stock file in place of the Stock: every path cuts into it from now on."""
        err, lo, hi, res = self.stock.load(file)
        if not err:
            self._loaded = True
            self._box = (lo, hi)
        return err

    def unload(self):
        self.stock.unload()
        self._loaded = False
        self._box = None
        if self._canon is not None:
            self._define(stock_box(self._canon, self.settings))


# ---------------------------------------------------------------------------- the executed path

class DonePathPart(glcanon_scene.Part):
    """The executed path: the part of the program's path the run has come to, drawn over the
    program's lines (after the program and its highlight in the scene) from the Stock's poses and
    its frontier - the path's own geometry, not samples of the position, so a stall of the status
    pauses it instead of cutting across what was missed.  Feeds in the live plot's feed colour,
    rapids in its traverse colour (the GUI's backplotfeed and backplottraverse), a little wider than
    the program's lines, at their depth with the live plot's bias so that it wins the tie.

    The whole path sits in one buffer in path order, as GL_LINES in the renderer's per-vertex-colour
    layout (done_path_vertices), made when the program or the colours change.  A frame draws its
    first segments, as many as the frontier says, through the renderer's line shader - or, where the
    driver refused the width, its quad-expanding one, the buffer bound as endpoint pairs, as the
    renderer draws its own wide lines - and the piece the tool is on up to the tool as a two point
    line of its own."""

    def __init__(self, stock):
        self.stock = stock
        self._buffer = None                                    # glcanon_gl.GLBuffer: the segments
        self._vao = None                                       # ... as GL_LINES
        self._wide_vao = None                                  # ... as endpoint pairs, one instance a segment
        self._wide_first = 0                                   # ... from this segment on
        self._segments = 0
        self._version = None                                   # (the Stock's program, the colours) the buffer holds

    @contextmanager
    def scope(self, ctx):
        glDepthFunc(GL_LEQUAL)
        glcanon_gl.set_line_width(DONE_PATH_WIDTH)
        try:
            yield
        finally:
            glUseProgram(0)
            glBindVertexArray(0)
            glcanon_gl.set_line_width(1.0)
            glDepthFunc(GL_LESS)

    def invalidate(self):
        """The GL context is new: forget the buffer."""
        self._delete()

    def _delete(self):
        for obj in (self._vao, self._wide_vao, self._buffer):
            if obj is not None:
                try:
                    obj.delete()
                except Exception:
                    pass
        self._vao = self._wide_vao = self._buffer = None
        self._segments = 0
        self._version = None

    @staticmethod
    def colours(colors):
        """(feed, rapid) as rgba from the GUI's colour table: the live plot's colours, opaque."""
        return (tuple(colors.get("backplotfeed", DONE_FEED))[:3] + (1.0,),
                tuple(colors.get("backplottraverse", DONE_RAPID))[:3] + (1.0,))

    def _ensure(self, ctx):
        """The buffer holding the program's path, made again when the program or the colours changed."""
        stock = self.stock
        colours = self.colours(ctx.colors)
        version = (stock._path_version, colours)
        if version == self._version:
            return
        self._delete()
        self._version = version
        if stock._tips is None or len(stock._tips) < 2:
            return
        verts = done_path_vertices(stock._tips, stock._flags, *colours)
        self._buffer = glcanon_gl.GLBuffer()
        self._buffer.set_data(verts)
        self._vao = glcanon_gl.VertexArray()
        self._vao.configure(self._buffer)
        self._segments = len(verts) // 2
        log.info("executed path: %d segments in the buffer", self._segments)

    def _wide(self, first=0):
        """The buffer as segment endpoint pairs for the quad-expanding shader, from segment first
        on: bound twice, a vertex apart, one instance a segment (as glcanon_gl.CategoryBuffers
        presents its own)."""
        if self._wide_vao is None or self._wide_first != first:
            if self._wide_vao is not None:
                self._wide_vao.delete()
            self._wide_vao = glcanon_gl.VertexArray()
            self._wide_first = first
            step = 2 * glcanon_gl.VERTEX_STRIDE
            self._wide_vao.configure(self._buffer, glcanon_gl.WIDE_LINE_A_ATTRIBUTES, step, divisor=1, base=first * step)
            self._wide_vao.configure(self._buffer, glcanon_gl.WIDE_LINE_B_ATTRIBUTES, step, divisor=1,
                                     base=first * step + glcanon_gl.VERTEX_STRIDE)
        return self._wide_vao

    @staticmethod
    def mvp(ctx):
        """The frame's MVP with the live plot's small eye space bias toward the viewer
        (glcanon_scene.BackplotPart.mvp), so that the path wins the depth tie with the program's lines."""
        bias = np.identity(4)
        bias[2, 3] = 0.003
        return ctx.mv.projection @ bias @ ctx.mv.top()

    def draw(self, ctx):
        stock = self.stock
        stock.sync(ctx)
        self._ensure(ctx)
        first, segments, fraction = stock.executed_range()
        n = min(segments, self._segments)
        first = min(first, n)
        mvp = self.mvp(ctx)
        renderer = ctx.renderer
        if n > first:
            width = renderer.expansion_width()
            if width:
                wide = renderer.wide_line_program()
                wide.begin(mvp)
                wide.set_expansion(renderer.viewport, width)
                vao = self._wide(first)
                vao.bind()
                glDrawArraysInstanced(GL_TRIANGLE_STRIP, 0, 4, n - first)
                vao.unbind()
            else:
                renderer.line_program().begin(mvp)
                self._vao.bind()
                glDrawArrays(GL_LINES, 2 * first, 2 * (n - first))
                self._vao.unbind()
        end = stock.frontier_point()
        if end is not None and fraction > 0 and segments < self._segments and segments >= first:
            flags = int(stock._flags[segments + 1])
            if flags & sim.SIMPOSE_MOVE:
                feed, rapid = self.colours(ctx.colors)
                colour = rapid if flags & sim.SIMPOSE_RAPID else feed
                ctx.prim.draw_lines(ctx, [stock._tips[segments], end], colour[:3], mvp=mvp)


# ---------------------------------------------------------------------------- the tool, drawn from its image

def simplify_profile(h, r, tol):
    """The profile with points that lie within tol of the line between their neighbours left out
    (Douglas-Peucker), so that a tool image of hundreds of points draws as a few dozen rings."""
    pts = list(zip(h, r))
    if len(pts) <= 2:
        return pts
    keep = [False] * len(pts)
    keep[0] = keep[-1] = True
    stack = [(0, len(pts) - 1)]
    while stack:
        a, b = stack.pop()
        (ha, ra), (hb, rb) = pts[a], pts[b]
        dx, dy = hb - ha, rb - ra
        length = math.hypot(dx, dy) or 1e-12
        far, at = 0.0, -1
        for i in range(a + 1, b):
            hi, ri = pts[i]
            d = abs(dx * (ri - ra) - dy * (hi - ha)) / length
            if d > far:
                far, at = d, i
        if at >= 0 and far > tol:
            keep[at] = True
            stack.append((a, at))
            stack.append((at, b))
    return [pt for pt, k in zip(pts, keep) if k]


def revolve_profile(h, r, open_above, slices=24, tol=None):
    """A tool's profile (heights above the tip, radii) as a surface of revolution about Z: float32
    (N, 6) position and normal triangles, wound counter-clockwise seen from outside, as LinuxCNC's
    glcanon_bake.cylinder_mesh is.  The tip is at z = 0.  A flat tip and the top are capped: an
    open tool (one the engine takes as going on upward) ends at its last profile point, the image's
    length, and is drawn solid to there - uncapped, its inside faces were culled and the tool was
    see-through from above."""
    h = [float(v) for v in h]
    r = [float(v) for v in r]
    if len(h) < 2:
        return np.zeros((0, 6), dtype=np.float32)
    if tol is None:
        tol = 0.01 * max(max(r), 1e-9)
    pts = simplify_profile(h, r, tol)
    cs = [(math.cos(2 * math.pi * i / slices), math.sin(2 * math.pi * i / slices)) for i in range(slices + 1)]
    out = []

    def ring(z, rad, i):
        c, sn = cs[i]
        return rad * c, rad * sn, z

    for (h0, r0), (h1, r1) in zip(pts[:-1], pts[1:]):
        dh, dr = h1 - h0, r1 - r0
        length = math.hypot(dh, dr)
        if length <= 0:
            continue
        nr, nz = dh / length, -dr / length            # outward: the segment's direction turned a quarter
        for i in range(slices):
            c0, s0 = cs[i]
            c1, s1 = cs[i + 1]
            n0 = (nr * c0, nr * s0, nz)
            n1 = (nr * c1, nr * s1, nz)
            b0 = ring(h0, r0, i) + n0
            b1 = ring(h0, r0, i + 1) + n1
            t0 = ring(h1, r1, i) + n0
            t1 = ring(h1, r1, i + 1) + n1
            if r1 > 0:
                out.append(b0); out.append(t1); out.append(t0)
            if r0 > 0:
                out.append(b0); out.append(b1); out.append(t1)
    if pts[0][1] > 0:                                   # a flat tip: a disk facing down
        z, rad = pts[0]
        for i in range(slices):
            out.append((0.0, 0.0, z, 0.0, 0.0, -1.0))
            out.append(ring(z, rad, i + 1) + (0.0, 0.0, -1.0))
            out.append(ring(z, rad, i) + (0.0, 0.0, -1.0))
    if pts[-1][1] > 0:                                  # the top: a disk facing up
        z, rad = pts[-1]
        for i in range(slices):
            out.append((0.0, 0.0, z, 0.0, 0.0, 1.0))
            out.append(ring(z, rad, i) + (0.0, 0.0, 1.0))
            out.append(ring(z, rad, i + 1) + (0.0, 0.0, 1.0))
    return np.array(out, dtype=np.float32).reshape(-1, 6)


class ImageToolPart(glcanon_scene.ToolPart):
    """LinuxCNC's tool marker, drawing the tool in the spindle as its tool image where it has one:
    the image's profile spun about the tool's axis, at the marker's place, with the marker's
    lighting and transparency.  A tool without an image, and a lathe, get LinuxCNC's own marker.
    Either one stands as the machine model has the tool stand (_apply_rotary), with its tip where
    the model has the tip (_place).  stock: the StockPart, for its model and for the frame's
    sample of the live pose; without one the model is KMotionCNC's rule."""

    def __init__(self, images, stock=None):
        self.images = images
        self.stock = stock
        self._meshes = {}
        self._logged = set()

    def _model(self, ctx):
        """(the machine model, what X Y Z are, the frame's live pose or None)"""
        if self.stock is None:
            return km.kmotioncnc(), km.TIP, None
        live = self.stock.live(ctx)
        return self.stock.source.machine, (self.stock.source.mode if live is None else live.mode), live

    @staticmethod
    def _angles(ctx, rx, ry, rz):
        """The joints' angles {"A", "B", "C"} from what LinuxCNC's position logger hands the marker.
        That is A, MINUS B and C (emcmodule.cc: "rx = pt[3]; ry = -pt[4]; rz = pt[5]" - its preview
        turns about Y the other way round), each less the tool offset's a b c: B is taken back and
        the offsets are put back."""
        off = tuple(getattr(getattr(ctx, "stat", None), "tool_offset", None) or ())
        oa, ob, oc = off[3:6] if len(off) >= 6 else (0.0, 0.0, 0.0)
        return {"A": rx + oa, "B": -ry + ob, "C": rz + oc}

    def _once(self, key, what):
        if key not in self._logged:
            self._logged.add(key)
            log.exception("%s", what)

    def _apply_rotary(self, ctx, rx, ry, rz):
        """Turn the tool to stand as the machine model has it: along the model's direction in the
        frame of the work where X Y Z are the tool tip on the work (the Stock stands still and
        the tool leans as the work sees it), along its direction in the machine where they are the
        slides (upright on a machine whose tables do the turning).  Under KMotionCNC's rule that is
        Rz(C) Ry(B) Rx(A) z, the tool that cuts the Stock.  One turn takes Z to that direction; a
        tool is a body of revolution, so how it is turned about its own axis does not show.
        LinuxCNC's marker turns by the rotary letters of [DISPLAY] GEOMETRY, in that string's
        order and sense, and not at all where there are none (gmoccapy's default is XYZ): a tool
        that cuts tilted and is drawn upright shows a cut it does not seem to make.  LinuxCNC's
        own marker, for a tool without an image, comes through here too; a lathe's is left as
        LinuxCNC turns it."""
        if getattr(ctx, "is_lathe", False):
            return glcanon_scene.ToolPart._apply_rotary(ctx, rx, ry, rz)
        if self.stock is not None and not self.stock.settings.rotary:
            return                                             # a machine without rotary axes: the tool stands upright
        try:
            machine, mode, _live = self._model(ctx)
            if mode == km.UNKNOWN:
                return                                         # a kinematics type the model has no meaning for: upright
            angles = self._angles(ctx, rx, ry, rz)
            dx, dy, dz = (float(v) for v in (machine.direction_machine(angles) if mode == km.SLIDES
                                             else machine.direction_work(angles)))
        except Exception:
            self._once("direction", "the tool's direction (drawn upright)")
            return
        side = math.hypot(dx, dy)
        if side > 1e-12:
            ctx.mv.rotate(math.degrees(math.atan2(side, dz)), -dy, dx, 0.0)
        elif dz < 0:
            ctx.mv.rotate(180.0, 1.0, 0.0, 0.0)

    def _place(self, ctx, pos, rx, ry, rz):
        """Where the tip is drawn.  pos is LinuxCNC's point for the marker, the tip of an upright
        tool at the position less the tool offset.  On a machine whose head turns, with X Y Z the
        slides, the real tip has swung about the head's pivot; and where a word moves the tool
        along its own axis without a motor of its own (5axiskins' W), with X Y Z the tip, it has
        moved while that point stood.  The model's tip is taken there; on a machine with neither,
        pos as it is."""
        try:
            machine, mode, live = self._model(ctx)
            if live is None or mode == km.UNKNOWN or not (machine.head if mode == km.SLIDES else machine.strokes):
                return pos
            angles = self._angles(ctx, rx, ry, rz)
            if mode == km.SLIDES:
                shift = machine.tool_shift(angles, tool_offset=live.offset)
            else:
                shift = machine.tip_from_tip(np.zeros(3), angles, live.strokes)
            return [p + float(s) for p, s in zip(pos, shift)]
        except Exception:
            self._once("place", "the tool's place (drawn at LinuxCNC's point)")
            return pos

    def draw(self, ctx):
        """LinuxCNC's own draw, from the frame's one sample of the live pose where the Stock has
        taken one from the position logger."""
        live = None
        if self.stock is not None and not getattr(ctx, "is_foam", False):
            live = self.stock.live(ctx)
        if live is None or live.logger is None:
            return glcanon_scene.ToolPart.draw(self, ctx)
        x, y, z, rx, ry, rz = live.logger
        self._draw_at_tool(ctx, ctx.to_internal_units((x, y, z)), rx, ry, rz)

    def mesh_for(self, tool):
        path = self.images.image(tool) if tool else ""
        if not path:
            return None
        try:
            key = (path, os.path.getmtime(path))
        except OSError:
            return None
        if key not in self._meshes:
            try:
                h, r, open_above = sim.read_tool_image(path)
                self._meshes[key] = revolve_profile(h, r, open_above)
                log.info("tool %s drawn from %s: %d profile points", tool, os.path.basename(path), len(h))
            except Exception:
                log.exception("the tool image %s could not be drawn", path)
                self._meshes[key] = None
        return self._meshes[key]

    def _draw_at_tool(self, ctx, pos, rx, ry, rz):
        mesh = None
        if not ctx.is_lathe:
            pos = self._place(ctx, pos, rx, ry, rz)
            try:
                mesh = self.mesh_for(int(getattr(ctx.stat, "tool_in_spindle", 0) or 0))
            except Exception:
                mesh = None
        if mesh is None or len(mesh) == 0:
            return glcanon_scene.ToolPart._draw_at_tool(self, ctx, pos, rx, ry, rz)
        ctx.mv.translate(*pos)
        self._apply_rotary(ctx, rx, ry, rz)
        # solid, not LinuxCNC's translucent cone: the image is a real tool, and a see-through cap
        # over its own inside read as a hole. The tool's scope blends source plus tool_alpha times
        # what is behind (GL_ONE, GL_CONSTANT_ALPHA), a brightening translucency; a constant alpha
        # of 1 there would add the background whole and turn the tool white over the Stock, so the
        # source replaces instead. A shade darker than the cone's colour, as the shader's light
        # (ambient 0.6 plus diffuse 0.6) saturates a white material on every face turned even half
        # toward the light, top and sides alike flat white
        glBlendFunc(GL_ONE, GL_ZERO)
        ctx.prim.draw_cone(ctx, tuple(0.72 * c for c in ctx.colors["cone"][:3]), mesh_verts=mesh)


class TurnedPart(glcanon_scene.Part):
    """A part of LinuxCNC's own that shows something fixed to the work, drawn where the Stock
    stands: its WORKPIECE outline (scene.workpiece), which LinuxCNC draws as the work stands with
    every rotary axis at zero.  Where the Stock stands still it is LinuxCNC's own picture."""

    def __init__(self, part, stock):
        self.part, self.stock = part, stock

    def __getattr__(self, name):
        return getattr(self.part, name)

    def scope(self, ctx):
        return self.part.scope(ctx)

    def invalidate(self):
        self.part.invalidate()

    def draw(self, ctx):
        placed = None
        try:
            self.stock.sync(ctx)                               # the program, the model, the frame's sample: whichever part comes first
            placed = self.stock.stock_matrix()
            if placed is not None:
                push, mult = ctx.mv.push, ctx.mv.mult
        except Exception:
            placed = None
            self.stock._log_once("outline", "LinuxCNC's WORKPIECE outline (drawn as the work stands with every rotary axis at zero)")
        if placed is None:
            return self.part.draw(ctx)
        with push():
            mult(placed)
            self.part.draw(ctx)


# ---------------------------------------------------------------------------- hooking in

def _want_axis_positions():
    """Have every parse record the machine's axis positions at each vertex (the renderer does so
    only when asked, before the parse): the tool direction comes from the A, B, C columns."""
    cls = rs274.glcanon.GLCanon
    if getattr(cls, "_kmotion_stock_axes", False):
        return
    original = cls.configure_program_geometry

    def configure(self, geometry, ro, is_foam, want_axis_positions=False):
        return original(self, geometry, ro, is_foam, want_axis_positions=True)

    cls.configure_program_geometry = configure
    cls._kmotion_stock_axes = True


def clear_executed_with(owner, name, part, widget):
    """Make owner.<name>, the GUI's clear-plot command, clear the executed path too: gremlin's
    widget.clear_live_plotter (gmoccapy), AXIS's live_plotter.clear (its broom button, Ctrl-K and
    axis-remote --clear; AXIS's preview widget has no clear_live_plotter).  widget: the preview, redrawn
    when something was cleared.  Returns True when the command is hooked (now or before)."""
    clear = getattr(owner, name, None)
    if not callable(clear):
        return False
    if getattr(clear, "kmotion_clears_executed", False):
        return True

    def clear_plots(*a, **k):
        if part.clear_executed():
            redraw = getattr(widget, "queue_draw", None) or getattr(widget, "tkRedraw", None)
            if redraw:
                redraw()
        return clear(*a, **k)
    clear_plots.kmotion_clears_executed = True
    setattr(owner, name, clear_plots)
    return True


def install(widget, inifile, ini_dir=None, read_pin=None):
    """Put the Stock into the preview widget (an rs274.glcanon.GlCanonDraw: gremlin, AXIS's
    canvas, QtVCP's graphics).  Returns the StockPart, also kept as widget.kmotion_stock."""
    settings = Settings(inifile, ini_dir or os.getcwd())
    if settings.rotary:
        _want_axis_positions()
    part = StockPart(settings, read_pin)
    scene = widget.scene
    scene.insert_before(scene.program, part, lambda ctx: part.visible)
    widget.kmotion_stock = part
    clear_executed_with(widget, "clear_live_plotter", part, widget)   # gmoccapy's clear-plot button; AXIS's: stock_rc.py
    if settings.tool_shape and getattr(scene, "tool", None) is not None:
        part.tool_part = ImageToolPart(part.images, part)
        scene.replace(scene.tool, part.tool_part)      # the gate (show_tool) stays
    if settings.enabled and settings.rotary and getattr(scene, "workpiece", None) is not None:
        try:                                           # LinuxCNC's WORKPIECE outline turns with the Stock; its gate stays
            part.outline = TurnedPart(scene.workpiece, part)
            scene.workpiece = scene.replace(scene.workpiece, part.outline)
        except Exception:
            log.exception("LinuxCNC's WORKPIECE outline is left as it is: it will not turn with the Stock")
    if settings.enabled and settings.done_path:
        part.done_path = DonePathPart(part)            # over the program's lines, whatever the Stock's toggle says, and
        scene.insert_after(getattr(scene, "highlight", None) or scene.program, part.done_path,   # hidden with them
                           lambda ctx: bool(getattr(ctx, "show_program", True)))
    # the dimension lines follow their toggle while the Stock shows the part. LinuxCNC draws
    # them, and a plain box, whatever the toggle says once the program's lines are hidden (the
    # Paths toggle), as a stand-in for the hidden program (PreviewScene.program_outline); with
    # the part itself in view the stand-in only overrides the dimensions toggle
    outline = getattr(type(scene), "program_outline", None)
    extents, box = getattr(scene, "extents", None), getattr(scene, "bounding_box", None)
    if outline is not None and extents is not None and box is not None:
        def dimensions(ctx):
            return bool(ctx.show_extents) if part.visible and ctx.canon is not None else outline(ctx)[0]

        def plain_box(ctx):
            return False if part.visible else outline(ctx)[1]
        scene.regate(extents, dimensions)
        scene.regate(box, plain_box)

    # redraws while the engine cuts: GTK (gremlin) or Tk (AXIS); another toolkit calls part.tick()
    # on a timer of its own and redraws when it says so
    if hasattr(widget, "queue_draw"):
        from gi.repository import GLib

        def gtk_tick():
            try:
                if part.tick():
                    widget.queue_draw()
            except Exception:
                log.exception("tick")                          # the timer stays (an exception would end it)
            return True
        GLib.timeout_add(100, gtk_tick)
    elif hasattr(widget, "after") and hasattr(widget, "tkRedraw"):
        def tk_tick():
            try:
                if part.tick():
                    widget.tkRedraw()
            except Exception:
                log.exception("tick")
            widget.after(100, tk_tick)
        widget.after(100, tk_tick)
    log.info("Stock installed in %s (%s): resolution %g, follow %s, tool images %s, tool drawn from its image %s, executed path %s, redraws by %s",
             type(widget).__name__, type(widget).__module__, settings.resolution, settings.follow, settings.tool_images or "none",
             settings.tool_shape, settings.done_path, "GLib" if hasattr(widget, "queue_draw") else "Tk" if hasattr(widget, "after") else "nobody")
    return part
