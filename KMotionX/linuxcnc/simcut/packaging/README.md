# Dynomotion Cut Simulator for LinuxCNC

A block of stock in LinuxCNC's G-code preview that the loaded program cuts: the finished part
as soon as a program is loaded, and the cut following the tool while the program runs. Grey is
uncut material, blue a surface cut by a feed, red one cut by a rapid - a crash shows before it
happens. It is the Cut Simulator of Dynomotion's KMotionCNC (its *Stock*), drawn as a part of
LinuxCNC's own preview.

It works with any LinuxCNC machine: no Dynomotion hardware or software is needed, and nothing
in LinuxCNC is changed.

## What it needs

- **LinuxCNC 2.10** (the development version, "2.10.0~pre"), of August 2026 or later: the Stock
  is drawn by the OpenGL 3.3 preview that came then. A LinuxCNC with the earlier preview (2.9,
  or a 2.10 from before) starts as always; the Cut Simulator says in a message that it is not
  shown, and stays out.
- **AXIS or gmoccapy** as the GUI.
- A mill or router, in inches or millimetres, with `[DISPLAY] GEOMETRY = XYZ` (the default;
  rotary letters may follow, as in `XYZ-A`). With rotary axes: one or two rotary tables on
  `trivkins` (one is taken as a table by itself, two once described in the ini file), and
  LinuxCNC's trunnion and dual rotary table kinematics (`xyzac-trt-kins`, `xyzbc-trt-kins`,
  `xyzab_tdr_kins`), are shown as the machine moves; every other machine with rotary axes as
  KMotionCNC shows it, the tool leaning about its tip. *Rotary axes* below has the details.
- The package of your Debian release and CPU. Its file name says which
  (`..._0.1.2-1.deb13_amd64.deb`: Debian 13, 64 bit PC); the engine inside is built for that
  release's Python (Debian 13: Python 3.13, Debian 12: Python 3.11).

## Installing

```
sudo apt install ./dynomotion-cut-simulator_<version>_<arch>.deb
```

It installs into `/usr/lib/dynomotion-cut-simulator` and changes nothing else; it works with a
LinuxCNC installed from a package and with one built from source and run in place alike.
`sudo apt remove dynomotion-cut-simulator` takes it away again.

apt may end with the notice `Download is performed unsandboxed as root as file ... couldn't be
accessed by user '_apt'`. That is normal for a package file in your home folder, such as
Downloads: apt's own user may not read there, so apt reads the file as root. The package is
installed all the same.

## Turning it on

Add one line to the `[DISPLAY]` section of your machine's ini file:

```ini
[DISPLAY]
USER_COMMAND_FILE = /usr/lib/dynomotion-cut-simulator/stock_rc.py
```

and start LinuxCNC. Take the line out and it is gone.

If the ini file already names a `USER_COMMAND_FILE`, or you have a `~/.axisrc` or
`~/.gmoccapyrc` (LinuxCNC runs one file only: the ini file's, else the one in your home folder),
keep yours and add this line to it instead:

```python
rcfile = "/usr/lib/dynomotion-cut-simulator/stock_rc.py"; exec(open(rcfile).read())
```

### A GUI without a preview: Touchy

Touchy has no preview and runs no `USER_COMMAND_FILE`, but it shows a program in a tab of its
own (`EMBED_TAB_NAME`, `EMBED_TAB_COMMAND`). The package has a tab with the preview and the
Stock in it, a gladevcp panel:

```ini
[DISPLAY]
DISPLAY = touchy
EMBED_TAB_NAME = Stock
EMBED_TAB_COMMAND = gladevcp -x {XID} -u /usr/lib/dynomotion-cut-simulator/stock_gladevcp.py /usr/lib/dynomotion-cut-simulator/stock_tab.ui
```

The tab has one preview and buttons sized for a finger: **Stock** and **Paths** show or hide the
material and the program's lines, **Zoom +** and **Zoom -**, **View** steps through 3D, top,
front and side, **Clear** removes the live plot and the executed path. A drag on the preview
turns the view; from the top, front or side view the part keeps its size as it turns (LinuxCNC's
own previews show it far away then). What the Stock has to say about a program appears in a line
under the preview.

- A gladevcp panel of your own works the same way: `stock_gladevcp.py` puts the Stock into the
  panel's first `HAL_Gremlin` (or the one named with `-U gremlin=<its id>`). The file's first
  lines name the handlers a panel's buttons can use.
- Put the Stock into one preview only. Each has a cutting engine of its own: LinuxCNC's sample
  panel with four previews would cut everything four times.
- The tab has no buttons for tool images: without them a tool cuts as a flat end mill of its
  tool table diameter. Images given to the tools in AXIS or gmoccapy are used here too (they
  are in the tool table).
- Tested with Touchy on LinuxCNC's simulator, with a mouse standing in for the finger.

## The block of stock

The program says what it is cut from, in a comment before its first move (LinuxCNC 2.10's
`WORKPIECE` comment, in the program's coordinates and units):

```
(WORKPIECE,BOX,XMIN=0,YMIN=0,ZMIN=-1,XMAX=9,YMAX=6,ZMAX=0)
```

Cylinders and tubes too, and several pieces: every `WORKPIECE` comment adds one, each cut
exactly as its shape (a tube's bore is empty), and each placed - and turned, under G10 L2 R - by
the work offset in force at its line:

```
(WORKPIECE,CYLINDER,AXIS=Z,X=12,Y=3,ZMIN=-1,ZMAX=0,OD=2)
(WORKPIECE,TUBE,AXIS=X,Y=8,Z=-0.5,XMIN=0,XMAX=4,OD=1,ID=0.5)
```

(`OD` and `ID` are LinuxCNC's keys; some builds of 2.10 have an earlier form, `DIAMETER` and
`INNER_DIAMETER`. The Cut Simulator reads both, but LinuxCNC itself drops a comment whose diameter
is not under its own key: if the outline of a cylinder does not appear in the preview, write both,
`OD=2,DIAMETER=2`.)

A program without the comment is cut from the block the ini file gives, in machine coordinates
and in the machine's units (millimetres on a millimetre machine):

```ini
[CUT_SIMULATOR]
; xmin ymin zmin xmax ymax zmax, in the machine's units
STOCK_BOX = 0 0 -1 9 6 0
```

(Version 0.1.0 takes no comment behind a value on its line, as in `STOCK_BOX = 0 0 -1 9 6 0 ; the
block`: it then says "Cut Simulator not shown: could not convert string to float". Later versions
do.)

With neither, no Stock is drawn, and a message says so once.

On a machine with rotary axes the block is given as it stands with every rotary axis at zero.

To try it, add the line above to one of LinuxCNC's simulated machines (`sim/axis/axis.ini`) and
open `/usr/share/doc/dynomotion-cut-simulator/examples/stock-demo.ngc`: a 9 x 6 x 1 inch block,
two slots and a rapid that crashes into it. On a millimetre machine (`sim/axis/axis_mm.ini`,
gmoccapy's `sim/gmoccapy/gmoccapy.ini`), LinuxCNC's own `3D_Chips.ngc` is cut from
`STOCK_BOX = -50 -50 -40 50 50 0`.

A second example, `3D_Chips with stock.ngc` in the same folder, is that 3D Chips program in
millimetres with a `WORKPIECE` comment (a 100 x 100 x 40 mm block) and two tools: tool 2 cuts
the surface and tool 3 a slot round the base. Give tool 2 a diameter of 6 and tool 3 one of 20
in the tool table (the program's `G41 D3` uses it), and with Create tool make tool 2 a ball
nose and tool 3 a T slot cutter with a Height of 3 mm (the dialog offers 6, which would leave
only half a millimetre of the block's edge above the slot): the surface gets its scallops, and
the slot leaves the edge above it standing. The block's top is at Z-50 and the rapids above it
at Z-40, so with the work offset at zero and tool lengths of up to 40 mm (the sample tool
table's are) the program runs as it is on LinuxCNC's simulated machines, whose Z travel ends
at zero; a longer tool stops at the travel limit before anything moves.

## Rotary axes

On a machine with A, B or C in `[TRAJ] COORDINATES` the Cut Simulator has to know two things:
which rotary axes turn the work (tables) and which turn the spindle (heads), and what the X Y Z
of your programs and of the DRO are - the tool tip on the part ("tip coordinates", LinuxCNC's
tool centre point control, TCP), or where the machine's slides stand ("slide coordinates").
Some machines it knows by themselves; others you describe in the ini file with a few lines.

The picture is always drawn in LinuxCNC's own coordinates, the ones of the DRO. LinuxCNC's
program lines, its live plot and the executed path stay where LinuxCNC draws them. In slide
coordinates they are the path of the slides: the block turns under them as the table turns, and
the lines meet the block where the tool is. The `WORKPIECE` outline turns with the block.

### What you see on each kind of machine

| your machine | X Y Z are | the block | the tool |
|---|---|---|---|
| no rotary axis | - | as before | upright |
| one rotary axis (A, B or C) on `trivkins`, nothing set in the ini file | the slides | turns with the axis, as a table about X (A), Y (B) or Z (C) through the origin of the work offset; one message says so | upright |
| tables described in the ini file (`ROTARY_TABLE`) | the slides | turns as the tables stand | upright |
| a head described in the ini file (`ROTARY_HEAD`) | the slides | stands still | leans as the head does, its tip drawn where the head's swing puts it |
| LinuxCNC's trunnion and dual rotary table kinematics (`xyzac-trt-kins`, `xyzbc-trt-kins`, `xyzab_tdr_kins`), under the identity kinematics | the slides | turns with the table angles, about the axes the kinematics' HAL pins give | upright |
| the same, under the TCP kinematics | the tip | stands still | leans as the tables make it lean, seen from the part |
| the same, a program that changes the kinematics type as it runs | each stretch its own | stands or turns by the type the machine is on now, and jumps with the DRO when the machine changes it | as the two rows above |
| LinuxCNC's bridge mill head kinematics `5axiskins` (B and C in the head), under its TCP type | the tip | stands still | leans as the head does; a move of W (`G1 W-4`) pushes the tool along its own axis, like a quill |
| the same, under its identity type | the slides | stands still | leans as the head does, its tip drawn where the head's swing puts it |
| LinuxCNC's `maxkins` (a B head over a C table) | the tip | stands still | leans as head and table make it lean, seen from the part |
| LinuxCNC's nutating heads `xyzacb_trsrn` and `xyzbca_trsrn` (a table A or B, a head C with a nutating axis under it), under their TCP type | the tip | stands still | leans as head and table make it lean, seen from the part |
| the same, under their identity type | the slides | turns with the table | leans as the head does, its tip drawn where the head's swing puts it |
| the same machines, on a kinematics type the Cut Simulator does not know (type 2 of the trunnion kinematics with `sparm=identityfirst`, of `5axiskins` and of the nutating heads, a user's own) | not known | stands still | upright, at LinuxCNC's point; what is done under that type is not cut, and a message says so |
| two or three rotary axes and nothing set; any other kinematics module (hexapods, your own); a KMotion machine with `[KMOTION] KINEMATICS`; or `ROTARY_XYZ = TIP` | the tip | stands still | leans about its tip: about X by A, then about Y by B, then about Z by C. This is KMotionCNC's picture, and that of version 0.1.2. One message says how to describe a table (not on a KMotion machine and not with `ROTARY_XYZ = TIP`) |
| a lathe or foam cutter (`[DISPLAY] LATHE`, `BACK_TOOL_LATHE` or `FOAM`) | | as in version 0.1.2 | no message about rotary axes |

The block of a `WORKPIECE` comment or of `STOCK_BOX` is the block as it stands with every
rotary axis at zero. A move that turns is cut in pieces of at most 2 degrees (`STOCK_ANGLE`).

### Describing a rotary table

A rotary table on `trivkins` is one line in `[CUT_SIMULATOR]`:

```ini
[CUT_SIMULATOR]
ROTARY_TABLE = A
```

Two tables are named from the machine to the work: the first one stands on the machine and
carries the second, which carries the part. A tilting table A that carries a turning table C
(a trunnion) is

```ini
ROTARY_TABLE = A C
```

Each axis can then have a line of its own, `ROTARY_A`, `ROTARY_B` or `ROTARY_C`: the direction it
turns about, and if wanted a point of its centre line.

- The direction: `X`, `Y`, `Z`, or three numbers for an axis that is not along one of them
  (`0 0.6 0.8`). Without the line A turns about X, B about Y and C about Z.
- A minus in front (`-X`) is the other sense of turning (below).
- The point: three numbers in the machine's units, any point of the centre line with every
  rotary axis at zero, in machine coordinates: the machine position (as the DRO shows it, or a
  `G53` move counts it) at which the spindle's gauge point - the tip of a tool of length 0, with
  no tool length offset in force - stands on the centre line. For an axis along X the X of the
  point does not matter, for one along Z the Z. Without a point, or with the word
  `ORIGIN`, the centre line goes through the origin of the work offset in force when the program
  is loaded (G54 or whichever is active, with G92). Touch off on the centre line and the Stock
  has it; after a new touch off, load the program again.

The sense: jog the axis a few degrees in the plus direction and watch the part.

- An A table turns the conventional way when the side of the part toward +Y (the side the tool
  goes to on Y plus) goes **down**. A B table when the side toward +X goes **up**. A C table
  when it turns **clockwise** seen from above. That is the sense without a minus.
- If your table turns the other way, put a minus in front of the direction: `ROTARY_A = -X`.
- Or: if the block on the screen turns the other way than your table, add the minus.

**Example: a wrapped A axis.** LinuxCNC's `sim/axis/wrapped_rotary` (millimetres, `trivkins`,
X Y Z A) needs no line at all: its one rotary axis is taken as a table about X through the
origin of the work offset, and a message says so once. Touch off Y and Z on the centre line of
the A axis. To give the centre line in machine coordinates instead, here machine Y50 Z30:

```ini
[CUT_SIMULATOR]
ROTARY_TABLE = A
ROTARY_A = X 0 50 30
```

**Example: two tables, A carrying C, with points.** A machine with X Y Z A C on `trivkins` whose
A centre line and C centre line meet at machine X300 Y200 Z-100:

```ini
[CUT_SIMULATOR]
ROTARY_TABLE = A C
ROTARY_A = X 300 200 -100
ROTARY_C = Z 300 200 -100
```

With G54 set to X300 Y200 Z-100 the part's origin is on both axes. Without the two last lines
both axes go through the origin of the work offset, wherever that is.

**Example: a trunnion whose axes do not meet.** The A centre line lies at machine Y-130 Z-200,
the centre of the C platter at machine X-250 Y-150 (20 mm toward -Y from the A line), both
turning the conventional way:

```ini
[CUT_SIMULATOR]
ROTARY_TABLE = A C
ROTARY_A = X 0 -130 -200
ROTARY_C = Z -250 -150 0
```

This is the machine LinuxCNC's `xyzac-trt-kins` computes with `x-rot-point` -250,
`y-rot-point` -150, `z-rot-point` -210, `y-offset` 20, `z-offset` 10 and
`conventional-directions` 1. LinuxCNC's trunnion kinematics turn the other way by default
(`conventional-directions` 0): their sample machine (`sim/axis/vismach/5axis/table-rotary-tilting`,
`xyzac-trt.ini`: `y-offset` 20, `z-offset` 10, the rest 0) written as a description is

```ini
ROTARY_TABLE = A C
ROTARY_A = -X 0 20 10
ROTARY_C = -Z 0 0 10
```

You do not need to write that for those kinematics: they are read from their pins (below). A
description is the way to correct what the pins say, or to describe a machine whose kinematics
the Cut Simulator does not know.

### Describing a head

A head that tilts the spindle is named in `ROTARY_HEAD`, from the ram to the spindle (`C B`: C
on the ram, B under it holding the spindle). Its axis's point is counted from the gauge point,
the point of the spindle from which tool lengths are measured, with every rotary axis at zero.
A B head that turns about a point 150 mm above the gauge point:

```ini
[CUT_SIMULATOR]
ROTARY_HEAD = B
ROTARY_B = Y 0 0 150
```

The tool length comes from the tool offset in force. With this head and a 50 mm tool, at B30
the tip is 100 mm toward -X and 26.8 mm higher than an upright tool's would be, and the tool is
drawn there. A conventional A head swings the tool's tip toward +Y for A plus, a B head toward
-X; a minus in front of the direction is the other way. A table and a head together are both
lines: `ROTARY_TABLE = C` and `ROTARY_HEAD = B`.

Every rotary letter of `[TRAJ] COORDINATES` belongs in `ROTARY_TABLE` or `ROTARY_HEAD`: a letter
that is left out turns nothing in the picture, and a message says so at the first program that
turns it.

### What the X Y Z are: `ROTARY_XYZ`

`ROTARY_XYZ = AUTO` (the default) takes them as the table above says. `ROTARY_XYZ = TIP` says
X Y Z are the tool tip on the part whatever the machine does: on a described machine the block
then stands still and the tool leans, on a machine with nothing described it gives KMotionCNC's
picture without the message. `ROTARY_XYZ = SLIDES` says they are the slides; on a machine shown
by KMotionCNC's picture there are no slides to show, so it is said once and taken as `AUTO`.
With the trunnion kinematics, `TIP` or `SLIDES` holds whatever kinematics type the machine is on.

### LinuxCNC's trunnion and dual rotary table kinematics

`xyzac-trt-kins` (a tilting A table carrying a C table), `xyzbc-trt-kins` (B carrying C) and
`xyzab_tdr_kins` (B carrying A) need no setting. The Cut Simulator reads where their axes are
from the same HAL pins the kinematics compute with (`x-rot-point`, `y-rot-point`,
`z-rot-point`, the offsets and `conventional-directions`), at every program load and once a
second. A pin you change, on a panel or with `halcmd`, is taken: the loaded program is cut
again when the pins have stood still for two or three seconds and no run is on. If the pins
cannot be read, the axes are taken through the machine's origin and a message says so; describe
the machine then.

What X Y Z are follows the kinematics type the machine is on, as LinuxCNC's status says it (on a
LinuxCNC that has `kins_type` in its status) or the kinematics' HAL pins. Under the identity type
(`G13.1`; `M429` in LinuxCNC's sample machines) they are the slides: the block turns, the tool
is upright. Under the TCP type (`G12.1 P1` in LinuxCNC's samples, whose trunnion kinematics have
`sparm=identityfirst`; `M428` there) they are the tool tip: the block stands still and the tool
leans. Change the type by MDI while the machine stands, and the picture changes with it.

### LinuxCNC's head kinematics: `5axiskins`, `maxkins` and the nutating heads

These need no setting either; their HAL pins are read as the trunnion's are.

`5axiskins` (LinuxCNC's sample `sim/axis/vismach/5axis/bridgemill`) is a bridge mill whose head
turns: C on the ram, and under it B carrying the spindle, both about a point `pivot-length`
above the gauge point. Its type 0 (`M428` in the sample) has X Y Z the tool tip, its type 1
(`M429`) the slides; its type 2 (`M430`, the user's own) is not cut. W is no slide of its own: a
move of W (`G1 W-4`) pushes the head, and the tool with it, along the tool's own axis while X Y Z
stand still, like a quill. LinuxCNC's preview cannot show that stroke (only the W column of its
DRO does); the Cut Simulator cuts it, so a hole drilled by moves of W appears in the block.

`maxkins` (the sample `sim/axis/vismach/5axis/max5`, `max5kins.ini`) tilts the head in B about a
point `pivot-length` above the gauge point, and turns the work on a C table about the machine's
X0 Y0. `conventional-directions` decides which way B turns, as it is read from the pin. It has
one type: X Y Z are the tool tip on the part.

The nutating heads `xyzacb_trsrn` and `xyzbca_trsrn` (the sample
`sim/axis/vismach/5axis/table-rotary_spindle-rotary-nutating`) have a table, A about X or B about
Y, through the point their pins `y-rot-axis` / `x-rot-axis` and `z-rot-axis` give, and a head: C
on the ram about the vertical through the pivot, and under it B (resp. A) turning the spindle
about an axis `nut-angle` degrees off the vertical (55 in the sample; 90 is an ordinary tilting
head). The pivot is `y-pivot` (`x-pivot`) and `z-pivot` from the gauge point, C's line moved by
`x-offset` and `y-offset`. Type 0 (`M428` in the sample, `G13.1`) has X Y Z the slides, type 1
(`M429`, `G12.1 P1`) the tool tip; type 2 (`M430`, tool kinematics) is not cut. In the sample
the pins are set by its side panel once the GUI is up; the program it opens at the start is cut
again when they are there, and again whenever a value is changed in the panel.

### A program that changes the kinematics type

LinuxCNC's preview does not record which kinematics type a move was made under. The Cut
Simulator reads it from the program's text: it follows the program into its subroutine files
and the bodies of remapped codes (`[RS274NGC] SUBROUTINE_PATH`, `REMAP` of the ini file, so an
`M428` that runs `G12.1 P1` is seen), through conditions and loops it can decide from the
program's own numbers. Every stretch is then cut in its own coordinates, beginning from the type
the machine is on when the program is loaded.

At a change of type the DRO jumps: the slides stand still, but the numbers that describe them
change. LinuxCNC's preview does not jump; it goes on from the numbers it had, so after a change
at rotary angles that are not zero its X Y Z are not the machine's until the program gives X, Y
and Z again. The Cut Simulator puts them right in that stretch. The executed path has no line
where the DRO jumps.

What it cannot follow is left out of the cut, and said:

- A change the text does not tell (a `G12.1` with a P from a value the text does not fix, a
  change inside a condition or loop the text cannot decide, a subroutine file that is not found):
  those lines are not cut until the program runs, and then cut as the machine goes (message
  "are not cut yet", below).
- After a change at angles that are not zero the preview's X Y Z are stale until the program has
  given X, Y and Z again by plain absolute moves (each with a number, not inside a condition or
  a loop). A program that goes on from the stale numbers before that - an incremental move, a
  canned cycle, `G10 L20`, `G92`, `G52`, `G28`/`G30`, a value read from the position: those lines
  are not cut (message "are not cut", below). Once X, Y and Z have been given, the same codes do
  no harm and the cut goes on: a program opened while the machine stands on tip coordinates is
  cut like any other.
- A change no text shows at all (a remap written in Python, the `motion.switchkins-type` pin, a
  change by MDI during a pause): the loaded program is cut under the type it had. When it runs,
  the Cut Simulator sees the machine on another type than the program has there, puts the cut
  right from that move on (nothing is cut twice), and says so once. What a run showed is kept for
  the next loads of the same program in this session of LinuxCNC (not after a restart, and not
  from a run started from a line in the middle).
- A program of more than 50000 lines (subroutine calls and loops counted), or one whose preview
  has more than 400000 points, is not read for its changes: it is cut under the type the machine
  is on when it is loaded, and if it may change the type a message says so. A run puts it right.

When the machine changes its type while a loaded program waits for its first run, and the
program's picture depends on that, the program is cut again. After a run it stays as the run
left it, and is cut again at the next start.

On LinuxCNC master `G43.4` and `G43.5` change the kinematics type too; that is followed where the
status shows it.

### Messages

Each is said once - for the session, or for a program - where the GUI shows its messages
("Cut Simulator:" in front), and written to `/tmp/kmotion-stock.log`. They are shown here with
example values filled in (the letters, lines, numbers and reasons of your machine and program).

- *"the rotary axes A C are shown as KMotionCNC shows them: X Y Z is the tool tip on the part,
  the tool leans and the Stock stands still. If an axis turns a table, describe the machine in
  the ini file, for example [CUT_SIMULATOR] ROTARY_TABLE = A C (the guide has the rest under
  "Rotary axes")"* - at the first program that turns a rotary axis, on a machine shown by
  KMotionCNC's picture because nothing says otherwise. If that picture is the one you want,
  `ROTARY_XYZ = TIP` keeps the message away. On a machine whose rotary axes turn the spindle,
  describe the head instead (`ROTARY_HEAD`): the example line of a table does not fit there.
- *"the rotary axis A is shown as a table that turns the part about X through the origin of the
  work offset, under an upright tool. If the axis lies elsewhere, turns the other way or tilts
  the tool, describe it in the ini file ([CUT_SIMULATOR] ROTARY_A = a direction and a point of
  the axis, ROTARY_TABLE, ROTARY_HEAD); ROTARY_XYZ = TIP gives KMotionCNC's picture, in which the
  tool leans and the Stock stands still (the guide has the rest under "Rotary axes")"* - the
  machine with one rotary axis and nothing described. `ROTARY_TABLE = A` keeps it away.
- *"ROTARY_TABLE and ROTARY_HEAD in the ini file leave out C, which is in [TRAJ] COORDINATES and
  turns in this program: a turn of C is not shown, neither in the cut nor in the drawing. Add C
  to ROTARY_TABLE or ROTARY_HEAD"*
- *"ROTARY_TABLE in the ini file names 'A B': it takes the letters A, B and C that are in [TRAJ]
  COORDINATES (A C), each once, from the machine to the work. The description is not used"* (for
  `ROTARY_HEAD`: "from the ram to the spindle"), and *"ROTARY_A in the ini file is 'W 1 2': it
  takes a direction (X, Y, Z, -X, -Y, -Z or three numbers) and then, if wanted, a point of the
  axis (three numbers or the word ORIGIN). The description is not used"* - the machine is then
  shown as if nothing were described. A sense goes in front of the direction of `ROTARY_A`, not
  in `ROTARY_TABLE`.
- *"ROTARY_XYZ in the ini file is 'WORK': it takes AUTO, TIP or SLIDES"* - taken as `AUTO`.
- *"ROTARY_XYZ in the ini file is SLIDES: the machine's slides can be shown where the ini file
  says which rotary axes turn the part and which the tool (ROTARY_TABLE, ROTARY_HEAD). The rotary
  axes are shown as with AUTO"* - on a machine shown by KMotionCNC's picture.
- *"STOCK_ANGLE in the ini file is 20: it takes 0.25 to 10 degrees, and 10 is used"*
- *"[DISPLAY] GEOMETRY = -XYZ turns or mirrors what LinuxCNC draws: the Stock is cut and drawn in
  plain X Y Z and does not lie on LinuxCNC's lines"* - a `GEOMETRY` with a `!`, a minus in front
  of X, Y or Z, or without one of them. Rotary letters in it (`XYZ-A`) are fine.
- *"the pins of xyzac-trt-kins cannot be read (...): its axes are taken through the machine's
  origin, and a cut made in slide coordinates is drawn in the wrong place. The axes can be given
  in the ini file (ROTARY_TABLE, ROTARY_A ...)"*
- *"kinematics type 2 of xyzac-trt-kins is not one the Cut Simulator knows (a user's own or tool
  kinematics): what the machine does under it is not cut"*
- *"lines 12 to 30 are not cut yet: the program changes the kinematics type where its text does
  not show it (a change inside a condition or a loop). They are cut when the program runs"* -
  the reasons: "a G12.1 with a computed P", "a change inside a condition or a loop", "a
  subroutine file that was not found", "a program longer than the scan follows", "a line the text
  and the preview do not agree on", "a change on a line that begins with the block delete slash"
  (when it is not known whether such lines run).
- *"lines 40 to 52 are not cut: after the change of kinematics at line 39 the preview's X Y Z are
  not the machine's, and the program goes on from them (an incremental move)"* - the other
  reasons: "G10 L20", "G92", "G52", "a canned cycle", "a G28 or G30", "a value read from the
  position", "an arc", "a change of kinematics between moves the preview does not draw", "a tool
  offset that changes at an angle", "a move the preview drew from another point", "moves in
  front of the first one the preview drew", "a move the text does not fix", "a line that runs
  twice in a row, drawn as one move", "a G53 move that does not word all of X Y Z" (only where
  `G53` moves the slides: `[RS274NGC] MACHINE_MOVES_IN_MACHINE_FRAME = 1`). Where the program
  gives X, Y and Z again by plain absolute moves, the cut goes on; after a `G10 L20`, `G92` or
  `G52` that was read from the stale numbers it does not, the offset it set stays wrong.
- *"the machine changed its kinematics type at line 25 where the program's text did not show it:
  the cut from there on follows the machine"* - said during a run. It is also said where the
  text has a change the machine did not make.
- *"this program's text was not read for changes of the kinematics type (it has more than 50000
  lines): all of it is cut under the type the machine is on now, 1. Where the program changes the
  type, the cut is right only when it runs"* - also for a file that cannot be read.
- *"this program was read before the Cut Simulator was started, without its rotary positions: it
  is cut with the tool upright and the Stock standing still. Load it again"* - the program a GUI
  opened at its start before the Cut Simulator was there (AXIS's is opened again by itself where
  it can be).
- *"this program could not be laid on the machine's rotary axes (the log has the error): it is
  cut as KMotionCNC shows it, the tool leaning and the Stock standing still"*

### Limits

- On a head in slide coordinates (a described head, `5axiskins` and the nutating heads under
  their identity type) the swing of the tool's tip depends on its length. A program is cut with
  the tool offsets it sets itself (`G43`, `G43.1`); one that sets none is cut as with a tool of
  length zero, even when an offset is in force from before (by MDI).
- A kinematics type that is neither the identity nor TCP (a user's own, tool kinematics, a tilted
  work plane made by a Python remap) is not cut.
- Moves in joint space under TCP (`G53.4` and the like, and with `MACHINE_MOVES_IN_MACHINE_FRAME
  = 1` also `G53`, `G28`, `G30`) are cut straight between their ends, as LinuxCNC draws them.
- If the rotary axes stand elsewhere at the start of a run than when the program was loaded, and
  the program does not give them before it moves, the picture is LinuxCNC's own and stale too.
- The machine's table, fixtures and head are not drawn, and collisions with them are not shown.
- Robots, lathes and mill-turn machines are shown as in version 0.1.2.

### Examples for rotary axes

In `/usr/share/doc/dynomotion-cut-simulator/examples`, each with a `WORKPIECE` comment and its
setup in the first lines:

- `bar-helix-xyza.ngc` - a square bar turned round, then a groove wound round it. For
  LinuxCNC's `sim/axis/wrapped_rotary` with `ROTARY_TABLE = A` (or nothing) and tool 1 8 mm
  across.
- `die-xyzac.ngc` - a cube gets the pips of a die on five faces. For `sim/gmoccapy/gmoccapy_XYZAC.ini`
  with the second example above and G54 at X300 Y200 Z-100; tool 5 is 5 mm across there.
- For LinuxCNC's trunnion sample `sim/axis/vismach/5axis/table-rotary-tilting`, `xyzac-trt.ini`
  (they use its `M428`, `M429` and subroutines): `pocket-a90-xyzac.ngc` (the cube tilted to A-90
  gets a pocket in its side, slide coordinates), `pocket-tcp-xyzac.ngc` (the same pocket from tip coordinates, with a change to
  the identity type and back while the tool stands in the pocket), `xyzac_switchkins_cut.ngc`
  (LinuxCNC's switching demo with a 10 mm tool: four ring grooves cut by a leaning tool) and
  `boat-xyzac-stock.ngc` (LinuxCNC's boat hull).
- `boat-xyzbc-stock.ngc` - the boat on the same sample's `xyzbc-trt.ini`.
- `dome-holes-5axis.ngc` - a dome finished with the tool held normal to it, then eight holes
  drilled along the tilted tool by moves of W. For `sim/axis/vismach/5axis/bridgemill` (`5axis.ini`) with
  tool 10 added to its tool table (`T10 P10 Z10 D10`, 10 mm across); it sets G54 itself.
- `dome-holes-maxkins.ngc` and `dome-holes-max5triv.ngc` - the same dome on
  `sim/axis/vismach/5axis/max5`: `max5kins.ini` (tip coordinates) and `max5triv.ini` (slide
  coordinates, with the machine described as `ROTARY_TABLE = C`, `ROTARY_HEAD = B`,
  `ROTARY_C = Z 0 0 0`, `ROTARY_B = -Y 0 0 0`); tool 10 as above.
- `dome-holes-xyzacb.ngc` and `dome-holes-xyzbca.ngc` - the same dome by a nutating head, the
  table at 0, for `sim/axis/vismach/5axis/table-rotary_spindle-rotary-nutating`
  (`xyzacb-trsrn.ini`, `xyzbca-trsrn.ini`) with tool 10 added to its tool table
  (`T10 P10 Z50 D10`); TCP (`M429`). That machine's C turns only 320 degrees either way, so the
  tool goes out a turn at a time and back once round after each.
- `xyzab-tdr-stock.ngc` - LinuxCNC's dual rotary table demo cut into a plate on the A table,
  for `sim/axis/vismach/5axis/table-dual-rotary`: its TCP show (the tip held at one point while A
  and B turn) runs 20 mm off the plate, then the tip follows two squares in the plate while the
  tables swing. (The sample holds the tip on the table's face, which with a plate there would go
  through it; LinuxCNC's preview does not draw those rapids, so nothing would show it.)

The trunnion and dual rotary table samples home the tool tip into the blocks. That needs nothing
of you (see "The start of a program" under "Good to know"), and a tool left in the spindle by
an earlier run does no harm. `xyzab-tdr-stock.ngc` takes its tool by `M61 Q2`, as LinuxCNC's
sample does; the Cut Simulator reads that from the program.

To have one opened at the start, copy it into the configuration's folder and name it in the ini
file, for example in `xyzac-trt.ini`:

```ini
[DISPLAY]
OPEN_FILE = ./xyzac_switchkins_cut.ngc
```

## Tools

A tool cuts as a flat end mill of the diameter in the tool table, unless it has a *tool
image*: a VRML file of the tool's shape, named at the end of the tool's comment in the tool
table as `[name.wrl]`. Both are read from the tool table file as it is saved, so an edit in
the tool editor shows in the Stock at once, before LinuxCNC itself has reloaded the table.

- **AXIS**: the `Stock` menu has **Tool image...**, **Remove tool image...** and **Create
  tool...** (an end mill, ball nose, V bit, T slot or dovetail from its sizes), and **Show
  stock**.
- **gmoccapy**: **Tool image** and **Create tool** buttons on the tool table page, and toggles
  for the Stock and the program's path lines under the preview.

Create tool asks for the sizes in the machine's units. The file's name says the tool and its
sizes, and an image made on a millimetre machine has ` mm` at the end of its name
(`EndMill D4 L40 mm.wrl`); opened again, the dialog starts from those sizes.

The tool images that come with the package are in
`/usr/lib/dynomotion-cut-simulator/ToolImages` (KMotionCNC's, in inches); the ones you create
go into a `ToolImages` folder beside your ini file (or the folder `TOOL_IMAGE_DIR` names).

## Settings

All optional, in a `[CUT_SIMULATOR]` section of the ini file; lengths are in the machine's units:

| Key | Default | |
|---|---|---|
| `STOCK` | 1 | 0: the Stock starts hidden |
| `STOCK_FOLLOW` | 1 | a run cuts as far as the tool has come; 0: always the finished part |
| `STOCK_BOX` | | the block of a program without a `WORKPIECE` comment |
| `STOCK_FILE` | | a KMotionCNC Stock file to start every program from |
| `STOCK_RESOLUTION` | 0 | the lattice spacing; 0: chosen by the Stock |
| `STOCK_DEFAULT_DIAMETER` | 0 | what a tool cuts with that the tool table does not have (0: nothing) |
| `STOCK_TOOL_SHAPE` | 1 | the tool in the preview drawn from its image; 0: LinuxCNC's cone |
| `STOCK_DONE_PATH` | 1 | the path a run has executed, drawn over the program's lines in the live plot's colours; hidden with the program's lines (AXIS's View > Show program, gmoccapy's Paths toggle) and cleared by the clear-plot button (AXIS's broom, Ctrl-K) |
| `STOCK_PIECE` | 0.05 inch (1.27 mm) | a longer move is cut in pieces of this length, so the cut follows the tool along it |
| `STOCK_LINE_WIDTH` | 1.5 | pixels by which the path lines are kept in front of the cut surface |
| `ROTARY_TABLE` | | the rotary axes that turn the work, from the machine to the work: `A`, `A C` (*Rotary axes*) |
| `ROTARY_HEAD` | | the rotary axes that turn the spindle, from the ram to the spindle: `B`, `C B` |
| `ROTARY_A`, `ROTARY_B`, `ROTARY_C` | A: `X`, B: `Y`, C: `Z`; `ORIGIN` | that axis: its direction (`X`, `-X`, ... or three numbers; a minus turns the other way), then a point of its centre line (three numbers in the machine's units: machine coordinates for a table, from the gauge point for a head) or `ORIGIN` (a table: the origin of the work offset at the program's load) |
| `ROTARY_XYZ` | `AUTO` | what X Y Z are: `TIP` (the tool tip on the part), `SLIDES` (the machine's slides), `AUTO` (by the machine and its kinematics type) |
| `STOCK_ANGLE` | 2 | degrees, 0.25 to 10: a move that turns is cut in pieces that turn no more than this |
| `TOOL_IMAGE_DIR` | `ToolImages` beside the ini file | where created tool images go and are looked for first |
| `TOOL_IMAGES` | | a file naming tool images by tool number (`T1 name.wrl` a line), for a tool table you do not want to edit |

## Good to know

- A loaded program is shown cut as a whole. A run starts from the uncut block; when it is
  stopped, the cut stays where the tool stopped, and the next start begins again. Jogging and
  MDI moves do not cut.
- The start of a program: nothing is cut by the tool merely standing in front of the program's
  first move - where the machine stood when the program was opened, at a tool change in front of
  the first move, or at the tool change at X0 Y0 Z0 that LinuxCNC master's preview puts at the
  start of every program. LinuxCNC's preview does not draw the rapids in front of a program's
  first feed, so they are not cut either: the first feed is cut from where it begins.
  `/tmp/kmotion-stock.log` says how many points of the start were left out.
- The moves before a program's first tool change are cut with the tool in the spindle. When
  another tool comes into the spindle, a loaded program is cut again with it (after a run: at
  the next start). After `T0 M6` nothing is cut.
- A message says once when moves cut nothing: no tool in the spindle, or a tool with neither
  a diameter in the tool table nor a tool image. The messages appear where the GUI shows its
  own (AXIS's notifications, gmoccapy's message list).
- A machine with its own tool change program (`[RS274NGC] REMAP = M6 ...`, as gmoccapy's
  simulated machine has): where that program does not tell the preview of the change, the tool
  changes are read from the program's text instead (`T.. M6`, `M61 Q..`). That reading does not
  follow a tool change inside a subroutine (a message says so) or a tool number that is
  calculated (`T#1`); those moves are cut with the tool of before, or the one in the spindle.
- `M61 Q..` on any machine: LinuxCNC's preview does not always tell of an M61 (LinuxCNC master
  does not). Where it does not, the Cut Simulator reads the M61 from the program's text: from
  its line to the next tool change the moves are cut with its tool. The Q is a plain number
  (`M61 Q2`) or a parameter the program has set to a plain number above (`#1 = 2`, then
  `M61 Q#1`); with a calculated Q (`M61 Q[#1+1]`) the tool in the spindle is taken. Where the
  preview tells of the change, the preview counts.
- That reading has limits, and a message says once when an M61 is not followed for one of
  them: an M61 inside a subroutine, behind a condition or in a loop (`o.. if`, `while`, `do`,
  `repeat`); an M61 in a program that calls subroutines of other files; a program whose tool
  changes are not recorded as its text shows them. Those moves are cut with the tool of before,
  or the one in the spindle. An M61 inside a subroutine file is not read, and no message tells
  of it.
- Lathes, and the QtVCP GUIs (QtDragon and others), are not supported yet.
- On a table shown in slide coordinates the block turns with the table also while you jog it:
  the finished part turns with it.
- What the Cut Simulator does and any trouble it has goes into `/tmp/kmotion-stock.log`.

## Source and licence

MIT licence, (c) DynoMotion Incorporated. The source is in the KMotionX repository,
<https://github.com/TomKerekes/KMotionX>, under `KMotionX/linuxcnc/simcut` (the engine:
`PC VC Examples/KMotionCNC/SimCut.cpp`); `packaging/build-deb.sh` there builds this package for
the system it is run on.

The example `3D_Chips with stock.ngc` is LinuxCNC's `3D_Chips.ngc`, changed; it is copyright of
Rab Gordon, Gary Drew and Paul Corner and under the GPL, as its first lines and the package's
`copyright` file say. The examples `boat-xyzac-stock.ngc`, `boat-xyzbc-stock.ngc`,
`xyzac_switchkins_cut.ngc` and `xyzab-tdr-stock.ngc` are programs of LinuxCNC's sample
configurations, changed (their first lines say how), and under LinuxCNC's licence.
