# The Stock: material removal in LinuxCNC's preview

KMotionCNC's Cut Simulator (the *Stock* of its G Code Viewer) for LinuxCNC: a block of material
that the loaded program cuts, drawn in the preview of gmoccapy, AXIS or any GUI that draws
through LinuxCNC's shared preview renderer (`rs274.glcanon`, LinuxCNC 2.10). Grey is uncut
material, blue a surface cut by a feed, red one cut by a rapid - a crash is visible.

It needs nothing of KMotion at run time: it cuts on any LinuxCNC 2.10 machine, with LinuxCNC's
own motion controller as well. `packaging/` makes it a Debian package of its own, the
*Dynomotion Cut Simulator* (below).

The cutting is KMotionCNC's engine, `SimCut.cpp` (in `PC VC Examples/KMotionCNC/`, with
`SimCut.h` and `SimCutPort.h`; MIT licence, `SimCut-LICENSE.txt` there), unchanged: the same
file serves KMotionCNC. `SimCut_LinuxCNC_Handoff.md` beside it describes the engine, and
`SimCutTest/` is its test (`make run` there: 285 checks).

## Files

- `simcut_module.cc`, `Makefile` - the engine as a Python module, `kmotion_simcut` (pybind11):
  class `Stock` with the poses and meshes as numpy arrays. `make` builds it here; `make check`
  cuts a slot; `make check-feed` runs `stock-demo.ngc` through LinuxCNC's interpreter into it.
- `kmotion_stock.py` - the Stock as a part of the preview's scene: feeds the engine from the
  preview's geometry and the machine's status, draws what the engine hands over.
  `kmotion_stock.install(widget, inifile)` is all a GUI has to call.
- `stock_rc.py` - does that call as the GUI's `[DISPLAY] USER_COMMAND_FILE`.
- `kmotion_machine.py` - the model of a machine with rotary axes and the numeric core of the
  poses; numpy only (no LinuxCNC, GUI or engine). The machines of LinuxCNC's seven kinematics
  modules with rotary joints from their HAL pins, machines described in the ini file, KMotionCNC's
  rule; from the preview's record to the poses the engine cuts with (`Plan`, `map_poses`,
  `map_tail`), the X Y Z across a change of the kinematics type (`timeline`, `resynchronise`),
  the space a run is followed in. Its docstring lists what it offers.
- `kmotion_kinscan.py` - the walk of a program's text for its changes of the kinematics type,
  through subroutine files, `REMAP` bodies, conditions and loops (`scan`), and the laying of the
  walk on the preview's record (`lay`). Standard library only.
- `gmoccapy_stock.py` - under gmoccapy, two toggles under the preview beside the dimensions
  toggle, the Stock and the program's path lines shown or hidden (KMotionCNC's Stock and Paths;
  kept as `view_stock` and `view_paths` in gmoccapy's preferences), and two buttons on the tool table page: **Tool image...**
  gives the selected tool a tool image, **Create tool...** makes one from a basic tool's sizes
  (KMotionCNC's Create Tool). `tool_image.py` does the latter from the command line.
- `axis_stock.py` - under AXIS, a `Stock` menu before `Help`: **Show stock**, **Tool image...**
  and **Remove tool image...** for a tool asked for by number (the one in the spindle offered;
  they edit the tool table file and have LinuxCNC read it again), **Create tool...**, which runs
  `tool_dialog.py`: the Create tool dialog as a process of its own (`--images DIR --table FILE
  --tool N`, `--mm` on a metric machine), for a GUI that is not GTK.
- `packaging/` - the Debian package: `build-deb.sh`, the control file, the user's `README.md`.
- `check.py`, `check_feed.py`, `check_ui.py` - `make check`, `make check-feed` (the Stock fed by
  LinuxCNC's interpreter and by made-up previews, without a display; LinuxCNC stopped) and
  `make check-ui` (the dialogs' and menus' logic, the executed path and the tool drawn in an
  offscreen GL context, the trunnion through the real drawing path). `LINUXCNC_DIR=...` names
  another LinuxCNC tree.
- `check_machine.py` (`make check-machine`) - the model against the verified formulas of
  LinuxCNC's modules (`tests/check_reference.py`, frozen), described machines against the modules
  they describe, the sense of an axis by hand, the live probe's snapshots of a running LinuxCNC.
- `check_poses.py` (`make check-poses`) - from the record to the poses and to the shapes the
  engine cuts: the renderer's cut of a turning move, release 0.1.2's rule unchanged, pieces, X Y
  Z across a change of type against LinuxCNC's compiled modules and its sample `test_3`, the
  switching demo against a logged run, and the demos' shapes (`python3 check_poses.py 6d`).
- `check_follow.py` (`make check-follow`) - `kmotion_stock.py` itself with stand-ins for
  LinuxCNC: which machine an ini file gives and what is said, word for word; the follower of a run
  replayed on a run a real LinuxCNC logged, in every clock of the GUI's timer; a run correcting
  the text; machines without a rotary letter to the bit as release 0.1.2, and build 1's machines
  as its frozen copy (`dist/5axis/verified`).
- `check_kinscan.py` (`make check-kinscan`) - the walk of the text, on LinuxCNC's sample programs
  and on made-up ones whose expected lines are worked by hand.
- `tests/` - `check_reference.py` (the frozen formulas and release 0.1.2's functions), `data/`
  (records and runs of a real LinuxCNC, the live probe's snapshots, the demos' records,
  `switch-oracle.npz`: the compiled modules' numbers for `check-poses`), `kins/` (`make
  check-modules`: LinuxCNC's own kinematics modules compiled unchanged from `LINUXCNC_SRC` and
  held against the model; not part of `make check`), `kinscan/` (the files the walk is tested on;
  `SOURCES.txt` says where each comes from).
- `demos/` - the programs for machines with rotary axes, each with a `WORKPIECE` comment and its
  setup in its first lines: `bar-helix-xyza.ngc` (one table, wrapped), `die-xyzac.ngc` (two
  tables, indexed), `pocket-a90-xyzac.ngc` and `pocket-tcp-xyzac.ngc` (xyzac-trt-kins under each
  type), and LinuxCNC's samples with a block (`boat-xyzac-stock.ngc`, `boat-xyzbc-stock.ngc`,
  `xyzac_switchkins_cut.ngc`, `xyzab-tdr-stock.ngc`). `make_demos.py` writes them all
  (`--check`: the files are what it writes); `record_demos.py` makes their records with
  LinuxCNC's own preview parse into `tests/data/demo-records.npz` (run it, with no LinuxCNC
  running, after a change to a table module's program). The package installs every `demos/*.ngc`
  as an example.
- `3D_Chips with stock.ngc` - LinuxCNC's 3D Chips sample with a `WORKPIECE` comment: a 100 x 100
  x 40 mm block cut with T2, a 1/4 inch ball nose, then a slot round its base with T3, a T-slot
  cutter. The block's top is at Z-50 and the rapids at Z-40 (tool tip), so with the work offset
  at zero and tool lengths of up to 40 mm it runs on LinuxCNC's simulated machines, whose Z
  travel ends at zero; the spindle goes to the top of the travel (`G53 G0 Z0`) before the tool
  change only. `configs/kmotion-sim` opens it at start.
- `stock-demo.ngc` - a 9 x 6 x 1 inch block, two slots and a rapid that crashes into it, cut
  with T1 and its length offset. Every move lies between X-0.5 and 9.5 and Y-0.5 and 6.5, inside
  soft limits of 10. The block's top is at Z-1 and the retracts at Z-0.5, so that a length offset
  of up to half an inch stays under a Z limit near 0 (kmotion-sim's is 0.12). The Minirouter
  bench's simulated limit switches (`BenchLoop.c`) are made at 12 inches for it.

## Setting it up

1. `make` in this folder (needs `python3-pybind11`, `python3-dev`, g++; the module is built
   against the Python that LinuxCNC runs with).
2. In the ini file:

   ```ini
   [DISPLAY]
   USER_COMMAND_FILE = ../../simcut/stock_rc.py    ; from the config folder to this one

   [KMOTION]                       ; or [CUT_SIMULATOR], which is looked in first
   STOCK = 1                       ; the Stock is on
   STOCK_RESOLUTION = 0            ; lattice spacing in machine units; 0: chosen by the Stock
   STOCK_FOLLOW = 1                ; a run cuts as far as the tool has come (0: always the finished part)
   TOOL_IMAGES = toolimages.txt    ; which tool image each tool has (below); optional
   ;TOOL_IMAGE_DIR = /path/to/ToolImages    ; where new tool images go and names without a folder are looked for first (below)
   ;STOCK_BOX = 0 0 -1 4 2 0       ; the block when the program has no WORKPIECE comment (machine units)
   ;STOCK_FILE = part.stock        ; a KMotionCNC Stock file to start every path from
   ;STOCK_LINE_WIDTH = 1.5         ; the path lines are kept in front of the surface by this many pixels
   ;STOCK_DEFAULT_DIAMETER = 0     ; a tool number that is not in the tool table cuts as a flat end mill of this diameter (0: nothing)
   ;STOCK_PIECE = 0.05             ; a move longer than this (machine units) is cut in pieces of it, so the cut follows the tool along it
   ;STOCK_TOOL_SHAPE = 1           ; the tool marker drawn from the tool's image (0: LinuxCNC's cone or cylinder)
   ;STOCK_DONE_PATH = 1            ; the path the run has executed, drawn over the program's lines (0: not)
   ;ROTARY_TABLE = A C             ; the rotary axes that turn the work, machine to work (4 to 6 axes, below)
   ;ROTARY_HEAD = B                ; those that turn the spindle, ram to spindle
   ;ROTARY_A = X 0 50 30           ; an axis: direction (-X: the other sense), then a point of it or ORIGIN
   ;ROTARY_XYZ = AUTO              ; what X Y Z are: TIP, SLIDES, or AUTO (by the machine and its kinematics type)
   ;STOCK_ANGLE = 2                ; degrees a piece of a turning move turns at most (0.25 to 10)
   ```

   `configs/kmotion-sim` (AXIS), `configs/kmotion-minirouter` and `configs/kmotion-3link`
   (gmoccapy) have these. The one `USER_COMMAND_FILE` serves both GUIs: in gmoccapy it adds the
   Stock and Paths toggles under the preview and the Tool image and Create tool buttons on the
   tool table page; in AXIS a `Stock` menu before `Help` (show or hide the Stock, a tool image
   picked for a tool or taken away, the Create tool dialog), the program's lines and the live
   plot being in AXIS's own View menu. The ini is the only place the Stock is set up; a config
   without the `USER_COMMAND_FILE` line has none of it. The keys are read from `[CUT_SIMULATOR]`
   (the package's section, for a machine that has nothing else of KMotion) and then from
   `[KMOTION]`; every one has a default. The lengths among them (`STOCK_BOX`,
   `STOCK_RESOLUTION`, `STOCK_PIECE`, `STOCK_DEFAULT_DIAMETER`) are in the machine's units.
3. Load a program whose first lines declare the stock, as `stock-demo.ngc` does:

   ```
   (WORKPIECE,BOX,XMIN=0,YMIN=0,ZMIN=-2,XMAX=9,YMAX=6,ZMAX=-1)
   ```

   The numbers are in the program's units. LinuxCNC reads them in the units in force at the
   comment's line, and its preview begins every program in the machine's units; a metric program
   on an inch machine, with the comment above its G21, would give a block 25.4 times too big. So
   a comment with no G20/G21 above it takes the units the program moves in (its last G20/G21
   before the first move), and the preview's outline is corrected with it. A comment can also say
   so itself: `(WORKPIECE,BOX,UNITS=MM,XMIN=-50,...)` (UNITS=MM or UNITS=INCH, LinuxCNC's key).

   Every `WORKPIECE` comment of the program counts, as in LinuxCNC's preview: the Stock is the
   union of them, each a box, a cylinder or a tube exactly (its round faces are round, a tube's
   bore is empty), for example

   ```
   (WORKPIECE,BOX,XMIN=0,YMIN=0,ZMIN=-1,XMAX=2,YMAX=1,ZMAX=0)
   (WORKPIECE,CYLINDER,AXIS=Z,X=4,Y=0.5,ZMIN=-1,ZMAX=0,OD=1.5)
   (WORKPIECE,TUBE,AXIS=X,Y=3,Z=-0.5,XMIN=0,XMAX=4,OD=1,ID=0.5)
   ```

   (LinuxCNC master's keys are `OD` and `ID`; the first form of the comments, in some builds of
   2.10, said `DIAMETER` and `INNER_DIAMETER`. The Stock reads both, but LinuxCNC drops a comment
   whose diameter it does not find under its own key, and then neither its preview nor the Stock
   has that piece. Both at once, `OD=1.5,DIAMETER=1.5`, work with either; LinuxCNC warns of the
   key it does not know.)

   LinuxCNC reads each comment in the coordinate system active at its line (G5x, G92, and the
   rotation of G10 L2 R), so the Stock moves and turns with the work offset - unlike
   KMotionCNC's Stock, which is fixed in machine coordinates. Each piece is laid where
   LinuxCNC's outline of it is. One box square to the machine's axes is a block, made as before;
   anything else takes the engine a moment longer to make. Without a comment the block is the
   ini file's `STOCK_BOX` (machine coordinates), else a Stock file, else nothing is drawn and a
   message says so once.

### Tool shapes

A tool cuts with its tool image, named in either of two places. In the tool table, as
`[name.wrl]` at the end of the tool's comment - which is what the **Tool image...** button on
gmoccapy's tool table page writes for the selected tool (it saves the table, LinuxCNC reloads
it, and the Stock cuts the loaded program again with the new shape):

```
T1 P1 Z0.511 D0.125 ;1/8 end mill [EndMill-z 1in .125.wrl]
```

Or in `TOOL_IMAGES`, one tool a line (the table's comment wins when both name one):

```
# tool number, then the file (in a tool image folder unless a folder is given)
T1 EndMill-z 1in .125.wrl
T5 Dovetail-z .750 60deg.wrl
```

New shapes: **Create tool...** (the button on gmoccapy's tool table page, the entry of AXIS's
Stock menu) writes an end mill, ball nose, V bit, T slot or dovetail from its sizes into the tool
image folder, as KMotionCNC's Create Tool dialog does, and gives it to the tool if asked. It shows
KMotionCNC's picture of the tool with its sizes lettered (`pictures/`, from KMotionCNC's
resources), the letters beside the sizes. It starts from the tool's image when that is one it made
(the file name says the type and sizes), its file name the image's so the tool is edited in place,
else from the table's diameter. The sizes are asked for in the machine's units; an image made on a
millimetre machine has ` mm` at the end of its name (`EndMill D4 L40 mm.wrl`), which is how the
dialog knows the name's sizes are millimetres. The image itself is in inches on every machine,
as KMotionCNC's are. `tool_image.py` does the same from the command line (sizes in inches, or in
mm with `--mm` before the tool's kind; the tip at height 0):

```
./tool_image.py endmill  0.125 1.0                      "EndMill D0.125 L1 in.wrl"
./tool_image.py ball     0.25  1.5                      ball.wrl
./tool_image.py v        0.5   60 0 2                   v60.wrl        # diameter, point angle, tip diameter, length
./tool_image.py tslot    0.75  0.25 0.3125 2            tslot.wrl      # diameter, cutter height, neck diameter, length
./tool_image.py dovetail 0.75  60 0.3125 0.375 2        dovetail.wrl   # diameter, side angle, cutter height, neck, length
./tool_image.py --read   dovetail.wrl                                  # the profile the engine makes of any image
```

Put the file in a tool image folder (or name its folder) and its name in the tool's comment or
in `TOOL_IMAGES`. Any VRML tool image KMotionCNC displays works the same way: the engine spins it
about Z.

There are two tool image folders. The ones that came - KMotionCNC's, `KMotion/Data/ToolImages`
of this checkout, or `ToolImages` beside `kmotion_stock.py` in an installed package - and the one
for new images: `TOOL_IMAGE_DIR`; without that key the folder that came where it can be written
(a checkout), else `ToolImages` beside the ini file (an installed package's folder is root's). A
name without a folder is looked for in the folder for new images first.

The tool marker in the preview is drawn from the image as well, where the tool in the spindle has
one: the profile spun about the tool's axis, at the marker's place, in the marker's colour and
transparency. A tool without an image keeps LinuxCNC's cone or cylinder. `STOCK_TOOL_SHAPE = 0`
keeps LinuxCNC's marker for every tool.

These are KMotionCNC's VRML tool images, spun about Z by the engine, at scale 1 (as a Tool
Table Image in KMotionCNC). A tool without an image cuts as a flat end mill of the tool table's
diameter (`D`); a tool number the table does not have cuts as `STOCK_DEFAULT_DIAMETER`
(0: nothing). The image name and the diameter are read from the tool table file as it is saved
(`ToolImages`), not from LinuxCNC's status, which keeps the table as last loaded: an edit in
AXIS's tool editor is in the file at once and in the status only after File > Reload Tool Table.

### The tool of a move

The tool of a move is the one the preview's tool changes give it (`program_tools`):

- Before the program's first tool change, the tool in the spindle. When another tool comes into
  the spindle, a loaded program that has such moves is given to the Stock again: at once while
  the machine is idle and no run has been since the load, else at the next run's start (the
  Stock stays as the run left it until then).
- After a `T0 M6`, none: nothing is cut.
- The preview's interpreter records an M6. KMotionX's M6 remap (`ngc/kmotion_m6.ngc`) ends in the
  built-in M6, so its changes are recorded. LinuxCNC master's preview records no M61. On every
  machine an `M61` in the program's text whose change the record does not have counts from its
  line to the next tool change, the text's or the record's (`text_tool_changes`, `text_counts`,
  `TextTools.over`); where the record has the change, the record wins. Its Q is a plain number,
  or a parameter the text set to a plain number above; a calculated Q is not known, and the tool
  in the spindle is taken there (in the log, and in a message where no tool is there).
  Whether a record has the text's M61 is told by its tool numbers: they are those of the text's
  M6 alone, or of its M6 and M61 together - with LinuxCNC's own `T<spindle> M6` in front or
  without, and first without the changes the record has at lines of the file's subroutines,
  conditions and loops. The limits, each said once where an M61 is not followed for it:
  - an M61 inside a subroutine of the file, behind an O-word's `if` or in a `while`, `do` or
    `repeat`: the text does not tell whether, or how often, it is executed;
  - an M61 in a program that calls subroutines of other files: their moves carry that file's line
    numbers, and by its line number is how an M61 is laid on the record. The record is kept;
  - a record whose tool changes are neither of the two (a change made inside a called file): it
    cannot be told whether it has the M61, and the record is kept.

  An M61 inside a called file is not read, and nothing is said of it.
- A remap that does not tell the preview of the change - gmoccapy's `change_g43.ngc` returns at
  once in the preview, and its Python glue does not call `CHANGE_TOOL` - leaves the preview
  with no tool change at all. Where the ini file has `[RS274NGC] REMAP = M6 ...` or `M61 ...`
  and the preview recorded none, the changes are read from the program's text
  (`text_tool_changes`: `T.. M6`, `M61 Q..`, by line). Its limits: a change inside a subroutine
  is not followed (a message names the line), a calculated tool number (`T#1`, `T[#2+1]`) is
  not known and the tool in the spindle is taken there (in the log), and a change in a branch
  that is not executed counts as executed.

### What the Stock says

Through the GUI's own messages (AXIS's notifications, gmoccapy's message list; `StockPart.notify`,
set by `stock_rc.py`), each once: no Stock is drawn for a program (no `WORKPIECE` comment, no
`STOCK_BOX`; nothing is said about AXIS's own splash program), moves cut nothing (no tool in the
spindle, a tool with neither a diameter nor an image), tool changes in subroutines are not
followed, an M61 of the program's text is not followed (above); on a machine with rotary axes
how they are shown, an ini value that cannot be taken,
a module's pins that cannot be read, a kinematics type the model does not know, the stretches of
a program that are not cut and why, a change of type that a run found (the texts are constants
at the top of `kmotion_stock.py`; the guide, "Rotary axes", lists them). Everything else, and
every error, goes into `/tmp/kmotion-stock.log` (`KMOTION_STOCK_LOG` names another file).

### Units

LinuxCNC's preview counts in inches on every machine: a metric program's lengths come divided
by 25.4, and the GUI brings the status's positions to inches before it draws them. The engine
and KMotionCNC's tool images count in inches too, so the Stock does. What comes in the machine's
units - the ini file's lengths, the tool table's diameters, the status's position and tool
offset - is brought to inches with `Settings.scale`: 1 on an inch machine, 1/25.4 on a metric
one (from `[TRAJ] LINEAR_UNITS`, then the status).

### When the Stock is cut

- A loaded program is cut at once, as a whole: the finished part.
- The start of a program (every machine): a record in front of the program's first move where
  the tool only stands - LinuxCNC master's init `T<tool> M6` at the preview's zero, the point the
  machine stood at when the program was opened, the program's own tool change before its first
  move - cuts nothing: those poses get `SIMPOSE_OFF`, nothing else of them changes (places,
  numbers, tools). The pose the first move begins at keeps its flags when that move is cut (the
  engine does not sweep a move whose pose in front is off). LinuxCNC's renderer (`first_move_`)
  draws no traverse in front of the first feed or arc, so a record's first move is a feed, begun
  at a jump record. The rule for a first move that is a traverse from a tip inside the block (not
  cut, logged) is built and tested on records made by hand; no LinuxCNC of today gives one.
- With `STOCK_FOLLOW = 1`, a run starts from the uncut block and the cut follows the tool: every
  vertex of the lines before the executing line, and on that line the piece the tool is on
  (within 0.01 inch). A long move is cut in pieces of `STOCK_PIECE` (0.05 inch) for that, as
  KMotionCNC plots long moves in pieces of 0.05 s. At the end of the run the whole program is
  cut. A run that is stopped leaves the cut, and the executed path, where the tool stopped; the
  next start begins from the uncut block again.
- The status's line is not where the tool is. Behind KMotion's planner it trails the tool by
  about a second. A plain LinuxCNC names the next line while the tool is still on the one before
  (build 2's run of the boat on `xyzac-trt`: in 65 of 1370 statuses, by up to 0.053 inch), and
  under `G64 P..` it sends a row of feeds in one straight line to the planner as one move with
  the number of the row's last line (`emccanon.cc`, the "naive CAM detector"): the status names
  that line from the row's start on. Release 0.1.2 takes the nearest piece of the status's line,
  or else of the 600 poses after it, and so the cut jumped to a later pass that came within the
  tolerance of the tool (the boat was cut up to a later contour).
- On a machine with a rotary letter (the switch of the guard on line numbers, `StockPart._reach`)
  the follower therefore keeps where the tool was last found in the run, and how far the machine
  can have come since (`_travelled`: from one status to the next the faster of their two speeds
  times the time, or the straight step between the two places where that is more; twice over,
  and 0.02 inch besides). The tool is looked for within that reach first: on the status's line,
  where the nearest piece counts as in 0.1.2 (a helix whose turns lie closer together than the
  tolerance is one line), then on any piece from where the tool was found on, where of the
  places within the tolerance the first along the path is taken. A tool found in front of the
  status's line decides: the cut ends at the piece the tool is on. Only where the reach has no
  place for the tool is the whole of the status's line looked at, as in 0.1.2. A tool that is
  on no piece is followed by the line number as before, but not to a line that the machine
  cannot have come to yet: there the cut waits. A machine that stands - the same place, and
  the status shows no speed: a feed hold, a dwell, a tool change, a run held for a jog - counts
  no way.
  What this does not cover: a status that shows no speed while the machine moves (KMotion's
  status counts its speed from X Y Z alone, so during a move of the rotary axes alone) leaves
  the straight steps to count by, and the wait for a line out of reach is off until the tool is
  found again; a tool off the path that is near a far piece of the status's own line, while the
  reach has no place for it, is taken there as in 0.1.2; and behind a status that trails, the
  cut can lag the tool by more than 0.1.2's where passes lie closer together than the tolerance
  (behind the tool, not ahead of it). A machine without a rotary letter keeps 0.1.2's follower,
  to the bit (`REACH_ON_EVERY_MACHINE`).
- Jogging and MDI moves do not cut (as in KMotionCNC).

### The executed path

With `STOCK_DONE_PATH = 1` (the default) the part of the program's path a run has executed is
drawn over the program's lines as the run proceeds: from the first move to the piece being
executed, and along that piece as far as the tool. Feeds are in the live plot's feed colour
(glcanon's `backplotfeed`, 0.75 0.25 0.25), rapids in its traverse colour (0.30 0.50 0.50), a
little wider than the program's lines. It is cleared when a run starts, and stays after the run
ends until the next start or a program load.

It is taken from the program's own path - the poses the Stock cuts with, and the progress that
feeds the engine - never from samples of the position. The board executes exactly the trajectory
the PC planned, so one status read gives the right picture, and a stall of the status (the board's
status over USB stalls for up to a second now and then) only pauses the frontier. gmoccapy's live
plot (the pencil toggle) is drawn from the samples, so a stall makes it jump in a straight line
across the segments it missed; with the executed path on, the pencil toggle can be left off.

### 4 to 6 axes

The user's side - which machines are shown as they move, the keys, every message - is in
`packaging/README.md`, "Rotary axes". The design is `dist/5axis/design/design-model.md`
(its section "Owner's decisions" is binding; stages in its section 9).

**The model** (`kmotion_machine.py`). Two frames: the machine frame M, whose X Y Z are the
slides as LinuxCNC counts them, and the work frame W, fixed to the work and equal to M while
every rotary axis is at zero. The block is a box in W and the engine cuts in W. A machine is a
chain of tables (the rotary axes that turn the work, from the bed to the work), a chain of heads
(those that turn the spindle, from the ram to the spindle) and strokes (W of 5axiskins, U V W of
maxkins: words that move the tool along itself without a motor; stage 5). Each rotary axis has a
letter, a unit direction, a point of its line (a table's in M, a head's from the gauge point,
both with every rotary at zero) and a sense: +1 is ISO 841's, for a growing angle the tool turns
right-handed about the direction as seen from the work, so a table turns by minus the angle and a
head by plus it; -1 the other way (LinuxCNC's trunnion modules with `conventional-directions` 0).
`kmotioncnc()` is KMotionCNC's rule as a machine: heads C, B, A, all conventional, through the
tip - the picture of release 0.1.2.

**The two kinds of coordinates.** What the X Y Z of the preview and of the DRO are: `TIP` (the
tool tip in W: TCP, KMotionCNC's rule) or `SLIDES` (the slides, P = slides less the tool offset;
the tip is that point carried through the head chain, then into W through the tables). `UNKNOWN`
is a kinematics type the model has no meaning for (a user's own, tool kinematics): nothing is cut
under it. The record's X Y Z A B C (U V W) are cut into pieces by length (`STOCK_PIECE`) and by
angle (`STOCK_ANGLE`) and mapped to the tip and the tool direction in W (`map_poses`); the
status's X Y Z are kept beside them, pose for pose, for the follower and the executed path.

**Which machine** (`MachineSource.choose()`, the one place it is decided): `described`
(`ROTARY_TABLE` or `ROTARY_HEAD`; wins over a module's pins, logged); for a lathe or foam cutter
or a machine with `[KMOTION] KINEMATICS`, nothing described, `KMotionCNC`; `module` (one of
`PIN_MODULES`: xyzac-trt-kins, xyzbc-trt-kins, xyzab_tdr_kins, 5axiskins, maxkins, xyzacb_trsrn, xyzbca_trsrn, made by `km.from_module` from the
pins `km.MODULE_PINS` names, read with `hal.get_value` - `hal` is imported at the first read,
which needs no HAL component of the Stock's own - at every load and once a second; a changed
model gives the program again once the pins stood for `STILL_READS` reads and no run is on);
`one table` (exactly one rotary letter on trivkins and `ROTARY_XYZ` not `TIP`: what
`ROTARY_TABLE = <letter>` would describe, through the work origin of the load); else
`KMotionCNC`. A table axis without a point of its own goes through the work origin in force at
the program's load (`work_origin`), never a later one.

**Where the type comes from** (`MachineSource.live(stat)`): `stat.kins_type` where the status has
it (LinuxCNC master); else the first true `kinstype.is-N` pin; else `motion.kins-type`; else 0.
Its meaning: the module's table by name and `sparm` (`km.switch_types`; `sparm=identityfirst`
puts the identity first); for a described machine on a module the model does not know by name,
master's `stat.kins_type_flags`; `ROTARY_XYZ = TIP` or `SLIDES` over all. `switches()` says
whether a program can change what X Y Z are. A frame takes one sample of the live pose
(`LivePose`, with its type and mode), so a change of type while the machine stands shows at the
next frame.

**From the text to the poses**, on a machine that switches (`StockPart._typed_plan`):

1. `kmotion_kinscan.scan()` walks the program's text from the live type, through the ini file's
   `SUBROUTINE_PATH`, `PROGRAM_PREFIX` and `REMAP` bodies (`read_ini`; the ini file's path is
   `INI_FILE_NAME`, which LinuxCNC's launcher sets), with the status's block delete. A program
   of more than `SCAN_LINES` lines walked or `SCAN_VERTICES` record vertices is not walked:
   `one_type()` makes one pass to see whether it can change the type at all, and the program is
   mapped under the type in force (`TEXT_NOT_READ` if it may change it).
2. `km.timeline(machine, scan, rec, lines, kinds)` lays the walk on the record (`ks.lay`: by
   line number and the kind of each vertex) and gives every vertex its type. Across a change at
   rotary angles that are not zero the preview goes on from the X Y Z of the old type; the
   timeline carries the machine's delta per axis until a plain absolute move words that axis
   again (`resynchronise`, design 4.4). What cannot be followed becomes a `Stretch` that is not
   cut: message 3 (a type the model does not know), 4 (the text does not tell the type) or 5
   (the stale numbers feed into an incremental move, a cycle, G10 L20 and the like), each with
   its reason (`ks.WHY_*`, `km.WHY_*`).
3. `km.Plan(machine, timeline=, start=(position, tool offset, mode at load), learned=)` and
   `km.map_poses()` give the `Poses`. Where the DRO jumps there is one pose at which the tool
   only stands (`Poses.switch`, flags 0): the follower goes through it, and the executed path
   leaves out the segment that ends there.
4. During a run, `StockPart._correct(stat)` (from `_follow`) holds the live type against the
   plan at the moves around the status's line. Where they differ the type is laid on the
   boundary between two moves (`learned`), `km.map_tail()` maps the poses from there again, and
   the tail is exchanged in the engine (`set_pose_count`, `add_poses`) and in the follower's
   arrays without cutting anything twice; message 6 once a program. What a run showed is kept in
   memory per program and starting type for the session's next loads; a correction made before
   anything of the run is cut (a run from a line) is that run's alone.

A machine that does not switch gets `km.Plan(machine, modes=<the one kind>)`: no walk, the
arithmetic of build 1. A machine without a rotary letter goes the released way and gets release
0.1.2's poses and follower results to the bit (`check-follow` part 6).

**Following a run.** On a machine with rotary axes the tool is looked for in X Y Z and the
rotary positions together (`km.follow_space`, 0.005 inch a degree), so a move that only turns is
followed. A line number the record has more than once (subroutine files, loops) is believed
only when the tool stands on that line (`km.lines_go_back`): the status's line trails the tool.

**Drawing.** Where the work turns on a table and X Y Z are the slides, `StockPart.stock_matrix()`
draws the Stock turned as the tables stand now (`work_to_machine` at the live angles), and
`TurnedPart` turns LinuxCNC's `WORKPIECE` outline with it. `ImageToolPart` leans the tool by the
model's direction and, on a head in slide coordinates, draws its tip where the swing puts it
(`tool_shift`). LinuxCNC's program lines, its live plot and the executed path stay in the
DRO's frame, where they are the path of the slides. `[DISPLAY] GEOMETRY` is not read for X Y Z:
rotary letters in it move nothing; a `!` or a minus before X, Y or Z is said (the Stock does not
lie on LinuxCNC's lines then).

## How it hooks in

Nothing in LinuxCNC is patched. `install()` adds a `StockPart` to the widget's scene
(`rs274.glcanon_scene`), before the program lines, and a timer that redraws while the engine
cuts. With `STOCK_DONE_PATH` on it adds a `DonePathPart` after the program's highlight, so that
the executed path lies over the program's lines (at their depth, with the live plot's bias)
whatever the Stock's own toggle says: it keeps the program's path as one `GL_LINES` buffer in the
renderer's per-vertex-colour layout and draws as many of its first segments as the Stock's frontier
says, plus the piece the tool is on up to the tool, through the renderer's line shader (or its
quad-expanding one where the driver refuses the width). The part reads the loaded program from `ctx.canon.program_geometry` (positions, line
numbers, kinds, tools, axis positions), the stock from `ctx.canon.workpieces`, the run from
`ctx.stat`. When the machine has a rotary axis, `install()` wraps
`rs274.glcanon.GLCanon.configure_program_geometry` so that every parse records the axis
positions (the renderer does that only when asked before the parse).

On a machine with a rotary axis `install()` also puts `ImageToolPart` in the place of the
scene's tool (with `STOCK_TOOL_SHAPE` on) and `TurnedPart` in the place of its `WORKPIECE`
outline. `tick()`, from the redraw timer, gives the GUI the messages that waited, follows a run
(`_follow`, with `_correct` for the kinematics type) and watches the machine
(`_watch_machine`: the model once a second, a module's pins with it; the kinematics type every
call; a program that waits for its first run given again when the machine changed). AXIS of a
2.10 from before November 2026 opens its `OPEN_FILE` before the user command file runs, so that
program has no axis positions: `stock_rc.py` has `axis_stock.first_program_again()` open it once
more the way AXIS did. No HAL component is made; `hal.get_value` reads the pins.

Drawing: each block the engine hands over (20 byte vertices - position, kind, direction;
16 bit indices) goes into a VBO and EBO of its own, drawn with a shader that colours by kind
and shades by the surface direction, as KMotionCNC's `Lib3D/Stock3d.cpp` does. The Stock is
pushed back in depth by the width of the path lines so that they show on the cut surface (the
handoff's section 4: KMotionCNC pulls the lines nearer instead), and drawn with
`glPolygonOffset(0, 1)`.

Debugging: with the environment variable `KMOTION_STOCK_DEBUG=<file>` the part appends what it
uploads (each block's vertices, their extent and kinds) and the matrices of a frame now and then.

## The package: Dynomotion Cut Simulator

`packaging/build-deb.sh` builds `dist/dynomotion-cut-simulator_<version>~deb<N>_<arch>.deb` for
the system it is run on (needs `g++`, `make`, `python3-dev`, `python3-pybind11`, `python3-numpy`,
`dpkg-dev`; `lintian` is run when it is there): the engine built for that release's Python, the
Python files of this folder (with `kmotion_machine.py` and `kmotion_kinscan.py`), `pictures/`,
KMotionCNC's tool images, `stock-demo.ngc`, `3D_Chips with stock.ngc` and `demos/*.ngc` as
examples, and `packaging/README.md` as the user's manual; before it packs, it runs `check.py`
and `check_machine.py` on the staged files. Everything goes into
`/usr/lib/dynomotion-cut-simulator` and `/usr/share/doc/dynomotion-cut-simulator`; the user
turns it on with `[DISPLAY] USER_COMMAND_FILE = /usr/lib/dynomotion-cut-simulator/stock_rc.py`
and sets it up in `[CUT_SIMULATOR]`.

One package per Debian release and CPU: the module is tied to the release's Python (Debian 13:
3.13, Debian 12: 3.11). It does not depend on a LinuxCNC package (`Enhances: linuxcnc-uspace`):
its users run a LinuxCNC 2.10 built from source, in place or installed, and no archive has a
packaged one with the new preview yet. On a LinuxCNC without `rs274.glcanon_scene` (2.9, or a
2.10 from before August 2026) `stock_rc.py` says in the GUI's messages that the Stock is not
shown, and the GUI runs on without it.

LinuxCNC's preview is still being worked on (the canon's tool list became a dictionary in
November 2026), and the Stock reads its internals: a package is to be checked against the
LinuxCNC it is meant for - `make check-feed check-ui LINUXCNC_DIR=<that tree>`, then a look at
AXIS and gmoccapy.

## Not yet

- Buttons to save, load and unload Stock files (the part has `save`, `load`, `unload` for a GUI
  to call); the Stock toggle is gmoccapy's and AXIS's (`set_visible` for another GUI), the Paths
  toggle gmoccapy's (AXIS has it in View). gmoccapy's own pencil toggle is the live plot of the
  actual position, which the executed path stands in for.
- The tool image lives in the tool's comment, not in a column of the table (LinuxCNC's table
  has none). gmoccapy's buttons edit its tool table page; AXIS's menu asks for the tool's number
  (its tool table is the separate tooledit program) and edits the table file, then has LinuxCNC
  read it again; another GUI edits the comment or `TOOL_IMAGES`.
- Jogging and MDI moves do not cut.
- Lathes. The QtVCP GUIs: they draw through the same renderer and run a user command file
  too, but `stock_rc.py` knows only gmoccapy's and AXIS's widgets, and nothing was tried there.
- Rotary axes, still to come: a trigger on a change of the tool offset while a
  program waits (it matters on a head in slide coordinates for a program that sets no offset of
  its own: such a program is mapped with tool length zero), joint moves under tip coordinates
  mapped through the slides. (Build 3 took in the heads of `5axiskins` and `maxkins` and the
  strokes W (U, V) along the tool, in the poses and in the follow space; build 4 the nutating
  heads `xyzacb_trsrn` and `xyzbca_trsrn`, their tables and heads from the pins.) Kinematics types that are neither the
  identity nor TCP are not cut. The walk of the text does not follow Python remap bodies or
  M98/M99; a run corrects what it misses. A run's correction maps the whole tail again in the
  GUI's thread, in one call (measured: 0.16 s at 200000 vertices, 2.2 s at two million).
- Tool changes inside subroutines and calculated tool numbers where the changes are read from
  the program's text (a remapped M6 that does not tell the preview).
- One draw call per block from Python; a very fine Stock (millions of triangles) may want the
  blocks merged or drawn from C++.
