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
  `make check-ui` (the dialogs' and menus' logic). `LINUXCNC_DIR=...` names another LinuxCNC tree.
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

   LinuxCNC reads the comment in the coordinate system active at that line (G5x, G92), so the
   block moves with the work offset - unlike KMotionCNC's Stock, which is fixed in machine
   coordinates. A cylinder or tube is taken by its bounding box. Without the comment the block
   is the ini file's `STOCK_BOX` (machine coordinates), else a Stock file, else nothing is drawn
   and a message says so once.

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
  built-in M6, so its changes are recorded. An M61 is recorded by LinuxCNC from 10 November 2026
  on and with the patch `patches/gcodemodule-m61-tool-change.patch`; without either, the moves
  after an M61 are cut with the tool of before.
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
followed. Everything else, and every error, goes into `/tmp/kmotion-stock.log`
(`KMOTION_STOCK_LOG` names another file).

### Units

LinuxCNC's preview counts in inches on every machine: a metric program's lengths come divided
by 25.4, and the GUI brings the status's positions to inches before it draws them. The engine
and KMotionCNC's tool images count in inches too, so the Stock does. What comes in the machine's
units - the ini file's lengths, the tool table's diameters, the status's position and tool
offset - is brought to inches with `Settings.scale`: 1 on an inch machine, 1/25.4 on a metric
one (from `[TRAJ] LINEAR_UNITS`, then the status).

### When the Stock is cut

- A loaded program is cut at once, as a whole: the finished part.
- With `STOCK_FOLLOW = 1`, a run starts from the uncut block and the cut follows the tool: every
  vertex of the lines before the executing line, and on that line the piece the tool is on
  (within 0.01 inch). A long move is cut in pieces of `STOCK_PIECE` (0.05 inch) for that, as
  KMotionCNC plots long moves in pieces of 0.05 s. At the end of the run the whole program is
  cut. A run that is stopped leaves the cut, and the executed path, where the tool stopped; the
  next start begins from the uncut block again.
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

### 4 and 5 axis

The tool tip is where the preview draws the vertex (the tool length offset taken out), and the
tool points as KMotionCNC's viewer turns it: (0, 0, 1) about X by A, then about Y by B, then
about Z by C, from the A, B, C positions the renderer records at each vertex. The part is taken
as fixed and the tool as pivoting about its tip (RTCP, `G43.4`), whatever the machine does to
achieve it - which is right for KMotion's kinematics, where the planner turns the CAD path into
actuator motion. `[DISPLAY] GEOMETRY` must be `XYZ` (the default): the Stock takes the preview's
coordinates as machine coordinates.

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
Python files of this folder, `pictures/`, KMotionCNC's tool images, `stock-demo.ngc`, and
`packaging/README.md` as the user's manual. Everything goes into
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
- Several `(WORKPIECE,...)` pieces, cylinders and tubes as such (one box for now).
- Jogging and MDI moves do not cut.
- Lathes. The QtVCP GUIs: they draw through the same renderer and run a user command file
  too, but `stock_rc.py` knows only gmoccapy's and AXIS's widgets, and nothing was tried there.
- Tool changes inside subroutines and calculated tool numbers where the changes are read from
  the program's text (a remapped M6 that does not tell the preview).
- One draw call per block from Python; a very fine Stock (millions of triangles) may want the
  blocks merged or drawn from C++.
