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
- A mill or router with `[DISPLAY] GEOMETRY = XYZ` (the default), with or without rotary axes,
  in inches or millimetres.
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

## The block of stock

The program says what it is cut from, in a comment before its first move (LinuxCNC 2.10's
`WORKPIECE` comment, in the program's coordinates and units):

```
(WORKPIECE,BOX,XMIN=0,YMIN=0,ZMIN=-1,XMAX=9,YMAX=6,ZMAX=0)
```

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
| `STOCK_DONE_PATH` | 1 | the path a run has executed, drawn over the program's lines |
| `STOCK_PIECE` | 0.05 inch (1.27 mm) | a longer move is cut in pieces of this length, so the cut follows the tool along it |
| `STOCK_LINE_WIDTH` | 1.5 | pixels by which the path lines are kept in front of the cut surface |
| `TOOL_IMAGE_DIR` | `ToolImages` beside the ini file | where created tool images go and are looked for first |
| `TOOL_IMAGES` | | a file naming tool images by tool number (`T1 name.wrl` a line), for a tool table you do not want to edit |

## Good to know

- A loaded program is shown cut as a whole. A run starts from the uncut block; when it is
  stopped, the cut stays where the tool stopped, and the next start begins again. Jogging and
  MDI moves do not cut.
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
- A program that changes tools with `M61` on a machine without such a remap: a LinuxCNC from
  before 10 November 2026 does not tell the preview of an M61, and its moves are cut with the
  tool of before.
- The block is one box: a `WORKPIECE` cylinder or tube is taken by its bounding box, and of
  several the first counts.
- Lathes, and the QtVCP GUIs (QtDragon and others), are not supported yet.
- What the Cut Simulator does and any trouble it has goes into `/tmp/kmotion-stock.log`.

## Source and licence

MIT licence, (c) DynoMotion Incorporated. The source is in the KMotionX repository,
<https://github.com/TomKerekes/KMotionX>, under `KMotionX/linuxcnc/simcut` (the engine:
`PC VC Examples/KMotionCNC/SimCut.cpp`); `packaging/build-deb.sh` there builds this package for
the system it is run on.

The example `3D_Chips with stock.ngc` is LinuxCNC's `3D_Chips.ngc`, changed; it is copyright of
Rab Gordon, Gary Drew and Paul Corner and under the GPL, as its first lines and the package's
`copyright` file say.
