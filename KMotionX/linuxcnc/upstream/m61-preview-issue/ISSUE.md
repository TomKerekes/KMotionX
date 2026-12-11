<!--
Draft for https://github.com/LinuxCNC/linuxcnc/issues/new
Title:  Preview: the tool recorded for a move does not follow M61 - intended?
Body:   everything below this comment
-->
On master (8dd7b3bffd, run-in-place, Debian 13) the preview records for every move the tool it is made with (`program_geometry.tools` / `tool_numbers`) and keeps the list of tool changes (`canon.tool_list`, the "Tool Change List" in AXIS's G-code properties). Both follow `CHANGE_TOOL()` only. `M61` reaches the preview as `CHANGE_TOOL_NUMBER()`, which since 4fc2d2106e (#4830) tells the Python canon (`set_tool_number`), but the record is not told: the moves after an M61 stay with the tool from before it.

I would like to ask whether that is intended before proposing a change.

### What I measured

A three-tool program (`T1 M6`, `G1 X1`, `T2 M6`, `G1 X2`, `T3 M6`, `G1 X3`), and for case 2 one with an `M61 Q2` in the program, parsed with `gcode.parse()` into a `GLCanon` (script and files below):

| | how the tool gets set | Tool Change List | tool recorded for the moves |
|---|---|---|---|
| 1 | built-in `M6` | 1, 2, 3 | 1, 2, 3 |
| 2 | `T1 M6`, a move, `M61 Q2`, a move | 1 | 1, then still 1 |
| 3 | `REMAP=M6 modalgroup=6 ngc=change_m61`, where `change_m61` ends in `M61 Q#<_selected_tool>` | empty | none for any move |
| 4 | `REMAP=M6` with `change_prolog` / `change_epilog` from stdglue | 1, 2, 3 | 1, 2, 3 |
| 5 | `REMAP=M6 modalgroup=6 ngc=change_m6`, where `change_m6` calls the built-in `M6` | 1, 2, 3 | 1, 2, 3 |

So the two documented ways to remap M6 (4 and 5) are recorded, and M61 (2 and 3) is not. This is not a regression: the preview of 2.9 does nothing at all with M61.

### Why I ask

We draw a material-removal view from the preview's record, cutting each move with the shape of its tool. Case 3 is how we met this: an M6 remap for a machine whose motion controller runs the whole tool change itself, and which then states the result with M61 - no second change request to iocontrol, and none of the built-in M6's spindle stop or move to the change position. With that remap the record holds no tool for any move of a program. Anything else that reads the per-move tool sees the same after an M61.

### The question

Should M61 set the tool of the moves that follow it in the preview's record - without an entry in the Tool Change List, since no tool is changed? Or is the record meant to follow `CHANGE_TOOL()` only, and a remap is expected to end in the built-in M6 or in `change_epilog`, as in cases 4 and 5?

If it is the former I can send a PR: an event from `CHANGE_TOOL_NUMBER()` in `gcodemodule.cc` that starts a new tool ordinal as the ChangeTool case in `gcode_renderer.cc` does, but adds no `ToolChangeRecord`. (A one-line trial, calling `parse_state.canon->change_tool(toolno)` there, sets the tool of the following moves but also enters each M61 in the Tool Change List.)

cc @rene-dev @grandixximo, since this is next to 4fc2d2106e

<details>
<summary>Files to reproduce</summary>

In a run-in-place tree, after `. scripts/rip-environment`, in a directory holding these files:

```
python3 preview_tools.py prog.ngc                                    # case 1
python3 preview_tools.py prog_m61.ngc                                # case 2
INI_FILE_NAME=$PWD/remap_m61.ini python3 preview_tools.py prog.ngc   # case 3
INI_FILE_NAME=$PWD/remap_m6.ini python3 preview_tools.py prog.ngc    # case 5
```

Case 4 is `REMAP=M6 modalgroup=6 prolog=change_prolog ngc=... epilog=change_epilog` with `stdglue.py` from `nc_files/remap_lib/python-stdglue` and a subroutine that ends in `endsub [1]`.

Output of case 3:

```
Tool Change List (canon.tool_list): []
tool_numbers: [None]
  line 3  G1 X1 F10  tool none
  line 5  G1 X2      tool none
  line 7  G1 X3      tool none
```

`prog.ngc`
```
G20 G90 G0 X0 Y0 Z0
T1 M6
G1 X1 F10
T2 M6
G1 X2
T3 M6
G1 X3
M2
```

`prog_m61.ngc`
```
G20 G90 G0 X0 Y0 Z0
T1 M6
G1 X1 F10
M61 Q2
G1 X2
M2
```

`remap_m61.ini`
```
[RS274NGC]
SUBROUTINE_PATH = .
REMAP = M6 modalgroup=6 ngc=change_m61
```

`change_m61.ngc`
```
o<change_m61> sub
(the machine's own tool change sequence goes here)
M61 Q#<_selected_tool>
o<change_m61> endsub
M2
```

`remap_m6.ini`
```
[RS274NGC]
SUBROUTINE_PATH = .
REMAP = M6 modalgroup=6 ngc=change_m6
```

`change_m6.ngc`
```
o<change_m6> sub
(the machine's own tool change sequence goes here)
M6 (inside its own remap: the built-in M6)
o<change_m6> endsub
M2
```

`preview_tools.py`
```python
#!/usr/bin/env python3
"""Which tool does the preview record for each feed move of a program?
In a run-in-place tree, after ". scripts/rip-environment", in this directory:
    python3 preview_tools.py prog.ngc                                    (1: built-in M6)
    python3 preview_tools.py prog_m61.ngc                                (2: M61 in the program)
    INI_FILE_NAME=$PWD/remap_m61.ini python3 preview_tools.py prog.ngc   (3: M6 remap ending in M61)
    INI_FILE_NAME=$PWD/remap_m6.ini python3 preview_tools.py prog.ngc    (5: M6 remap calling the built-in M6)"""
import os, sys, tempfile
import numpy as np
import gcode, rs274.glcanon
from rs274 import glcanon_bake
from rs274.interpret import Tool

class Progress:
    def nextphase(self, *a): pass
    def update(self, *a): pass
    def done(self, *a): pass

class Canon(rs274.glcanon.GLCanon):
    def __init__(self):
        super().__init__(rs274.glcanon.GlCanonDraw.colors, "XYZ")
        self.tools = {n: Tool(id=n, diameter=0.125 * n, pocketno=n) for n in (1, 2, 3)}
        self.progress = Progress()
        self.parameter_file = os.path.join(tempfile.mkdtemp(), "preview.var")
    def get_tool(self, toolno): return self.tools.get(toolno, Tool())
    def get_tool_in_spindle(self): return 0
    def get_selected_tool(self): return -1
    def get_external_angular_units(self): return 1.0
    def get_external_length_units(self): return 1.0
    def get_axis_mask(self): return 7
    def get_block_delete(self): return False

canon = Canon()
canon.configure_program_geometry("XYZ", glcanon_bake.RotationOffsets(), False, want_axis_positions=False)
result, seq = gcode.parse(sys.argv[1], canon, "G20", "G17 G90 G94 G54 G49 G40")
if result > gcode.MIN_ERROR:
    sys.exit("line %d: %s" % (seq, gcode.strerror(result)))
geom = canon.program_geometry
print("Tool Change List (canon.tool_list):", canon.tool_list)
print("tool_numbers:", list(geom.tool_numbers))
feed = np.asarray(geom.kinds) == glcanon_bake.KIND_FEED
lines, tools = np.asarray(geom.lines)[feed], np.asarray(geom.tools)[feed]
source = open(sys.argv[1]).read().splitlines()
for n in sorted(set(int(l) for l in lines)):
    used = sorted(set(geom.tool_numbers[int(t)] or 0 for t in tools[lines == n]))
    print("  line %d  %-10s tool %s" % (n, source[n - 1], ", ".join(str(t) if t else "none" for t in used)))
```

</details>
