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
