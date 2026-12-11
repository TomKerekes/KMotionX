# Copyright (c) 2026 DynoMotion Incorporated.  SPDX-License-Identifier: MIT
"""make check-feed: stock-demo.ngc parsed by LinuxCNC's interpreter (the gcode module, as the
preview parses it) and given to the engine through kmotion_stock, without a GUI or a running
LinuxCNC.  Checks that the preview positions are the tool tip (a tool length offset in force), the Stock box from
the WORKPIECE comment, the material removed, and a followed run: the cut and the executed path's
frontier as the run proceeds, after it ends, and at a new start.  LINUXCNC_DIR (or ~/linuxcnc-dev) gives the
run-in-place tree whose lib/python has gcode and linuxcnc.  Run it while LinuxCNC is not running: the
interpreter attaches to a running LinuxCNC's tool table memory and crashes in it."""
import os
import sys
import tempfile
from collections import namedtuple

# the Stock's own log: a file of this test, begun anew at each run (/tmp/kmotion-stock.log is a running LinuxCNC's)
os.environ["KMOTION_STOCK_LOG"] = os.path.join(tempfile.gettempdir(), "kmotion-stock-check-feed.log")
open(os.environ["KMOTION_STOCK_LOG"], "w").close()
HERE = os.path.dirname(os.path.abspath(__file__))
LINUXCNC_DIR = os.environ.get("LINUXCNC_DIR", os.path.expanduser("~/linuxcnc-dev"))
sys.path.insert(0, os.path.join(LINUXCNC_DIR, "lib", "python"))
sys.path.insert(0, HERE)

import numpy as np
import gcode
import rs274.glcanon
from rs274 import glcanon_bake
import kmotion_stock
import kmotion_simcut as sim

Tool = namedtuple("Tool", "id xoffset yoffset zoffset aoffset boffset coffset uoffset voffset woffset "
                          "diameter frontangle backangle orientation")
EMPTY = Tool(-1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)
TOOLS = [EMPTY, Tool(1, 0, 0, 0.5, 0, 0, 0, 0, 0, 0, 0.25, 0, 0, 0)]      # T1: 1/4 inch, length offset 0.5


class Progress:
    def nextphase(self, *a): pass
    def update(self, *a): pass
    def done(self, *a): pass


class Canon(rs274.glcanon.GLCanon):
    """The preview's canon with a tool table and machine facts of its own (what rs274.interpret.StatMixin
    takes from a running LinuxCNC)."""

    def __init__(self):
        rs274.glcanon.GLCanon.__init__(self, rs274.glcanon.GlCanonDraw.colors, "XYZ")
        self.tools = list(TOOLS)
        self.progress = Progress()

    def change_tool(self, pocket):
        rs274.glcanon.GLCanon.change_tool(self, pocket)
        self.tools[0] = self.tools[pocket] if 0 < pocket < len(self.tools) else EMPTY

    def get_tool(self, idx):
        return tuple(self.tools[idx]) if 0 <= idx < len(self.tools) else tuple(EMPTY)

    def get_external_angular_units(self): return 1.0
    def get_external_length_units(self): return 1.0
    def get_axis_mask(self): return 7
    def get_block_delete(self): return False


def check_workpieces(check, td):
    """The Stock from every (WORKPIECE,...) comment, each exactly its shape: four pieces (both
    spellings of the diameters: OD/ID of LinuxCNC master, DIAMETER/INNER_DIAMETER of its first
    form - the other one is ignored with a warning), a box turned by G10 L2 R30, one box square to
    the axes (a plain block, as release 0.1.2 made it), an outline that is no turn and shift of
    its numbers (the box around it), a metric tube on an inch machine (scaled, then fitted), and
    the engine's union of the pieces."""
    import math
    import types
    print("WORKPIECE comments")

    def parse(text):
        canon = Canon()
        canon.parameter_file = os.path.join(td, "wp.var")
        with open(os.path.join(HERE, "..", "configs", "kmotion-sim", "sim.var")) as src, open(canon.parameter_file, "w") as dst:
            for line in src:
                words = line.split()
                dst.write("%s\t0.000000\n" % words[0] if words[:1] in (["5221"], ["5222"], ["5223"]) else line)
        canon.configure_program_geometry("XYZ", glcanon_bake.RotationOffsets(), False, want_axis_positions=False)
        path = os.path.join(td, "wp.ngc")
        with open(path, "w") as f:
            f.write(text)
        result, seq = gcode.parse(path, canon, "G20", "G53 G0 X0 Y0 Z0 G17 G90 G94 G54 G49 G40")
        check(result <= gcode.MIN_ERROR, "parsed (result %d, line %d)" % (result, seq))
        return canon, path
    none = type("S", (), {"box": None})()
    inside = kmotion_stock.tip_in_block

    canon, _ = parse("G20\n"
                     "(WORKPIECE,BOX,XMIN=0,YMIN=0,ZMIN=-1,XMAX=2,YMAX=1,ZMAX=0)\n"
                     "(WORKPIECE,BOX,XMIN=3,YMIN=0,ZMIN=-1,XMAX=5,YMAX=1,ZMAX=0)\n"
                     "(WORKPIECE,CYLINDER,AXIS=Z,X=7,Y=0.5,ZMIN=-1,ZMAX=0,OD=1.5,DIAMETER=1.5)\n"
                     "(WORKPIECE,TUBE,AXIS=X,Y=3,Z=-0.5,XMIN=0,XMAX=4,OD=1,DIAMETER=1,ID=0.5,INNER_DIAMETER=0.5)\n"
                     "G0 X0 Y0 Z1\nG1 X1 F10\nM2\n")
    box = kmotion_stock.stock_box(canon, none)
    solids = getattr(box, "solids", None) or ()
    check(len(solids) == 4, "four comments, four solids: %s" % getattr(box, "about", box))
    check(np.allclose(box[0], (0, -0.25, -1)) and np.allclose(box[1], (7.75, 3.5, 0)), "the box around them: %s" % (box,))
    if len(solids) == 4:
        cyl, tube = solids[2], solids[3]
        check(cyl[0] == sim.SIMSOLID_CYLINDER and np.allclose(cyl[1], (7, 0.5, 0)) and np.allclose(cyl[2][2], (0, 0, 1))
              and np.isclose(cyl[5], 0.75) and cyl[6] == 0 and np.allclose((cyl[3][2], cyl[4][2]), (-1, 0)), "the cylinder about Z, at X 7 Y 0.5")
        check(tube[0] == sim.SIMSOLID_CYLINDER and np.allclose(tube[1], (0, 3, -0.5)) and np.allclose(tube[2][2], (1, 0, 0))
              and np.allclose((tube[5], tube[6]), (0.5, 0.25)) and np.allclose((tube[3][2], tube[4][2]), (0, 4)), "the tube along X, its bore")
    check(inside((1, 0.5, -0.5), box) and not inside((2.5, 0.5, -0.5), box) and not inside((2, 3, -0.5), box)
          and inside((2, 3.4, -0.5), box) and inside((7.7, 0.5, -0.5), box) and not inside((7.7, 1.2, -0.5), box),
          "a tip in a piece is in the Stock; between the boxes, in the tube's bore, beside the cylinder it is not")
    stock = sim.Stock()
    me = types.SimpleNamespace(_loaded=False, _box=None, stock=stock, settings=types.SimpleNamespace(resolution=0.01))
    kmotion_stock.StockPart._define(me, box)
    stock.cut_all()
    stock.wait_idle(120000)
    st = stock.stats()
    exact = 2 + 2 + math.pi * 0.75 ** 2 + math.pi * (0.5 ** 2 - 0.25 ** 2) * 4
    vol = sum(st["volume"]) / 3
    # (faces on the lattice's nodes count half a cell more: +0.4 % at this step)
    check(abs(vol - exact) < 0.01 * exact, "the engine's union: volume %.4f, the pieces' %.4f (%+.2f %%)" % (vol, exact, 100 * (vol / exact - 1)))
    made = me._box
    kmotion_stock.StockPart._define(me, kmotion_stock.stock_box(canon, none))
    check(me._box is made, "the same comments again: the Stock is not made again")

    canon, _ = parse("G20\nG10 L2 P1 X1 Y2 Z0 R30\nG54\n(WORKPIECE,BOX,XMIN=0,YMIN=0,ZMIN=-1,XMAX=2,YMAX=1,ZMAX=0)\nG0 X0 Y0 Z1\nM2\n")
    box = kmotion_stock.stock_box(canon, none)
    c, s = math.cos(math.radians(30)), math.sin(math.radians(30))
    one = (getattr(box, "solids", None) or (None,))[0]
    check(one is not None and np.allclose(one[1], (1, 2, 0)) and np.allclose(one[2][0], (c, s, 0)) and np.allclose(one[2][1], (-s, c, 0))
          and np.allclose(box[0], (1 - s, 2, -1)) and np.allclose(box[1], (1 + 2 * c, 2 + 2 * s + c, 0)),
          "a box under G10 L2 R30: at the work offset, turned 30 degrees (%s)" % (box,))
    if one is not None:
        stock.define_solids([one], 0.01)
        stock.cut_all()
        stock.wait_idle(120000)
        vol = sum(stock.stats()["volume"]) / 3
        check(abs(vol - 2) < 0.01, "... cut as it stands: volume %.4f (2)" % vol)

    canon, _ = parse("G20\nG10 L2 P1 X1 Y2 Z0 R90\nG54\n(WORKPIECE,BOX,XMIN=0,YMIN=0,ZMIN=-1,XMAX=2,YMAX=1,ZMAX=0)\nG0 X0 Y0 Z1\nM2\n")
    box = kmotion_stock.stock_box(canon, none)
    check(getattr(box, "solids", 1) is None and np.allclose(box[0], (0, 2, -1)) and np.allclose(box[1], (1, 4, 0))
          and box == (tuple(box[0]), tuple(box[1])), "one box square to the axes (turned 90 degrees): a plain block %s" % (box,))
    wp = canon.workpieces[0]
    wp.machine_points = np.asarray(wp.machine_points) * np.array((1.5, 1.0, 1.0))
    box = kmotion_stock.stock_box(canon, none)
    check(getattr(box, "solids", 1) is None and np.allclose(box[0], (0, 2, -1)) and np.allclose(box[1], (1.5, 4, 0)),
          "an outline that is no turn and shift of its numbers: the box around it %s" % (box,))

    canon, path = parse("(WORKPIECE,TUBE,AXIS=Z,X=10,Y=0,ZMIN=-20,ZMAX=0,OD=50,DIAMETER=50,ID=20,INNER_DIAMETER=20)\n"
                        "G21\nG0 X0 Y0 Z10\nG1 X5 F100\nM2\n")
    stat = types.SimpleNamespace(file=path, linear_units=1 / 25.4, g5x_offset=(0.0,) * 9, g92_offset=(0.0,) * 9, rotation_xy=0.0)
    n = kmotion_stock.workpiece_units(canon, stat, canon.program_geometry)
    one = (getattr(kmotion_stock.stock_box(canon, none), "solids", None) or (None,))[0]
    check(n == 1 and one is not None and np.allclose((one[5], one[6], one[3][2]), (25 / 25.4, 10 / 25.4, -20 / 25.4))
          and np.allclose(one[1], (10 / 25.4, 0, 0)), "a metric tube on an inch machine: scaled, then laid on its outline")


def main():
    fails = 0

    def check(ok, text):
        nonlocal fails
        print("  %s  %s" % ("pass" if ok else "FAIL", text))
        if not ok: fails += 1

    canon = Canon()
    td = tempfile.mkdtemp()
    canon.parameter_file = os.path.join(td, "sim.var")
    # kmotion-sim's parameters, without its G54 offset (its Z puts the 3D Chips block below the spindle's
    # home): the positions below are the demo's own, with no work offset
    with open(os.path.join(HERE, "..", "configs", "kmotion-sim", "sim.var")) as src, open(canon.parameter_file, "w") as dst:
        for line in src:
            words = line.split()
            dst.write("%s\t0.000000\n" % words[0] if words[:1] in (["5221"], ["5222"], ["5223"]) else line)
    canon.configure_program_geometry("XYZ", glcanon_bake.RotationOffsets(), False, want_axis_positions=False)
    # Without a running LinuxCNC the interpreter has no tool table (it lives in shared memory), so the
    # demo is parsed with the tool's length offset given as G43.1 in place of T1 M6 G43 H1
    program = os.path.join(td, "stock-demo.ngc")
    with open(os.path.join(HERE, "stock-demo.ngc")) as src, open(program, "w") as dst:
        for line in src:
            dst.write("G43.1 Z0.5\n" if line.startswith("T1 M6") else line)
    result, seq = gcode.parse(program, canon, "G20", "G53 G0 X0 Y0 Z0 G17 G90 G94 G54 G49 G40")
    check(result <= gcode.MIN_ERROR, "stock-demo.ngc (with G43.1) parsed (result %d, line %d)" % (result, seq))
    geom = canon.program_geometry
    n = len(geom)
    print("  %d vertices, lines %s..%s, tools %s, offsets %s" % (n, geom.lines.min(), geom.lines.max(),
          sorted(set(int(t) for t in geom.tools)), geom.tool_offsets))

    # the tool tip: the move of line 6 (G1 Z-0.25) ends at Z -0.25
    pos = geom.positions(0)
    i = int(np.nonzero(geom.lines == 7)[0][-1])
    tip = kmotion_stock.tip_positions(geom)
    print("  line 7 ends at drawn Z %.4f, tip Z %.4f, with a length offset of %.2f in force" % (pos[i][2], tip[i][2], geom.tool_offset_at(i)[2]))
    check(abs(tip[i][2] - (-1.25)) < 1e-4, "the tool tip is where the program says (Z -1.25): the preview draws the tip")

    # the tool table's diameters, from the preview's own table as this LinuxCNC keeps it (a list of the
    # status's entries, or {tool number: Tool} since November 2026)
    import rs274.interpret

    class TableStat:
        tool_table = tuple(TOOLS) + (Tool(7, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0.125, 0, 0, 0),)
        tool_in_spindle = 0
    own = rs274.interpret.StatMixin(TableStat(), 0)
    check(kmotion_stock.table_diameters(own) == {1: 0.25, 7: 0.125},
          "the tool table's diameters from the preview's own table, a %s here: %s" % (type(own.tools).__name__, kmotion_stock.table_diameters(own)))
    own.change_tool(7)
    check(kmotion_stock.table_diameters(own) == {1: 0.25, 7: 0.125}, "... and after a tool change in the preview")
    check(kmotion_stock.table_diameters(type("C", (), {"tools": {1: TOOLS[1]}})()) == {1: 0.25}
          and kmotion_stock.table_diameters(type("C", (), {"tools": [(-1, 0.0), TOOLS[1]]})()) == {1: 0.25}
          and kmotion_stock.table_diameters(object()) == {}, "both forms read: by tool number, and a list with a bare tuple for the empty spindle")
    # ... and from the tool table file's D words, which win over the status's: the file is what the user
    # last saved, the status has the table as last loaded (AXIS's tool editor saves and no more)
    tdir = tempfile.mkdtemp(prefix="stock-table-")
    tfile = os.path.join(tdir, "tool.tbl")
    with open(tfile, "w") as f:
        f.write("T1 P1 D0.25 Z0.5 ;1/4 end mill\nT7 P7 D0.125 ;[v60.wrl]\nT9 P9 Z1 ;no diameter\n")
    timages = kmotion_stock.ToolImages(None, HERE, tool_table=tfile)
    check(timages.diameters() == {1: 0.25, 7: 0.125} and timages.diameters(2.0) == {1: 0.5, 7: 0.25}
          and timages.from_table == {7: "v60.wrl"}, "the tool table file's D words, and scaled: %s" % timages.diameters())
    with open(tfile, "w") as f:
        f.write("T1 P1 D0.5 Z0.5 ;1/2 end mill\n")
    st = os.stat(tfile)
    os.utime(tfile, (st.st_mtime + 2, st.st_mtime + 2))        # (a save within the same second would look unchanged)
    seen = timages.changed()
    timages.reload()
    check(seen and timages.diameters() == {1: 0.5} and not timages.from_table, "the file edited: seen, and read again: %s" % timages.diameters())

    box = kmotion_stock.stock_box(canon, type("S", (), {"box": None})())
    check(box is not None and np.allclose(box[0], (0, 0, -2)) and np.allclose(box[1], (9, 6, -1)), "the Stock box from the WORKPIECE comment: %s" % (box,))

    stock = sim.Stock()
    stock.define(box[0], box[1], 0.01)
    images = kmotion_stock.ToolImages(None, HERE)
    fed = kmotion_stock.program_poses(geom, stock, images, {0: 0.25, 1: 0.25})
    check(fed is not None and stock.nb_poses() == n, "%d poses given to the engine (one a vertex: no pieces asked for)" % stock.nb_poses())
    stock.cut_all()
    check(stock.wait_idle(180000), "cut")
    st = stock.stats()
    block = 9.0 * 6.0 * 1.0
    removed = block - st["volume"][2]
    # slot 1 (0.25 wide, 0.25 deep, through the block, 9 long), slot 2 (0.125 deep, through, 6 long) less its
    # crossing of slot 1, and the rapid inside the block (0.1 deep, from X2 to X7 with round ends) less its
    # crossing of slot 2
    import math
    expect = (0.25 * 0.25 * 9.0 + 0.25 * 0.125 * 6.0 - 0.25 * 0.25 * 0.125
              + (0.25 * 5.0 + math.pi * 0.125 ** 2) * 0.1 - 0.25 * 0.25 * 0.1)
    check(abs(removed - expect) < 0.05 * expect, "removed %.4f cubic inch of %.4f expected (lattice %s)" % (removed, expect, st["nodes"]))
    meshes = stock.take_meshes()
    kinds = set()
    for _slot, v, t in meshes:
        verts = np.frombuffer(bytes(v), dtype=np.dtype([("xyz", np.float32, 3), ("kind", np.float32), ("dir", np.uint32)]))
        kinds.update(np.unique(np.round(verts["kind"])).astype(int).tolist())
    check(kinds >= {0, 1, 2}, "the surface has uncut, feed-cut and rapid-cut parts (kinds %s) in %d meshes" % (sorted(kinds), len(meshes)))

    flags = kmotion_stock.pose_flags(geom.kinds)
    check(flags[0] == 0 and (flags[1:] & sim.SIMPOSE_MOVE).all(), "every vertex but the first is a move")

    # the executed path's lines, from the poses given
    _lines, tips, flags = fed
    rapid = (flags[1:] & sim.SIMPOSE_RAPID) != 0
    verts = kmotion_stock.done_path_vertices(tips, flags, (1, 0, 0, 1), (0, 1, 0, 1))
    check(verts.shape == (2 * (n - 1), 8) and np.array_equal(verts[0::2, :3], tips[:-1]) and np.array_equal(verts[1::2, :3], tips[1:])
          and np.array_equal(verts[0::2, 4] == 1, rapid) and np.array_equal(verts[1::2, 3] == 1, ~rapid) and 0 < rapid.sum() < n - 1,
          "the executed path's lines: a segment a move in path order, %d rapids in the traverse colour and %d feeds in the feed colour"
          % (rapid.sum(), (~rapid).sum()))
    v = kmotion_stock.done_path_vertices(np.array([[0, 0, 0], [1, 0, 0], [2, 0, 0]], np.float32),
                                         np.array([0, sim.SIMPOSE_MOVE, 0], np.int32), (1, 0, 0, 1), (0, 1, 0, 1))
    check(np.array_equal(v[2, :3], v[3, :3]) and np.array_equal(v[0, :3], [0, 0, 0]) and np.array_equal(v[1, :3], [1, 0, 0]),
          "a pose without a move (a dwell, a tool change) gets a segment of no length")

    # a run, followed: the StockPart with a stand-in ini and status
    class Ini:
        def find(self, section, key):
            return {("KMOTION", "STOCK_RESOLUTION"): "0.01", ("KMOTION", "STOCK_DEFAULT_DIAMETER"): "0.25",
                    ("TRAJ", "COORDINATES"): "XYZ"}.get((section, key))   # (tool 0 here: no T1 M6 without a tool table)

    class Stat:
        task_mode = 1                                   # MODE_MANUAL
        interp_state = 1                                # INTERP_IDLE
        motion_line = 0
        queue = 0                                       # moves of a program queued in motion
        paused = False
        read_line = 1                                   # the line the interpreter reads (0 at the end of the file)
        actual_position = (0.0,) * 9
        tool_offset = (0.0,) * 9
        linear_units = 1 / 25.4                         # an inch machine

    canon.tools = list(TOOLS)
    part = kmotion_stock.StockPart(kmotion_stock.Settings(Ini(), td))
    stat = Stat()
    part.load_program(canon, stat)
    given = part.stock.nb_poses()                       # the vertices, the long moves in pieces
    check(part.stock.wait_idle(180000) and abs((block - part.stock.stats()["volume"][2]) - expect) < 0.04 * expect,
          "the part cuts the whole program when it is loaded while the machine is idle")
    stat.task_mode, stat.interp_state = 2, 2            # MODE_AUTO, running
    stat.queue = 10
    stat.motion_line = 8                                # G1 X9.5: the first slot, the tool half way along it
    stat.actual_position = (4.5, 3.0, -1.25 + 0.5, 0, 0, 0, 0, 0, 0)
    stat.tool_offset = (0, 0, 0.5, 0, 0, 0, 0, 0, 0)
    part._follow(stat)
    check(part._running and 0 < part._done < part.stock.nb_poses() and abs(part._tips[part._done - 1][0] - 4.5) <= 0.06,
          "a run started: the Stock is cut again up to the piece the tool is on (%d poses of %d, the last at X %.3f for the tool at X 4.5)"
          % (part._done, part.stock.nb_poses(), part._tips[part._done - 1][0]))
    tip = np.array(stat.actual_position[:3]) - np.array(stat.tool_offset[:3])
    segs, frac = part.frontier
    end = part.frontier_point()
    check(0 < segs <= part._done - 1 and end is not None and np.allclose(end, tip, atol=1e-3) and abs(part._tips[segs][0] - 4.5) <= 0.06,
          "the executed path: %d whole segments, then the piece the tool is on as far as the tool (its end %s for the tool at %s)"
          % (segs, end.round(3), tip))
    stat.actual_position = (4.52, 3.0, -1.25 + 0.5, 0, 0, 0, 0, 0, 0)      # a little further along the same piece
    part._follow(stat)
    segs2, frac2 = part.frontier
    end2 = part.frontier_point()
    check((segs2, frac2) > (segs, frac) and 0 < frac2 < 1 and abs(end2[0] - 4.52) < 1e-3 and part._done == part._progress(stat)[0],
          "... and follows the tool within the piece (%.2f of segment %d, the end at X %.3f for the tool at X 4.52)" % (frac2, segs2, end2[0]))
    part.stock.wait_idle(180000)
    st = part.stock.stats()
    check(st["applied"] == part._done and 0.22 < block - st["volume"][2] < 0.34,
          "... and the engine has cut %d poses, %.4f cubic inch (half of the first slot: 0.28)" % (st["applied"], block - st["volume"][2]))
    stat.actual_position = (4.5, 2.5, -1.125 + 0.5, 0, 0, 0, 0, 0, 0)   # the tool already on line 12 while the status still says 8
    part._follow(stat)
    check(int(part._lines[part._done - 1]) == 12 and abs(part._tips[part._done - 1][1] - 2.5) <= 0.06,
          "the status's line trailing the tool: the tool is found on line 12's piece and the cut brought there (%d poses)" % part._done)
    stat.motion_line = 12                               # the second slot, G1 Y6.5, the tool a little way in
    stat.actual_position = (4.5, 2.5, -1.125 + 0.5, 0, 0, 0, 0, 0, 0)
    part._follow(stat)
    check(abs(part._tips[part._done - 1][1] - 2.5) <= 0.06, "later in the run: up to the piece of line 12 the tool is on (%d poses, the last at Y %.3f for the tool at Y 2.5)" % (part._done, part._tips[part._done - 1][1]))
    end = part.frontier_point()
    check(part.frontier > (segs2, frac2) and np.allclose(end, (4.5, 2.5, -1.125), atol=1e-3),
          "the executed path has come to line 12, its end at %s for the tool there" % (end.round(3),))
    stat.motion_line = 8
    stat.actual_position = (6.0, 3.0, -0.5 + 0.5, 0, 0, 0, 0, 0, 0)
    before = part._done
    front = part.frontier
    part._follow(stat)
    check(part._done == before and part.frontier == front, "a line number seen again (a loop, a late status) never takes cuts, or the executed path, back")
    stat.task_mode, stat.interp_state = 1, 1            # paused and the GUI in manual to jog: task reports MANUAL and the interpreter idle ...
    part._stat = stat                                   # as draw() leaves it
    part.tick()
    check(part._running and part._done == before and part.frontier == front,
          "... but the program's moves stay queued (%d): the run only stands, nothing is cut again" % stat.queue)

    class Reloaded:                                     # gmoccapy reloads the display meanwhile: the same program, a new canon
        program_geometry, workpieces, tools = canon.program_geometry, canon.workpieces, canon.tools
    part.load_program(Reloaded(), stat)
    check(part._running and part._done == before and part.frontier == front and part.stock.nb_poses() == given,
          "the same program loaded again while the run stands keeps the run, its cuts and the executed path")
    stat.task_mode, stat.queue = 2, 0                   # an abort: the queue emptied (the executing line keeps its last value) ...
    part.load_program(Reloaded(), stat)                 # ... and gmoccapy reloads the display at once, before any tick
    again = part.tick()
    removed = block - part.stock.stats()["volume"][2] if part.stock.wait_idle(180000) else 0
    check(not part._running and part._done == before and 0.3 * expect < removed < 0.8 * expect,
          "the run stopped, the display reloaded in the same moment: the cut stays as it was (%.3f of %.3f cubic inch)" % (removed, expect))
    check(part.frontier == front and np.allclose(part.frontier_point(), end, atol=1e-6), "... and the executed path stays as it was, to where it stopped")
    check(part.clear_executed() and part.executed_range()[0] == front[0] and part.frontier == front and part._done == before,
          "the GUI's clear-plot button hides the executed path drawn so far and leaves the cut")
    stat.task_mode, stat.interp_state = 2, 2            # a new start, the tool at X 1 on the first slot
    stat.queue = 10
    stat.motion_line = 8
    stat.actual_position = (1.0, 3.0, -1.25 + 0.5, 0, 0, 0, 0, 0, 0)
    part._follow(stat)
    end3 = part.frontier_point()
    check(part._running and part.frontier < front and part._done < before and end3 is not None and abs(end3[0] - 1.0) < 1e-3,
          "a new start clears it: the executed path begins again, up to the tool (X %.3f)" % end3[0])
    stat.motion_line, stat.read_line = 0, 0             # cleared lines with the interpreter idle: an abort in progress, not the end
    stat.interp_state = 1
    part._follow(stat)
    check(part._running and not part._eof, "cleared line numbers with the interpreter idle (an abort draining) are not the program's end")
    stat.interp_state = 4                               # the program read to its end: task clears the lines, the interpreter waits for the last moves
    part._follow(stat)
    check(part._running and part._eof, "the end of the program read, its last moves in flight: noted")
    stat.task_mode, stat.interp_state, stat.queue = 2, 1, 0   # ... and done
    again = part.tick()
    check(again and not part._running and part.stock.wait_idle(180000) and abs((block - part.stock.stats()["volume"][2]) - expect) < 0.04 * expect,
          "the run complete: the whole program is cut (the moves after the last line seen too)")
    stat.task_mode = 1

    class Loaded:                                       # the same program loaded again, the machine idle: a new canon object
        program_geometry, workpieces, tools = canon.program_geometry, canon.workpieces, canon.tools
    kept = part.frontier
    part.load_program(Loaded(), stat)
    check(part.frontier == kept and part.stock.nb_poses() == given and part._canon is not canon,
          "the same program loaded again while idle keeps the Stock and the executed path as they are")
    # a metric program on the inch machine with its WORKPIECE comment above its G21: the preview begins
    # the parse in the machine's units and reads the comment's 50 as inches; the part takes the
    # program's units for it (and leaves a comment that says UNITS= alone)
    mm = os.path.join(td, "mm.ngc")
    with open(mm, "w") as f:
        # shaped like the 3D_Chips sample: parameters between the inch preamble and the G21 (the path's
        # start vertex was labelled with one of their lines, above the G21)
        f.write("(WORKPIECE,BOX,XMIN=-50,YMIN=-50,ZMIN=-40,XMAX=50,YMAX=50,ZMAX=0)\nG20 G90 G17 G54 G94\n#<xs> = 1.0\n#<zs> = 1.0\n"
                "#<fs> = 1.0\n#<rpm> = 1600\n\nN30 G21\nN40 G90\nG64\nS#<rpm> M3\n"
                "(WORKPIECE,BOX,UNITS=INCH,XMIN=0,YMIN=0,ZMIN=0,XMAX=1,YMAX=1,ZMAX=1)\nG0 Z[#<zs>*10.]\nG0 X[#<xs>*53.] Y-56.128\n"
                "G1 Z[#<zs>*-5] F[#<fs>*100]\nM2\n")
    canon2 = Canon()
    canon2.parameter_file = canon.parameter_file
    canon2.configure_program_geometry("XYZ", glcanon_bake.RotationOffsets(), False, want_axis_positions=False)
    result, seq = gcode.parse(mm, canon2, "G20", "G53 G0 X0 Y0 Z0 G17 G90 G94 G54 G49 G40")
    big = canon2.workpieces[0].machine_points.max(axis=0) if len(canon2.workpieces) == 2 else (0,)
    check(result <= gcode.MIN_ERROR and len(canon2.workpieces) == 2 and abs(big[0] - 50.0) < 1e-6,
          "a metric program parsed as the preview does on an inch machine: its WORKPIECE above the G21 read as inches (X to %.1f; "
          "the path's vertices labelled with lines %s, %s..)" % (big[0], canon2.program_geometry.lines[0], canon2.program_geometry.lines[1]))
    stat2 = Stat()
    stat2.file = mm
    part.load_program(canon2, stat2)                   # another program into the first part: a fresh load
    check(part.frontier == (0, 0.0) and part.frontier_point() is None and part.stock.nb_poses() != given,
          "another program loaded clears the executed path and cuts it whole (%d poses)" % part.stock.nb_poses())
    part.stock.wait_idle(60000)
    part2 = kmotion_stock.StockPart(kmotion_stock.Settings(Ini(), td))
    part2.load_program(canon2, stat2)
    box = kmotion_stock.stock_box(canon2, part2.settings)
    check(np.allclose(box[0], (-50 / 25.4, -50 / 25.4, -40 / 25.4)) and np.allclose(box[1], (50 / 25.4, 50 / 25.4, 1.0))
          and len(getattr(box, "solids", None) or ()) == 2 and np.allclose(box.solids[0][4], (50 / 25.4, 50 / 25.4, 0.0)),
          "the Stock takes the comment in the program's units, mm, and the inch cube of the other comment with it: %s"
          % (tuple(round(v, 3) for v in box[1]),))
    wp = canon2.workpieces
    check(np.allclose(wp[0].points, wp[0].machine_points) and abs(wp[0].params["XMAX"] - 50 / 25.4) < 1e-9,
          "the preview's outline and the comment's params follow")
    check(abs(wp[1].machine_points.max() - 1.0) < 1e-9, "a comment that says UNITS=INCH is left alone")
    part2.stock.wait_idle(60000)
    check(part.settings.scale == 1.0 and not part.settings.metric, "an inch machine by its status: the ini file's lengths are inches as given")

    # a metric machine.  The preview's scene is in inches there too (LinuxCNC's internal unit), so what
    # the ini file, the tool table and the status give in mm is brought to inches: the demo's path as
    # the preview has it, without its WORKPIECE comment, in the ini file's box
    class MetricIni:
        def find(self, section, key):
            return {("CUT_SIMULATOR", "STOCK_RESOLUTION"): "0.254", ("CUT_SIMULATOR", "STOCK_DEFAULT_DIAMETER"): "6.35",
                    ("CUT_SIMULATOR", "STOCK_BOX"): "0 0 -50.8 228.6 152.4 -25.4", ("CUT_SIMULATOR", "STOCK_PIECE"): "2.54",
                    ("TRAJ", "LINEAR_UNITS"): "mm", ("TRAJ", "COORDINATES"): "XYZ"}.get((section, key))
    ms = kmotion_stock.Settings(MetricIni(), td)
    check(ms.metric and abs(ms.resolution - 0.01) < 1e-9 and abs(ms.default_diameter - 0.25) < 1e-9 and abs(ms.piece - 0.1) < 1e-9
          and np.allclose(ms.box, ((0, 0, -2), (9, 6, -1))),
          "[TRAJ] LINEAR_UNITS = mm: the ini file's box, resolution, default diameter and piece length, given in mm, are taken as inches (box %s)"
          % (tuple(tuple(round(v, 3) for v in c) for c in ms.box),))
    # a comment behind a value on its line comes with the value from LinuxCNC's ini reader; a value
    # that is no number leaves its default and is said, and the Stock is installed all the same
    class CommentIni:
        def find(self, section, key):
            return {("CUT_SIMULATOR", "STOCK_BOX"): "0 0 -50.8 228.6 152.4 -25.4        ; xmin ymin zmin xmax ymax zmax",
                    ("CUT_SIMULATOR", "STOCK_RESOLUTION"): "0.254 # the lattice", ("CUT_SIMULATOR", "STOCK_FOLLOW"): "0\t; the finished part",
                    ("CUT_SIMULATOR", "STOCK_FILE"): "; none", ("CUT_SIMULATOR", "TOOL_IMAGES"): "my#1 images.txt ; by tool number",
                    ("TRAJ", "LINEAR_UNITS"): "mm", ("TRAJ", "COORDINATES"): "XYZ"}.get((section, key))
    cs = kmotion_stock.Settings(CommentIni(), td)
    check(np.allclose(cs.box, ((0, 0, -2), (9, 6, -1))) and abs(cs.resolution - 0.01) < 1e-9 and not cs.follow
          and cs.stock_file is None and cs.tool_images == os.path.join(td, "my#1 images.txt") and not cs.problems,
          "a comment behind an ini value (; or #) is not the value's: box %s, images %r" % (cs.given_box, cs.tool_images))

    class WrongIni:
        def find(self, section, key):
            return {("CUT_SIMULATOR", "STOCK_BOX"): "0 0 -1 9 6", ("CUT_SIMULATOR", "STOCK_RESOLUTION"): "fine",
                    ("CUT_SIMULATOR", "STOCK_PIECE"): "0,05", ("TRAJ", "COORDINATES"): "XYZ"}.get((section, key))
    ws = kmotion_stock.Settings(WrongIni(), td)
    wpart = kmotion_stock.StockPart(ws)
    check(ws.given_box is None and ws.given_resolution == 0 and ws.given_piece is None and len(ws.problems) == 3
          and len(wpart._notices) == 3 and "STOCK_BOX" in wpart._notices[0] + wpart._notices[1] + wpart._notices[2],
          "ini values that cannot be taken stay at their defaults and are said: %s" % "; ".join(ws.problems))

    mm_tools = [EMPTY, TOOLS[1]._replace(diameter=6.35, zoffset=12.7)]
    d = kmotion_stock.table_diameters(type("C", (), {"tools": mm_tools})(), ms.scale)
    check(list(d) == [1] and abs(d[1] - 0.25) < 1e-9, "the tool table's diameters, mm there, likewise: %s" % d)

    class MetricCanon:
        program_geometry, workpieces, tools = canon.program_geometry, [], mm_tools

    class MetricStat(Stat):
        linear_units = 1.0                              # machine units per mm
    mstat = MetricStat()
    mpart = kmotion_stock.StockPart(ms)
    mpart.load_program(MetricCanon(), mstat)
    check(mpart.stock.wait_idle(180000) and abs((block - mpart.stock.stats()["volume"][2]) - expect) < 0.04 * expect,
          "the program cut in the ini file's box with the default diameter: %.4f cubic inch of %.4f"
          % (block - mpart.stock.stats()["volume"][2], expect))
    mstat.task_mode, mstat.interp_state, mstat.queue, mstat.motion_line = 2, 2, 10, 8
    mstat.actual_position = (4.5 * 25.4, 3.0 * 25.4, (-1.25 + 0.5) * 25.4, 0, 0, 0, 0, 0, 0)
    mstat.tool_offset = (0, 0, 0.5 * 25.4, 0, 0, 0, 0, 0, 0)
    mpart._follow(mstat)
    end = mpart.frontier_point()
    check(mpart._running and end is not None and np.allclose(end, (4.5, 3.0, -1.25), atol=1e-3)
          and abs(mpart._tips[mpart._done - 1][0] - 4.5) <= 0.11,
          "a run followed with the status's position in mm: the executed path ends at the tool (%s inch for X 114.3 Y 76.2 mm)"
          % (None if end is None else end.round(3),))
    mpart.stock.wait_idle(180000)
    st = mpart.stock.stats()
    check(st["applied"] == mpart._done and 0.22 < block - st["volume"][2] < 0.34,
          "... and half of the first slot is cut (%.4f cubic inch)" % (block - st["volume"][2]))
    wrong = kmotion_stock.StockPart(kmotion_stock.Settings(Ini(), td))     # an ini file that does not say mm
    wrong._canon = object()
    wrong._units(MetricStat())
    check(wrong.settings.metric and abs(wrong.settings.default_diameter - 0.25 / 25.4) < 1e-9
          and abs(wrong.settings.resolution - 0.01 / 25.4) < 1e-9 and wrong._canon is None,
          "an ini file without the unit: the status says mm, the lengths follow and the program is given again")

    # a machine whose M6 is remapped to a program of its own that does not tell the preview
    # (gmoccapy's change_g43.ngc): the preview records no tool change, and the program's text is read
    tc = os.path.join(td, "tools.ngc")
    with open(tc, "w") as f:
        f.write("(tool changes as a program's text has them)\n"                  # 1
                "#<toolno> = 2\n"                                                 # 2
                "N10 G21 (not T5 M6: a comment)\n"                                # 3
                "N20 T1 M6 G43 H1\n"                                              # 4
                "G0 X0 Y0\n"                                                      # 5
                "G1 X10 F100\n"                                                   # 6
                "o<slot> sub\n"                                                   # 7
                "  T9 M6\n"                                                       # 8
                "  G1 X1\n"                                                       # 9
                "o<slot> endsub\n"                                                # 10
                "N50T#<toolno>M06\n"                                              # 11
                "G1 X20\n"                                                        # 12
                "o<slot> call\n"                                                  # 13
                "m61 q3\n"                                                        # 14
                "G1 X30\n"                                                        # 15
                "T[#<toolno>+1] M6\n"                                             # 16
                "G1 X40 M66 P0 L0\n"                                              # 17
                "T0 M6\n"                                                         # 18
                "M2\n")
    text = kmotion_stock.text_tool_changes(tc)
    check(text.changes == [(4, 1), (11, 2), (14, 3), (16, -1), (18, 0)] and text.subs == [(7, 10)] and text.calls == [13]
          and text.in_subs == [8] and text.unknown == [16],
          "a program's tool changes from its text: M6 with the T word (a number, a parameter set above), M61 Q; %s, the one in a "
          "subroutine (line %s) and the computed one (line %s) set apart" % (text.changes, text.in_subs, text.unknown))
    at = text.at([5, 6, 12, 9, 15, 17, 19]).tolist()
    check(at == [1, 1, 2, 2, 3, -1, 0],
          "... and the tool at a vertex by its line: %s (the subroutine's move at the line it is called from; -1: not known)" % at)

    class TextGeom:
        tools, tool_numbers, lines = np.zeros(7, np.int64), [None], np.array([5, 6, 12, 9, 15, 17, 19])

    class ToldGeom(TextGeom):
        tools, tool_numbers = np.array([0, 1, 1, 1, 1, 1, 1]), [None, 4]

    class EmptiedGeom(TextGeom):
        tools, tool_numbers = np.array([0, 1, 1, 1, 1, 2, 2]), [None, 4, 0]
    check(kmotion_stock.vertex_tools(TextGeom, 7, text).tolist() == [1, 1, 2, 2, 3, 7, 0]
          and kmotion_stock.vertex_tools(TextGeom, 7).tolist() == [7] * 7
          and kmotion_stock.vertex_tools(ToldGeom, 7, text).tolist() == [7, 4, 4, 4, 4, 4, 4]
          and kmotion_stock.vertex_tools(EmptiedGeom, 7).tolist() == [7, 4, 4, 4, 4, 0, 0],
          "the text's tools taken where the preview recorded no change, the preview's own when it did; the tool in the spindle "
          "where the program has changed none yet or the text's is not known, and none after a T0 M6")
    check(kmotion_stock.text_tool_changes(os.path.join(td, "none.ngc")) is None, "a program file that cannot be read: no text, no harm")

    class RemapIni:
        remaps = ["M6  modalgroup=6 prolog=change_prolog ngc=change_g43 epilog=change_epilog"]

        def find(self, section, key):
            return {("CUT_SIMULATOR", "STOCK_RESOLUTION"): "0.01", ("TRAJ", "COORDINATES"): "XYZ"}.get((section, key))

        def findall(self, section, key):
            return list(self.remaps) if (section, key) == ("RS274NGC", "REMAP") else []

    class PlainIni(RemapIni):
        remaps = ["M66 modalgroup=5 ngc=wait", "G88.1 modalgroup=1 ngc=cycle"]

    class M61Ini(RemapIni):
        remaps = ["M61  modalgroup=6 prolog=settool_prolog ngc=settool_g43 epilog=settool_epilog"]
    check(kmotion_stock.Settings(RemapIni(), td).m6_remapped and kmotion_stock.Settings(M61Ini(), td).m6_remapped
          and not kmotion_stock.Settings(PlainIni(), td).m6_remapped and not kmotion_stock.Settings(Ini(), td).m6_remapped,
          "[RS274NGC] REMAP = M6 (or M61) in the ini file is seen, other remaps and none are not")
    # the demo as the preview has it here (no tool change recorded), its file the demo itself: T1 M6
    # at line 5.  No default diameter: a tool cuts by the tool table (T1: 0.25) or not at all
    rstat = Stat()
    rstat.file = os.path.join(HERE, "stock-demo.ngc")
    rstat.tool_in_spindle = 0
    rpart = kmotion_stock.StockPart(kmotion_stock.Settings(RemapIni(), td))
    said = []
    rpart.notify = said.append
    rpart.load_program(canon, rstat)
    rpart._stat = rstat
    rpart.tick()
    removed = block - rpart.stock.stats()["volume"][2] if rpart.stock.wait_idle(180000) else 0
    check(abs(removed - expect) < 0.04 * expect and not said and not rpart._spindle_matters,
          "M6 remapped: the program cut with T1 from its text (%.4f cubic inch of %.4f), nothing to say" % (removed, expect))
    # ... and with a tool table file that says T1 D0.5 (the one edited above): the file's diameter wins
    # over the status's 0.25, as it does after an edit in AXIS's tool editor
    class TableIni(RemapIni):
        def find(self, section, key):
            return tfile if (section, key) == ("EMCIO", "TOOL_TABLE") else RemapIni.find(self, section, key)
    fpart = kmotion_stock.StockPart(kmotion_stock.Settings(TableIni(), td))
    fpart.load_program(canon, rstat)
    removed = block - fpart.stock.stats()["volume"][2] if fpart.stock.wait_idle(180000) else 0
    check(1.7 * expect < removed < 2.3 * expect,
          "the tool table file's diameter (T1 D0.5) wins over the status's (0.25): %.4f cubic inch removed, %.4f with 0.25" % (removed, expect))
    plain = kmotion_stock.StockPart(kmotion_stock.Settings(PlainIni(), td))
    plain.notify = said.append
    plain.load_program(canon, rstat)
    plain._stat = rstat
    plain.tick()
    removed = block - plain.stock.stats()["volume"][2] if plain.stock.wait_idle(180000) else -1
    check(abs(removed) < 1e-6 and len(said) == 1 and "none is in the spindle" in said[0] and plain._spindle_matters,
          "M6 not remapped, no tool change recorded and no tool in the spindle: nothing cut, and the GUI is told: %s" % said)
    plain.load_program(canon, rstat, again=True)
    plain.tick()
    check(len(said) == 1, "... once")
    plain.stock.wait_idle(180000)
    rstat.tool_in_spindle = 1                           # T1 put in the spindle (an MDI M6) while the program waits
    again = plain.tick()
    removed = block - plain.stock.stats()["volume"][2] if plain.stock.wait_idle(180000) else 0
    check(again and plain._spindle_tool == 1 and abs(removed - expect) < 0.04 * expect and len(said) == 1,
          "a tool put in the spindle while the program waits: the program is given again and cut with it (%.4f cubic inch)" % removed)
    rstat.task_mode, rstat.interp_state, rstat.queue, rstat.motion_line = 2, 2, 10, 8      # a run ...
    rstat.actual_position, rstat.tool_offset = (4.5, 3.0, -0.75, 0, 0, 0, 0, 0, 0), (0, 0, 0.5, 0, 0, 0, 0, 0, 0)
    plain.tick()
    ran = plain._running and plain._done > 0
    rstat.task_mode, rstat.interp_state, rstat.queue = 1, 1, 0                             # ... stopped
    plain.tick()
    stopped = plain._done
    rstat.tool_in_spindle = 0                           # the tool taken out afterwards
    plain.tick()
    check(ran and not plain._running and plain._done == stopped and plain._spindle_tool == 1,
          "after a run another tool in the spindle leaves the Stock as the run left it (%d poses cut)" % stopped)
    rstat.task_mode, rstat.interp_state, rstat.queue = 2, 2, 10                            # the next start
    plain.tick()
    check(plain._running and plain._spindle_tool == 0, "... and the next start gives the program again, with the tool then in the spindle")
    rstat.task_mode, rstat.interp_state, rstat.queue = 1, 1, 0
    plain.tick()
    plain.stock.wait_idle(180000)

    class Bare:                                         # the same path, no WORKPIECE comment (and no STOCK_BOX in the ini file)
        program_geometry, workpieces, tools = canon.program_geometry, [], canon.tools
    said.clear()
    bare = kmotion_stock.StockPart(kmotion_stock.Settings(PlainIni(), td))
    bare.notify = said.append
    sstat = Stat()
    sstat.file = "/usr/share/axis/images/axis.ngc"      # as AXIS opens by itself
    bare.load_program(Bare(), sstat)
    bare.tick()
    quiet = list(said)
    bare.load_program(Bare(), rstat)
    bare.tick()
    check(not quiet and len(said) == 1 and "no Stock is drawn" in said[0],
          "a program with no WORKPIECE comment and no STOCK_BOX: said once (%s), and not about AXIS's own start-up program" % said)

    check_workpieces(check, td)

    print("check-feed", "passed" if not fails else "FAILED (%d)" % fails)
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
