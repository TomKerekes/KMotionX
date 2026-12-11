#!/usr/bin/env python3
# record_demos.py : the preview records LinuxCNC itself makes of the demo programs, for check_poses.py
# Copyright (c) 2026 DynoMotion Incorporated.  SPDX-License-Identifier: MIT (see SimCut-LICENSE.txt
# beside SimCut.cpp)
"""The records check_poses.py part 6 cuts the demos of the three table modules with, made by LinuxCNC.

    record_demos.py [tree]     writes ../tests/data/demo-records.npz (tree: a LinuxCNC tree that runs in
                               place, default ~/linuxcnc-master)
    record_demos.py --heads [tree]
                               the same of the programs for the head machines (sim.bridgemill, sim.max5,
                               sim.xyzacb-trsrn, sim.xyzbca-trsrn)
                               into ../tests/data/head-records.npz, with the parse's result and error

Each program of make_demos.py that is made for sim.xyzac-trt or sim.xyzab-tdr is parsed the way AXIS
does it before it draws a program: LinuxCNC's own gcode module with its preview canon (rs274.glcanon,
whose renderer cuts a move into the vertices the Cut Simulator is handed), in a scratch copy of the
configuration folder (the interpreter writes the var file back), with the configuration's ini file.
The status the parse begins from is a stand-in: the machine at X0 Y0 Z100 on the identity type, no tool
(a sim that was homed and sent to Z100).  The demos no longer ask for that: the Stock cuts nothing where
the tool stands before a program's first move.  The records begin at that point all the same.
What is kept of each: the record (axis_positions, axis_letters, lines, kinds, tools, the tool offsets),
the WORKPIECE comment as LinuxCNC placed it, the parse's result and the text's sha256, so that
check_poses.py notices a program that changed since.

One change to the copy of the ini file: MACHINE_MOVES_IN_MACHINE_FRAME = 1 becomes 0.  With 1, master's
interpreter evaluates the kinematics module for a G53 (through HAL: it needs the module's pins, so a
running LinuxCNC); with 0 a G53 moves in the coordinates of the type in force.  Under the identity type
the two are the same move; a G53 under tip coordinates is not (the boats' and the tdr demo's last
retracts): check_poses.py leaves the moves from such a G53 on out of its measures.

One change to the program: #<_hal[pin]> (the tdr demo reads pins in its G10 L20) is replaced by the
value the pin has in a running sim.xyzab-tdr (HAL_VALUES): offline there is no HAL to read.

Only while no LinuxCNC runs (the interpreter attaches to a running LinuxCNC's tool table memory).  The
parses run in the tree's environment (scripts/rip-environment), one process a program.  Nothing of
LinuxCNC is imported by check_poses.py: it reads the file this writes.
"""
import collections
import hashlib
import json
import re
import os
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(os.path.dirname(HERE), "tests", "data", "demo-records.npz")
HEAD_OUT = os.path.join(os.path.dirname(HERE), "tests", "data", "head-records.npz")
TABLES, HEADS = ("sim.xyzac-trt", "sim.xyzab-tdr"), ("sim.bridgemill", "sim.max5", "sim.xyzacb-trsrn", "sim.xyzbca-trsrn")
CONFIGS = os.path.expanduser("~/linuxcnc/configs")       # the configuration folders (their programs are not read)
# what #<_hal[...]> reads in a running sim.xyzab-tdr: the initval of each slider in xyzab-tdr.xml
HAL_VALUES = {"xyzab_tdr_kins.x-rot-point": -50.0, "xyzab_tdr_kins.y-rot-point": -50.0, "xyzab_tdr_kins.z-rot-point": -100.0,
              "xyzab_tdr_kins.x-offset": -20.0, "xyzab_tdr_kins.z-offset": -10.0}


def linuxcnc_runs():
    busy = subprocess.run(["pgrep", "-f", "milltas[k]|linuxcncsv[r]"], capture_output=True, text=True).stdout.strip()
    return bool(busy) or os.path.exists("/tmp/linuxcnc.lock")


# ------------------------------------------------------------------------------- one parse (in the tree's environment)
def one(ini, program, out_json):
    os.environ["INI_FILE_NAME"] = ini
    import numpy as np
    import gcode
    import linuxcnc
    import rs274.glcanon
    import rs274.interpret
    from rs274 import glcanon_bake
    import preview_helpers

    inifile = linuxcnc.ini(ini)
    coords = (inifile.find("TRAJ", "COORDINATES") or "").replace(" ", "").upper()
    Tool14 = collections.namedtuple("Tool14", "id xoffset yoffset zoffset aoffset boffset coffset uoffset voffset woffset "
                                              "diameter frontangle backangle orientation")
    tools, diameters = [Tool14(-1, *([0.0] * 12), 0)], {}
    for line in open(os.path.join(os.path.dirname(ini), inifile.find("EMCIO", "TOOL_TABLE"))):
        v = {w[0].upper(): w[1:] for w in line.split(";")[0].split() if len(w) > 1}
        if "T" in v:
            tools.append(Tool14(int(v["T"]), float(v.get("X", 0)), float(v.get("Y", 0)), float(v.get("Z", 0)), 0.0, 0.0, 0.0,
                                0.0, 0.0, 0.0, float(v.get("D", 0)), 0.0, 0.0, 0))
            diameters[int(v["T"])] = float(v.get("D", 0))
    mask = sum(1 << k for k, c in enumerate("XYZABCUVW") if c in coords)      # a letter may name two joints (XYZBCWY)

    class Stat:
        """The status of a sim homed and sent to Z100: identity type, mm, no tool, the usual modes."""
        position = actual_position = (0.0, 0.0, 100.0) + (0.0,) * 6        # after homing and G53 G0 Z100
        tool_offset = g5x_offset = g92_offset = (0.0,) * 9
        joint_position = joint_actual_position = (0.0,) * 16
        kins_type, kinematics_type, linear_units, axis_mask = 0, 4, 1.0, mask
        tool_in_spindle, tool_prepped, block_delete, g68_active = 0, -1, False, 0
        gcodes = (0, 800, -1, 170, 400, 210, 900, 940, 540, 490, 990, 640, -1, 970, 911, 80, -1)
        mcodes = (0, -1, 5, -1, 9, -1, 48, -1, 53, -1)
        settings = (0.0, 0.0, 0.0, 0.0, 0.0)
        g5x_index, rotation_xy, program_units, angular_units = 1, 0.0, 2, 1.0
        tool_table = tuple(tools)

        def poll(self):
            pass

    s = Stat()

    class Progress:
        def nextphase(self, *a): pass
        def update(self, *a): pass
        def done(self, *a): pass

    class Canon(rs274.glcanon.GLCanon, rs274.interpret.StatMixin):
        """AXIS's AxisCanon without its widgets."""

        def __init__(self, geometry):
            rs274.glcanon.GLCanon.__init__(self, rs274.glcanon.GlCanonDraw.colors, geometry, 0)
            rs274.interpret.StatMixin.__init__(self, s, 0)
            self.progress = Progress()
            self.messages = []

        def change_tool(self, toolno):
            rs274.glcanon.GLCanon.change_tool(self, toolno)
            rs274.interpret.StatMixin.change_tool(self, toolno)

        def is_lathe(self):
            return False

        def message(self, arg):
            self.messages.append(arg)

        def check_abort(self):
            pass

    geometry = (inifile.find("DISPLAY", "GEOMETRY") or "XYZABCUVW").upper()
    canon = Canon(geometry)
    work = os.path.dirname(ini)
    canon.parameter_file = os.path.join(work, inifile.find("RS274NGC", "PARAMETER_FILE"))
    canon.configure_program_geometry(geometry, glcanon_bake.RotationOffsets(respect_offsets="!" in geometry, coords=coords),
                                     False, want_axis_positions=True)
    initcodes = preview_helpers.preview_initcodes(s, inifile)
    result, seq = gcode.parse(program, canon, initcodes, "")
    geom = canon.program_geometry
    n = len(geom)
    # [AXIS_<letter>] and [JOINT_<k>] limits; joint k is the k-th letter of COORDINATES in these configurations
    limits = [[float(inifile.find("AXIS_" + c, k) or "nan") for k in ("MIN_LIMIT", "MAX_LIMIT")]
              + [float(inifile.find("JOINT_%d" % i, k) or "nan") for k in ("MIN_LIMIT", "MAX_LIMIT")] for i, c in enumerate(coords)]
    wp = [np.asarray(w.machine_points, dtype=float).tolist() for w in canon.workpieces]
    out = {"result": int(result), "error": "" if result <= gcode.MIN_ERROR else gcode.strerror(result), "line": int(seq),
           "letters": geom.axis_letters, "axis_positions": np.asarray(geom.axis_positions, dtype=np.float32).tolist(),
           "lines": np.asarray(geom.lines).tolist(), "kinds": np.asarray(geom.kinds).tolist(), "tools": np.asarray(geom.tools).tolist(),
           "tool_numbers": [t if t is None else int(t) for t in geom.tool_numbers],
           "tool_offsets": [[int(row), list(off)[:9]] for row, off in (geom.tool_offsets or ())],
           "workpieces": wp, "limits": limits, "coordinates": coords, "diameters": diameters, "messages": canon.messages, "initcodes": initcodes, "n": n,
           "tree": "%s %s" % (gcode.__file__, linuxcnc.version)}
    with open(out_json, "w") as f:
        json.dump(out, f)


# ------------------------------------------------------------------------------- all of them
#: programs the tests keep as they were, recorded beside the demos: (key + ".ngc", their file, the configuration).
#: xyzab-tdr-stock-2c: the tilting-table demo as the GUI runs of builds 2 to 2c had it (tests/data/gui-run5b.tsv,
#: build2c-records.npz) - with the TCP show of LinuxCNC's sample at X0, through the plate, which the demo has no more
KEPT = [("xyzab-tdr-stock-2c.ngc", os.path.join(HERE, "..", "tests", "data", "build2c", "xyzab-tdr-stock.ngc"),
         "sim.xyzab-tdr/xyzab-tdr.ini")]


def kept():
    for name, path, config in KEPT:
        with open(path, newline="") as f:
            yield name, f.read(), config


def main(argv):
    if argv[:1] == ["--one"]:
        return one(*argv[1:4])
    heads = argv[:1] == ["--heads"]
    argv = argv[1:] if heads else argv
    folders, out_file = (HEADS, HEAD_OUT) if heads else (TABLES, OUT)
    tree = argv[0] if argv else os.path.expanduser("~/linuxcnc-master")
    if linuxcnc_runs():
        print("a LinuxCNC runs (or /tmp/linuxcnc.lock exists): nothing parsed")
        return 3
    sys.path.insert(0, HERE)
    import numpy as np
    import make_demos
    scratch = tempfile.mkdtemp(prefix="record-demos-")
    arrays, good = {}, True
    try:
        for name, text, config in list(make_demos.programs(variants=True)) + ([] if heads else list(kept())):
            folder, ini_name = config.split("/") if "/" in config else (config, "xyzac-trt.ini")
            if folder not in folders or text is None:
                continue
            work = os.path.join(scratch, "%s-%d" % (folder, len(arrays)))
            shutil.copytree(os.path.join(CONFIGS, folder), work, ignore=shutil.ignore_patterns("*.ngc"))
            for sub in ("remap_subs",):                                   # the subroutines are .ngc files too
                if not os.path.isdir(os.path.join(CONFIGS, folder, sub)):
                    continue
                shutil.rmtree(os.path.join(work, sub), ignore_errors=True)
                shutil.copytree(os.path.join(CONFIGS, folder, sub), os.path.join(work, sub))
            os.makedirs(os.path.join(work, "demos"), exist_ok=True)
            program = os.path.join(work, "demos", name)
            with open(program, "w", newline="") as f:
                f.write(re.sub(r"#<_hal\[([^\]]+)\]>", lambda m: "[%r]" % HAL_VALUES[m.group(1)], text))
            ini = os.path.join(work, ini_name)
            with open(ini) as f:
                lines = f.read().split("\n")
            frame = [k for k, l in enumerate(lines) if l.split("=")[0].strip() == "MACHINE_MOVES_IN_MACHINE_FRAME"]
            for k in frame:                            # see the docstring: G53 under the identity type is the same either way
                lines[k] = "MACHINE_MOVES_IN_MACHINE_FRAME = 0"
            with open(ini, "w") as f:
                f.write("\n".join(lines))
            got = os.path.join(scratch, name + ".json")
            run = subprocess.run(["bash", "-c", '. "$0/scripts/rip-environment" >/dev/null; unset DISPLAY; '
                                  'exec env -C "$1" PYTHONDONTWRITEBYTECODE=1 python3 "$2" --one "$3" "$4" "$5"',
                                  tree, work, os.path.abspath(__file__), ini, program, got], capture_output=True, text=True, timeout=600)
            if run.returncode or not os.path.exists(got):
                print("FAIL %s: the parse ended with %d\n%s" % (name, run.returncode, (run.stderr or run.stdout)[-2000:]))
                good = False
                continue
            with open(got) as f:
                r = json.load(f)
            ok = r["result"] <= 3 and r["n"] > 0
            good = good and ok
            print("%-4s %s with %s: gcode.parse gave %d at line %d%s, %d vertices, axis letters %s, WORKPIECE %s" % (
                "ok" if ok else "FAIL", name, ini_name, r["result"], r["line"], (" (" + r["error"] + ")") if r["error"] else "", r["n"],
                r["letters"], "placed" if r["workpieces"] else "none"))
            key = name.replace(".ngc", "")
            arrays[key + "/sha256"] = np.array(hashlib.sha256(text.encode()).hexdigest())
            arrays[key + "/ini"] = np.array(ini_name)
            arrays[key + "/letters"] = np.array(r["letters"])
            arrays[key + "/axis_positions"] = np.array(r["axis_positions"], dtype=np.float32).reshape(r["n"], -1)
            for field in ("lines", "kinds", "tools"):
                arrays[key + "/" + field] = np.array(r[field], dtype=np.int32)
            arrays[key + "/tool_numbers"] = np.array([-1 if t is None else t for t in r["tool_numbers"]], dtype=np.int32)
            arrays[key + "/offset_rows"] = np.array([row for row, _ in r["tool_offsets"]], dtype=np.int64)
            arrays[key + "/offset_values"] = np.array([v + [0.0] * (9 - len(v)) for _, v in r["tool_offsets"]], dtype=np.float64).reshape(-1, 9)
            arrays[key + "/workpiece"] = np.array(r["workpieces"][0] if r["workpieces"] else np.zeros((0, 3)), dtype=np.float64)
            arrays[key + "/diameters"] = np.array(sorted(r["diameters"].items()), dtype=np.float64).reshape(-1, 2)
            arrays[key + "/tree"] = np.array(r["tree"])
            arrays[key + "/limits"] = np.array(r["limits"], dtype=np.float64)       # per letter of COORDINATES: axis min, max, joint min, max
            arrays[key + "/coordinates"] = np.array(r["coordinates"])
            if heads:
                arrays[key + "/result"] = np.array(r["result"])
                arrays[key + "/error"] = np.array(r["error"])
                arrays[key + "/messages"] = np.array(r["messages"] or [""])
    finally:
        shutil.rmtree(scratch, ignore_errors=True)
    if not good:
        print("nothing written")
        return 1
    np.savez_compressed(out_file, **arrays)
    print("wrote %s (%d KB)" % (out_file, os.path.getsize(out_file) // 1024))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
