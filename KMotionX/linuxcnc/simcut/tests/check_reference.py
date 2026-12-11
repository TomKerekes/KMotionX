# Copyright (c) 2026 DynoMotion Incorporated.  SPDX-License-Identifier: MIT
"""check_reference.py - the reference values of check_machine.py and check_poses.py.  FROZEN: this
file is not the code under test and is not changed with it.

1. The formulas of LinuxCNC's kinematics modules with rotary joints, written from the modules'
   sources in the study of December 2026 and verified there against the modules' own C code
   (compiled unchanged; tests/kins repeats that comparison for kmotion_machine.py):

     tool_dir(...)   unit vector from the tool tip toward the spindle, in the frame fixed to the
                     WORK, from the rotary joint angles (degrees, as LinuxCNC has them)
     tip_work(...)   the tool tip in the frame fixed to the WORK, from T, the tool tip in MACHINE
                     coordinates with the tool taken as upright:  T = (X, Y, Z joints) - tool offset

   The frame fixed to the work is the one the module's own TCP forward reports in: it coincides
   with the machine frame when every rotary joint is at zero.

   The study's correction for 5axiskins and maxkins: their W (and U, V) joints have no motor.
   fiveaxis_tip_work() and max_tip_work() WITH w (u, v) are the module's forward less the tool
   offset, the PROGRAMMED point of tip coordinates; the tip the tool really has is the same
   function with w = 0 (u = v = 0), whatever those joints read.

2. Two functions of release 0.1.2 of kmotion_stock.py, copied from it (commit 4873f37): the
   reference wherever "unchanged against the release" is the claim.

The data beside this file (tests/data), none of it made by the code under test:

  sphere_2in_post_1in_AB_linuxcnc.ngc.xz   the sphere on a post, 5 axis with A and B under KMotionCNC's
                             rule: the program release 0.1.2's tool tilt was proved with
  boat-xyzac.ngc.xz          LinuxCNC's demo of that name (configs/sim/axis/vismach/5axis/table-rotary-tilting)
  switchkins-record.npz      the preview record AXIS had of LinuxCNC's demo xyzac_switchkins.ngc, which
                             changes the kinematics type as it runs (LinuxCNC master 8dd7b3bffd, the
                             live probe of 2026-12-07): letters, axis_positions, positions, lines, kinds, tools
  switchkins-run.tsv         that program run on LinuxCNC's sim xyzac-trt: the status 20 times a second,
                             the columns named in its first line (for the follower's check and stage 4)
  live-trt.json, live-tdr.json   status snapshots of a running LinuxCNC with xyzac-trt-kins and with
                             xyzab_tdr_kins: position, joints, tool offset, kinematics type, the pins
"""
import math
import numpy as np

Z = np.array([0.0, 0.0, 1.0])


def Rx(deg):
    t = math.radians(deg); c, s = math.cos(t), math.sin(t)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]], float)


def Ry(deg):
    t = math.radians(deg); c, s = math.cos(t), math.sin(t)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]], float)


def Rz(deg):
    t = math.radians(deg); c, s = math.cos(t), math.sin(t)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]], float)


def Raxis(n, deg):
    """Right-handed turn by deg about the unit vector n (Rodrigues)."""
    n = np.asarray(n, float)
    t = math.radians(deg); c, s = math.cos(t), math.sin(t)
    K = np.array([[0, -n[2], n[1]], [n[2], 0, -n[0]], [-n[1], n[0], 0]])
    return c * np.eye(3) + s * K + (1 - c) * np.outer(n, n)


def stock_tool_direction(a, b, c):
    """What kmotion_stock.py's tool_direction() computes today (KMotionCNC):
    (0,0,1) turned about X by A, then about Y by B, then about Z by C."""
    return Rz(c) @ Ry(b) @ Rx(a) @ Z


def con_sign(conventional_directions):
    """trtfuncs.c:70 and maxkins.c:42: the pin true -> +1, false (default) -> -1."""
    return 1.0 if conventional_directions else -1.0


# ------------------------------------------------------------------ xyzac-trt-kins
# pins: xyzac-trt-kins.{x,y,z}-rot-point, .y-offset, .z-offset, .conventional-directions
def xyzac_tool_dir(a, c, con):
    # = Rz(con*c) Rx(con*a) z
    sa, ca = math.sin(math.radians(a)), math.cos(math.radians(a))
    sc, cc = math.sin(math.radians(c)), math.cos(math.radians(c))
    return np.array([sa * sc, -con * sa * cc, ca])


def xyzac_tip_work(T, a, c, con, rot_point, y_offset, z_offset):
    xr, yr, zr = rot_point
    pa = np.array([xr, yr + y_offset, zr + z_offset])        # a point of the A axis (parallel to X)
    return (np.array([xr, yr, zr + z_offset])
            + Rz(con * c) @ (Rx(con * a) @ (np.asarray(T, float) - pa) + np.array([0, y_offset, 0])))


# ------------------------------------------------------------------ xyzbc-trt-kins
# pins: xyzbc-trt-kins.{x,y,z}-rot-point, .x-offset, .z-offset, .conventional-directions
def xyzbc_tool_dir(b, c, con):
    # = Rz(con*c) Ry(con*b) z
    sb, cb = math.sin(math.radians(b)), math.cos(math.radians(b))
    sc, cc = math.sin(math.radians(c)), math.cos(math.radians(c))
    return np.array([con * sb * cc, sb * sc, cb])


def xyzbc_tip_work(T, b, c, con, rot_point, x_offset, z_offset):
    xr, yr, zr = rot_point
    pb = np.array([xr + x_offset, yr, zr + z_offset])        # a point of the B axis (parallel to Y)
    return (np.array([xr, yr, zr + z_offset])
            + Rz(con * c) @ (Ry(con * b) @ (np.asarray(T, float) - pb) + np.array([x_offset, 0, 0])))


# ------------------------------------------------------------------ xyzab_tdr_kins
# pins: xyzab_tdr_kins.{x,y,z}-rot-point, .z-offset  (.x-offset cancels out)
def xyzab_tdr_tool_dir(a, b):
    # = Rx(a) Ry(b) z
    sa, ca = math.sin(math.radians(a)), math.cos(math.radians(a))
    sb, cb = math.sin(math.radians(b)), math.cos(math.radians(b))
    return np.array([sb, -sa * cb, ca * cb])


def xyzab_tdr_tip_work(T, a, b, rot_point, z_offset):
    r0 = np.asarray(rot_point, float)                        # a point of the B axis (parallel to Y)
    return (r0 + np.array([0, 0, z_offset])
            + Rx(a) @ (Ry(b) @ (np.asarray(T, float) - r0) - np.array([0, 0, z_offset])))


# ------------------------------------------------------------------ 5axiskins
# pin: 5axiskins.pivot-length; the tool length is motion's (motion.tooloffset.z)
def fiveaxis_tool_dir(b, c):
    # = Rz(c) Ry(-b) z
    sb, cb = math.sin(math.radians(b)), math.cos(math.radians(b))
    sc, cc = math.sin(math.radians(c)), math.cos(math.radians(c))
    return np.array([-sb * cc, -sb * sc, cb])


def fiveaxis_tip_work(T, b, c, pivot_length, tool_length, w=0.0):
    d = fiveaxis_tool_dir(b, c)
    D = pivot_length + tool_length
    return np.asarray(T, float) + D * Z - (D + w) * d


# ------------------------------------------------------------------ maxkins
# pins: maxkins.pivot-length, .conventional-directions; tool length is motion's
def max_tool_dir(b, c, con):
    # = Rz(c) Ry(con*b) z
    sb, cb = math.sin(math.radians(b)), math.cos(math.radians(b))
    sc, cc = math.sin(math.radians(c)), math.cos(math.radians(c))
    return np.array([con * sb * cc, con * sb * sc, cb])


def max_tip_work(T, b, c, con, pivot_length, tool_length, u=0.0, v=0.0, w=0.0):
    """maxkins has ONE type (no identity type); this is where joints put the tip."""
    D = pivot_length + tool_length
    dm = Ry(con * b) @ Z                                     # tool axis in the machine frame
    sb, cb = math.sin(math.radians(b)), math.cos(math.radians(b))
    um = np.array([cb, 0.0, con * sb])                       # the U correction as maxkins.c:63-64,71,80 writes it
                                                             # (NOT Ry(con*b) x: the Z part has the other sign)
    tm = np.asarray(T, float) + D * Z - (D + w) * dm - u * um - np.array([0, v, 0])
    return Rz(c) @ tm                                        # the C table turns about machine X=Y=0


# ------------------------------------------------------------------ xyzacb_trsrn
# pins: xyzacb_trsrn_kins.y-pivot, .z-pivot, .x-offset, .y-offset, .y-rot-axis, .z-rot-axis, .nut-angle
# joints: A = table (about X), B = nutating head joint, C = head joint about Z
def xyzacb_tool_dir(a, b, c, nut_angle):
    n = np.array([0.0, math.sin(math.radians(nut_angle)), math.cos(math.radians(nut_angle))])
    return Rx(a) @ Rz(c) @ Raxis(n, b) @ Z


def xyzacb_tip_machine(T, b, c, y_pivot, z_pivot, x_offset, y_offset, nut_angle, tool_length):
    n = np.array([0.0, math.sin(math.radians(nut_angle)), math.cos(math.radians(nut_angle))])
    J = np.asarray(T, float) + tool_length * Z
    return (J + np.array([x_offset, y_offset + y_pivot, z_pivot])
            + Rz(c) @ (Raxis(n, b) @ np.array([0, -y_pivot, -(z_pivot + tool_length)])
                       - np.array([x_offset, y_offset, 0])))


def xyzacb_tip_work(T, a, b, c, y_pivot, z_pivot, x_offset, y_offset, y_rot_axis, z_rot_axis,
                    nut_angle, tool_length):
    ra = np.array([0.0, y_rot_axis, z_rot_axis])             # a point of the table's A axis
    tm = xyzacb_tip_machine(T, b, c, y_pivot, z_pivot, x_offset, y_offset, nut_angle, tool_length)
    return ra + Rx(a) @ (tm - ra)


# ------------------------------------------------------------------ xyzbca_trsrn
# pins: xyzbca_trsrn_kins.x-pivot, .z-pivot, .x-offset, .y-offset, .x-rot-axis, .z-rot-axis, .nut-angle
# joints: B = table (about Y), A = nutating head joint, C = head joint about Z
def xyzbca_tool_dir(a, b, c, nut_angle):
    n = np.array([math.sin(math.radians(nut_angle)), 0.0, math.cos(math.radians(nut_angle))])
    return Ry(b) @ Rz(c) @ Raxis(n, a) @ Z


def xyzbca_tip_machine(T, a, c, x_pivot, z_pivot, x_offset, y_offset, nut_angle, tool_length):
    n = np.array([math.sin(math.radians(nut_angle)), 0.0, math.cos(math.radians(nut_angle))])
    J = np.asarray(T, float) + tool_length * Z
    return (J + np.array([x_offset + x_pivot, y_offset, z_pivot])
            + Rz(c) @ (Raxis(n, a) @ np.array([-x_pivot, 0, -(z_pivot + tool_length)])
                       - np.array([x_offset, y_offset, 0])))


def xyzbca_tip_work(T, a, b, c, x_pivot, z_pivot, x_offset, y_offset, x_rot_axis, z_rot_axis,
                    nut_angle, tool_length):
    rb = np.array([x_rot_axis, 0.0, z_rot_axis])             # a point of the table's B axis
    tm = xyzbca_tip_machine(T, a, c, x_pivot, z_pivot, x_offset, y_offset, nut_angle, tool_length)
    return rb + Ry(b) @ (tm - rb)


# ------------------------------------------------------------------ rotatekins
def rotate_tool_dir(c):
    return Z.copy()                                          # a C table never tilts the tool


def rotate_tip_work(T, c):
    return Rz(-c) @ np.asarray(T, float)                     # rotatekins.c:33-36


# ------------------------------------------------------------------ release 0.1.2 of kmotion_stock.py
def released_tool_direction(a, b, c):
    """tool_direction(): which way the tool points for A, B, C in degrees, as KMotionCNC's viewer
    turns it: (0, 0, 1) turned about X by A, then about Y by B, then about Z by C.  Arrays in,
    (n, 3) float32 out."""
    ra, rb, rc = np.radians(a), np.radians(b), np.radians(c)
    x0 = np.cos(ra) * np.sin(rb)
    y0 = -np.sin(ra)
    z0 = np.cos(ra) * np.cos(rb)
    x = x0 * np.cos(rc) - y0 * np.sin(rc)
    y = x0 * np.sin(rc) + y0 * np.cos(rc)
    return np.stack([x, y, z0], axis=1).astype(np.float32)


def released_pieces(tips, flags, piece):
    """split_moves(): in how many pieces every vertex's move is given, (n,) int64.  tips (n, 3)
    float32, flags the SIMPOSE flags (1 = a move into the vertex), piece in inches."""
    seg = tips[1:] - tips[:-1]
    length = np.linalg.norm(seg, axis=1)
    pieces = np.ones(len(tips), dtype=np.int64)
    moving = (flags[1:] & 1) != 0
    pieces[1:] = np.where(moving, np.maximum(1, np.ceil(length / piece).astype(np.int64)), 1)
    return np.minimum(pieces, 500)
