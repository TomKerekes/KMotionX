# Patches to LinuxCNC

## For `[EMC] KEEP_ENABLED_ON_EXIT`

LinuxCNC ends every session by disabling the machine: task's shutdown sends a motion
DISABLE, and gmoccapy's quit sends Machine off and E-stop before that. On a machine whose
axes keep their state across sessions (absolute servos, the 3 Link robot) KMotionCNC leaves
them enabled, so a restart needs no init and no homing. These two patches add the ini key
`[EMC] KEEP_ENABLED_ON_EXIT = 1`, off by default (a stock LinuxCNC, or the key absent, ends
a session as always):

- `task-keep-enabled-on-exit.patch` (`src/emc/task/`): task reads the key with its other
  `[EMC]` settings; with it set, its shutdown (`emcMotionHalt`) does not disable motion.
- `gmoccapy-keep-enabled-on-exit.patch` (`src/emc/usr_intf/gmoccapy/gmoccapy.py`): with the
  key set, the quit sends no Machine off and no E-stop, and the E-stop button's start-up
  reset leaves a machine that is already on alone (the start-up script
  `configs/kmotion-3link/autostart.py` turns it on before the GUI is up), and the exit
  button stays available while the machine is on (stock gmoccapy disables it then, since
  its exit would turn the machine off; the window's close button works either way).
  The same patch puts the tool reload at start-up (`reload_tool`, the "reload tool" setting:
  `M61 Q<tool> G43` for the tool the last session left in the spindle) off until the machine is
  on: gmoccapy runs it from the all-homed signal, which on an always-homed machine comes at
  start-up, in E-stop, and task refused it with "command (EMC_TASK_PLAN_EXECUTE) cannot be
  executed until the machine is out of E-stop and turned on" at every start.

The gmoccapy patch also adds `[DISPLAY] CLEAR_PLOT_AT_FIRST_MACHINE_ON = 1`: a machine
whose position is unknown until its axes are enabled (serial servos read 0 until they are
set up) shows a stand-in position at the start, and the first Machine on draws a line in
the plot from there to the real position; with the key, the first position change after the
session's first Machine on clears the plot.

A third patch, `gremlin-backplot-clear.patch` (`lib/python/gremlin.py`,
`lib/python/rs274/glcanon_gl.py`, `glcanon_scene.py`), fixes the clearing itself, in
LinuxCNC 2.10's renderer: the live plot is kept in a GPU buffer that is only re-sent when
the logger's point count shrinks, and after a clear the logger refills a two-point trail
within milliseconds, so the plot kept drawing the old segment (the eraser button has the
same flaw: it does nothing until the tool has moved). With the patch the buffer also
recognises the trail by its first point, and gremlin redraws once the logger's trail is not
the one it had before the clear. No timing is involved.

## For the preview: M61 records the tool

`gcodemodule-m61-tool-change.patch` (`src/emc/rs274ngc/gcodemodule.cc`, the interpreter the GUIs
parse a program with for the preview): an `M61 Qn` is recorded as a tool change, as an M6 is. The
module ignored M61, so a program that puts the tool in the spindle with `M61 Q` showed no tool change
at all in the preview: every vertex carried the tool of before the first change, and the Stock
(`simcut/`) cut the whole program with the tool that was in the spindle, or with none. KMotionX's M6
remap (`ngc/kmotion_m6.ngc`) was such a program; it now ends in the built-in M6, which the preview
records without this patch, so the patch only matters for a program that uses M61 itself. Rebuild the
module with `make -C ~/linuxcnc-dev/src ../lib/python/gcode.so`.

## For the tool length offset after an abort

`task-tool-offset-after-abort.patch` (`src/emc/task/emctask.cc`, `src/emc/task/emccanon.cc`,
`src/emc/nml_intf/canon.hh`): task's canon applies a tool length offset to the moves it converts the
moment G43 runs, and queues the status update (EMC_TRAJ_SET_OFFSET) behind them, "at the right
time, not at read-ahead time". An abort clears that queue, and then the status and motion disagree
with the moves. On this machine a G43 from gmoccapy's tool reload at Machine on was lost to the
aborts gmoccapy sends on its own mode changes: every move went 1.5 in high while the status said 0,
so the DRO read 38 mm off the program, and the tool marker and the live plot sat 38 mm above the
Stock's cut. The patch has `emcTaskAbort()` give the canon's offset (new
`GET_EXTERNAL_TOOL_OFFSET_IN_FORCE()`, external units) to the status and to motion whenever it
differs. `milltask` is rebuilt.

## For `[RS274NGC] RIGID_TAP_CYCLES`

`interp-rigid-tap-cycles.patch` (`src/emc/rs274ngc/`): with the key set, the interpreter's
G84 and G74 cycles are rigid taps - the cycle's rapid to the retract plane, then the same
synchronized tap as G33.1 (`START_SPEED_FEED_SYNCH` with the pitch, `RIGID_TAP` to the
bottom), which the controller runs to the bottom, reverses and brings back to the retract
plane. The pitch is F / S in G94 (F = S x pitch, exactly what the stock floating-chuck cycle
expects) and F in G95; G93 and G96 are refused; P is ignored. Without the key (the default),
or on a stock LinuxCNC, G84 is the floating-chuck sequence as documented (feed down, M5, M4,
dwell, feed up, M5, M3). LinuxCNC's remapping cannot do this: only codes that do not exist
can be remapped, and G84 exists.

Other GUIs decide for themselves what they send at init and at quit: AXIS sends nothing at
either and needs no patch; another one would need its own.

On the motion side `kmotion-motion` reads the same key: the DISABLE that task sends as part
of its own start (before the session's first ENABLE) leaves the board's axes as they are;
every other DISABLE disables them at once. No timing is involved.

Apply, in the LinuxCNC run-in-place tree (the pinned commit of `linuxcnc/README.md`):

    cd ~/linuxcnc-dev
    git apply ~/KMotionX/KMotionX/linuxcnc/patches/*.patch
    cd src && make

(`milltask`, the interpreter library and its python module are rebuilt; `bin/gmoccapy` is regenerated from the patched source.)

The gmoccapy patch also makes `_periodic` reconcile, every poll, the E-stop and power buttons with the task state and the homed state, and the stop button with the interpreter state (stock gmoccapy enables it on the "interp-run" edge alone, sent only when the interpreter leaves idle; a run begun from a waiting interpreter found the button grey and its clicks went nowhere). It also applies the live plot toggle's saved preference to the preview widget at start-up (a toggle that starts inactive emits no signal, so the live plot showed with the pencil off until it was toggled on and off). The tool reload returns to manual itself and clears gmoccapy's load_tool/tool_change flags: stock gmoccapy leaves that to the idle handler unlocked by a tool-changed event, which never comes when the tool is already in the spindle (kmotion-motion syncs it after homing), and the flags stayed armed until the tool table was rewritten at the program's M6, switching to manual in the middle of the run ("Can't switch mode while mode is AUTO and interpreter is not IDLE" right after Start). And the reload at all-homed (and the one deferred to Machine on) runs two seconds later and only while no tool is in the spindle: kmotion-motion brings LinuxCNC's tool in step with the board's slot by an MDI of its own the moment the homing is over, and gmoccapy's reload, with its switch back to manual, raced it ("Must be in MDI mode to issue MDI command" at start-up) (gmoccapy's own flag and buttons, and the Combi_DROs' homed colour) with the status: those follow the status watcher's edge signals, which a machine turned on or homed from outside before the GUI's first poll never produces (E-stop shown with the power on; red DROs on a homed machine).
