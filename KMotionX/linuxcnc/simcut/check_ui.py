# Copyright (c) 2026 DynoMotion Incorporated.  SPDX-License-Identifier: MIT
"""make check-ui: gmoccapy_stock (the Tool image and Create tool buttons, the dialog) and the tool table
comments, with stand-ins for gmoccapy's widgets; the machine's rotary axes in the picture (the drawn
tool's axis and tip, the Stock's matrix, LinuxCNC's WORKPIECE outline, the parts install() puts into
LinuxCNC's scene); and the executed path and the Stock on a turned table drawn into an offscreen GL
context (Mesa's EGL on a pbuffer, software rendering; skipped where there is none).  Needs a display
(DISPLAY; Xvfb will do) and the run-in-place tree's lib/python (LINUXCNC_DIR, default
~/linuxcnc-dev); LinuxCNC need not run.  What the Stock logs meanwhile is in kmotion-stock-check-ui.log
in the temporary folder."""
import os, sys, tempfile, time
# PyOpenGL keeps some state per GL context, asking the window system binding which context is current;
# the drawing test below makes its context through EGL, so that is the binding to ask (before OpenGL is imported)
os.environ.setdefault("PYOPENGL_PLATFORM", "egl")
# the Stock's own log: a file of this test, begun anew at each run (/tmp/kmotion-stock.log is a running LinuxCNC's)
os.environ["KMOTION_STOCK_LOG"] = os.path.join(tempfile.gettempdir(), "kmotion-stock-check-ui.log")
open(os.environ["KMOTION_STOCK_LOG"], "w").close()
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.environ.get("LINUXCNC_DIR", os.path.expanduser("~/linuxcnc-dev")), "lib", "python"))
sys.path.insert(0, HERE)
import gi; gi.require_version("Gtk", "3.0"); from gi.repository import Gtk
import kmotion_stock, gmoccapy_stock, kmotion_simcut as sim

fails = 0
def check(ok, text):
    global fails
    print("  %s  %s" % ("pass" if ok else "FAIL", text)); fails += 0 if ok else 1

# the comments
check(kmotion_stock.image_in_comment("1/8 end mill [EndMill-z 1in .125.wrl]") == "EndMill-z 1in .125.wrl", "image read from a comment")
check(kmotion_stock.image_in_comment("1/8 end mill") == "", "no image in a plain comment")
check(kmotion_stock.comment_with_image("1/8 end mill [old.wrl]", "new.wrl") == "1/8 end mill [new.wrl]", "image replaced in a comment")
check(kmotion_stock.comment_with_image("1/8 end mill [old.wrl]", "") == "1/8 end mill", "image taken out of a comment")
check(kmotion_stock.comment_with_image("", "x.wrl") == "[x.wrl]", "image into an empty comment")

td = tempfile.mkdtemp()
table = os.path.join(td, "tool.tbl")
open(table, "w").write("T1 P1 Z0.511 D0.125 ;1/8 end mill [EndMill-z 1in .125.wrl]\nT2 P2 D0.0625 ;1/16 end mill\n")
images = os.path.join(td, "images"); os.mkdir(images)
open(os.path.join(td, "toolimages.txt"), "w").write("T2 other.wrl\nT1 fromfile.wrl\n")
ti = kmotion_stock.ToolImages(os.path.join(td, "toolimages.txt"), images, table)
check(ti.name(1) == "EndMill-z 1in .125.wrl" and ti.name(2) == "other.wrl" and ti.name(3) == "", "the table's comment wins, TOOL_IMAGES next (%s, %s)" % (ti.name(1), ti.name(2)))
check(not ti.changed(), "nothing changed yet")
with open(table, "a") as f:
    f.write("T3 P3 D0.2 ;drill\n")
os.utime(table, (time.time(), os.path.getmtime(table) + 2.0))     # the file's time set ahead: not left to the clock and a short wait
check(ti.changed(), "a change of the tool table is seen")

# the table file edited for a GUI without gmoccapy's tool table
open(table, "w").write("T1 P1 Z0.511 D0.125 ;1/8 end mill [EndMill-z 1in .125.wrl]\nT2 P2 D0.0625 ;1/16 end mill\nT3 P3 D0.2\n")
check(kmotion_stock.table_file_with_image(table, 2, "V D0.5 A60 T0 L2.wrl") and open(table).read().split("\n")[1] == "T2 P2 D0.0625 ;1/16 end mill [V D0.5 A60 T0 L2.wrl]",
      "the image goes into tool 2's comment in the file: %r" % open(table).read().split("\n")[1])
check(kmotion_stock.table_file_with_image(table, 3, "x.wrl") and open(table).read().split("\n")[2] == "T3 P3 D0.2 ;[x.wrl]", "a line without a comment gets one")
check(kmotion_stock.table_file_with_image(table, 1, "") and open(table).read().split("\n")[0] == "T1 P1 Z0.511 D0.125 ;1/8 end mill", "an image taken out of the file")
check(not kmotion_stock.table_file_with_image(table, 9, "x.wrl") and len(open(table).read().split("\n")) == 4, "a tool that is not there: nothing written")
check(kmotion_stock.read_tool_table_images(table) == {2: "V D0.5 A60 T0 L2.wrl", 3: "x.wrl"}, "and read back as the Stock reads them")
open(table, "w").write("T1 P1 Z0.511 D0.125 ;1/8 end mill [EndMill-z 1in .125.wrl]\nT2 P2 D0.0625 ;1/16 end mill\n")

# AXIS: the Stock menu on a Tk root with stand-ins for AXIS's preview, stat and command
import tkinter, axis_stock, tool_dialog
class TkPart:
    class Settings: tool_table = table
    settings = Settings(); images = ti; visible = True
    def set_visible(self, on): self.visible = bool(on)
class Preview:
    redraws = 0
    def tkRedraw(self): self.redraws += 1
class TkStat:
    tool_in_spindle = 2
    def poll(self): pass
class Command:
    loads = 0
    def load_tool_table(self): self.loads += 1
root = tkinter.Tk(); root.withdraw()
root.tk.call("menu", ".menu", "-tearoff", "0"); root.tk.call("menu", ".menu.file"); root.tk.call("menu", ".menu.help")
root.tk.call(".menu", "add", "cascade", "-label", "File", "-menu", ".menu.file")
root.tk.call(".menu", "add", "cascade", "-label", "Help", "-menu", ".menu.help")
tkpart, o, c = TkPart(), Preview(), Command()
menu = axis_stock.install(root, o, TkStat(), c, tkpart)
labels = [root.tk.call(".menu", "entrycget", str(i), "-label") for i in range(int(root.tk.call(".menu", "index", "end")) + 1)]
check(labels == ["File", "Stock", "Help"], "the Stock cascade sits before Help: %r" % labels)
entries = [root.tk.call(menu, "entrycget", str(i), "-label") for i in range(int(root.tk.call(menu, "index", "end")) + 1) if root.tk.call(menu, "type", str(i)) != "separator"]
check(entries == ["Show stock", "Tool image...", "Remove tool image...", "Create tool..."], "its entries: %r" % entries)
check(int(root.tk.getvar(axis_stock.SHOW_VAR)) == 1, "Show stock starts checked (the Stock shown)")
root.tk.call(menu, "invoke", "0")                                    # the checkbutton entry toggles its variable, then runs the command
check(not tkpart.visible and o.redraws == 1, "unchecking hides the Stock and redraws the preview")
asked = []
tkinter.simpledialog.askinteger = lambda title, prompt, **kw: asked.append((title, kw.get("initialvalue"))) or 2
tkinter.filedialog.askopenfilename = lambda **kw: os.path.join(images, "V D0.5 A60 T0 L2.wrl")
root.tk.call(menu, "invoke", "2")
check(asked == [("Tool image", 2)] and open(table).read().split("\n")[1] == "T2 P2 D0.0625 ;1/16 end mill [V D0.5 A60 T0 L2.wrl]" and c.loads == 1,
      "Tool image: asks for the tool (the one in the spindle offered), writes the file, has LinuxCNC read the table")
root.tk.call(menu, "invoke", "3")
check(open(table).read().split("\n")[1] == "T2 P2 D0.0625 ;1/16 end mill" and c.loads == 2, "Remove tool image takes it out")
started = []
popen = axis_stock.subprocess.Popen
axis_stock.subprocess.Popen = lambda args, **kw: started.append((args, kw.get("env", {}).get("PYTHONPATH", "")))
root.tk.call(menu, "invoke", "4")
axis_stock.subprocess.Popen = popen
started = [started[0][0]] if started else []
check(len(started) == 1 and started[0][1].endswith("tool_dialog.py") and started[0][2:] == ["--images", images, "--tool", "2", "--table", table],
      "Create tool starts the dialog's own process for the tool: %r" % (started and started[0][2:]))
tkpart.settings.metric = True                                        # a metric machine: the dialog is to ask in mm
started = []
axis_stock.subprocess.Popen = lambda args, **kw: started.append(args)
root.tk.call(menu, "invoke", "4")
axis_stock.subprocess.Popen = popen
check(len(started) >= 1 and started[0][2:] == ["--images", images, "--tool", "2", "--table", table, "--mm"],
      "... with --mm on a metric machine: %r" % (started and started[0][2:]))
tkpart.settings.metric = False
root.destroy()
open(table, "w").write("T1 P1 Z0.511 D0.125 ;1/8 end mill [EndMill-z 1in .125.wrl]\nT2 P2 D0.0625 ;1/16 end mill [EndMill D0.5 L1.5.wrl]\n")
check(tool_dialog.table_tool_defaults(table, 2) == (0, {"D": "0.5", "L": "1.5"}), "the stand-alone dialog starts from the tool's image in the file: %r" % (tool_dialog.table_tool_defaults(table, 2),))
check(tool_dialog.table_tool_defaults(table, 1) == (None, {"D": "0.125"}), "or from the table's diameter: %r" % (tool_dialog.table_tool_defaults(table, 1),))
check(tool_dialog.table_tool_defaults(table, 2, True) == (0, {"D": "12.7", "L": "38.1"}),
      "for a metric machine an image named in inches gives its sizes in mm: %r" % (tool_dialog.table_tool_defaults(table, 2, True),))
open(table, "w").write("T1 P1 Z0.511 D0.125 ;1/8 end mill [EndMill-z 1in .125.wrl]\nT2 P2 D0.0625 ;1/16 end mill\n")

# gmoccapy stand-ins
class WTree:
    def __init__(self): self.box = Gtk.ButtonBox()
    def get_object(self, name): return self.box if name == "buttonbox" else None
class ToolEdit:
    def __init__(self):
        self.wTree = WTree(); self.edited = False
        self.model = Gtk.ListStore(int, int, int, str, str, str, str, str, str, str, str, str, str, str, str, int, str)
        self.model.append([0, 1, 1] + ["0"] * 12 + [0, "1/8 end mill"])
        self.model.append([0, 2, 2] + ["0"] * 12 + [0, "1/16 end mill [x.wrl]"])
    def get_selected_row(self): return 2
class Widgets: pass
class Dialogs:
    def warning_dialog(self, *a): print("   (warning dialog)", a[1:])
class Prefs:
    def __init__(self): self.d = {"view_stock": False}
    def getpref(self, k, default, kind): return self.d.get(k, default)
    def putpref(self, k, v, kind=None): self.d[k] = v
class Gremlin(Gtk.DrawingArea):
    draws = 0
    show_program = True
    def queue_draw(self): self.draws += 1
class App:
    def __init__(self):
        self.widgets = Widgets(); self.widgets.tooledit1 = ToolEdit(); self.widgets.window1 = Gtk.Window()
        self.widgets.gremlin = Gremlin(); self.prefs = Prefs()
        self.widgets.box_gremlin_buttons = Gtk.Box()
        self.widgets.tbtn_view_dimension = Gtk.ToggleButton(label="dim"); self.widgets.tbtn_view_dimension.set_size_request(48, 48)
        self.widgets.box_gremlin_buttons.pack_start(Gtk.Button(label="zoom"), False, False, 0)
        self.widgets.box_gremlin_buttons.pack_start(self.widgets.tbtn_view_dimension, False, False, 0)
        self.widgets.box_gremlin_buttons.pack_start(Gtk.Button(label="clear"), False, False, 0)
        self.dialogs = Dialogs(); self.saved = 0
    def on_btn_save_tool_changes_clicked(self, w): self.saved += 1
class Part:
    def __init__(self): self.images = ti; self.refed = []; self.visible = True
    def refeed(self, why=""): self.refed.append(why); return True
    def set_visible(self, on): self.visible = bool(on)
app, part = App(), Part()
gmoccapy_stock.install(app, part)
check(len(app.widgets.tooledit1.wTree.box.get_children()) == 2, "two buttons on the tool table page")
kids = app.widgets.box_gremlin_buttons.get_children()
tog = [k for k in kids if isinstance(k, Gtk.ToggleButton) and k is not app.widgets.tbtn_view_dimension]
d = kids.index(app.widgets.tbtn_view_dimension)
check(len(tog) == 2 and kids.index(tog[0]) == d + 1 and kids.index(tog[1]) == d + 2 and all(t.get_size_request() == (48, 48) for t in tog),
      "the Stock and Paths toggles sit right after the dimensions toggle, the same size")
check(not part.visible and not tog[0].get_active(), "the Stock toggle starts as the preference says (hidden here)")
tog[0].set_active(True)
check(part.visible and app.prefs.d["view_stock"] is True and app.widgets.gremlin.draws == 1, "toggling shows the Stock, saves the preference and redraws")
check(tog[1].get_active() and app.widgets.gremlin.show_program is True, "the Paths toggle starts on (no preference yet)")
tog[1].set_active(False)
check(app.widgets.gremlin.show_program is False and app.prefs.d["view_paths"] is False, "toggling it off hides the program's lines and saves the preference")
ok = gmoccapy_stock.set_tool_image(app, part, 2, os.path.join(images, "V D0.5 A60 T0 L2.wrl"))
row = [r for r in app.widgets.tooledit1.model if r[1] == 2][0]
check(ok and row[16] == "1/16 end mill [V D0.5 A60 T0 L2.wrl]" and app.saved == 1 and part.refed, "the image goes into tool 2's comment by its name, the table is saved, the Stock refed: %r" % row[16])
gmoccapy_stock.set_tool_image(app, part, 2, "/elsewhere/odd.wrl")
check(row[16] == "1/16 end mill [/elsewhere/odd.wrl]", "an image outside the folder by its full path")

# the Create tool dialog
dlg = gmoccapy_stock.CreateToolDialog(None, images, tool=2)
check(dlg.file_entry.get_text() == "EndMill D0.25 L1.5", "the name follows the sizes: %r" % dlg.file_entry.get_text())
dlg.combo.set_active(2)                                   # V bit
pic = dlg.picture_box.get_children()[0]
check(isinstance(pic, Gtk.Image) and pic.get_pixbuf() is not None and pic.get_pixbuf().get_width() == gmoccapy_stock.PICTURE_WIDTH, "the V picture is shown")
letters = [c.get_text() for c in dlg.grid.get_children() if isinstance(c, Gtk.Label) and len(c.get_text()) == 1]
check(sorted(letters) == ["A", "D", "L", "T"], "the sizes are lettered as on the picture: %s" % letters)
for k in range(len(gmoccapy_stock.TOOL_TYPES)):
    dlg.combo.set_active(k)
    assert dlg.picture_box.get_children()[0].get_pixbuf() is not None, k
dlg.combo.set_active(2)
check(len(dlg.entries) == 4 and dlg.file_entry.get_text() == "V D0.5 A60 T0 L2", "a V bit has four sizes and its name: %r" % dlg.file_entry.get_text())
dlg.entries[0].set_text("0.25"); dlg.entries[1].set_text("90")
path = dlg.create()
check(path and os.path.exists(path) and path.endswith("V D0.25 A90 T0 L2.wrl"), "created %s" % path)
h, r, open_ = sim.read_tool_image(path)
check(len(h) == 3 and abs(max(r) - 0.125) < 1e-6 and abs(h[1] - 0.125) < 1e-4, "read back: a 90 degree point of radius 0.125 reaches full radius at height 0.125 (%s)" % list(zip(h, r)))
dlg.entries[3].set_text("0.01")
check(dlg.create() is None and dlg.message.get_text(), "sizes that make no tool are refused with a reason: %r" % dlg.message.get_text())
dlg.destroy()
nt = gmoccapy_stock.number_text
d = gmoccapy_stock.image_defaults("Dovetail D0.75 A60 H0.3125 N0.375 L2.wrl")
check(d == (4, {"D": nt(0.75), "A": nt(60), "H": nt(0.3125), "N": nt(0.375), "L": nt(2)}), "a dialog-made image's name parses back to its type and sizes: %r" % (d,))
check(gmoccapy_stock.image_defaults("EndMill-z 1in .125.wrl") is None and gmoccapy_stock.image_defaults("") is None, "a name of another making does not")
dlg = gmoccapy_stock.CreateToolDialog(None, images, tool=2, defaults=d)
check(dlg.combo.get_active() == 4 and [e.get_text() for e in dlg.entries] == [nt(0.75), nt(60), nt(0.3125), nt(0.375), nt(2)]
      and dlg.file_entry.get_text() == "Dovetail D0.75 A60 H0.3125 N0.375 L2", "the dialog starts from them, its name the image's: %r" % dlg.file_entry.get_text())
dlg.destroy()
gmoccapy_stock.set_tool_image(app, part, 2, os.path.join(images, "V D0.5 A60 T0 L2.wrl"))
check(gmoccapy_stock.tool_defaults(app, part, 2) == (2, {"D": nt(0.5), "A": nt(60), "T": nt(0), "L": nt(2)}), "the selected tool's image gives the dialog its defaults")
gmoccapy_stock.set_tool_image(app, part, 2, "")
row[12] = "0.201"
check(gmoccapy_stock.tool_defaults(app, part, 2) == (None, {"D": nt(0.201)}), "a tool without an image: the table's diameter")

# a metric machine: the dialog asks in mm, the image holds inches (as every tool image), its name says mm
check(gmoccapy_stock.image_defaults("EndMill D6 L40 mm.wrl", True) == (0, {"D": "6", "L": "40"})
      and gmoccapy_stock.image_defaults("EndMill D6.35 L38.1 mm.wrl") == (0, {"D": "0.25", "L": "1.5"})
      and gmoccapy_stock.image_defaults("V D0.5 A60 T0 L2.wrl", True) == (2, {"D": "12.7", "A": "60", "T": "0", "L": "50.8"}),
      "a name's sizes come in the dialog's unit whichever the name has, the angle as it is")
dlg = gmoccapy_stock.CreateToolDialog(None, images, tool=2, metric=True)
check(dlg.file_entry.get_text() == "EndMill D6 L40 mm", "the metric dialog starts with mm sizes and a name that says so: %r" % dlg.file_entry.get_text())
path = dlg.create()
h, r, open_ = sim.read_tool_image(path)
check(path.endswith("EndMill D6 L40 mm.wrl") and abs(max(r) - 3 / 25.4) < 1e-6 and abs(h[-1] - 40 / 25.4) < 1e-5,
      "its image is in inches: radius %.4f, length %.4f for 6 by 40 mm" % (max(r), h[-1]))
dlg.combo.set_active(2); dlg.entries[0].set_text("12.7"); dlg.entries[1].set_text("90")
path = dlg.create()
h, r, open_ = sim.read_tool_image(path)
check(path.endswith("V D12.7 A90 T0 L50 mm.wrl") and abs(max(r) - 0.25) < 1e-6 and abs(h[1] - 0.25) < 1e-4,
      "a V bit's angle stays degrees: 12.7 mm at 90 degrees reaches its radius of 0.25 inch at height %.4f" % h[1])
dlg.destroy()
part.settings = type("S", (), {"metric": True})()
gmoccapy_stock.set_tool_image(app, part, 2, os.path.join(images, "EndMill D6 L40 mm.wrl"))
check(gmoccapy_stock.tool_defaults(app, part, 2) == (0, {"D": "6", "L": "40"}), "on a metric machine the selected tool's image gives the dialog its sizes in mm")
gmoccapy_stock.set_tool_image(app, part, 2, "")
del part.settings

# the tool drawn from its image: the mesh of revolution
import math, numpy as np
f = os.path.join(td, "dove.wrl")
assert sim.write_tool_image(f, sim.SIMTOOL_DOVETAIL, [0.75, 60, 0.3125, 0.375, 2.0], 36, "") is None
h, r, open_ = sim.read_tool_image(f)
pts = kmotion_stock.simplify_profile(h, r, 0.01 * max(r))
check(4 <= len(pts) <= 12, "a dovetail's %d profile points simplify to %d corners" % (len(h), len(pts)))
m = kmotion_stock.revolve_profile(h, r, open_)
tri = m.reshape(-1, 3, 6)
a, b, cc = tri[:, 0, :3], tri[:, 1, :3], tri[:, 2, :3]
face = np.cross(b - a, cc - a)
n = tri[:, :, 3:].mean(axis=1)
okk = np.linalg.norm(face, axis=1) > 1e-9
check(m.dtype == np.float32 and m.shape[1] == 6 and (np.einsum("ij,ij->i", face[okk], n[okk]) > 0).all(),
      "the dovetail's mesh: %d triangles, all wound counter-clockwise seen from outside" % (len(m) // 3))
check(abs(m[:, 2].min()) < 1e-6 and abs(m[:, 2].max() - 2.0) < 1e-6 and abs(np.hypot(m[:, 0], m[:, 1]).max() - 0.375) < 1e-4,
      "from the tip at z 0 to the length 2, radius 0.375 at most")
m2 = kmotion_stock.revolve_profile([0, 1], [0.125, 0.125], False, slices=8)
m3 = kmotion_stock.revolve_profile([0, 1], [0.125, 0.125], True, slices=8)
check(len(m2) == 8 * 6 + 8 * 3 * 2 and len(m3) == 8 * 6 + 8 * 3 * 2, "an end mill has both caps, closed or open above (drawn solid)")
tp = kmotion_stock.ImageToolPart(ti)
check(tp.mesh_for(3) is None, "a tool without an image draws LinuxCNC's own marker")

# ---------------------------------------------------------------- the machine's rotary axes in the picture
# The tool, the Stock and LinuxCNC's WORKPIECE outline are drawn through the machine model
# (kmotion_machine.py; MachineSource picks the machine).  No reference value below comes from that
# model: they are release 0.1.2's rule (tests/check_reference.py, a frozen copy), what a running
# LinuxCNC showed (tests/data/live-trt.json and live-tdr.json, status snapshots of two of its
# sim machines), answers of LinuxCNC's own kinematics code (the modules compiled unchanged into
# tests/kins/build and driven as make check-modules does, the numbers frozen here) and places
# worked by hand.  No machine here reads HAL: one that is made from a kinematics module's pins
# is handed them as a dictionary.
import json, types
sys.path.insert(0, os.path.join(HERE, "tests"))
import check_reference
import kmotion_machine as km
from rs274 import glcanon_scene as _scene
MM = 1 / 25.4                                           # a metric machine's unit in inches, the preview's unit


class IniText:
    """linuxcnc.ini over the lines of an ini file: find() gives a key's first value."""

    def __init__(self, text):
        self.items, section = [], None
        for line in (raw.strip() for raw in text.splitlines()):
            if line.startswith("["):
                section = line[1:line.index("]")]
            elif "=" in line:
                key, value = line.split("=", 1)
                self.items.append((section, key.strip(), value.strip()))

    def find(self, section, key):
        return next((v for s, k, v in self.items if s == section and k == key), None)


def rotary_ini(coordinates, keys="", kins="trivkins"):
    """A metric machine with these [TRAJ] COORDINATES and these [CUT_SIMULATOR] lines."""
    return IniText("[TRAJ]\nCOORDINATES = %s\nLINEAR_UNITS = mm\n[KINS]\nKINEMATICS = %s coordinates=%s\n[CUT_SIMULATOR]\n%s\n"
                   % (coordinates, kins, coordinates.replace(" ", "").lower(), keys))


def rotary_stock(coordinates, keys="", kins="trivkins", pins=None):
    """pins: HAL as a dictionary {pin name: value}, for a machine that is made from a kinematics module's pins."""
    return kmotion_stock.StockPart(kmotion_stock.Settings(rotary_ini(coordinates, keys, kins), td), pins)


class MachineStat:
    """linuxcnc.stat as far as a frame reads it: a metric machine, idle, standing at position
    (machine units and degrees, up to nine values) with this tool offset.  kins_type: the
    kinematics type in force, which the status of LinuxCNC master has; None: a status without
    it, linuxcnc-dev's."""
    task_mode, interp_state, motion_line, linear_units, tool_in_spindle = 1, 1, 0, 1.0, 0

    def __init__(self, position, tool_offset=(), kins_type=None):
        nine = lambda v: tuple(float(x) for x in v) + (0.0,) * (9 - len(v))
        self.position = self.actual_position = nine(position)
        self.tool_offset = nine(tool_offset)
        if kins_type is not None:
            self.kins_type = kins_type


class Logger:
    """LinuxCNC's position logger as its tool marker reads it: the position less the tool offset,
    with A, MINUS B, C (emcmodule.cc, the logger's thread: "rx = pt[3]; ry = -pt[4]; rz = pt[5]";
    read on a running gmoccapy at B 32.434: ry -32.434).  last(False) is its newest point, where
    the machine stands (pose).  last(True) is the last point the backplot has DRAWN (emcmodule.cc,
    Logger_last and Logger_get_points): the backplot draws after the Stock's parts, so to them
    that is still the point of the redraw before - here 5 mm and 12 degrees back (drawn).
    asked: how often a frame's parts read it."""

    def __init__(self, stat):
        p = [a - b for a, b in zip(stat.position, stat.tool_offset)]
        self.pose, self.asked = (p[0], p[1], p[2], p[3], -p[4], p[5]), 0
        self.drawn = (p[0] - 5.0, p[1], p[2], p[3] - 12.0, -p[4], p[5] - 12.0)

    def last(self, show_live_plot=True):
        self.asked += 1
        return self.drawn if show_live_plot else self.pose


class DrawnLogger(Logger):
    """A logger that hands out the last point drawn whatever is asked."""

    def last(self, show_live_plot=True):
        return Logger.last(self, True)


def standing(position, tool_offset=(), logger=True, kins_type=None, **more):
    """A frame's context with the machine at position: the status (kins_type: with this
    kinematics type in it), the position logger (or a frame without one) and a matrix stack of
    its own."""
    stat = MachineStat(position, tool_offset, kins_type)
    fields = dict(stat=stat, canon=None, lp=Logger(stat) if logger else None, show_live_plot=True, mv=_scene.MatrixStack(),
                  geometry="XYZ", is_lathe=False, is_foam=False)
    fields.update(more)
    return types.SimpleNamespace(**fields)


def drawn_axis(tool, position, tool_offset=(), **more):
    """Where the drawn tool's own +Z, tip to spindle, points with the machine at position: the
    marker turned as LinuxCNC has its tool part turn it, by what the position logger hands out."""
    ctx = standing(position, tool_offset, **more)
    tool._apply_rotary(ctx, *ctx.lp.pose[3:6])
    return ctx.mv.top()[:3, 2]


def drawn_tip(tool, position, tool_offset=(), **more):
    """Where the drawn tool's tip is put (inches) when LinuxCNC hands the marker its own point,
    the position less the tool offset."""
    ctx = standing(position, tool_offset, **more)
    return np.array(tool._place(ctx, [v * MM for v in ctx.lp.pose[:3]], *ctx.lp.pose[3:6]))


def released(a, b, c):
    return check_reference.released_tool_direction(np.array([a]), np.array([b]), np.array([c]))[0]


# KMotionCNC's rule, the Stock of release 0.1.2: the tool that is drawn leans as the tool that cuts,
# about X by A, then about Y by B, then about Z by C, whatever [DISPLAY] GEOMETRY says (gmoccapy's
# default has no rotary letter, and LinuxCNC's marker then stands upright beside a cut that a
# tilted tool made).  It is the rule of a tool part without a Stock and of a machine with two or
# more rotary letters and nothing said about them
five = rotary_stock("X Y Z A B C")
tool5 = kmotion_stock.ImageToolPart(ti, five)
_tilts = [(30.0, 0.0, 0.0), (0.0, 70.0, 0.0), (25.0, -40.0, 0.0), (-159.0, 157.0, 0.0), (10.0, 20.0, 30.0), (-16.5565, 32.434, 0.0)]
_same = all(np.allclose(drawn_axis(t, (0, 0, 0, a, b, c), geometry=g), released(a, b, c), atol=1e-6)
            for a, b, c in _tilts for g in ("XYZ", "XYZABC", "XYZ-A") for t in (tp, tool5))
check(_same and five.source.kind == "KMotionCNC"
      and np.allclose(drawn_axis(tool5, (0, 0, 0, 0, 70, 0)), (np.sin(np.radians(70.0)), 0.0, np.cos(np.radians(70.0))), atol=1e-6)
      and np.allclose(drawn_axis(tool5, (0, 0, 0, -16.5565, 32.434, 0)), (0.5141, 0.2850, 0.8090), atol=2e-4),
      "KMotionCNC's rule: the drawn tool's axis is release 0.1.2's tool direction (B 70: toward +X; the sphere program's A -16.56 "
      "B 32.43: along the sphere's normal 0.514 0.285 0.809), with and without rotary letters in GEOMETRY, with and without a Stock")
check(np.allclose(drawn_axis(tool5, (0, 0, 0, 30, 70, 0), (0, 0, 0, 5, -8, 0)), released(30.0, 70.0, 0.0), atol=1e-6),
      "... at the joints' angles: a tool offset with A 5 and B -8 in it, which the logger takes off, is put back")
_upright = standing((0, 0, 0, 0, 70, 0))
_scene.ToolPart._apply_rotary(_upright, *_upright.lp.pose[3:6])
_handed = standing((0, 0, 0, 0, 70, 0))
tp._apply_rotary(_handed, 0.0, 70.0, 0.0)
check(np.allclose(_upright.mv.top()[:3, 2], (0, 0, 1)) and not np.allclose(_handed.mv.top()[:3, 2], released(0.0, 70.0, 0.0), atol=0.1),
      "the comparison can fail: LinuxCNC's own marker stays upright under GEOMETRY XYZ, and a marker handed B for minus B leans the other way")
check(np.allclose(drawn_axis(tp, (0, 0, 0, 0, 70, 0), is_lathe=True), (0.0, 0.0, 1.0))
      and not np.allclose(drawn_axis(tp, (0, 0, 0, 0, 70, 0), geometry="XYZB", is_lathe=True), (0.0, 0.0, 1.0)),
      "a lathe's tool is left to LinuxCNC: turned by GEOMETRY's letters only")
plain = rotary_stock("X Y Z")
check(np.array_equal(drawn_axis(kmotion_stock.ImageToolPart(ti, plain), (0, 0, 0, 30, 70, 0)), (0.0, 0.0, 1.0))
      and plain.live(standing((1, 2, 3))) is None and plain.stock_matrix() is None,
      "a machine without rotary axes: the tool upright, no live pose is sampled, the Stock stands still")

# A trunnion: LinuxCNC's xyzac-trt-kins as its sim xyzac-trt has it (table A along X through
# Y 20 Z 10 on the bed, table C along Z through Y 0 on it, neither conventional), described in
# the ini file.  The module's own tool direction on the work under its tip type:
#   (the forward with tool length 0 less the forward with a tool 15 long) / 15
TRUNNION = "ROTARY_TABLE = A C\nROTARY_A = -X 0 20 10\nROTARY_C = -Z 0 0 10"
TRUNNION_LEANS = {(30.0, 45.0): (0.3535533905932738, 0.3535533905932738, 0.8660254037844387),
                  (-40.0, 120.0): (-0.5566703992264195, 0.32139380484326946, 0.7660444431189781)}
trt, trt_tip = rotary_stock("X Y Z A C", TRUNNION), rotary_stock("X Y Z A C", TRUNNION + "\nROTARY_XYZ = TIP")
tool_trt, tool_trt_tip = kmotion_stock.ImageToolPart(ti, trt), kmotion_stock.ImageToolPart(ti, trt_tip)
check(all(np.allclose(drawn_axis(tool_trt_tip, (10, 20, 5, a, 0, c), (0, 0, 15)), want, atol=1e-12) for (a, c), want in TRUNNION_LEANS.items())
      and trt_tip.stock_matrix() is None,
      "a trunnion with X Y Z the tool tip (ROTARY_XYZ = TIP): the drawn tool's axis is the direction LinuxCNC's module has on the work "
      "(A 30 C 45: 0.354 0.354 0.866), and the Stock stands still")
check(all(np.array_equal(drawn_axis(tool_trt, (10, 20, 5, a, 0, c), (0, 0, 15)), (0.0, 0.0, 1.0)) for a, c in TRUNNION_LEANS)
      and trt.stock_matrix() is not None,
      "the same trunnion with X Y Z the slides: the tool stands exactly upright, as it does in the machine, and the Stock turns")
check(not any(np.allclose(drawn_axis(tool5, (10, 20, 5, a, 0, c)), want, atol=0.1) for (a, c), want in TRUNNION_LEANS.items()),
      "the comparison can fail: KMotionCNC's rule leans the tool another way at these angles")

# A head: LinuxCNC's 5axiskins (C on the ram about Z, under it B about Y the left-handed way, both
# through a pivot 250 above the gauge point), a tool 50 long.  The module's own answers at the
# joints X Y Z, B, C: the direction; its tip type's forward less the joints, which is where the
# tip is from the tip of an upright tool; and for a joint W, which no motor moves: the forward
# with W at zero less the forward with it, which is the true tip from the programmed point
HEAD = "ROTARY_HEAD = C B\nROTARY_C = Z 0 0 250\nROTARY_B = -Y 0 0 250"
HEAD_POSES = [   # joints X Y Z, B, C; the direction; the tip from an upright tool's tip; W, and the true tip from the programmed point
    ((120.0, -40.0, 300.0), 35.0, 60.0, (-0.28678821817552264, -0.49673176489215365, 0.8191520442889919),
     (86.0364654526569, 149.01952946764615, 54.25438671330244), 20.0, (-5.735764363510469, -9.934635297843101, 16.38304088577985)),
    ((-80.0, 55.0, 260.0), -50.0, -130.0, (-0.49240387650610384, -0.5868240888334652, 0.6427876096865407),
     (147.7211629518312, 176.04722665003953, 107.16371709403813), -15.0, (7.386058147591569, 8.802361332501988, -9.641814145298099))]
head, head_tip = rotary_stock("X Y Z B C", HEAD), rotary_stock("X Y Z B C", HEAD + "\nROTARY_XYZ = TIP")
tool_head, tool_head_tip = kmotion_stock.ImageToolPart(ti, head), kmotion_stock.ImageToolPart(ti, head_tip)
tool50 = (0, 0, 50)
check(all(np.allclose(drawn_axis(t, j + (0, b, c), tool50), d, atol=1e-12) for j, b, c, d, _, _, _ in HEAD_POSES for t in (tool_head, tool_head_tip))
      and head.stock_matrix() is None,
      "a head (5axiskins' C and B), under either meaning of X Y Z: the drawn tool's axis is the module's direction (B 35 C 60: "
      "-0.287 -0.497 0.819); no table, so the Stock stands still")
right_handed = kmotion_stock.ImageToolPart(ti, rotary_stock("X Y Z B C", HEAD.replace("-Y", "Y")))
check(not any(np.allclose(drawn_axis(right_handed, j + (0, b, c), tool50), d, atol=0.1) for j, b, c, d, _, _, _ in HEAD_POSES),
      "the comparison can fail: with B the right-handed way the tool leans to the other side")
_off = max(np.abs(drawn_tip(tool_head, j + (0, b, c), tool50) / MM - (np.subtract(j, tool50) + swing)).max() for j, b, c, _, swing, _, _ in HEAD_POSES)
check(_off < 1e-9, "with X Y Z the slides its tip is drawn where the module has the tip: LinuxCNC's point plus the swing about the pivot "
      "(86.0 149.0 54.3 mm at B 35 C 60), within %.0e mm" % _off)
check(all(np.array_equal(drawn_tip(tool_head_tip, j + (0, b, c), tool50), np.subtract(j, tool50) * MM) for j, b, c, _, _, _, _ in HEAD_POSES),
      "with X Y Z the tool tip LinuxCNC's point is the tip, and the tool is drawn there (a tip drawn there under the slides' "
      "meaning would be 86 mm and more off: the comparison can fail)")
# ... and the module's own machine, made from its pin (build 3: 5axiskins is in PIN_MODULES): its
# joint W moves the programmed point along the tool, and not the tool; type 0 is its tip type
kins = rotary_stock("X Y Z B C W", kins="5axiskins", pins={"5axiskins.pivot-length": 250.0})
tool_kins = kmotion_stock.ImageToolPart(ti, kins)
_off = max(np.abs((drawn_tip(tool_kins, j + (0, b, c, 0, 0, w), tool50, kins_type=0) / MM - np.subtract(j, tool50)) - stroke).max()
           for j, b, c, _, _, w, stroke in HEAD_POSES)
check(kins.source.kind == "module" and _off < 1e-9
      and all(np.allclose(drawn_axis(tool_kins, j + (0, b, c, 0, 0, w), tool50, kins_type=0), d, atol=1e-12) for j, b, c, d, _, w, _ in HEAD_POSES),
      "5axiskins' own machine, from its pin, under its tip type with W not at zero: the tip is drawn where the tool is, W along the tool "
      "from LinuxCNC's point (W 20 at B 35 C 60: -5.7 -9.9 16.4 mm), within %.0e mm" % _off)
# ... under its type 1 (M429: X Y Z the slides) the tip is LinuxCNC's point plus the swing about the pivot, as the head above
_off = max(np.abs(drawn_tip(tool_kins, j + (0, b, c), tool50, kins_type=1) / MM - (np.subtract(j, tool50) + swing)).max()
           for j, b, c, _, swing, _, _ in HEAD_POSES)
check(_off < 1e-9, "... and under its type 1, X Y Z the slides: where the module has the tip, LinuxCNC's point plus the swing about the "
      "pivot, within %.0e mm" % _off)
# maxkins (sim.max5's max5kins.ini, pivot-length 0 there): the head B about Y through the gauge point the left-handed way
# while conventional-directions is not set, the table C about Z through the machine's origin; one type, the tip.
# The drawn tool leans as from_module()'s machine has its tool on the work, which check_poses part 8 holds to the compiled
# module's forward (the tips of random programs with random tool lengths)
mx = rotary_stock("X Y Z B C", kins="maxkins", pins={"maxkins.pivot-length": 0.0, "maxkins.conventional-directions": 0.0})
tool_mx = kmotion_stock.ImageToolPart(ti, mx)
_mk = km.from_module("maxkins", {"maxkins.pivot-length": 0.0, "maxkins.conventional-directions": 0.0})
check(mx.source.kind == "module"
      and all(np.allclose(drawn_axis(tool_mx, j + (0, b, c), tool50), _mk.direction_work({"B": b, "C": c}), atol=1e-12) for j, b, c, _, _, _, _ in HEAD_POSES)
      and all(np.array_equal(drawn_tip(tool_mx, j + (0, b, c), tool50), np.subtract(j, tool50) * MM) for j, b, c, _, _, _, _ in HEAD_POSES),
      "maxkins from its pins: the drawn tool leans as its tool on the work, and its tip is LinuxCNC's point (one type, the tip)")
check(all(np.array_equal(drawn_tip(tool_head_tip, j + (0, b, c, 0, 0, w), tool50), np.subtract(j, tool50) * MM) for j, b, c, _, _, w, _ in HEAD_POSES),
      "the comparison can fail: the head described in the ini file knows no W and draws the tip at LinuxCNC's point, 20 and 15 mm away")


# The Stock's matrix: where the work stands in the frame.  The trunnion above is one machine of
# the live probe, its xyzab_tdr_kins the other (table B along Y through X -50 Y -50 Z -100 on the
# bed, table A along X 10 lower on it, both conventional).  The probe's status snapshots come in
# pairs at the same joints: under the tip type (kinematics type 1 on both: the position less the
# tool offset is the tool tip on the work) and under the identity type (0: it is the tip of the
# upright tool in the machine).  With the machine standing as the second says, the matrix takes
# the first to the second
TWO_TABLES = "ROTARY_TABLE = B A\nROTARY_B = Y -50 -50 -100\nROTARY_A = X -50 -50 -110"


def probe_pairs(name):
    """(tip snapshot, identity snapshot) of the probe's file, for every tip snapshot with a rotary axis not at zero."""
    snaps = json.load(open(os.path.join(HERE, "tests", "data", name)))["snapshots"]
    return [(t, next(s for s in snaps if s["kins_type"] == 0 and np.allclose(s["joints"], t["joints"]) and s["tool_offset"] == t["tool_offset"]))
            for t in snaps if t["kins_type"] == 1 and any(t["joints"][3:])]


def matrix_off(stock, pairs, logger, kins_type=None):
    """The largest distance (mm) the Stock's matrix leaves between a tip snapshot's point and its identity snapshot's."""
    worst = 0.0
    for t, s in pairs:
        stock.sync(standing(s["position"], s["tool_offset"], logger, kins_type))
        on_work = np.subtract(t["position"][:3], t["tool_offset"]) * MM
        in_machine = np.subtract(s["position"][:3], s["tool_offset"]) * MM
        worst = max(worst, np.abs((stock.stock_matrix() @ np.r_[on_work, 1.0])[:3] - in_machine).max() / MM)
    return worst


trt_pairs, tdr_pairs = probe_pairs("live-trt.json"), probe_pairs("live-tdr.json")
tdr = rotary_stock("X Y Z A B", TWO_TABLES)
_off = max(matrix_off(trt, trt_pairs, True), matrix_off(trt, trt_pairs, False), matrix_off(tdr, tdr_pairs, True), matrix_off(tdr, tdr_pairs, False))
check(len(trt_pairs) >= 5 and len(tdr_pairs) >= 5 and _off < 1e-9,
      "the Stock's matrix: for %d status snapshots of a running LinuxCNC on the trunnion (A 30 C 45, A -40 C 120, A 10 C -30) and %d on "
      "two tables B and A (A 30 B -40, A -25 B 35, A 12 B -20), with and without a tool, the tool tip on the work is taken to the "
      "point the status shows, from the logger's pose and from the status's own, within %.0e mm" % (len(trt_pairs), len(tdr_pairs), _off))
_wrong = (matrix_off(rotary_stock("X Y Z A C", TRUNNION.replace("-X", "X").replace("-Z", "Z")), trt_pairs, True),
          matrix_off(rotary_stock("X Y Z A B", TWO_TABLES.replace("B A", "A B")), tdr_pairs, True))
check(min(_wrong) > 1.0, "the comparison can fail: the trunnion's tables described as conventional are %.0f mm off, the two tables with A "
      "on the bed and B on it %.0f mm" % _wrong)

# The trunnion through the real path: nothing described, [KINS] KINEMATICS names LinuxCNC's
# xyzac-trt-kins as its sim does (sparm=identityfirst: kinematics type 0 is the identity, X Y Z
# the slides; 1 is TCP, X Y Z the tool tip; 2 the user's own), and the machine is made from the
# module's HAL pins, here a dictionary.  The status of LinuxCNC master has the type in force
# (kins_type); linuxcnc-dev's has not, and HAL's kinstype.is-N pins say it.
# With the sim's pins: the probe's snapshots and the leans above.  With other pins - the
# rot-point at 12 -7 4, conventional directions - the module's own answers at the joints X Y Z,
# A, C with a tool 15 long: what its TCP type shows there (less the tool: the tip on the work),
# and its tool direction on the work
TRT_KINS = "xyzac-trt-kins sparm=identityfirst"
OTHER_POSES = [
    ((10.0, 20.0, 5.0), 30.0, 45.0, (-16.328237610213172, 18.499810485466988, 11.715390309173472),
     (0.3535533905932738, -0.3535533905932738, 0.8660254037844387)),
    ((-15.0, 25.0, -10.0), -40.0, 120.0, (21.928670116114315, -32.4445941720062, -8.589184597878614),
     (-0.5566703992264195, -0.3213938048432695, 0.7660444431189778)),
    ((36.0, -27.5, -7.25), 10.0, -30.0, (25.98962591254243, -30.769257140594394, -13.732032242203218),
     (-0.0868240888334654, -0.15038373318043508, 0.984807753012208))]


def trunnion_hal(**other):
    """HAL with the pins of xyzac-trt-kins: the sim's (y-offset 20, z-offset 10, the rot-point at zero, not conventional) unless said."""
    pins = {"x-rot-point": 0.0, "y-rot-point": 0.0, "z-rot-point": 0.0, "y-offset": 20.0, "z-offset": 10.0, "conventional-directions": False}
    pins.update({name.replace("_", "-"): value for name, value in other.items()})
    return {"xyzac-trt-kins." + name: value for name, value in pins.items()}


def on_type(hal, number, master):
    """The machine put on a kinematics type: HAL's kinstype.is-N pins say so; returns what the
    frame's status is to have - the number on LinuxCNC master, nothing on linuxcnc-dev."""
    hal.update({"kinstype.is-%d" % n: n == number for n in range(3)})
    return number if master else None


sim_hal, other_hal = trunnion_hal(), trunnion_hal(x_rot_point=12.0, y_rot_point=-7.0, z_rot_point=4.0, conventional_directions=True)
real, other = rotary_stock("X Y Z A C", kins=TRT_KINS, pins=sim_hal), rotary_stock("X Y Z A C", kins=TRT_KINS, pins=other_hal)
tool_real, tool_other = kmotion_stock.ImageToolPart(ti, real), kmotion_stock.ImageToolPart(ti, other)
tool15 = (0, 0, 15)
check(real.source.kind == "module" and other.source.kind == "module" and trt.source.kind == "described",
      "xyzac-trt-kins in [KINS] KINEMATICS and nothing described: the machine is the module's, made from its pins")
for master in (True, False):
    status = "a status with the kinematics type (LinuxCNC master)" if master else "a status without it (linuxcnc-dev), the type from HAL's kinstype.is-N"
    # type 0, the identity: X Y Z are the slides, the Stock turns under an upright tool
    k = on_type(sim_hal, 0, master)
    _off = max(matrix_off(real, trt_pairs, True, k), matrix_off(real, trt_pairs, False, k))
    k = on_type(other_hal, 0, master)
    _other, _upright = 0.0, True
    for j, a, c, shows, _ in OTHER_POSES:
        at = j + (a, 0.0, c)
        other.sync(standing(at, tool15, kins_type=k))
        on_machine = (other.stock_matrix() @ np.r_[np.subtract(shows, tool15) * MM, 1.0])[:3]
        _other = max(_other, np.abs(on_machine - np.subtract(j, tool15) * MM).max() / MM)
        _upright = (_upright and np.array_equal(drawn_axis(tool_other, at, tool15, kins_type=k), (0.0, 0.0, 1.0))
                    and np.array_equal(drawn_tip(tool_other, at, tool15, kins_type=k), np.subtract(j, tool15) * MM))
    check(_off < 1e-9 and _other < 1e-9 and _upright,
          "the trunnion from its pins, %s, under the identity type: the Stock's matrix takes the tool tip on the work to the point "
          "the status shows - for the probe's %d snapshots with the sim's pins within %.0e mm, and with the rot-point at 12 -7 4 and "
          "conventional directions for the module's own answers at three poses within %.0e mm; the tool is drawn exactly upright at "
          "LinuxCNC's point" % (status, len(trt_pairs), _off, _other))
    # type 1, TCP: X Y Z are the tool tip on the work, the Stock stands and the tool leans
    k = on_type(sim_hal, 1, master)
    _leans = all(np.allclose(drawn_axis(tool_real, (10, 20, 5, a, 0, c), tool15, kins_type=k), want, atol=1e-12) for (a, c), want in TRUNNION_LEANS.items())
    real.sync(standing((10, 20, 5, 30, 0, 45), tool15, kins_type=k))
    _stands = real.stock_matrix() is None
    k = on_type(other_hal, 1, master)
    for j, a, c, shows, lean in OTHER_POSES:
        at = shows + (a, 0.0, c)
        other.sync(standing(at, tool15, kins_type=k))
        _stands = _stands and other.stock_matrix() is None
        _leans = (_leans and np.allclose(drawn_axis(tool_other, at, tool15, kins_type=k), lean, atol=1e-12)
                  and np.array_equal(drawn_tip(tool_other, at, tool15, kins_type=k), np.subtract(shows, tool15) * MM))
    check(_leans and _stands,
          "... under the tip type: the Stock stands still and the drawn tool's axis is the direction LinuxCNC's module has on the work "
          "(the sim's pins at A 30 C 45: 0.354 0.354 0.866; conventional: 0.354 -0.354 0.866), its tip at LinuxCNC's point")
    # the type changed while the machine stands (an MDI M428, M429): the next frame has the other picture
    j, a, c, shows, lean = OTHER_POSES[0]
    _frames = []
    for number, at in ((0, j), (1, shows), (0, j), (2, j)):
        k = on_type(other_hal, number, master)
        other.sync(standing(at + (a, 0.0, c), tool15, kins_type=k))
        _frames.append((other.stock_matrix() is not None, bool(np.array_equal(drawn_axis(tool_other, at + (a, 0.0, c), tool15, kins_type=k), (0.0, 0.0, 1.0)))))
    check(_frames == [(True, True), (False, False), (True, True), (False, True)],
          "... the type changed while the machine stands, 0, 1, 0, 2: frame by frame the Stock turned under an upright tool, the Stock "
          "standing under a leaning tool, turned again; and under type 2, which the model does not know, standing under an upright tool")
k = on_type(other_hal, 0, True)
_wrong = matrix_off(other, trt_pairs, True, k)
k = on_type(sim_hal, 1, True)
check(_wrong > 1.0 and not any(np.allclose(drawn_axis(tool_real, shows + (a, 0.0, c), tool15, kins_type=k), lean, atol=0.1) for _, a, c, shows, lean in OTHER_POSES),
      "the comparison can fail: the pins with the rot-point at 12 -7 4 leave the sim's snapshots %.0f mm off, and the sim's pins lean "
      "the tool another way than the conventional module does" % _wrong)

# The nutating heads (build 4), from their pins as LinuxCNC's samples' panels set them: xyzacb_trsrn (table A about X
# through Y-1000 Z-2000; head C about Z through the pivot, under it B about (0, sin 55, cos 55)) and xyzbca_trsrn
# (table B, nutating A).  Type 0 is the identity, 1 TCP.  The module's own answers (tests/kins/build, master's source)
# at the joints X Y Z, A B C with a tool 50 long under TCP: the tip on the work (its forward less the tool) and the
# tool's direction on the work ((the forward with tool 0 less the tip) / 50)
NUT_HAL = {"xyzacb_trsrn": {"nut-angle": 55.0, "y-pivot": 50.0, "z-pivot": 120.0, "x-offset": 0.0, "y-offset": 0.0,
                            "y-rot-axis": -1000.0, "z-rot-axis": -2000.0},
           "xyzbca_trsrn": {"nut-angle": 55.0, "x-pivot": 50.0, "z-pivot": 120.0, "x-offset": 0.0, "y-offset": 0.0,
                            "x-rot-axis": 1000.0, "z-rot-axis": -2000.0}}
NUT_POSES = {"xyzacb_trsrn": [((120.0, -40.0, 300.0), (25.0, 35.0, 60.0), (141.5225395851909, -1120.0794994106993, 444.6808701146092),
                               (0.1613363316792811, 0.03594721394907083, 0.986244587254896)),
                              ((-80.0, 55.0, 260.0), (-10.0, -50.0, -130.0), (-190.10626055031105, 459.68301136646346, 19.566541608384796),
                               (0.5319226526526961, 0.49917793638606783, 0.6840173092987243))],
             "xyzbca_trsrn": [((120.0, -40.0, 300.0), (35.0, 25.0, 60.0), (1127.942253204569, -61.52253958519091, 441.0144078063404),
                               (0.7786136093519918, -0.16133633167928083, 0.6064086373165719)),
                              ((-80.0, 55.0, 260.0), (-50.0, -10.0, -130.0), (-421.64363623007034, 165.10626055031105, 26.273909774221693),
                               (0.23512612511754014, -0.5319226526526961, 0.8134949273856228))]}
for _module, _hal in NUT_HAL.items():
    for master in (True, False):
        _pins = {"%s_kins.%s" % (_module, n): v for n, v in _hal.items()}
        nut = rotary_stock("X Y Z A B C", kins=_module, pins=_pins)
        tool_nut = kmotion_stock.ImageToolPart(ti, nut)
        # type 1, TCP: the position less the tool offset is the tip on the work; the Stock stands, the tool leans
        k = on_type(_pins, 1, master)
        _tcp = True
        for j, abc, tip_w, d_w in NUT_POSES[_module]:
            at = tuple(np.add(tip_w, tool50)) + abc
            nut.sync(standing(at, tool50, kins_type=k))
            _tcp = (_tcp and nut.stock_matrix() is None and np.allclose(drawn_axis(tool_nut, at, tool50, kins_type=k), d_w, atol=1e-12)
                    and np.array_equal(drawn_tip(tool_nut, at, tool50, kins_type=k), np.subtract(tip_w, (0.0, 0.0, 0.0)) * MM))
        # type 0, the identity: the position less the offset is the slides less the tool; the Stock turns with the table, and
        # its matrix takes the module's tip on the work to the drawn tool's tip, along the drawn tool's axis turned the same way
        k = on_type(_pins, 0, master)
        _off = _axis = _bare = 0.0
        for j, abc, tip_w, d_w in NUT_POSES[_module]:
            at = j + abc
            nut.sync(standing(at, tool50, kins_type=k))
            M = nut.stock_matrix()
            if M is None:
                _off = _axis = 1e9
                break
            tip = drawn_tip(tool_nut, at, tool50, kins_type=k)
            _off = max(_off, np.abs((M @ np.r_[np.multiply(tip_w, MM), 1.0])[:3] - tip).max() / MM)
            _axis = max(_axis, np.abs(M[:3, :3] @ np.asarray(d_w) - drawn_axis(tool_nut, at, tool50, kins_type=k)).max())
            _bare = max(_bare, np.abs((M @ np.r_[np.multiply(tip_w, MM), 1.0])[:3] - np.subtract(j, tool50) * MM).max() / MM)
        check(nut.source.kind == "module" and _tcp and _off < 1e-9 and _axis < 1e-12 and _bare > 1.0,
              "%s from its pins (%s): under TCP the Stock stands still, the drawn tool leans as the module's tool on the work and its "
              "tip is LinuxCNC's point; under the identity the Stock turns with the table and its matrix takes the module's tip to the "
              "drawn tip (within %.0e mm) and its direction to the drawn axis (%.0e); without the head's swing the tip would be %.0f mm off"
              % (_module, "LinuxCNC master's status" if master else "the type from HAL's kinstype.is-N", _off, _axis, _bare))

# A table under a head that tilts: LinuxCNC's maxkins (table C about the machine's Z axis, head B
# about Y, not conventional, through a pivot 150 above the gauge point), a tool 60 long.  The
# module's own inverse gives the joints X Y Z that put the tip on a point of the work at B and C;
# the Stock's matrix must take that point to where the tool's tip is drawn at those joints, which
# is LinuxCNC's point plus the tool's swing
BOTH = "ROTARY_TABLE = C\nROTARY_C = Z 0 0 0\nROTARY_HEAD = B\nROTARY_B = -Y 0 0 150"
BOTH_POSES = [((40.0, -25.0, 10.0), 30.0, 70.0, (-114.81150978662095, -46.13820841457806, 41.86533479473212)),
              ((-55.0, 35.0, -20.0), -45.0, 200.0, (188.2048131760015, -51.70034961041857, -21.507575950825014))]
both = rotary_stock("X Y Z B C", BOTH)
tool_both = kmotion_stock.ImageToolPart(ti, both)
_off = _bare = 0.0
for q, b, c, j in BOTH_POSES:
    at, tool60 = j + (0, b, c), (0, 0, 60)
    tip = drawn_tip(tool_both, at, tool60)
    both.sync(standing(at, tool60))
    on_machine = (both.stock_matrix() @ np.r_[np.multiply(q, MM), 1.0])[:3]
    _off = max(_off, np.abs(on_machine - tip).max() / MM)
    _bare = max(_bare, np.abs(on_machine - np.subtract(j, tool60) * MM).max() / MM)
check(_off < 1e-9, "a table under a tilting head (maxkins' C and B): the Stock's matrix takes the work point to the drawn tool's tip, the "
      "status's point plus the tool's swing, at the joints the module's inverse gives for it, within %.0e mm" % _off)
check(_bare > 1.0, "the comparison can fail: without the swing the tool's point is %.0f mm from it" % _bare)
check(trt_tip.stock_matrix() is None and five.stock_matrix() is None and head.stock_matrix() is None,
      "no matrix where the Stock stands still: X Y Z the tool tip, KMotionCNC's rule, a machine without a table")

# LinuxCNC's own scene: install() puts the Stock's parts into it.  On a machine with rotary axes
# the WORKPIECE outline is drawn through a part that turns it with the Stock, in the outline's
# place and under its gate; a machine without them keeps LinuxCNC's own
class PreviewWidget:
    """The preview widget as far as install() reads it (nobody redraws it)."""

    def __init__(self):
        self.scene = _scene.PreviewScene()


def installed(coordinates, keys=""):
    widget = PreviewWidget()
    before = list(widget.scene.parts)
    return widget.scene, before, kmotion_stock.install(widget, rotary_ini(coordinates, keys), td)


TABLE = "ROTARY_TABLE = A\nROTARY_A = X 0 12.7 0\nSTOCK_BOX = 0 0 0 101.6 50.8 25.4\nSTOCK_RESOLUTION = 1.27"
scene, before, bar = installed("X Y Z A", TABLE)
ours = (kmotion_stock.StockPart, kmotion_stock.DonePathPart)
order = [(p.part if isinstance(p, kmotion_stock.TurnedPart) else p, gate) for p, gate in scene.parts if not isinstance(p, ours)]
was = dict(before)
check(isinstance(scene.workpiece, kmotion_stock.TurnedPart) and isinstance(scene.workpiece.part, _scene.WorkpiecePart)
      and scene.workpiece is bar.outline and scene.workpiece.stock is bar
      and len(order) == len(before) and all(p is q or isinstance(p, kmotion_stock.ImageToolPart) for (p, _), (q, _) in zip(order, before))
      and dict(scene.parts)[scene.workpiece] is was[scene.workpiece.part],
      "installed on a machine with a rotary table: LinuxCNC's WORKPIECE outline is drawn through the part that turns it, in its place "
      "in the scene and under its own gate")
check(isinstance(bar.tool_part, kmotion_stock.ImageToolPart) and bar.tool_part.stock is bar and bar.tool_part in dict(scene.parts),
      "... and the tool part knows the Stock, whose model and live pose it draws from")
scene3, before3, mill = installed("X Y Z")
check(type(scene3.workpiece) is _scene.WorkpiecePart and scene3.workpiece in dict(scene3.parts) and not hasattr(mill, "outline"),
      "installed on a machine without rotary axes: the WORKPIECE outline stays LinuxCNC's own part")
old = PreviewWidget()
old.scene.remove(old.scene.workpiece)
del old.scene.workpiece
aged = kmotion_stock.install(old, rotary_ini("X Y Z A", TABLE), td)
check(aged.source.kind == "described" and not hasattr(aged, "outline") and len(old.scene.parts) == len(before) - 1 + 2,
      "a LinuxCNC whose scene has no WORKPIECE part: the Stock is installed all the same")

# The executed path (the red line of a run, drawn over the program's lines) is drawn only while the
# program's lines are (AXIS's View > Show program, gmoccapy's Paths toggle), and the GUI's clear-plot
# command hides what is drawn so far: gremlin's widget.clear_live_plotter (gmoccapy); in AXIS the
# broom and Ctrl-K call live_plotter.clear, which stock_rc.py hooks (AXIS's preview has no clear_live_plotter)
_gate = dict(scene.parts).get(getattr(bar, "done_path", None))
check(_gate is not None and _gate(types.SimpleNamespace(show_program=True)) and not _gate(types.SimpleNamespace(show_program=False)),
      "the executed path is drawn while the program's lines are shown, and hidden with them")


class LivePlotter:
    """AXIS's live_plotter as far as its broom reaches it: clear() empties the position logger."""

    def __init__(self):
        self.cleared = 0

    def clear(self):
        self.cleared += 1


class TkPreview:
    """AXIS's preview as far as a clear redraws it."""

    def __init__(self):
        self.redraws = 0

    def tkRedraw(self):
        self.redraws += 1


_lp, _tk = LivePlotter(), TkPreview()
bar._frontier, bar._clear_from = (5, 0.25), 0             # a run has come a quarter into segment 5
_lp.clear()
check(_lp.cleared == 1 and bar.executed_range() == (0, 5, 0.25),
      "the comparison can fail: AXIS's broom, not hooked, clears its live plot and leaves the executed path drawn")
_hooked = kmotion_stock.clear_executed_with(_lp, "clear", bar, _tk)
_lp.clear()
_first = (_lp.cleared, bar.executed_range(), _tk.redraws)
_lp.clear()                                             # nothing more to clear: AXIS's own clear, no redraw of ours
check(_hooked and _first == (2, (5, 5, 0.25), 1) and (_lp.cleared, _tk.redraws) == (3, 1)
      and kmotion_stock.clear_executed_with(_lp, "clear", bar, _tk) and _lp.cleared == 3,
      "AXIS's broom, hooked: it clears its live plot and hides the executed path drawn so far, redrawing once; hooked twice it "
      "still clears once")


class GremlinPreview:
    """gmoccapy's preview (gremlin) as far as its clear-plot button reaches it."""

    def __init__(self):
        self.cleared = self.draws = 0

    def clear_live_plotter(self):
        self.cleared += 1

    def queue_draw(self):
        self.draws += 1


_gm = GremlinPreview()
bar._frontier, bar._clear_from = (7, 0.5), 0
_hooked = kmotion_stock.clear_executed_with(_gm, "clear_live_plotter", bar, _gm)
_gm.clear_live_plotter()
check(_hooked and (_gm.cleared, _gm.draws, bar.executed_range()) == (1, 1, (7, 7, 0.5))
      and not kmotion_stock.clear_executed_with(types.SimpleNamespace(), "clear", bar, _tk),
      "gmoccapy's clear-plot button (gremlin's clear_live_plotter) the same; a GUI without the command is left alone")

# AXIS's first program.  linuxcnc-dev's AXIS opens the program of [DISPLAY] OPEN_FILE before it
# runs the user command file, so that program was read without its rotary positions; LinuxCNC
# master's opens it afterwards.  stock_rc.py has the first kind opened once more, the way AXIS
# opened it: AXIS's own open_file_guts(initialfile, False, False).  Stand-ins for AXIS's preview,
# status and open_file_guts; what must and what must not be opened again is read off the rule
import linuxcnc as _linuxcnc
FIRST = os.path.join(td, "first.ngc")


class Record:
    """A preview's record as far as the rule reads it: three vertices, with or without their axis positions."""
    is_empty, axis_letters = False, "XYZA"

    def __init__(self, axes):
        self.axis_positions = np.zeros((3, 4 if axes else 0), dtype=np.float32)

    def __len__(self):
        return 3


def axis_preview(axes=False, ended=True, loaded=True):
    """AXIS's preview: with the program it opened by itself (its record with or without axis
    positions; its parse come to its end, which gives it extents, or not), or with none yet."""
    canon = types.SimpleNamespace(program_geometry=Record(axes), min_extents=[0.0, 0.0, 0.0] if ended else [9e99] * 3,
                                  max_extents=[1.0, 1.0, 1.0] if ended else [-9e99] * 3)
    return types.SimpleNamespace(canon=canon if loaded else None)


class AxisStat:
    """AXIS's status: idle with its first program open, unless said."""

    def __init__(self, **more):
        self.task_mode, self.interp_state, self.queue, self.paused, self.file, self.polls = _linuxcnc.MODE_MANUAL, _linuxcnc.INTERP_IDLE, 0, False, FIRST, 0
        self.__dict__.update(more)

    def poll(self):
        self.polls += 1


def first_again(preview, coordinates="X Y Z A", **status):
    """What axis_stock.first_program_again does, called twice: (opened at the first call, at the second, what was opened)."""
    part, opened = rotary_stock(coordinates), []
    args = (preview, AxisStat(**status), part, lambda *a: opened.append(a), FIRST)
    return axis_stock.first_program_again(*args), axis_stock.first_program_again(*args), opened


check(first_again(axis_preview()) == (True, False, [(FIRST, False, False)]),
      "AXIS's first program, read without its rotary positions on a machine with a rotary letter: opened again the way AXIS opened "
      "it (not filtered, not added to the recent files), once")
_left = {"the preview has no program yet (LinuxCNC master's AXIS)": first_again(axis_preview(loaded=False)),
         "its record has the rotary positions": first_again(axis_preview(axes=True)),
         "the machine has no rotary letter": first_again(axis_preview(), "X Y Z"),
         "AXIS's parse stopped at an error (no extents)": first_again(axis_preview(ended=False)),
         "the interpreter is not idle": first_again(axis_preview(), interp_state=_linuxcnc.INTERP_READING),
         "moves are queued": first_again(axis_preview(), queue=3),
         "a program is paused": first_again(axis_preview(), paused=True),
         "the status has another file (a filter's)": first_again(axis_preview(), file=os.path.join(td, "filtered-first.ngc"))}
check(all(got == (False, False, []) for got in _left.values()),
      "... and not opened again where %s%s" % ("; ".join(_left), "".join(": %s %r" % (n, g) for n, g in _left.items() if g != (False, False, []))))
# stock_rc.py itself, run as AXIS runs it (its names: o, s, c, inifile, notifications, open_file_guts, initialfile)
_opened, _said = [], []
_axis = PreviewWidget()
_axis.canon = axis_preview().canon
_names = dict(rcfile=os.path.join(HERE, "stock_rc.py"), o=_axis, s=AxisStat(), c=Command(), inifile=rotary_ini("X Y Z A"),
              notifications=types.SimpleNamespace(add=lambda kind, text: _said.append(text)), initialfile=FIRST,
              open_file_guts=lambda *a: _opened.append(a), live_plotter=LivePlotter())
exec(compile(open(_names["rcfile"], "rb").read(), _names["rcfile"], "exec"), _names)
_bare = dict(_names, o=PreviewWidget(), s=AxisStat())
_bare["o"].canon = axis_preview().canon
del _bare["open_file_guts"], _bare["_part"]
exec(compile(open(_names["rcfile"], "rb").read(), _names["rcfile"], "exec"), _bare)
check(isinstance(_names.get("_part"), kmotion_stock.StockPart) and _opened == [(FIRST, False, False)] and not _said
      and isinstance(_bare.get("_part"), kmotion_stock.StockPart) and len(_opened) == 1,
      "stock_rc.py run as AXIS runs it, the first program read without its rotary positions: the Stock is installed and the program "
      "opened again through AXIS's open_file_guts; where AXIS has no such function nothing is opened, and the Stock is installed")
_rcpart = _names["_part"]
_rcpart._frontier, _rcpart._clear_from = (4, 0.0), 0
_names["live_plotter"].clear()
check(getattr(_names["live_plotter"].clear, "kmotion_clears_executed", False) and _names["live_plotter"].cleared == 1
      and _rcpart.executed_range()[0] == 4,
      "stock_rc.py hooks AXIS's live_plotter.clear (the broom, Ctrl-K): it clears the live plot and the executed path")


# the outline's part hands LinuxCNC's part the Stock's matrix.  By hand: this table turns about
# the line Y 0.5 inch, Z 0 along X, the conventional way (its +Y edge goes down for A+): at A 90
# a point x y z of the work stands at x, 0.5 + z, 0.5 - y, so the block's corner 4 2 1 at 4 1.5 -1.5
class Drawn:
    """In place of LinuxCNC's outline: keeps the matrix it is drawn under."""
    under = None

    def draw(self, ctx):
        self.under = np.array(ctx.mv.top())


def outline_at(stock, a, **more):
    drawn = Drawn()
    kmotion_stock.TurnedPart(drawn, stock).draw(standing((0, 0, 0, a), **more))
    return drawn.under


check(np.allclose(outline_at(bar, 90.0) @ (4.0, 2.0, 1.0, 1.0), (4.0, 1.5, -1.5, 1.0), atol=1e-12)
      and np.allclose(outline_at(bar, 90.0, logger=False) @ (0.0, 0.0, 0.0, 1.0), (0.0, 0.5, 0.5, 1.0), atol=1e-12)
      and np.array_equal(outline_at(bar, 0.0), np.identity(4)),
      "the outline is drawn under the Stock's matrix: at A 90 the block's corner X4 Y2 Z1 (inches) stands at X4 Y1.5 Z-1.5, at A 0 "
      "nothing is turned")
check(not np.allclose(outline_at(bar, -90.0) @ (4.0, 2.0, 1.0, 1.0), (4.0, 1.5, -1.5, 1.0), atol=0.1)
      and np.array_equal(outline_at(mill, 90.0), np.identity(4)) and np.array_equal(outline_at(trt_tip, 90.0), np.identity(4)),
      "the comparison can fail: A -90 puts the corner elsewhere; and where the Stock stands still (no rotary axis; X Y Z the tool "
      "tip) the outline is LinuxCNC's own picture")
_stale = outline_at(bar, 90.0, lp=DrawnLogger(MachineStat((0, 0, 0, 90.0))))
check(not np.allclose(_stale @ (4.0, 2.0, 1.0, 1.0), (4.0, 1.5, -1.5, 1.0), atol=0.1),
      "the comparison can fail: a frame sampled at the last point the backplot drew, the redraw before, has the table 12 degrees back "
      "and the corner at %s" % np.round((_stale @ (4.0, 2.0, 1.0, 1.0))[:3], 2))
flat = Drawn()
kmotion_stock.TurnedPart(flat, bar).draw(standing((0, 0, 0, 90.0), mv=types.SimpleNamespace(top=lambda: np.identity(4))))
check(np.array_equal(flat.under, np.identity(4)),
      "a LinuxCNC whose matrix stack cannot be pushed: the outline is drawn as LinuxCNC draws it, and nothing is raised")

# the executed path, drawn: a GL 3.3 core context offscreen, LinuxCNC's renderer and a stand-in frame; a
# path of ten unit segments along X with a rapid among them, the frontier half way along the fifth;
# the pixels say what was drawn
import rs274.glcanon
from rs274 import glcanon_gl, glcanon_scene
from OpenGL.GL import glViewport, glClearColor, glClear, glReadPixels, GL_COLOR_BUFFER_BIT, GL_DEPTH_BUFFER_BIT, GL_RGBA, GL_UNSIGNED_BYTE


def egl_context(width, height):
    """A GL 3.3 core context on a pbuffer of width x height, through EGL's surfaceless platform."""
    os.environ.setdefault("EGL_PLATFORM", "surfaceless")
    os.environ.setdefault("LIBGL_ALWAYS_SOFTWARE", "1")
    from OpenGL import EGL, arrays
    dpy = EGL.eglGetDisplay(EGL.EGL_DEFAULT_DISPLAY)
    major, minor = EGL.EGLint(), EGL.EGLint()
    if not EGL.eglInitialize(dpy, major, minor):
        raise RuntimeError("eglInitialize failed")
    attribs = arrays.GLintArray.asArray([EGL.EGL_SURFACE_TYPE, EGL.EGL_PBUFFER_BIT, EGL.EGL_RENDERABLE_TYPE, EGL.EGL_OPENGL_BIT,
                                         EGL.EGL_RED_SIZE, 8, EGL.EGL_GREEN_SIZE, 8, EGL.EGL_BLUE_SIZE, 8, EGL.EGL_ALPHA_SIZE, 8,
                                         EGL.EGL_DEPTH_SIZE, 24, EGL.EGL_NONE])
    configs = (EGL.EGLConfig * 1)()
    count = EGL.EGLint()
    if not EGL.eglChooseConfig(dpy, attribs, configs, 1, count) or count.value < 1:
        raise RuntimeError("no EGL config with a depth buffer")
    EGL.eglBindAPI(EGL.EGL_OPENGL_API)
    context = EGL.eglCreateContext(dpy, configs[0], EGL.EGL_NO_CONTEXT, arrays.GLintArray.asArray(
        [EGL.EGL_CONTEXT_MAJOR_VERSION, 3, EGL.EGL_CONTEXT_MINOR_VERSION, 3,
         EGL.EGL_CONTEXT_OPENGL_PROFILE_MASK, EGL.EGL_CONTEXT_OPENGL_CORE_PROFILE_BIT, EGL.EGL_NONE]))
    surface = EGL.eglCreatePbufferSurface(dpy, configs[0], arrays.GLintArray.asArray([EGL.EGL_WIDTH, width, EGL.EGL_HEIGHT, height, EGL.EGL_NONE]))
    if not context or not surface or not EGL.eglMakeCurrent(dpy, surface, surface, context):
        raise RuntimeError("no GL 3.3 core context")


W, H = 120, 24
try:
    egl_context(W, 80)                                        # 80 rows: the Stock's frames further down
except Exception as e:
    print("  skip  the executed path and the turned Stock drawn: no offscreen GL context here (%s)" % e)
else:
    glViewport(0, 0, W, H)
    renderer = glcanon_gl.GlCanonRenderer()
    renderer.set_viewport(W, H)
    # X -1..11 across the pixels (a unit is 10 columns, X 0 at column 10), Y -1..1 down them: the path lies at Y 0
    proj = np.array([[2 / 12, 0, 0, -10 / 12], [0, 1, 0, 0], [0, 0, -1, 0], [0, 0, 0, 1]], dtype=np.float64)

    class Ini:
        def find(self, section, key): return None
    class Stat:
        task_mode, interp_state, motion_line = 1, 1, 0
    class Canon: pass
    stock = kmotion_stock.StockPart(kmotion_stock.Settings(Ini(), td))
    tips = np.array([[x, 0.0, 0.0] for x in range(11)], np.float32)          # ten unit segments along X
    flags = np.full(11, sim.SIMPOSE_MOVE, np.int32); flags[0] = 0; flags[3] |= sim.SIMPOSE_RAPID   # X 2..3 a rapid
    stock._tips, stock._flags, stock._lines = tips, flags, np.arange(11)
    stock._canon, stock._path_version, stock._frontier = Canon(), 1, (4, 0.5)   # X 0..4 whole, then half of X 4..5
    fields = {name: None for name in glcanon_scene.FrameContext.__slots__}
    fields.update(mv=glcanon_scene.MatrixStack(projection=proj), prim=glcanon_scene.Primitives(), renderer=renderer, caps=renderer.caps,
                  colors=rs274.glcanon.GlCanonDraw.colors, stat=Stat(), canon=stock._canon, width=W, height=H)
    ctx = glcanon_scene.FrameContext(**fields)
    part = kmotion_stock.DonePathPart(stock)

    def frame():
        """One frame of the part alone: the brightest colour in each column, and how many rows are lit in it."""
        glcanon_scene.Scene().apply_baseline()
        glClearColor(0, 0, 0, 1); glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT)
        with part.scope(ctx):
            part.draw(ctx)
        px = np.frombuffer(glReadPixels(0, 0, W, H, GL_RGBA, GL_UNSIGNED_BYTE, outputType=bytes), np.uint8).reshape(H, W, 4)[:, :, :3]
        return px.max(axis=0).astype(int), (px.max(axis=2) > 0).sum(axis=0)
    feed = lambda col, x: col[int(10 * (x + 1))][0] > 150 and col[int(10 * (x + 1))][1] < 100     # backplotfeed 0.75 0.25 0.25
    rapid = lambda col, x: col[int(10 * (x + 1))][1] > 100 and col[int(10 * (x + 1))][0] < 100    # backplottraverse 0.30 0.50 0.50
    dark = lambda col, x: col[int(10 * (x + 1))].max() == 0

    def looks_right(col, rows, how):
        check(feed(col, 0.5) and feed(col, 1.5) and rapid(col, 2.5) and feed(col, 3.5),
              "%s: the whole segments in the feed colour, the rapid among them in the traverse colour" % how)
        check(feed(col, 4.2) and dark(col, 4.8) and dark(col, 7) and dark(col, 9.5), "%s: the piece the tool is on as far as the tool (X 4.5), nothing beyond" % how)
        check(dark(col, -0.5) and rows[15] >= 2 and rows[52] >= 2, "%s: nothing before the first move; two pixels wide (%d rows lit at X 0.5)" % (how, rows[15]))
    col, rows = frame()
    looks_right(col, rows, "drawn with GL's line width")
    check(part._segments == 10 and part._vao is not None and part._wide_vao is None, "the path sits in one buffer of %d segments" % part._segments)
    granted = glcanon_gl._MAX_LINE_WIDTH
    glcanon_gl._MAX_LINE_WIDTH = 1.0                                        # a driver that refuses wide lines
    col, rows = frame()
    looks_right(col, rows, "drawn as quads where the driver refuses the width")
    check(part._wide_vao is not None, "... through the buffer bound as endpoint pairs")
    glcanon_gl._MAX_LINE_WIDTH = granted
    stock._frontier = (0, 0.0)
    col, rows = frame()
    check(col.max() == 0, "nothing executed: nothing drawn")
    stock._frontier = (10, 0.0)
    col, rows = frame()
    check(feed(col, 0.5) and rapid(col, 2.5) and feed(col, 9.5) and dark(col, 10.5), "the whole path executed: all of it drawn, to X 10")
    stock._path_version = 2
    stock._tips, stock._flags, stock._lines = tips[:6], flags[:6], np.arange(6)   # another program, half as long
    stock._frontier = (5, 0.0)
    col, rows = frame()
    check(part._segments == 5 and feed(col, 4.5) and dark(col, 5.5), "a new program: the buffer is made again (%d segments)" % part._segments)
    # a pose the tool only appears at - the one a change of the kinematics type adds, a jump record: X 0..3, then the
    # tool at X 7, then on to X 9.  While the machine stands at the change the frontier is the whole of the "segment"
    # up to that pose, and nothing is drawn along the jump
    stock._path_version = 3
    stock._tips = np.array([[x, 0.0, 0.0] for x in (0, 1, 2, 3, 7, 8, 9)], np.float32)
    stock._flags = np.array([0, 1, 1, 1, 0, 1, 1], np.int32) * sim.SIMPOSE_MOVE
    stock._lines = np.arange(7)
    stock._frontier = (3, 1.0)
    col, rows = frame()
    check(feed(col, 0.5) and feed(col, 2.5) and dark(col, 3.5) and dark(col, 5) and dark(col, 6.5) and dark(col, 7.5),
          "the machine at a pose the tool only appears at (X 7, behind moves to X 3): the path is drawn to X 3 and nothing along the jump")
    stock._frontier = (4, 0.5)
    col, rows = frame()
    check(feed(col, 2.5) and dark(col, 5) and feed(col, 7.2) and dark(col, 7.8),
          "... and half way along the move behind it: drawn from X 7 to X 7.5, still nothing along the jump (the piece up to the "
          "tool is drawn where the next pose is a move, and only there)")

    # The Stock on a table that turns, drawn.  The machine installed above: a table A along X
    # through Y 12.7 Z 0 mm (half an inch) and a block of 4 x 2 x 1 inch from the machine's origin
    # (STOCK_BOX), seen from above at 20 pixels an inch: X -1..5 across the 120 columns, Y -1..3 up
    # the 80 rows.  By hand: at A 0 the block covers columns 20..100 and rows 20..60; at A 90 its
    # point x y z stands at x, 0.5 + z, 0.5 - y, so it covers the strip Y 0.5..1.5, rows 30..50, and
    # its corner X4 Y2 Z1 is the strip's corner at column 100, row 50; at A -90 the strip is
    # Y -0.5..0.5, rows 10..30
    W2, H2 = 120, 80
    glViewport(0, 0, W2, H2)
    renderer.set_viewport(W2, H2)
    above = np.array([[2 / 6, 0, 0, -4 / 6], [0, 2 / 4, 0, -2 / 4], [0, 0, -0.1, 0], [0, 0, 0, 1]], dtype=np.float64)
    corners = np.array([[x, y, z] for x in (0.0, 4.0) for y in (0.0, 2.0) for z in (0.0, 1.0)])
    edges = np.array([[p, q] for i, p in enumerate(corners) for q in corners[i + 1:] if (p != q).sum() == 1]).reshape(-1, 3)

    class Block:
        """The canon of a program that only declares its block: LinuxCNC's outline of it, the twelve edges."""
        workpieces = [types.SimpleNamespace(machine_points=edges, points=edges, mesh=np.zeros((0, 6), np.float32))]
    block = Block()

    def frame_at(position, logger=True, **more):
        """A new frame's context (LinuxCNC makes one for every redraw) with the machine at position."""
        stat = MachineStat(position)
        f = dict(fields)
        f.update(mv=glcanon_scene.MatrixStack(projection=above), stat=stat, canon=block, lp=Logger(stat) if logger else None,
                 show_live_plot=True, width=W2, height=H2, geometry="XYZ", is_lathe=False, is_foam=False,
                 to_internal_units=lambda pos: [v * MM for v in pos], current_tool=lambda: None, view_tool_min_dia=1.0,
                 cone_basesize=4.0, disable_cone_scaling=True)             # LinuxCNC's cone marker 0.8 inch across, 1 inch tall
        if "workpiece_opacity" in f:
            f["workpiece_opacity"] = 0.0
        f.update(more)
        return glcanon_scene.FrameContext(**f)

    def lit(ctx, *parts):
        """The pixels the parts light in the frame, rows from Y -1 up."""
        glcanon_scene.Scene().apply_baseline()
        glClearColor(0, 0, 0, 1); glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT)
        for p in parts:
            with p.scope(ctx):
                p.draw(ctx)
        px = np.frombuffer(glReadPixels(0, 0, W2, H2, GL_RGBA, GL_UNSIGNED_BYTE, outputType=bytes), np.uint8).reshape(H2, W2, 4)[:, :, :3]
        return px.max(axis=2) > 0

    def bounds(shown):
        """(first column, behind the last, first row, behind the last) of the lit pixels, or None."""
        cols, rows = np.nonzero(shown.any(axis=0))[0], np.nonzero(shown.any(axis=1))[0]
        return (int(cols[0]), int(cols[-1]) + 1, int(rows[0]), int(rows[-1]) + 1) if len(cols) else None

    def covers(shown, c0, c1, r0, r1, filled=True):
        """The lit pixels are the rectangle of columns c0..c1 and rows r0..r1 to a pixel: all of it (filled) or its border alone."""
        b = bounds(shown)
        if b is None or max(abs(got - want) for got, want in zip(b, (c0, c1, r0, r1))) > 1:
            return False
        inside = shown[r0 + 2:r1 - 2, c0 + 2:c1 - 2]
        return bool(inside.all()) if filled else not inside.any()
    where = lambda shown: "columns %d..%d, rows %d..%d" % bounds(shown) if bounds(shown) else "nothing"

    bar.sync(frame_at((0, 0, 0, 0)))                          # no program: the block of STOCK_BOX, and the engine makes its surface
    for _ in range(200):
        if bar.stock.pending() and not bar.stock.busy():
            break
        bar.stock.wait_idle(50)
    flat = lit(frame_at((0, 0, 0, 0)), bar)
    uploaded = dict(bar._slots)
    up, down = lit(frame_at((0, 0, 0, 90)), bar), lit(frame_at((0, 0, 0, -90)), bar)
    check(covers(flat, 20, 100, 20, 60), "the Stock drawn with the table at A 0: the block as it lies, %s" % where(flat))
    check(covers(up, 20, 100, 30, 50), "at A 90 it is drawn turned with the table: %s, the block's corner X4 Y2 Z1 at column 100, row 50" % where(up))
    check(covers(down, 20, 100, 10, 30) and not covers(down, 20, 100, 30, 50), "at A -90 turned the other way: %s" % where(down))
    check(np.array_equal(lit(frame_at((0, 0, 0, 90), logger=False), bar), up) and uploaded and bar._slots == uploaded,
          "the same picture from the status's own position, in a frame without a position logger; nothing was uploaded again for a turn "
          "(the meshes stay in the frame of the work)")
    own = glcanon_scene.WorkpiecePart()
    turned = kmotion_stock.TurnedPart(own, bar)
    line, stays = lit(frame_at((0, 0, 0, 90)), turned), lit(frame_at((0, 0, 0, 90)), own)
    check(covers(line, 20, 100, 30, 50, filled=False),
          "LinuxCNC's WORKPIECE outline through the outline's part at A 90: on the turned Stock's edges, %s" % where(line))
    check(covers(stays, 20, 100, 20, 60, filled=False) and not covers(stays, 20, 100, 30, 50, filled=False),
          "the comparison can fail: LinuxCNC's own part draws it where the block lay at A 0, %s" % where(stays))
    # one frame, three parts: the Stock, the outline and the tool, from one reading of the position
    # logger.  The marker is LinuxCNC's cone (no tool image): upright it is a disc seen from above,
    # 16 pixels across, about its tip at X 76.2 Y 50.8 mm (column 80, row 60); the table at A 90
    # does not lean it.  LinuxCNC's own tool part with A in GEOMETRY lays it on its side
    marker = kmotion_stock.ImageToolPart(ti, bar)
    ctx = frame_at((76.2, 50.8, 25.4, 90))
    lit(ctx, bar, turned, marker)
    disc = bounds(lit(frame_at((76.2, 50.8, 25.4, 90)), marker))
    lying = bounds(lit(frame_at((76.2, 50.8, 25.4, 90), geometry="XYZA"), glcanon_scene.ToolPart()))
    round_ = lambda b: b is not None and max(abs(got - want) for got, want in zip(b, (72, 88, 52, 68))) <= 1
    check(ctx.lp.asked == 1 and round_(disc),
          "the Stock, the outline and the tool of one frame read the position logger once; the tool's marker stands upright over its "
          "place, columns %d..%d, rows %d..%d" % (disc or (0, 0, 0, 0)))
    check(not round_(lying), "the comparison can fail: LinuxCNC's own marker, turned by GEOMETRY XYZA, lies over at A 90 (rows %d..%d)" % (lying or (0,) * 4)[2:])
print("ui test", "passed" if not fails else "FAILED (%d)" % fails)
sys.exit(1 if fails else 0)
