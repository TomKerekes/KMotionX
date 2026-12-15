# stock_gladevcp.py : the Stock in a gladevcp panel's preview (a tab of Touchy, AXIS or gmoccapy)
# Copyright (c) 2026 DynoMotion Incorporated.  SPDX-License-Identifier: MIT
#
# A GUI without a preview of its own (Touchy) shows one in a tab: a gladevcp panel that holds a
# HAL_Gremlin, named in the ini file.  gladevcp runs this file with -u, and it puts kmotion_stock's
# StockPart into that gremlin:
#
#     [DISPLAY]
#     EMBED_TAB_NAME = Stock
#     EMBED_TAB_COMMAND = gladevcp -x {XID} -u <this folder>/stock_gladevcp.py <this folder>/stock_tab.ui
#
# stock_tab.ui is a panel made for it (one preview, buttons a finger can hit, a line for what the
# Stock has to say).  A panel of your own works the same: any .ui with a HAL_Gremlin.  The first
# HAL_Gremlin of the panel gets the Stock, or the one named with  -U gremlin=<its id> .  Put the
# Stock into ONE preview only: each has an engine of its own, and four previews cut four times.
#
# The panel's buttons name these handlers in their signals (all optional):
#     on_stock_show_toggled       a toggle button: the Stock shown or hidden
#     on_stock_paths_toggled      a toggle button: the program's path lines shown or hidden
#     on_stock_zoom_in_clicked    on_stock_zoom_out_clicked
#     on_stock_view_clicked       the next view: perspective, top (Z), front (Y), side (X)
#     on_stock_clear_clicked      clears the live plot and the executed path
# A GtkLabel with the id stock_message shows what the Stock has to say about a program.
#
# Two things LinuxCNC's gremlin does in such a tab are put right here: every preview of the panel is
# painted when its tab comes into view (redraw_when_shown), and the Stock's preview keeps the part's
# size when a finger turns a flat view (keep_size_when_turned).
import logging
import math
import os
import sys

# kmotion_stock is beside this file (the package, the source folder), or this file was copied to a
# configuration folder and the package has it
_here = os.path.dirname(os.path.abspath(__file__))
for _dir in (_here, "/usr/lib/dynomotion-cut-simulator"):
    if os.path.exists(os.path.join(_dir, "kmotion_stock.py")):
        if _dir not in sys.path:
            sys.path.insert(0, _dir)
        _here = _dir
        break

log = logging.getLogger("kmotion_stock")
VIEWS = ("p", "z", "y", "x")
VIEW_NAMES = {"p": "3D", "z": "Top", "y": "Front", "x": "Side", "y2": "Back", "z2": "Top 2"}
ZOOM_STEPS = 3                 # gremlin zooms by a tenth a step (a mouse wheel click): three for a press of a finger


def find_gremlin(builder, useropts=()):
    """The panel's preview: the object named by a gremlin=<id> user option, or the first object
    that is a gremlin (it has the scene the Stock is put into)."""
    for opt in useropts or ():
        if str(opt).startswith("gremlin="):
            return builder.get_object(str(opt).split("=", 1)[1])
    found = [o for o in builder.get_objects() if type(o).__name__ == "HAL_Gremlin"]
    if not found:
        found = [o for o in builder.get_objects() if hasattr(o, "scene") and hasattr(o, "inifile")]
    return found[0] if found else None


def redraw_when_shown(gremlin):
    """The preview painted again when its tab comes into view.  A gremlin in an embedded tab is
    not: the page stays as the page before left it until the preview next redraws for a reason of
    its own (the machine moves, a finger turns the view).  Seen with Touchy's tabs and LinuxCNC's
    own touchy-gremlin.ui, without the Stock."""
    from gi.repository import Gdk, GLib

    def paint():
        try:
            if getattr(gremlin, "initialised", False):
                gremlin.expose()
        except Exception:
            log.exception("the preview's redraw as its tab is shown")
        return False

    def shown(widget, event):
        GLib.timeout_add(150, paint)
        return False
    gremlin.add_events(Gdk.EventMask.VISIBILITY_NOTIFY_MASK)
    gremlin.connect("visibility-notify-event", shown)


def view_depth(gremlin):
    """How deep the program's extents are along the line of sight (machine units; 0 when unknown)."""
    try:
        size = [abs(float(s)) for s in gremlin.extents_info()[1][:3]]
        if max(size) > 1e9:                                 # no moves in the preview
            return 0.0
        modelview = getattr(gremlin, "modelview", None)     # its third row is the line of sight
        if modelview is not None:
            return sum(abs(float(modelview[2][i])) * size[i] for i in range(3))
        axis = {"x": 0, "y": 1, "y2": 1, "z": 2, "z2": 2}.get(getattr(gremlin, "current_view", ""))
        return size[axis] if axis is not None else 0.0
    except Exception:
        return 0.0


def keep_size_when_turned(gremlin):
    """The part keeps its size on the screen when a finger turns a flat view (top, front, side).
    LinuxCNC's rotate() switches such a view to perspective and keeps the eye's distance, which the
    two read differently (a flat view is distance ** .55555 wide to each side, a perspective view
    distance * tan(fovy / 2) high): the part jumps far away, small in the box of the machine's
    limits.  At that switch the distance is set to the one that shows the nearest face of the
    program's extents at the size the flat view had it.  What lies behind it looks smaller, as
    perspective has it: nothing grows and nothing leaves the view, however deep the part is."""
    rotate = gremlin.rotate

    def rotate_at_the_same_size(x, y):
        try:
            if not gremlin.perspective:
                width, height = max(1, gremlin.winfo_width()), max(1, gremlin.winfo_height())
                half_height = abs(gremlin.distance or 1.0) ** .55555 * height / width
                gremlin.distance = half_height / math.tan(math.radians(gremlin.fovy) / 2.0) + view_depth(gremlin) / 2.0
        except Exception:
            log.exception("the eye's distance as a flat view is turned")
        return rotate(x, y)
    gremlin.rotate = rotate_at_the_same_size                # glnav's rotateOrTranslate / translateOrRotate call self.rotate


class StockTab:
    """The panel's handlers (gladevcp connects the .ui's signals to these by name)."""

    def __init__(self, builder, gremlin, part):
        self.builder, self.gremlin, self.part = builder, gremlin, part
        self.label = builder.get_object("stock_message")
        self.view_button = builder.get_object("stock_view")
        self._name_view()

    def say(self, message):
        """A line for the user: into the panel's stock_message label, and to stderr."""
        sys.stderr.write("stock_gladevcp.py: %s\n" % message)
        if self.label is not None:
            try:
                from gi.repository import GLib
                GLib.idle_add(self._set_label, "Cut Simulator: " + message)
            except Exception:
                pass

    def _set_label(self, text):
        self.label.set_text(text)
        return False

    def _redraw(self):
        if self.gremlin is not None:
            self.gremlin.queue_draw()

    def _name_view(self):
        """The view button says which view the next press gives."""
        if self.view_button is None or self.gremlin is None:
            return
        now = getattr(self.gremlin, "current_view", "p")
        nxt = VIEWS[(VIEWS.index(now) + 1) % len(VIEWS)] if now in VIEWS else VIEWS[0]
        self.view_button.set_label("View\n%s" % VIEW_NAMES.get(nxt, nxt))

    def on_stock_show_toggled(self, button, *args):
        if self.part is not None:
            self.part.set_visible(bool(button.get_active()))
        self._redraw()

    def on_stock_paths_toggled(self, button, *args):
        if self.gremlin is None:
            return
        on = bool(button.get_active())
        try:
            self.gremlin.set_property("show_program", on)
        except TypeError:                                  # not a property of this widget: the attribute then
            self.gremlin.show_program = on
        self._redraw()

    def on_stock_zoom_in_clicked(self, *args):
        if self.gremlin is not None:
            for i in range(ZOOM_STEPS):
                self.gremlin.zoomin()

    def on_stock_zoom_out_clicked(self, *args):
        if self.gremlin is not None:
            for i in range(ZOOM_STEPS):
                self.gremlin.zoomout()

    def on_stock_view_clicked(self, *args):
        g = self.gremlin
        if g is None:
            return
        now = getattr(g, "current_view", "p")
        nxt = VIEWS[(VIEWS.index(now) + 1) % len(VIEWS)] if now in VIEWS else VIEWS[0]
        try:
            g.set_property("view", nxt)                    # HAL_Gremlin: sets the view and redraws
        except TypeError:
            g.current_view = nxt
            g.set_current_view()
        self._name_view()
        self._redraw()

    def on_stock_clear_clicked(self, *args):
        if self.gremlin is not None:
            self.gremlin.clear_live_plotter()              # the Stock's executed path goes with it (kmotion_stock.install)
        self._redraw()


def get_handlers(halcomp, builder, useropts):
    """gladevcp's entry: the Stock into the panel's gremlin, and the handlers for its buttons."""
    gremlin = find_gremlin(builder, useropts)
    tab = StockTab(builder, gremlin, None)
    show = builder.get_object("stock_show")
    if gremlin is None:
        tab.say("not shown: this panel has no HAL_Gremlin preview to put it in")
        return [tab]
    try:
        import rs274.glcanon_scene                         # noqa: F401 - LinuxCNC 2.10's preview: the Stock is a part of its scene
    except ImportError:
        try:
            import linuxcnc
            version = "LinuxCNC %s" % linuxcnc.version
        except Exception:
            version = "this LinuxCNC"
        tab.say("not shown: it draws in the preview that LinuxCNC 2.10 got in August 2026, and %s has the earlier one" % version)
        if show is not None:
            show.set_sensitive(False)
        return [tab]
    for g in builder.get_objects():                        # every preview of the panel, with the Stock or without
        if g is gremlin or type(g).__name__ == "HAL_Gremlin":
            try:
                redraw_when_shown(g)
            except Exception:
                log.exception("redraw_when_shown")
    try:                                                   # the Stock's preview: no jump as a flat view is turned
        keep_size_when_turned(gremlin)
    except Exception:
        log.exception("keep_size_when_turned")
    if builder.get_object("stock_panel") is not None:      # stock_tab.ui: the dimensions in the machine's units
        try:                                               # (a panel of your own sets metric_units itself)
            units = (gremlin.inifile.find("TRAJ", "LINEAR_UNITS") or "mm").strip().lower()
            gremlin.set_property("metric_units", units not in ("inch", "in", "imperial"))
        except Exception:
            log.exception("metric_units")
    try:
        import kmotion_stock
        ini_file = os.environ.get("INI_FILE_NAME", "")
        ini_dir = os.path.dirname(os.path.abspath(ini_file)) if ini_file else os.getcwd()
        part = kmotion_stock.install(gremlin, gremlin.inifile, ini_dir)
        part.notify = tab.say
        tab.part = part
        if show is not None:                               # the toggle as the ini file's settings have the Stock
            show.set_active(bool(part.visible))
    except ImportError as error:
        log.exception("the Stock could not be installed")
        if getattr(error, "name", None) == "kmotion_simcut":
            tab.say("not shown: its engine in %s is not built for Python %d.%d (the package of this Debian release has it, "
                    "or `make` in the source folder builds it)" % ((_here,) + tuple(sys.version_info[:2])))
        else:
            tab.say("not shown: %s" % error)
        if show is not None:
            show.set_sensitive(False)
    except Exception as error:
        log.exception("the Stock could not be installed")
        tab.say("not shown: %s (more in /tmp/kmotion-stock.log)" % error)
        if show is not None:
            show.set_sensitive(False)
    return [tab]
