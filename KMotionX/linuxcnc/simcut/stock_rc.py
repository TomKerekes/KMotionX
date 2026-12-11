# stock_rc.py : the Stock in a LinuxCNC GUI, from the ini file's [DISPLAY] USER_COMMAND_FILE
# Copyright (c) 2026 DynoMotion Incorporated.  SPDX-License-Identifier: MIT
#
# gmoccapy and AXIS run the file named by [DISPLAY] USER_COMMAND_FILE when they start (gmoccapy
# with its own object as `self`, AXIS with its canvas as `o`; both with the file's path as
# `rcfile`).  This one puts kmotion_stock's StockPart into the preview.  A GUI that has a user
# command file of its own does the same with these two lines:
#
#     import sys; sys.path.insert(0, "<this file's folder>"); import kmotion_stock
#     kmotion_stock.install(<the gremlin widget or AXIS's o>, <the linuxcnc.ini object>)
#
# What keeps the Stock out (a LinuxCNC before 2.10, which has the older preview; an engine built
# for another Python) is said once in the GUI's own messages, and LinuxCNC runs on without it.
# No function is defined here: the file runs inside the GUI's own code (in gmoccapy inside a
# method, where a function defined here would not see this file's other names).  The two lambdas
# hold what they need as default arguments.
import logging
import os
import sys

_here = os.path.dirname(os.path.abspath(rcfile))                 # noqa: F821 - set by the GUI
if _here not in sys.path:
    sys.path.insert(0, _here)
_stock_message = None
try:
    import rs274.glcanon_scene                                   # noqa: F401 - LinuxCNC 2.10's preview: the Stock is a part of its scene
except ImportError:
    try:
        import linuxcnc as _stock_linuxcnc
        _stock_version = "LinuxCNC %s" % _stock_linuxcnc.version
    except Exception:
        _stock_version = "this LinuxCNC"
    _stock_message = ("not shown: it draws in the preview that LinuxCNC 2.10 got in August 2026, and %s has the earlier one"
                      % _stock_version)
if _stock_message is None:
    try:
        import kmotion_stock
        if "self" in dir() and hasattr(self, "widgets") and hasattr(self.widgets, "gremlin"):   # noqa: F821 - gmoccapy
            _widget = self.widgets.gremlin                                                        # noqa: F821
            _ini = getattr(_widget, "inifile", None) or self.get_ini_info.inifile                 # noqa: F821
        elif "o" in dir():                                                                        # AXIS
            _widget = o                                                                           # noqa: F821
            _ini = inifile                                                                        # noqa: F821
        else:
            raise RuntimeError("neither gmoccapy (self.widgets.gremlin) nor AXIS (o) is here: those are the GUIs it knows")
        _part = kmotion_stock.install(_widget, _ini, os.getcwd())
        # what the Stock has to say about a program (no Stock for it, a tool that cuts nothing): into
        # the GUI's own messages
        if "notifications" in dir():                                                              # AXIS
            _part.notify = lambda _m, _n=notifications: _n.add("info", "Cut Simulator: " + _m)    # noqa: F821
        elif "self" in dir() and hasattr(self, "notification"):                                   # noqa: F821 - gmoccapy
            _part.notify = (lambda _m, _s=self, _i=globals().get("INFO_ICON", "dialog_information"):   # noqa: F821
                            _s.notification.add_message("Cut Simulator: " + _m, _i))
        if "o" in dir() and "root_window" in dir():                                              # AXIS: a Stock menu
            try:
                import axis_stock
                axis_stock.install(root_window, o, s, c, _part)                                   # noqa: F821
            except Exception:
                kmotion_stock.log.exception("AXIS's Stock menu")
        if "o" in dir() and "live_plotter" in dir():                                             # AXIS: its broom (clear live plot)
            if not kmotion_stock.clear_executed_with(live_plotter, "clear", _part, o):          # noqa: F821 - clears the executed path too
                kmotion_stock.log.info("AXIS's clear-plot button is not hooked: it leaves the executed path")
        if "o" in dir() and "open_file_guts" in dir() and "initialfile" in dir():                # AXIS, with its first program
            try:                                             # ... opened before this file ran: once more, for its rotary positions
                import axis_stock
                axis_stock.first_program_again(o, s, _part, open_file_guts, initialfile)          # noqa: F821
            except Exception:
                kmotion_stock.log.exception("AXIS's first program (it is not opened again)")
        if "self" in dir() and hasattr(self, "widgets") and hasattr(self.widgets, "tooledit1"):      # noqa: F821 - gmoccapy
            import gmoccapy_stock
            gmoccapy_stock.install(self, _part)                                                       # noqa: F821
    except ImportError as _stock_error:
        logging.getLogger("kmotion_stock").exception("the Stock could not be installed")
        if getattr(_stock_error, "name", None) == "kmotion_simcut":
            _stock_message = ("not shown: its engine in %s is not built for Python %d.%d (the package of this Debian "
                              "release has it, or `make` in the source folder builds it)" % ((_here,) + tuple(sys.version_info[:2])))
        else:
            _stock_message = "not shown: %s" % _stock_error
    except Exception as _stock_error:
        logging.getLogger("kmotion_stock").exception("the Stock could not be installed")
        _stock_message = "not shown: %s (more in /tmp/kmotion-stock.log)" % _stock_error
if _stock_message:
    _stock_message = "Cut Simulator " + _stock_message
    sys.stderr.write("stock_rc.py: %s\n" % _stock_message)
    try:
        if "notifications" in dir():                                                              # AXIS
            notifications.add("info", _stock_message)                                             # noqa: F821
        elif "self" in dir() and hasattr(self, "notification"):                                   # noqa: F821 - gmoccapy
            self.notification.add_message(_stock_message, globals().get("INFO_ICON", "dialog_information"))  # noqa: F821
    except Exception:
        pass
