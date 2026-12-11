"""kmotion_kinscan.py - which kinematics type each part of a loaded program is under, read from its text.

LinuxCNC's preview records no kinematics type per vertex, and a machine that switches types (G12.1,
G13.1, master's G43.4 / G43.5 / G49, or remapped codes such as M428 / M429 whose ngc bodies hold them)
gives X Y Z of the tool tip under one type and of the slides under another.  This module walks the
program's text in the order the interpreter executes it - through o-word subroutines, REMAP ngc= bodies,
conditions and loops, with the parameters the text itself sets - and writes a list of entries (scan).
The entries are then laid on the preview's record by line number and kind (lay).

    cfg   = read_ini(ini_path)                      # [RS274NGC] SUBROUTINE_PATH, USER_M_PATH, REMAP; [DISPLAY] PROGRAM_PREFIX
    sc    = scan(program_path, cfg, start_type=..., g13_type=..., tip_type=..., g434=..., block_delete=...)
    laid  = lay(sc, record_lines, record_kinds, types=("SLIDES", "TIP"))
    laid.modes, laid.own, laid.pre ...              # kmotion_machine.timeline() turns them into what a Plan takes

Standard library only: no LinuxCNC import, so it is tested on files.  Design: dist/5axis/design/design-model.md
4.2 and 4.3, with the expression walk of design-pipeline.md 4.3 (the values the text fixes are followed).

Not an interpreter.  It does not know the position, the var file, HAL, probing or tool data; what depends
on them is "not known".  A switch whose type the text does not fix makes the stretch from there UNKNOWN
with one of the reasons below (the words of the Stock's message 4).  What the preview's stale X Y Z feed into
after a switch at rotary angles that are not zero (design 4.4 rule 6) is only REPORTED here, per vertex, with
the reasons of message 5: whether the numbers are stale there is the machine model's to say
(kmotion_machine.resynchronise).
"""
import copy
import math
import os
import re

# message 4: the type is not known
WHY_P = "a G12.1 with a computed P"
WHY_COND = "a change inside a condition or a loop"
WHY_FILE = "a subroutine file that was not found"
WHY_LONG = "a program longer than the scan follows"          # beyond LIMIT lines walked, or calls nested too deep
WHY_TEXT = "a line the text and the preview do not agree on"  # lay: a drawn vertex without its line, a switch still ahead
# message 5: after a switch at an angle the preview's X Y Z are not the machine's
WHY_INC = "an incremental move"
WHY_G10 = "G10 L20"
WHY_G92 = "G92"
WHY_G52 = "G52"
WHY_CYCLE = "a canned cycle"
WHY_G28 = "a G28 or G30"
WHY_G53 = "a G53 move that does not word all of X Y Z"       # where G53 moves the slides (Scan.joint_g53)
WHY_READ = "a value read from the position"
WHY_SLASH = "a change on a line that begins with the block delete slash"   # (message 4) whether such lines run is not known
MESSAGE5 = (WHY_INC, WHY_G10, WHY_G92, WHY_G52, WHY_CYCLE, WHY_G28, WHY_G53, WHY_READ)
FOR_GOOD = (WHY_G10, WHY_G92, WHY_G52)      # behind these the work offset itself is another than the preview's

LIMIT = 1000000          # lines walked at most (about 10 s; a program that walks more is UNKNOWN from there)
DEPTH = 30               # calls nested at most

TRAVERSE, FEED, ARC = 0, 1, 2          # the record's kinds of drawn vertices; an entry's cls None fits any
JUMP, DWELL, TOOL = 3, 4, 5

_COMMENT = re.compile(r"\([^)]*\)|;.*")
_LINENO = re.compile(r"^n[0-9.]*")
_OWORD = re.compile(r"^o(<[^>]*>|\d+|\[)([a-z]*)(.*)$")
_NUMBER = re.compile(r"\d+\.?\d*|\.\d+")
_FUNCS = ("atan", "abs", "acos", "asin", "cos", "exists", "exp", "fix", "fup", "ln", "round", "sin", "sqrt", "tan")
_LEVELS = (("**",), ("*", "/", "mod"), ("+", "-"), ("eq", "ne", "gt", "ge", "lt", "le"), ("and", "or", "xor"))
_OPS = sorted((o for level in _LEVELS for o in level), key=len, reverse=True)
_POSITION = ("_x", "_y", "_z", "_abs_x", "_abs_y", "_abs_z")
_PLAIN = (0, 10, 20, 30)                                   # G-codes times ten
_CYCLES = (730, 740, 760, 810, 820, 830, 840, 850, 860, 870, 880, 890)
_FEEDS = (10, 50, 51, 52, 330, 331, 382, 383, 384, 385)
_MOTION = _PLAIN + _CYCLES + _FEEDS[1:] + (800,)
_OFFSET_CODES = (430, 431, 432, 434, 435, 490)              # the renderer's ToolOffset: no traverse drawn until a feed


class Entry(object):
    """One thing the walk met, in execution order.

    kind      "move", "switch", "reads" (an expression read the position), "offset" (G10 L20, G92, G52),
              "length" (a tool offset code: G43, G43.1, G43.2, G43.4, G43.5, G49) or
              "mark" (a line the preview keeps a record of without a move: M6, G4, M100 .. M199)
    file      the file's path; line its line number (1 based, as the record counts inside subroutine files)
    site      the line of the main program the walk was on (its outermost call)
    at        (file, line) of the code a remap body runs for (the M428 line), else (file, line)
    type      the kinematics type number in force after this entry, None where not known
    why       the reason when type is None
    cls       move: TRAVERSE, FEED, ARC, or None (a canned cycle, G28, G30: any kind of the record fits);
              mark: TOOL or DWELL, the kind of its record
    words     move: the letters of X Y Z the line words, e.g. "xz"
    fixes     plain move: those of them it words with a number the text fixes (not one computed from a parameter
              the walk cannot follow - a value read from the position, a HAL pin, a probe's result -, not a
              polar word)
    rotary    move: the letters of A B C the line words, e.g. "ac"; zero: those of them it leaves at the
              MACHINE's zero for sure (a G53 move to a number the text fixes at a whole turn)
    turn      plain move: {letter: the number its line gives A, B or C, None where the text does not fix it}
    absolute  move: G90 in force or G53 on the line (None where a branch left it open)
    plain     move: G0..G3 (with or without G53)
    recorded  move: False for a traverse the renderer does not draw (before the first feed, after M6 or a
              tool offset code until the next feed)
    optional  inside a branch of a condition or the body of a loop the text cannot decide
    what      offset: WHY_G10 / WHY_G92 / WHY_G52; move that is not plain: WHY_CYCLE / WHY_G28 / WHY_G53; mark: "M61" for
              the mark of an M61 (a record only where the preview keeps one of it: lay())
    g53       move: G53 stands on the line
    safe      an entry that feeds the preview's own X Y Z into what follows (a read of the position, an offset
              code, a move that is incremental or not plain): True where the text itself has made the
              preview's X Y Z the machine's again in front of it (_mark_safe)
    """
    __slots__ = ("kind", "file", "line", "site", "at", "type", "why", "cls", "words", "absolute", "plain",
                 "recorded", "optional", "what", "rotary", "zero", "turn", "g53", "safe", "fixes")

    def __init__(self, kind, file, line, site, ktype, why, **kw):
        self.kind, self.file, self.line, self.site, self.type, self.why = kind, file, line, site, ktype, why
        self.at = (file, line)
        self.cls = self.words = self.absolute = self.what = self.turn = None
        self.rotary = self.zero = self.fixes = ""
        self.plain = self.recorded = self.optional = self.g53 = self.safe = False
        for k, v in kw.items():
            setattr(self, k, v)

    def __repr__(self):
        extra = ""
        if self.kind == "move":
            extra = " cls %s %s%s%s%s" % (self.cls, self.words or "-", "" if self.absolute else " inc",
                                         "" if self.plain else " " + str(self.what), "" if self.recorded else " unrecorded")
        elif self.what:
            extra = " " + self.what
        return "<%s %s:%d type %s%s%s>" % (self.kind, os.path.basename(self.file), self.line, self.type,
                                          " (%s)" % self.why if self.why else "", extra)


class Scan(object):
    """The result of scan().

    entries        list of Entry in execution order
    loops          (first, end) index ranges of entries of loop bodies the text cannot count: they may repeat
    unknown        [(entry index, file, line, why)]: the first entry of each stretch whose type is not known
    start_type     the type the walk began on (the live type at load)
    start_matters  a move comes before the first switch outside a condition: the timeline depends on start_type
    percent        the program's first line is "%": the interpreter has counted it when the GUI's own codes run
                   in front of the program, so their records carry line 1 (rs274ngc_pre.cc, open())
    files          the files read; notes: what the log should say
    g434           scan()'s g434: the status has kins_type (master); frame_type: scan()'s g13_type, the type of
                   the machine's frame; joint_g53: on this machine a G53 move off that type moves the slides
                   to its words (master with [RS274NGC] MACHINE_MOVES_IN_MACHINE_FRAME)
    """

    def __init__(self, start_type):
        self.entries, self.loops, self.unknown, self.files, self.notes = [], [], [], [], []
        self.start_type, self.start_matters, self.percent = start_type, False, False
        self.g434, self.frame_type, self.joint_g53 = False, None, False

    def switches(self):
        return [e for e in self.entries if e.kind == "switch"]


class _Lost(Exception):
    pass


class _Source(object):
    """A file cut into lines: (number, o-name, keyword, rest) or (number, None, None, words text).
    block_delete: the interpreter's switch (interp_read.cc, read_text): True - a line that begins with "/" is an
    empty line; False - it runs; None - not known: the indices of such lines are in slashed."""

    def __init__(self, path, block_delete=None):
        self.path = path
        with open(path, encoding="utf-8", errors="replace") as f:
            raw = f.read().splitlines()
        self.lines, self.slashed = [], set()
        percent = 0
        self.percent = next((t.strip() == "%" for t in raw if t.strip()), False)
        for no, text in enumerate(raw, 1):
            t = "".join(_COMMENT.sub("", text).split()).lower()
            if t.startswith("/"):
                if block_delete is None:
                    self.slashed.add(len(self.lines))
                t = "" if block_delete else t[1:]
            t = _LINENO.sub("", t)
            if t.startswith("%"):
                percent += 1
                if percent == 2:
                    break                                    # a second % ends the program
                continue
            m = _OWORD.match(t)
            if m and m.group(1) != "[":
                self.lines.append((no, m.group(1).strip("<>"), m.group(2), m.group(3)))
            elif m:
                self.lines.append((no, "[", None, t))         # an o-word whose name is computed
            else:
                self.lines.append((no, None, None, t))
        self.names = {}
        for i, ln in enumerate(self.lines):
            if ln[1] is not None:
                self.names.setdefault(ln[1], []).append((i, ln[2]))

    def after(self, name, i, keys):
        for j, k in self.names.get(name, ()):
            if j > i and k in keys:
                return j, k
        raise _Lost("%s: o<%s> has no %s after line %d" % (os.path.basename(self.path), name, "/".join(keys),
                                                             self.lines[i][0]))

    def sub(self, name):
        """(first index of the body, index of its endsub) of o<name> sub in this file, or None."""
        for j, k in self.names.get(name, ()):
            if k == "sub":
                end = self.after(name, j, ("endsub",))[0]
                return j + 1, end
        return None


class _Frame(object):
    __slots__ = ("src", "numbered", "named", "remap", "line")

    def __init__(self, src, numbered, remap=None):
        self.src, self.numbered, self.named, self.remap, self.line = src, dict(numbered), {}, remap, 0


class _State(object):
    __slots__ = ("ktype", "why", "by434", "absolute", "motion", "first")

    def __init__(self, ktype):
        self.ktype, self.why, self.by434, self.absolute, self.motion, self.first = ktype, None, False, True, None, True

    def copy(self):
        s = _State(self.ktype)
        s.why, s.by434, s.absolute, s.motion, s.first = self.why, self.by434, self.absolute, self.motion, self.first
        return s


def read_ini(path):
    """The keys of an ini file the scan needs: {"config_dir": the ini file's folder, "subroutine_path": [dirs],
    "user_m_path": [dirs], "program_prefix": dir or None, "remaps": {"m428": "428remap", "g881": None (a Python
    body only)}, "machine_frame": [RS274NGC] MACHINE_MOVES_IN_MACHINE_FRAME is set}.  Relative folders are taken
    from the ini file's folder, as LinuxCNC does."""
    base = os.path.dirname(os.path.abspath(path))
    out = {"config_dir": base, "subroutine_path": [], "user_m_path": [], "program_prefix": None, "remaps": {},
           "machine_frame": False}
    section = None
    with open(path, encoding="utf-8", errors="replace") as f:
        for raw in f:
            line = raw.strip()
            if not line or line[0] in "#;":
                continue
            if line.startswith("["):
                section = line[1:line.find("]")].strip().upper()
                continue
            if "=" not in line:
                continue
            key, value = line.split("=", 1)
            key = key.strip().upper()
            value = re.split(r"\s#", value, 1)[0].strip()       # a comment behind a value is not the value's
            if section == "RS274NGC" and key in ("SUBROUTINE_PATH", "USER_M_PATH"):
                out[key.lower()] += [os.path.join(base, os.path.expanduser(d.strip()))
                                     for d in value.split(":") if d.strip()]
            elif section == "DISPLAY" and key == "PROGRAM_PREFIX" and value:
                out["program_prefix"] = os.path.join(base, os.path.expanduser(value))
            elif section == "RS274NGC" and key == "MACHINE_MOVES_IN_MACHINE_FRAME":
                out["machine_frame"] = value.split()[:1] and value.split()[0].lower() in ("1", "true", "yes", "on")
            elif section == "RS274NGC" and key == "REMAP":
                parts = value.split()
                if not parts:
                    continue
                opts = dict(p.split("=", 1) for p in parts[1:] if "=" in p)
                out["remaps"][_code_key(parts[0])] = opts.get("ngc")
    return out


def _code_key(code):
    """"M428" -> "m428", "G88.1" -> "g881" (G codes times ten, as the walk keeps them)."""
    code = code.strip().lower()
    try:
        v = float(code[1:])
    except ValueError:
        return code
    return "%s%d" % (code[0], int(round(v * 10)) if code[0] == "g" else int(round(v)))


def one_type(program, cfg=None, g434=False):
    """True when one pass over the program's own text shows that a walk would find no change of the
    kinematics type in it, whatever its length: no o-word, no parameter and no expression, none of
    G12.1, G13.1 and M98 (and of G43.4, G43.5 where they change the type: g434), and no M or G
    code that the ini file remaps to a body in G-code (cfg: as scan() takes it).  False in any
    doubt, and when the file cannot be read."""
    if isinstance(cfg, str):
        cfg = read_ini(cfg)
    try:
        with open(program, "rb") as f:
            text = f.read()
    except (OSError, TypeError, ValueError):
        return False
    if b"(" in text or b";" in text:
        text = re.sub(rb"\([^()\n]*\)|;[^\n]*", b"", text)   # comments; a bracket that is left over is a doubt
    text = text.translate(None, b" \t\r").upper()            # blanks count nowhere in a line: "g 1 2.1" is G12.1
    doubt = [rb"[#\[\]<>=O()]", rb"G0*1[23]\.10*(?![0-9])", rb"M0*98(?![0-9])"]
    if g434:
        doubt.append(rb"G0*43\.[45]0*(?![0-9])")
    for key, body in ((cfg or {}).get("remaps") or {}).items():
        if body is None or key[:1] not in ("m", "g") or not key[1:].isdigit():
            continue                                           # the walk follows the bodies of M and G codes only
        n = int(key[1:])
        if key[0] == "m":
            doubt.append(b"M0*%d(?![0-9])" % n)
        elif n % 10:                                           # G codes are kept times ten: g881 is G88.1
            doubt.append(b"G0*%d\\.%d0*(?![0-9])" % (n // 10, n % 10))
        else:
            doubt.append(b"G0*%d(?:\\.0*)?(?![0-9.])" % (n // 10))
    return re.search(b"|".join(doubt), text) is None


def scan(program, cfg=None, start_type=0, g13_type=0, tip_type=None, g434=False, block_delete=None):
    """Walk the program and return a Scan.

    program     path of the loaded file (stat.file)
    cfg         read_ini()'s dictionary, or an ini path, or None
    start_type  the type the preview starts on: the live type on master; 0 on a 2.10 without stat.kins_type
    g13_type    the type G13.1 selects: the one the module flags KINSTYPE_MACHINE (0 for xyzac-trt-kins
                with sparm=identityfirst, 1 without it)
    tip_type    the type G43.4 / G43.5 select (KINSTYPE_PRIMARY)
    g434        True where the status has kins_type (master): only there G43.4, G43.5 switch, and G49 after them
    block_delete  the status's block_delete, which the preview's parse and the run both go by: True - a line
                that begins with "/" does not run (AXIS starts so); False - it runs; None - not known: such a
                line may run or not, and one that changes the type leaves it not known (WHY_SLASH)
    """
    if isinstance(cfg, str):
        cfg = read_ini(cfg)
    cfg = cfg or {}
    w = _Walk(program, cfg, start_type, g13_type, tip_type, g434, block_delete)
    w.scan.g434, w.scan.frame_type = bool(g434), g13_type
    w.scan.joint_g53 = bool(g434) and bool(cfg.get("machine_frame"))
    w.run()
    _mark_safe(w.scan)
    return w.scan


class _Walk(object):
    def __init__(self, program, cfg, start_type, g13_type, tip_type, g434, block_delete=None):
        self.program = os.path.abspath(program)
        # the interpreter's order (rs274ngc_pre.cc, find_ngc_file): its working folder, which is the
        # configuration's; PROGRAM_PREFIX; the folders of SUBROUTINE_PATH.  Then, the interpreter's not,
        # USER_M_PATH and the program's own folder: a file found there is better than a stretch not known
        dirs = [cfg["config_dir"]] if cfg.get("config_dir") else []
        if cfg.get("program_prefix"):
            dirs.append(cfg["program_prefix"])
        dirs += list(cfg.get("subroutine_path", ())) + list(cfg.get("user_m_path", ())) + [os.path.dirname(self.program)]
        self.dirs = dirs
        self.remaps = dict(cfg.get("remaps", {}))
        self.g13, self.tip, self.g434 = g13_type, tip_type, g434 and tip_type is not None
        self.scan = Scan(start_type)
        self.st = _State(start_type)
        self.glob = {}
        self.frames = []
        self.sources = {}
        self.count = 0
        self.alt = 0                   # > 0 inside a branch or a loop body the text cannot decide
        self.read_at = None            # the line whose read of the position has its entry already
        self.block_delete = None if block_delete is None else bool(block_delete)
        self.slash = None              # (source, index) of the "/" line being walked as one that runs

    # ------------------------------------------------------------ files
    def source(self, path):
        if path not in self.sources:
            self.sources[path] = _Source(path, self.block_delete)
            self.scan.files.append(path)
        return self.sources[path]

    def find(self, name):
        for d in self.dirs:
            p = os.path.join(d, name + ".ngc")
            if os.path.isfile(p):
                return self.source(p)
        return None

    # ------------------------------------------------------------ the walk
    def run(self):
        sc = self.scan
        try:
            src = self.source(self.program)
        except OSError as e:
            sc.notes.append("the program cannot be read: %s" % e)
            self.put_switch(None, WHY_FILE, self.program, 0)
            return
        sc.percent = src.percent
        self.frames.append(_Frame(src, {}))
        try:
            self.block(src, 0, len(src.lines))
        except _Lost as e:
            sc.notes.append("the scan stops: %s" % e)
            self.put_switch(None, WHY_LONG, self.frames[-1].src.path if self.frames else self.program,
                            self.frames[-1].line if self.frames else 0)
        first_switch = next((i for i, e in enumerate(sc.entries) if e.kind == "switch" and not e.optional), len(sc.entries))
        sc.start_matters = any(e.kind == "move" for e in sc.entries[:first_switch])
        last = None
        for i, e in enumerate(sc.entries):
            key = (e.type is None, e.why)
            if e.type is None and key != last:
                sc.unknown.append((i, e.file, e.line, e.why))
            last = key

    def block(self, src, lo, hi):
        """Execute lines lo..hi-1 of src.  Returns None, or "end" (M2, M30), "return", "break", "continue"."""
        i = lo
        while i < hi:
            self.step()
            no, name, key, rest = src.lines[i]
            self.frames[-1].line = no
            if i in src.slashed and self.slash != (src, i):    # block delete is not known: the line may run or not
                if name is None:
                    before, self.slash = self.slash, (src, i)
                    try:
                        status = self.alternatives(src, [(i, i + 1), (i + 1, i + 1)], WHY_SLASH)
                    finally:
                        self.slash = before
                    if status:
                        return status
                    i += 1
                    continue
                self.unknown_here(WHY_SLASH, src, no, "an o-word on a line with the block delete slash")
            if name is None:
                if rest and self.words(src, no, rest) == "end":
                    return "end"
                i += 1
                continue
            if name == "[":
                self.unknown_here(WHY_FILE, src, no, "an o-word with a computed name")
                i += 1
                continue
            if key == "sub":
                i = src.after(name, i, ("endsub",))[0] + 1
            elif key in ("endsub", "return"):
                return "return"
            elif key == "call":
                status = self.call(name, self.args(rest), src, no)
                if status == "end":
                    return status
                i += 1
            elif key == "if":
                status, i = self.do_if(src, i, name)
                if status:
                    return status
            elif key in ("while", "do", "repeat"):
                status, i = self.do_loop(src, i, name, key, rest)
                if status:
                    return status
            elif key == "break":
                return "break"
            elif key == "continue":
                return "continue"
            else:                                              # endif, endwhile ... met out of their block
                i += 1
        return None

    def step(self):
        """One more line walked, or one more pass of a loop (a body without lines must come to an end too)."""
        self.count += 1
        if self.count > LIMIT:
            raise _Lost("more than %d lines walked" % LIMIT)

    def args(self, rest):
        e, out = _Expr(rest, self), {}
        while e.i < len(e.s) and e.s[e.i] == "[":
            out[len(out) + 1] = e.real()
        return out

    def call(self, name, args, src, no, remap=None):
        body = None
        if remap is None:
            for fr in reversed(self.frames):
                body = fr.src.sub(name)
                if body:
                    body = (fr.src,) + body
                    break
        if body is None and not name.isdigit():
            s = self.find(name)
            if s is not None:
                rng = s.sub(name)
                body = (s,) + (rng if rng else (0, len(s.lines)))
        if body is None:
            self.unknown_here(WHY_FILE, src, no, "o<%s> is not in %s" % (name, " or ".join(self.dirs)))
            return None
        if len(self.frames) >= DEPTH:
            raise _Lost("calls nested more than %d deep at %s:%d" % (DEPTH, os.path.basename(src.path), no))
        self.frames.append(_Frame(body[0], args, remap))
        try:
            status = self.block(*body)
        finally:
            self.frames.pop()
        return "end" if status == "end" else None

    # ------------------------------------------------------------ conditions and loops
    def snapshot(self):
        f = self.frames[-1]
        return (self.st.copy(), dict(self.glob), dict(f.numbered), dict(f.named))

    def restore(self, snap):
        f = self.frames[-1]
        self.st, self.glob, f.numbered, f.named = snap[0].copy(), dict(snap[1]), dict(snap[2]), dict(snap[3])

    def do_if(self, src, i, name):
        chain, j = [(i, src.lines[i][3])], i
        while True:
            j, k = src.after(name, j, ("elseif", "else", "endif"))
            if k == "endif":
                break
            chain.append((j, src.lines[j][3] if k == "elseif" else None))
        end = j
        ranges = [(c[0] + 1, (chain[n + 1][0] if n + 1 < len(chain) else end), c[1]) for n, c in enumerate(chain)]
        alts = []
        for lo, hi, cond in ranges:
            v = 1.0 if cond is None else _Expr(cond, self).value()
            if v is None:
                alts.append((lo, hi))
            elif v:
                if not alts:
                    return self.block(src, lo, hi), end + 1
                alts.append((lo, hi))
                break
        else:
            if not alts:
                return None, end + 1
            if ranges[-1][2] is not None:
                alts.append((end, end))                       # no else: the empty way round
        return self.alternatives(src, alts), end + 1

    def alternatives(self, src, alts, why=WHY_COND):
        """Branches the text cannot choose between: each is walked from the same state, its entries are
        optional; if they do not all end on one type, the type is not known from the first switch in a branch."""
        snap = self.snapshot()
        t0, why0 = self.st.ktype, self.st.why
        ends, spans, statuses = [], [], []
        self.alt += 1
        try:
            for lo, hi in alts:
                self.restore(snap)
                first = len(self.scan.entries)
                status = self.block(src, lo, hi)
                spans.append((first, len(self.scan.entries)))
                statuses.append(status)
                if status != "end":
                    ends.append(self.snapshot())
        finally:
            self.alt -= 1
        if not ends:
            return "end"
        self.merge(snap, ends)
        if self.st.ktype is None and not (t0 is None and self.st.why == why0):
            self.st.why = why
            for a, b in spans:
                k = next((n for n in range(a, b) if self.scan.entries[n].kind == "switch"), b)
                for e in self.scan.entries[k:b]:
                    e.type, e.why = None, why
        rest = set(s for s in statuses if s != "end")
        return rest.pop() if len(rest) == 1 and None not in rest else None

    def merge(self, snap, ends):
        f = self.frames[-1]
        st = ends[0][0].copy()
        for e in ends[1:]:
            o = e[0]
            if (o.ktype, o.why) != (st.ktype, st.why):
                st.ktype, st.why = None, WHY_COND
            st.by434 = st.by434 or o.by434
            if o.absolute != st.absolute:
                st.absolute = None
            if o.motion != st.motion:
                st.motion = None
            st.first = st.first and o.first
        self.st = st
        for n, target in ((1, "glob"), (2, "numbered"), (3, "named")):
            merged = {}
            for k in set().union(*(e[n].keys() for e in ends)):
                vals = set(e[n].get(k) for e in ends)
                merged[k] = vals.pop() if len(vals) == 1 else None
            if target == "glob":
                self.glob = merged
            else:
                setattr(f, target, merged)

    def do_loop(self, src, i, name, key, rest):
        if key == "do":
            j = src.after(name, i, ("while",))[0]
            lo, hi, cond = i + 1, j, src.lines[j][3]
            first = True
        elif key == "while":
            j = src.after(name, i, ("endwhile",))[0]
            lo, hi, cond = i + 1, j, rest
            first = False
        else:
            j = src.after(name, i, ("endrepeat",))[0]
            lo, hi = i + 1, j
            n = _Expr(rest, self).value()
            if n is None:
                return self.unknown_loop(src, lo, hi), j + 1
            for _ in range(int(n)):
                self.step()
                status = self.block(src, lo, hi)
                if status == "break":
                    break
                if status in ("end", "return"):
                    return status, j + 1
            return None, j + 1
        while True:
            if not first:
                v = _Expr(cond, self).value()
                if v is None:
                    return self.unknown_loop(src, lo, hi), j + 1
                if not v:
                    return None, j + 1
            first = False
            self.step()
            status = self.block(src, lo, hi)
            if status == "break":
                return None, j + 1
            if status in ("end", "return"):
                return status, j + 1

    def unknown_loop(self, src, lo, hi):
        """A loop the text cannot count: the body is walked once, its entries may repeat (or not come at all).
        A body that changes the type makes it not known from the loop's first entry on."""
        snap = self.snapshot()
        first = len(self.scan.entries)
        self.alt += 1
        try:
            status = self.block(src, lo, hi)
        finally:
            self.alt -= 1
        self.scan.loops.append((first, len(self.scan.entries)))
        end = self.snapshot()
        self.merge(snap, [snap, end])
        if (end[0].ktype, end[0].why) != (snap[0].ktype, snap[0].why):
            self.st.ktype, self.st.why = None, WHY_COND
            for e in self.scan.entries[first:]:
                e.type, e.why = None, WHY_COND
        return "end" if status == "end" else None

    # ------------------------------------------------------------ parameters
    def get(self, key):
        if key is None:
            return None
        f = self.frames[-1]
        if isinstance(key, int):
            if 5420 <= key <= 5422:
                self.read_here()
            if 1 <= key <= 30:
                return f.numbered.get(key, 0.0)
            return self.glob.get(key)
        if key in _POSITION:
            self.read_here()
            return None
        if key == "_task":
            return 0.0                                        # a preview is not the task (both trees print 0)
        if key == "_kins_type":
            return None if self.st.ktype is None else float(self.st.ktype)
        if key.startswith("_"):
            return self.glob.get(key)
        return f.named.get(key)

    def read_here(self):
        """A line reads the position: its entry, once a line, at once - in front of what the line does with
        the value (a move, an assignment, a condition, the arguments of a call)."""
        f = self.frames[-1]
        if self.read_at != (len(self.frames), f.src.path, f.line, self.count):
            self.read_at = (len(self.frames), f.src.path, f.line, self.count)
            self.add("reads", f.src.path, f.line)

    def exists(self, key):
        if isinstance(key, str) and not key.startswith("_"):
            return 1.0 if key in self.frames[-1].named else 0.0
        return 1.0 if key in self.glob or key in ("_task", "_kins_type") else None

    def put(self, key, value):
        if key is None:
            return
        f = self.frames[-1]
        if isinstance(key, int) and 1 <= key <= 30:
            f.numbered[key] = value
        elif isinstance(key, int) or key.startswith("_"):
            self.glob[key] = value
        else:
            f.named[key] = value

    # ------------------------------------------------------------ entries
    def site(self):
        return self.frames[0].line if self.frames else 0

    def add(self, kind, path, no, **kw):
        e = Entry(kind, path, no, self.site(), self.st.ktype, self.st.why, optional=self.alt > 0, **kw)
        for k in range(len(self.frames) - 1, 0, -1):
            if self.frames[k].remap:
                e.at = (self.frames[k - 1].src.path, self.frames[k - 1].line)
                break
        self.scan.entries.append(e)
        return e

    def put_switch(self, ktype, why, path, no):
        self.st.ktype, self.st.why = ktype, (None if ktype is not None else why)
        self.add("switch", path, no)

    def unknown_here(self, why, src, no, note):
        self.scan.notes.append("%s:%d: %s" % (os.path.basename(src.path), no, note))
        self.put_switch(None, why, src.path, no)

    # ------------------------------------------------------------ one line of words
    def words(self, src, no, text):
        e = _Expr(text, self)
        words, sets = [], []
        try:
            while e.i < len(e.s):
                c = e.s[e.i]
                if c == "#":
                    key = e.ref()
                    if e.s[e.i:e.i + 1] != "=":
                        raise ValueError
                    e.i += 1
                    sets.append((key, e.real()))
                elif c.isalpha() or c in "@^$":
                    e.i += 1
                    words.append((c, e.real()))
                else:
                    raise ValueError
        except (ValueError, IndexError):
            self.scan.notes.append("%s:%d: not read: %r" % (os.path.basename(src.path), no, text))
        for key, v in sets:                                    # the values of a line are read before any is set
            self.put(key, v)
        if not words:
            return None
        path = src.path
        g = set(_tens(v) for l, v in words if l == "g")
        m = set(None if v is None else int(round(v)) for l, v in words if l == "m")
        has = set(l for l, v in words)
        st = self.st
        remapping = set(fr.remap for fr in self.frames if fr.remap)

        def remapped(key):
            return key in self.remaps and key not in remapping

        # M6, then the tool offset codes: the renderer draws no traverse after them until a feed
        if 6 in m:
            if remapped("m6"):
                if self.remap(src, no, "m6") == "end":
                    return "end"
            else:
                st.first = True
                self.add("mark", path, no, cls=TOOL)
        if 61 in m and not self.scan.g434 and not remapped("m61"):
            # M61 sets the tool without a change.  Master's preview keeps no record of it; linuxcnc-dev's keeps
            # a tool change record, and draws no traverse behind it until a feed (gcodemodule.cc,
            # CHANGE_TOOL_NUMBER): which of the two the tree at hand does, its record shows (lay())
            self.add("mark", path, no, cls=TOOL, what="M61")
        if 40 in g or any(c is not None and 100 <= c <= 199 and not remapped("m%d" % c) for c in m):
            self.add("mark", path, no, cls=DWELL)
        for code in sorted(c for c in g if c in _OFFSET_CODES):
            if remapped("g%d" % code):
                continue
            st.first = True
            if code in (434, 435):
                if self.g434:
                    self.put_switch(self.tip, None, path, no)
                    st.by434 = True
            elif code == 490 and st.by434:
                st.by434 = False
                self.put_switch(self.g13, None, path, no)
            else:
                st.by434 = False
            self.add("length", path, no)
        if 900 in g:
            st.absolute = True
        if 910 in g:
            st.absolute = False
        if 121 in g:
            p = next((v for l, v in words if l == "p"), None)
            st.by434 = False
            self.put_switch(None if p is None else int(round(p)), WHY_P, path, no)
        if 131 in g:
            st.by434 = False
            self.put_switch(self.g13, None, path, no)
        for key in sorted("m%d" % c for c in m if c is not None and c != 6) + sorted("g%d" % c for c in g if c is not None):
            if remapped(key):
                if self.remap(src, no, key) == "end":
                    return "end"
        # offsets that take the position, and the motion
        axes = "".join(l for l in "xyzabcuvw" if l in has)
        if has & set("@^"):
            axes += "xy"                                       # polar words move X and Y
        motion = [c for c in g if c in _MOTION]
        if motion:
            st.motion = motion[0]
        if 100 in g:
            if _tens(next((v for l, v in words if l == "l"), None)) == 200:
                self.add("offset", path, no, what=WHY_G10)
        elif 920 in g:
            self.add("offset", path, no, what=WHY_G92)
        elif 520 in g:
            self.add("offset", path, no, what=WHY_G52)
        elif g & {281, 301, 431, 921, 922, 923, 40}:
            pass
        elif g & {280, 300}:
            self.move(path, no, None, axes, False, WHY_G28)
        elif None in g and not motion:
            self.scan.notes.append("%s:%d: a computed G code is passed over" % (os.path.basename(path), no))
        elif st.motion is not None and st.motion != 800 and (axes or (st.motion in (20, 30) and has & set("ijkrp"))):
            mo = st.motion
            if mo in _PLAIN:
                zero = "".join(l for l, v in words if l in "abc" and v is not None and math.fmod(v, 360.0) == 0.0)
                # Where G53 moves the slides (master with [RS274NGC] MACHINE_MOVES_IN_MACHINE_FRAME, off the machine's
                # frame: G53.5, interp_workplane.cc machine_frame_codes and convert_ptp_joints), a slide whose letter
                # is not worded stays where the interpreter believes it is.  With X, Y and Z worded the end is the
                # machine's whatever it believed; with fewer the preview's end is made of its own X Y Z, all three
                slides = 530 in g and self.scan.joint_g53 and st.ktype != self.scan.frame_type and not set("xyz") <= set(axes)
                self.move(path, no, (TRAVERSE, FEED, ARC, ARC)[mo // 10], axes, not slides, WHY_G53 if slides else None,
                          g53=530 in g, zero=zero, turn=dict((l, v) for l, v in words if l in "abc"),
                          fixes="".join(l for l in "xyz" if any(w == l and v is not None for w, v in words)))
            elif mo in _CYCLES:
                self.move(path, no, None, axes, False, WHY_CYCLE)
            else:
                self.move(path, no, FEED, axes, False, WHY_CYCLE)
                if mo in (382, 383, 384, 385):
                    for k in range(5061, 5071):                # a probe sets its results: not known any more
                        self.glob.pop(k, None)
        if m & {2, 30} and not (remapped("m2") or remapped("m30")):
            return "end"
        return None

    def move(self, path, no, cls, axes, plain, what, g53=False, zero="", turn=None, fixes=""):
        st = self.st
        recorded = not (cls == TRAVERSE and st.first)
        if cls != TRAVERSE:
            st.first = False
        self.add("move", path, no, cls=cls, words="".join(l for l in "xyz" if l in axes),
                 absolute=True if g53 else st.absolute, plain=plain, recorded=recorded, what=what,
                 rotary="".join(l for l in "abc" if l in axes), zero=zero if g53 else "", turn=turn, g53=bool(g53),
                 fixes=fixes)

    def remap(self, src, no, key):
        body = self.remaps[key]
        if not body:
            return None                                       # a Python body only: taken to change nothing
        return self.call(body, {}, src, no, remap=key)


def _tens(v):
    return None if v is None else int(round(v * 10))


class _Expr(object):
    """The interpreter's values on a line without spaces, in lower case; None is a value not known."""

    def __init__(self, s, walk):
        self.s, self.i, self.w = s, 0, walk

    def value(self):
        try:
            return self.real()
        except (ValueError, IndexError):
            return None

    def real(self):
        s = self.s
        c = s[self.i]
        if c == "[":
            self.i += 1
            v = self.expr()
            if s[self.i:self.i + 1] != "]":
                raise ValueError(s)
            self.i += 1
            return v
        if c == "#":
            return self.w.get(self.ref())
        if c in "+-":
            self.i += 1
            v = self.real()
            return None if v is None else (-v if c == "-" else v)
        if c.isalpha():
            name = next((f for f in _FUNCS if s.startswith(f + "[", self.i)), None)
            if name is None:
                raise ValueError(s)
            self.i += len(name)
            if name == "exists":
                self.i += 1
                key = self.ref()
                self.i += 1
                return self.w.exists(key)
            v = self.real()
            if name == "atan":
                if s[self.i:self.i + 1] != "/":
                    raise ValueError(s)
                self.i += 1
                d = self.real()
                return None if v is None or d is None else math.degrees(math.atan2(v, d))
            if v is None:
                return None
            try:
                return _UNARY[name](v)
            except (ValueError, OverflowError):
                return None
        m = _NUMBER.match(s, self.i)
        if not m:
            raise ValueError(s)
        self.i = m.end()
        return float(m.group())

    def ref(self):
        """After '#': the key of a parameter, an int or a name; None where it cannot be worked out."""
        self.i += 1
        s = self.s
        if s[self.i] == "<":
            j = s.index(">", self.i)
            name = s[self.i + 1:j]
            self.i = j + 1
            return name
        v = self.real()
        return None if v is None else int(round(v))

    def expr(self):
        vals, ops = [self.real()], []
        while True:
            op = next((o for o in _OPS if self.s.startswith(o, self.i)), None)
            if op is None:
                break
            self.i += len(op)
            ops.append(op)
            vals.append(self.real())
        for level in _LEVELS:
            k = 0
            while k < len(ops):
                if ops[k] in level:
                    vals[k:k + 2] = [_binary(ops[k], vals[k], vals[k + 1])]
                    del ops[k]
                else:
                    k += 1
        return vals[0]


_UNARY = {"abs": abs, "acos": lambda x: math.degrees(math.acos(x)), "asin": lambda x: math.degrees(math.asin(x)),
          "cos": lambda x: math.cos(math.radians(x)), "exp": math.exp, "fix": lambda x: float(math.floor(x)),
          "fup": lambda x: float(math.ceil(x)), "ln": math.log, "round": lambda x: float(math.floor(x + 0.5)),
          "sin": lambda x: math.sin(math.radians(x)), "sqrt": math.sqrt, "tan": lambda x: math.tan(math.radians(x))}


def _binary(op, a, b):
    if op == "and":
        return 0.0 if a == 0 or b == 0 else (None if a is None or b is None else 1.0)
    if op == "or":
        return 1.0 if a not in (None, 0) or b not in (None, 0) else (None if a is None or b is None else 0.0)
    if a is None or b is None:
        return None
    try:
        if op == "**":
            return float(a ** b)
        if op == "*":
            return a * b
        if op == "/":
            return a / b
        if op == "mod":
            r = math.fmod(a, b)
            return r + b if r < 0 else r
        if op == "+":
            return a + b
        if op == "-":
            return a - b
        if op == "xor":
            return float((a != 0) != (b != 0))
        return float({"eq": a == b, "ne": a != b, "gt": a > b, "ge": a >= b, "lt": a < b, "le": a <= b}[op])
    except (ZeroDivisionError, OverflowError, ValueError, TypeError):
        return None


# ------------------------------------------------------------------ laying the entries on the record
class Laid(object):
    """The result of lay(), one value per vertex of the record.

    numbers   the type number, None where not known
    why       the reason where not known
    modes     types[number] ("TIP" / "SLIDES" or what the caller's table holds), "UNKNOWN" where not known
    entry     the index of the entry a drawn vertex was matched with, -1 for the others

    What the program did on its way from the record's vertex before to this one (design-model 4.4), which
    kmotion_machine.resynchronise() needs to tell where the preview's X Y Z are the machine's:
    own       (x, y, z) booleans: the vertex's own line words the axis in absolute distance mode as a plain
              G0 .. G3: at the end of that move the record is right in it
    pre       (x, y, z): a move the record does not hold (a traverse the renderer leaves out) has worded the
              axis so, behind the last change of type on this way; ahead: the same in front of a hidden one
    doubt     (x, y, z): the axis may have been moved in a way the text does not fix (a move under a
              condition, one the record should hold and does not, a line the text does not have)
    before    the reason, or None: something the preview's own X Y Z feed into (an incremental move, a
              canned cycle, G28, a value read from the position, G10 L20, G92, G52) in front of the change
              of type the machine made at the vertex before; after: the same behind the last change on
              this way, the vertex's own line included; mid: between that first one and a hidden one
    hidden    None, or (a, b, c): the machine changed its type on this way where the record has no vertex
              (between moves the record does not hold).  Per rotary letter where it stood then: 0 at the
              machine's zero for sure, 1 as at the vertex before, 2 not known
    via       where hidden: the type number in force when the first such change came (None: not known);
              the change from the vertex before to it was made AT the vertex before
    turned    a move the record does not hold may have turned a rotary axis on this way
    switch    the line of the last change of type on this way (of the M428 where the code is remapped), 0: none
    mark      1: a switch outside every condition and loop lies on this way; 2: one the text cannot be sure of
              (under a condition, in a loop it cannot count, of a type not known); 3: both
    through   the type numbers of the switches of mark 1 on this way, in order, the last one too: the types the
              machine is on for sure, one after the other, between the vertex before and this one.  A run that
              finds the machine on one of them there has found what the text says (xyzab-tdr-demo.ngc: M429,
              G10 L20, M428, all in front of the first move the preview draws - opened on tip coordinates, the
              machine is on type 0 between two changes that leave the record's types as they were)
    code      None, or (a, b, c): a tool offset code (G43, G43.1, G43.2, G43.4, G43.5, G49) lies on this way.
              Per rotary letter where it stood at the code, in hidden's numbers, and 3: where the moves the
              record does not hold have left it (none behind the code turns it): at a record vertex that is
              the vertex's own angle, at a drawn one the angle of the vertex before.  (2, 2, 2) where two
              codes have a move between them
    early     (x, y, z): of pre and ahead, the axes whose last such move lies IN FRONT of that code (the code
              moves the machine's X Y Z where the tool is tilted: such an axis is not right behind it)
    late      a move lies behind that code on this way
    codetype  the type number the TEXT has in force at the code (None: not known, or not one for all the
              codes of the way).  It is the type the preview's interpreter is on there, whatever the machine does
    joined    0, or the vertices of a move of the record that holds more than one run of its line (two turns
              with one step, which fit the renderer's rule as one move; two arcs of one line): 1, and 2 where
              the program did something between the runs that the record has no place for (a change of type)
    harm      (before, mid, after) again, of the reasons that can do harm alone: one that comes where the text
              itself has made the preview's X Y Z the machine's again (Entry.safe) is left out.  The three
              fields above hold every reason, as they did before there was this one

    A jump record (kind 3) and a dwell or tool change record stand where the moves the record does not
    hold have left the tool: such a vertex takes the type in force behind the last of them, and what the
    program did behind that is the way of the vertex after it.  A tool offset code there is the record's
    own all the same: the renderer gives the new offset to the next vertex it writes, which is this one.

    messages  [(4, lines, reason)]: the stretches whose type is not known, in the words of the Stock's message 4
    notes     what the log should say
    """

    def __init__(self, n):
        self.numbers, self.why, self.modes, self.entry = [None] * n, [None] * n, [None] * n, [-1] * n
        no = (False, False, False)
        self.own, self.pre, self.ahead, self.doubt = [no] * n, [no] * n, [no] * n, [no] * n
        self.before, self.mid, self.after = [None] * n, [None] * n, [None] * n
        self.hidden, self.via, self.turned, self.switch, self.mark = [None] * n, [None] * n, [False] * n, [0] * n, [0] * n
        self.through = [()] * n
        self.code, self.early, self.late, self.codetype = [None] * n, [no] * n, [False] * n, [None] * n
        self.joined = [0] * n
        self.harm = [(None, None, None)] * n
        self.messages, self.notes = [], []


def _worse(a, b):
    """Of two reasons the one that lasts: G10 L20, G92 and G52 are for good; else the first."""
    return b if a is None or (b in FOR_GOOD and a not in FOR_GOOD) else a


def _xyz(words):
    return tuple(a in (words or "") for a in "xyz")


def _own(e):
    """(the X Y Z a move's line makes right, the reason it makes none right) of a move entry."""
    if not e.plain:
        return _xyz(""), e.what or WHY_CYCLE
    if e.absolute is not True:
        return _xyz(""), WHY_INC
    return _xyz(e.words), None


def _mark_safe(sc):
    """Entry.safe for every entry of a Scan that feeds the preview's own X Y Z into what follows.

    The preview's interpreter is never told where the machine stands: behind a change of the kinematics
    type it goes on from the numbers it had, which the machine, reading its position again, does not have
    (design-model 4.4).  But an absolute move makes the two agree in every axis it words: both go to the
    number in the text.  So where every one of X, Y and Z has been worded so since the last change, the
    preview's point IS the machine's, and what is computed from it there - a work offset (G10 L20, G92,
    G52), a value read from the position, the end of an incremental move or of a cycle - comes out in
    the preview as in the run.  Counted as wording an axis: a plain G0 .. G3 in absolute distance mode or
    with G53, outside every condition and loop the text cannot decide, on a line that does not itself
    read a position that is not right, with a NUMBER THE TEXT FIXES for that axis (Entry.fixes).  A word
    computed from a parameter the walk cannot follow does not count: the value may have been read from the
    position on an earlier line, while it was not right, and then the preview and the machine each go to
    a number of their own (#1 = #<_z>, later G0 Z#1).  Not counted, and the axes worded so far forgotten:
      - a change of type, or what may be one (a switch under a condition or in a loop, a call the text
        cannot follow);
      - a tool offset code off the machine's frame while not all three are worded: master's interpreter
        reads its point again there, through the kinematics, from all three (interp_convert.cc,
        convert_tool_length_offset);
      - a G53, G28 or G30 move that does not word all three, where it moves the SLIDES to its words
        (Scan.joint_g53) off the machine's frame: the slides it does not word stay where the preview
        believes them, and the point it ends at is made of all of them;
      - a tool change, a dwell or M100 .. M199 (a machine may move at them), a probing or spindle
        synchronised move (it ends where the machine stops)."""
    entries = sc.entries
    all3 = set("xyz")
    loop_tops = set(a for a, b in sc.loops if any(e.kind == "switch" for e in entries[a:b]))
    fixed, cur, stale = set(), sc.start_type, None     # stale: the line whose read of the position was not safe
    for i, e in enumerate(entries):
        if i in loop_tops:                             # the body may run again behind its own change
            fixed = set()
        off_frame = e.type is None or e.type != sc.frame_type
        if e.kind == "switch":
            if e.optional or e.type is None or e.type != cur:
                fixed = set()
            if e.optional:
                cur = None
        elif e.kind == "length":
            if fixed != all3 and off_frame:
                fixed = set()
        elif e.kind == "mark":
            if e.what != "M61":
                fixed = set()
        elif e.kind == "offset":
            e.safe = fixed == all3
        elif e.kind == "reads":
            e.safe = fixed == all3
            stale = None if e.safe else (e.file, e.line)
        elif e.kind == "move":
            reason = _own(e)[1]
            joints = sc.joint_g53 and off_frame and (e.g53 or e.what == WHY_G28) and not all3 <= set(e.words or "")
            if reason is not None:
                e.safe = fixed == all3
                if e.cls == FEED and not e.plain and e.what != WHY_G53:    # a probe, a thread, a spline: where it ends
                                                                           # is the machine's to say
                    fixed = set()
            if joints:
                if fixed != all3:
                    fixed = set()
            elif reason is None and not e.optional and stale != (e.file, e.line):
                fixed |= set(e.fixes or "")
        if not e.optional:
            cur = e.type
        if stale is not None and stale != (e.file, e.line):
            stale = None


class _Way(object):
    """Laid's fields of one vertex, gathered."""

    def __init__(self):
        self.pre, self.ahead, self.doubt = set(), set(), set()
        self.before = self.mid = self.after = self.hidden = self.via = None
        self.harm = [None, None, None]                             # before, mid, after of the reasons that can do harm
        self.turned = False
        self.switch, self.mark = 0, 0
        self.through = []                                          # Laid.through
        self.code, self.behind, self.late = None, set(), False     # behind: the axes worded for sure behind the code
        self.apart, self.back = False, set()                       # two codes with a move between; turned behind the code
        self.types = set()                                         # the types in force at the codes
        self.again = 0                                             # Laid.joined of the move of the vertices before

    def put(self, out, v):
        out.pre[v], out.ahead[v], out.doubt[v] = _xyz(self.pre), _xyz(self.ahead), _xyz(self.doubt)
        if self.code is not None:
            out.code[v] = tuple(3 if c == 2 and l not in self.back and not self.apart else c for c, l in zip(self.code, "abc"))
            out.late[v] = self.late
            out.codetype[v] = next(iter(self.types)) if len(self.types) == 1 else None
            out.early[v] = _xyz((self.pre | self.ahead) - self.behind)
        out.before[v], out.mid[v], out.after[v] = self.before, self.mid, self.after
        out.harm[v] = tuple(self.harm)
        out.hidden[v], out.via[v] = (None if self.hidden is None else tuple(self.hidden)), self.via
        out.turned[v], out.switch[v], out.mark[v] = self.turned, self.switch, self.mark
        out.through[v] = tuple(self.through)


def _way(events, state, point, last, stray):
    """The way to a vertex from the record's vertex before.

    events  the entries the walk passed between the two, in order
    state   [type, reason] in force at the vertex before; left as it is at this vertex
    point   the vertex shows where the moves the record does not hold have left the tool (a jump, dwell or
            tool change record).  What lies behind the last of them is then not this way's: it is returned
    last    the entry of the drawn vertex before, or None
    stray   a record without a line in the text lies on the way: where it stands among the moves is not known
    Returns the _Way and the entries left for the next way."""
    way = _Way()
    # the line of the vertices before again, with no vertices of its own: the record has both runs as one move
    again = [k for k, e in enumerate(events) if e.kind == "move" and e.recorded and last is not None
             and (e.file, e.line, e.cls) == (last.file, last.line, last.cls)]
    if again:
        way.again = 2 if any(e.kind in ("switch", "length", "offset", "reads") for e in events[:again[-1]]) else 1
        events = [e for k, e in enumerate(events) if k not in again]
    moves = [k for k, e in enumerate(events) if e.kind == "move"]
    first, end = (moves[0], moves[-1] + 1) if moves else (len(events), len(events))
    stands = {"a": 1, "b": 1, "c": 1}                  # where each rotary axis stands: Laid.hidden's numbers
    at_code = {}                                       # the text's type at a code that is laid apart from its switches

    def zone(a, b, still):
        """still: no move is among these entries and the tool stands where the record's vertex before is."""
        changed = reasons = False
        for e in events[a:b]:
            if e.kind == "switch":
                way.mark |= (0 if e.optional else 1) | (2 if e.optional or e.type is None else 0)
                if not e.optional and e.type is not None:
                    way.through.append(e.type)
                if e.type != state[0] or e.type is None:
                    if not still or (changed and reasons):       # not at the vertex before, or with a reason
                        if way.hidden is None:                   # between two changes there
                            way.hidden, way.via = [0, 0, 0], state[0]
                            way.mid, way.after = way.after, None
                            way.harm[1:] = way.harm[2], None
                        way.hidden = [max(h, stands[l]) for h, l in zip(way.hidden, "abc")]
                        if e.type is None or state[0] is None:   # to or from a type the text does not tell
                            way.hidden = [2, 2, 2]
                        way.ahead |= way.pre
                        way.pre = set()
                    state[:] = e.type, e.why
                    way.switch = e.at[1]
                    changed, reasons = True, False
                continue
            if e.kind == "length":
                way.apart = way.apart or way.late
                way.code = [2, 2, 2] if way.apart else [stands[l] for l in "abc"]
                way.behind, way.back, way.late = set(), set(), False
                way.types.add(at_code.get(id(e), state[0]))
                continue
            reason = None
            if e.kind == "move":
                reason = _own(e)[1]
                sure = not e.recorded and not e.optional
                (way.pre if sure and reason is None else way.doubt).update(a for a in "xyz" if a in e.words)
                if way.code is not None:
                    way.late = True
                    way.back.update(e.rotary)
                    if sure and reason is None:
                        way.behind.update(a for a in "xyz" if a in e.words)
                for l in e.rotary:
                    stands[l] = 0 if sure and l in e.zero else 2
                way.turned = way.turned or bool(e.rotary)
            elif e.kind == "reads":
                reason = WHY_READ
            elif e.kind == "offset":
                reason = e.what
            if reason is not None:
                reasons = True
                k = 0 if still and not changed else 2
                if k == 0:
                    way.before = _worse(way.before, reason)
                else:
                    way.after = _worse(way.after, reason)
                if not e.safe:
                    way.harm[k] = _worse(way.harm[k], reason)

    zone(0, first, True)
    zone(first, end, False)
    rest = []
    if point and moves:
        tail, t = events[end:], state[0]
        for e in tail:                                 # a tool offset code behind the last move is this record's,
            if e.kind == "switch":                     # a switch there the next way's
                t = e.type
            elif e.kind == "length":
                at_code[id(e)] = t
        rest = [e for e in tail if e.kind != "length"]
        events[end:] = [e for e in tail if e.kind == "length"]
        zone(end, len(events), False)
    else:
        zone(end, len(events), not moves)              # behind moves, with no vertex to stand at: hidden
    if stray and moves and way.switch:
        way.hidden, way.via = [2, 2, 2], None
    return way, rest


def lay(scan, lines, kinds, types=None, moves=None):
    """Give every vertex of the preview's record the type its line was walked under (design-model 4.3), and
    what the program did on the way to it (Laid).

    lines, kinds    the record's per-vertex line numbers and kinds (0 traverse, 1 feed, 2 arc, 3 jump, 4 dwell,
                    5 tool change)
    types           types[number] -> "TIP" / "SLIDES" (the machine's table); None leaves modes = numbers
    moves           the number of the program move each vertex belongs to (kmotion_machine.move_numbers).
                    Without it neighbours with one line and one kind are taken as one move, and a line that
                    runs twice in a row (a subroutine of one move called again, with a switch between) is not
                    told from a move the renderer cut in pieces
    """
    n = len(lines)
    out = Laid(n)
    entries = list(scan.entries)                       # its own list: an entry may be replaced below (an M61's traverses)
    drawn = (TRAVERSE, FEED, ARC)
    p, cur, at, prev = 0, -1, -1, -1                   # the next entry; the drawn vertex's and the last entry matched
    lost = kept = None
    state = [scan.start_type, None]                    # the type in force at the record vertex matched last
    rest, stray = [], False
    typed = [False] * n
    run = [0, -1]                                      # the vertices of the move matched last

    def joined(way):
        for w in range(run[0], run[1] + 1):
            out.joined[w] = max(out.joined[w], way.again)

    for v in range(n):
        k = int(kinds[v])
        if k == JUMP:
            continue
        if k not in drawn:                             # a dwell or tool change record: the entry of its line, if the
            if lost or kept is not None or lines[v] <= (1 if scan.percent else 0):    # text has it (line 0, and 1
                continue                               # where line 1 is "%": the GUI's own codes in front)
            hit = _search(entries, scan.loops, p, at, int(lines[v]), k, True)
            if hit is None or any(entries[i].kind == "move" and entries[i].recorded and not entries[i].optional
                                  for i in hit[1][:-1]):
                stray = True
                continue
            way, rest = _way(rest + [entries[i] for i in hit[1][:-1]], state, True, entries[cur] if cur >= 0 else None, stray)
            joined(way)
            way.put(out, v)
            out.numbers[v], out.why[v] = state
            typed[v], stray = True, False
            at, p = hit[0], hit[0] + 1
            if entries[at].what == "M61":              # the preview of this tree keeps a record of an M61: its renderer
                for j in range(p, len(entries)):       # then draws no traverse until the next feed, as behind an M6
                    e = entries[j]
                    if e.kind == "move" and e.cls != TRAVERSE:
                        break
                    if e.kind == "move" and e.recorded:
                        entries[j] = copy.copy(e)
                        entries[j].recorded = False
            continue
        if lost:
            out.numbers[v], out.why[v] = None, lost
            typed[v] = True
            prev = v
            continue
        if kept is None and not (cur >= 0 and prev == v - 1 and lines[v] == lines[v - 1] and int(kinds[v - 1]) == k
                                 and (moves is None or moves[v] == moves[v - 1])):
            hit = _search(entries, scan.loops, p, at, int(lines[v]), k)
            if hit is None:
                if any(e.kind == "switch" for e in entries[p:]):
                    lost = WHY_TEXT
                    out.notes.append("vertex %d (line %d) has no line in the text, and a switch is still ahead: "
                                     "the vertices from there on are not known" % (v, lines[v]))
                    out.numbers[v], out.why[v] = None, lost
                    typed[v] = True
                    prev = v
                    continue
                kept = True
                out.notes.append("vertex %d (line %d) has no line in the text; no switch is ahead, the type in force "
                                 "is kept to the end" % (v, lines[v]))
            else:
                j, passed = hit
                last = entries[cur] if cur >= 0 else None
                events = rest + [entries[i] for i in passed[:-1]]
                if v > 0 and int(kinds[v - 1]) == JUMP:
                    way, events = _way(events, state, True, last, stray)
                    joined(way)
                    way.put(out, v - 1)
                    out.numbers[v - 1], out.why[v - 1] = state
                    typed[v - 1], stray = True, False
                way, rest = _way(events, state, False, last, stray)
                joined(way)
                rest, stray, run[0] = [], False, v
                e = entries[j]
                out.own[v], reason = _own(e)
                way.after = _worse(way.after, reason)
                if not e.safe:
                    way.harm[2] = _worse(way.harm[2], reason)
                way.put(out, v)
                cur, at, p = j, j, j + 1
                state = [e.type, e.why]
        elif cur >= 0 and kept is None:
            out.own[v], out.after[v] = _own(entries[cur])
            out.harm[v] = (None, None, None if entries[cur].safe else out.after[v])
        if kept is not None:
            out.doubt[v] = (True, True, True)          # what such a line words is not known
        if cur >= 0:
            e = entries[cur]
            out.numbers[v], out.why[v] = e.type, e.why
            out.entry[v] = cur if kept is None else -1
            run[1] = v
        else:
            out.numbers[v] = scan.start_type
        typed[v] = True
        prev = v
    # the records left: a jump takes the vertex after it, a dwell or a tool change the drawn vertex before
    nxt = None
    for v in range(n - 1, -1, -1):
        if int(kinds[v]) in drawn:
            nxt = v
        elif int(kinds[v]) == JUMP and not typed[v] and nxt is not None:
            out.numbers[v], out.why[v] = out.numbers[nxt], out.why[nxt]
            typed[v] = True
    before = None
    for v in range(n):
        if int(kinds[v]) in drawn:
            before = v
        elif not typed[v]:
            out.numbers[v], out.why[v] = ((out.numbers[before], out.why[before]) if before is not None
                                          else (scan.start_type, None))
    for v in range(n):
        t = out.numbers[v]
        if types is None:
            out.modes[v] = t
        else:
            out.modes[v] = types[t] if t is not None and 0 <= t < len(types) and types[t] else "UNKNOWN"
    _messages(out, lines)
    return out


def _search(entries, loops, p, cur, line, kind, mark=False):
    """The next entry with this line and kind that the renderer draws (mark: keeps a record of): from p on;
    inside a loop the text cannot count, the body's entries from its top as well before the entries after the
    loop.  -> (index, passed)."""
    def fits(e):
        if mark:
            return e.kind == "mark" and e.line == line and e.cls == kind
        return e.kind == "move" and e.recorded and e.line == line and (e.cls is None or e.cls == kind)

    loop = None
    for a, b in loops:
        if a <= cur < b and (loop is None or b - a < loop[1] - loop[0]):
            loop = (a, b)
    if loop is None:
        order = [range(p, len(entries))]
    else:
        a, b = loop
        order = [range(p, b), range(a, min(p, b)), range(max(b, p), len(entries))]
    passed = []
    for rng in order:
        for j in rng:
            passed.append(j)
            if fits(entries[j]):
                return j, passed
    return None


def _messages(out, lines):
    """Message 4: the stretches whose type is not known, each with its lines and its reason."""
    n = len(lines)
    v = 0
    while v < n:
        if out.numbers[v] is not None:
            v += 1
            continue
        why = out.why[v]
        w = v
        while w + 1 < n and out.numbers[w + 1] is None and out.why[w + 1] == why:
            w += 1
        span = "%d" % lines[v] if lines[v] == lines[w] else "%d to %d" % (lines[v], lines[w])
        out.messages.append((4, span, why or WHY_TEXT))
        v = w + 1
