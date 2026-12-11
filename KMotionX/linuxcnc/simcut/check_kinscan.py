#!/usr/bin/env python3
"""check_kinscan.py - the scan of a program's text for changes of the kinematics type (kmotion_kinscan.py).

Standard library only; no LinuxCNC.  The references never come from the module: the switch lines are read
from LinuxCNC's sample programs by hand; the record is the one AXIS had of xyzac_switchkins.ngc; the types are
the ones the running machine showed on each line (the live probe's table) and the numbers LinuxCNC's own
preview interpreters printed at the debug lines of the probe's item6_test.ngc (master and the dev tree).
The made-up programs under tests/kinscan/made carry their expected lines in this file, worked by hand, and so do
the small programs of the last part (what a review of the scan found): their records are written as LinuxCNC's
renderer makes them, their entries and the facts of every vertex's way are read from the text by hand.
What the stale X Y Z of a preview mean for the cut (design 4.4, rule 6) is kmotion_machine's to say, with the
model's own numbers: check_poses.py part 4 tests that, on tests/kinscan/made/incremental.ngc too.
Every comparison has a twin with a deliberate mistake that must fail.  tests/kinscan/SOURCES.txt says
where every file comes from."""
import lzma
import os
import shutil
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import kmotion_kinscan as ks  # noqa: E402

T = os.path.join(HERE, "tests", "kinscan")
TRT_INI = os.path.join(T, "trt", "xyzac-trt.ini")
TDR_INI = os.path.join(T, "tdr", "xyzab-tdr.ini")
# xyzac-trt-kins sparm=identityfirst: type 0 identity (KINSTYPE_MACHINE, G13.1), type 1 the tip (PRIMARY, G43.4)
TRT = dict(g13_type=0, tip_type=1, g434=True)
TRT_TYPES = ("SLIDES", "TIP")

failures = []


def check(name, ok, detail=""):
    print("%s  %s%s" % ("ok  " if ok else "FAIL", name, "" if ok or not detail else "\n        " + str(detail)))
    if not ok:
        failures.append(name)


def twin(name, ok):
    """A comparison with a deliberate mistake: it must fail."""
    print("%s  twin: %s" % ("ok  " if not ok else "FAIL", name))
    if ok:
        failures.append("twin: " + name)


def record(name):
    """A record kept as runs (line kind count rotaries...) -> lines, kinds, turned (per vertex)."""
    lines, kinds, turned = [], [], []
    with open(os.path.join(T, name)) as f:
        for row in f:
            if row.startswith("#") or not row.strip():
                continue
            a = row.split()
            l, k, c = int(a[0]), int(a[1]), int(a[2])
            t = any(abs(float(x)) > 1e-9 for x in a[3:])
            lines += [l] * c
            kinds += [k] * c
            turned += [t] * c
    return lines, kinds, turned


def made(runs):
    """A hand-made record: [(line, kind, count, turned)] -> lines, kinds, turned."""
    lines, kinds, turned = [], [], []
    for l, k, c, t in runs:
        lines += [l] * c
        kinds += [k] * c
        turned += [t] * c
    return lines, kinds, turned


def per_line(lines, kinds, laid):
    """[(line, mode)] for every drawn run of the record, in order."""
    out = []
    for v in range(len(lines)):
        if kinds[v] in (0, 1, 2) and not (v and lines[v - 1] == lines[v] and kinds[v - 1] == kinds[v]):
            out.append((lines[v], laid.modes[v]))
    return out


def facts(laid, v):
    """What lay() says of the way to vertex v, the X Y Z as letters."""
    def w(three):
        return "".join(a for a, b in zip("xyz", three) if b)
    return dict(mode=laid.modes[v], own=w(laid.own[v]), pre=w(laid.pre[v]), ahead=w(laid.ahead[v]), doubt=w(laid.doubt[v]),
                before=laid.before[v], mid=laid.mid[v], after=laid.after[v], hidden=laid.hidden[v], via=laid.via[v],
                switch=laid.switch[v], mark=laid.mark[v])


def fits(laid, v, **want):
    """facts(laid, v) with every field not named at its empty value."""
    full = dict(mode="SLIDES", own="", pre="", ahead="", doubt="", before=None, mid=None, after=None, hidden=None,
                via=None, switch=0, mark=0)
    full.update(want)
    return facts(laid, v) == full


def switch_sites(sc):
    return [(os.path.basename(e.at[0]), e.at[1], e.type) for e in sc.switches()]


# ---------------------------------------------------------------------- 1. the switches of LinuxCNC's samples
def samples():
    d = os.path.join(T, "trt", "demos")
    sw = "xyzac_switchkins_sub.ngc"
    expect = [(sw, 15, 0)]
    for q in (22, 29, 36, 43):
        expect += [("helix_ac.ngc", 12, 0), ("helix_ac.ngc", 15, 1), ("helix_ac.ngc", 18, 0), ("helix_ac.ngc", 21, 1),
                   (sw, q, 0)]
    sc = ks.scan(os.path.join(d, "xyzac_switchkins.ngc"), TRT_INI, start_type=0, **TRT)
    got = switch_sites(sc)
    check("xyzac_switchkins.ngc: the M428 / M429 of the sub file and helix_ac.ngc, 21 switches", got == expect, got)
    check("xyzac_switchkins.ngc: the G12.1 / G13.1 are line 5 of 428remap.ngc / 429remap.ngc",
          [(os.path.basename(e.file), e.line) for e in sc.switches()] ==
          [("429remap.ngc" if t == 0 else "428remap.ngc", 5) for f, l, t in expect])
    check("xyzac_switchkins.ngc: nothing not known, the start does not matter", not sc.unknown and not sc.start_matters,
          (sc.unknown, sc.notes))
    twin("without the ini file's REMAP lines the switches are found",
         switch_sites(ks.scan(os.path.join(d, "xyzac_switchkins.ngc"), None, **TRT)) == expect)

    t1 = "xyzac_switchkins_test_1.ngc"
    cases = [
        (t1, [(4, 0), (9, 1), (12, 0), (17, 1), (20, 0), (25, 1), (28, 0), (33, 1), (35, 0)]),
        ("xyzac_switchkins_test_2.ngc", [(4, 0), (11, 1), (46, 0)]),
        ("xyzac_switchkins_test_3.ngc", [(2, 0), (8, 1), (13, 0)]),
    ]
    for name, want in cases:
        sc = ks.scan(os.path.join(d, name), TRT_INI, start_type=0, **TRT)
        got = [(l, t) for f, l, t in switch_sites(sc)]
        check("%s: switches on lines %s" % (name, " ".join("%d" % l for l, t in want)),
              got == want and not sc.unknown, (got, sc.unknown))
    # the switch moves on a line: in test_2 the moves from line 12 to 44 are under the tip type
    sc = ks.scan(os.path.join(d, "xyzac_switchkins_test_2.ngc"), TRT_INI, start_type=0, **TRT)
    moves = [(e.line, e.type) for e in sc.entries if e.kind == "move"]
    check("xyzac_switchkins_test_2.ngc: lines 12..44 tip type, the rest identity",
          all(t == (1 if 12 <= l <= 44 else 0) for l, t in moves) and len(moves) == 33, moves)

    tmp = tempfile.mkdtemp()
    try:
        boat = os.path.join(tmp, "boat-xyzac.ngc")
        with lzma.open(os.path.join(d, "boat-xyzac.ngc.xz")) as f, open(boat, "wb") as g:
            shutil.copyfileobj(f, g)
        sc = ks.scan(boat, TRT_INI, start_type=0, **TRT)
        got = [(l, t) for f, l, t in switch_sites(sc)]
        moves = [e for e in sc.entries if e.kind == "move"]
        check("boat-xyzac.ngc: M428 at line 2, M429 at 1879, every move between them under the tip type",
              got == [(2, 1), (1879, 0)] and not sc.start_matters and not sc.unknown
              and all(e.type == (1 if e.line < 1879 else 0) for e in moves) and len(moves) > 1500,
              (got, len(moves), sc.notes[:3]))
    finally:
        shutil.rmtree(tmp)

    sc = ks.scan(os.path.join(T, "tdr", "demos", "xyzab-tdr-demo.ngc"), TDR_INI, start_type=0,
                 g13_type=0, tip_type=1, g434=True)
    got = [(l, t) for f, l, t in switch_sites(sc)]
    moves = [(e.line, e.type, e.recorded) for e in sc.entries if e.kind == "move"]
    # line 12 is G43 H2: no switch, but no traverse is drawn after it until the feed of line 31
    check("xyzab-tdr-demo.ngc: m429 line 4, m428 line 14; the G43 of line 12 switches nothing",
          got == [(4, 0), (14, 1)] and not sc.unknown and all(t == (1 if l > 14 else 0) for l, t, r in moves)
          and [l for l, t, r in moves if not r] == [8, 15, 17, 19, 20, 21, 22, 23, 24, 25, 26, 27, 30], (got, moves))


# ---------------------------------------------------------------------- 2. the demo against the real record and run
def demo():
    sc = ks.scan(os.path.join(T, "trt", "demos", "xyzac_switchkins.ngc"), TRT_INI, start_type=0, **TRT)
    lines, kinds, turned = record("switchkins-record.txt")
    laid = ks.lay(sc, lines, kinds, TRT_TYPES)
    check("record: 1622 vertices", len(lines) == 1622)
    # the entries the record matched, in order, against the record's own moves (line and kind)
    matched = []
    for v in range(len(lines)):
        if laid.entry[v] >= 0 and (not matched or matched[-1] != laid.entry[v]):
            matched.append(laid.entry[v])
    rec_moves = [(lines[v], kinds[v]) for v in range(len(lines))
                 if kinds[v] in (0, 1, 2) and not (v and lines[v - 1] == lines[v] and kinds[v - 1] == kinds[v])]
    ent_moves = [(sc.entries[j].line, sc.entries[j].cls) for j in matched]
    check("the entry list fits the record line by line and kind by kind: 25 moves", ent_moves == rec_moves
          and len(ent_moves) == 25 and all(laid.entry[v] >= 0 for v in range(len(lines)) if kinds[v] in (0, 1, 2)),
          (ent_moves, rec_moves))
    recorded = [e for e in sc.entries if e.kind == "move" and e.recorded]
    check("every recorded move entry is matched once, in order", [sc.entries[j] for j in matched] == recorded)
    unrec = [(os.path.basename(e.file), e.line) for e in sc.entries if e.kind == "move" and not e.recorded]
    check("the four traverses in front of the first feed are marked not recorded",
          unrec == [("xyzac_switchkins_sub.ngc", 16), ("xyzac_switchkins_sub.ngc", 18), ("helix_ac.ngc", 13),
                    ("helix_ac.ngc", 16)], unrec)
    tip = sum(1 for m in laid.modes if m == "TIP")
    check("1567 vertices TIP, 55 SLIDES, no message", tip == 1567 and laid.modes.count("SLIDES") == 55
          and not laid.messages and not laid.notes, (tip, laid.messages, laid.notes))

    run = []
    with open(os.path.join(T, "switchkins-run.txt")) as f:
        for row in f:
            if row.startswith("#"):
                continue
            a = row.split()
            counts = dict(tuple(int(x) for x in p.split(":")) for p in a[1:])
            run.append((int(a[0]), max(counts, key=counts.get)))

    def against_run(modes_per_line):
        k, bad = 0, []
        for line, mode in modes_per_line:
            if line == 0:
                continue
            while k < len(run) and run[k][0] != line:
                k += 1
            if k == len(run):
                return ["line %d not in the run" % line]
            if TRT_TYPES[run[k][1]] != mode:
                bad.append((line, mode, TRT_TYPES[run[k][1]]))
            k += 1
        return bad

    bad = against_run(per_line(lines, kinds, laid))
    check("every move has the type the running machine had on its line (live probe, 29 stretches)", not bad, bad)
    swapped = ks.lay(sc, lines, kinds, ("TIP", "SLIDES"))
    twin("the types of the table swapped agree with the run", not against_run(per_line(lines, kinds, swapped)))
    wrong = ks.scan(os.path.join(T, "trt", "demos", "xyzac_switchkins.ngc"), TRT_INI, start_type=0,
                    g13_type=1, tip_type=0, g434=True)
    twin("G13.1 taken as type 1 (sparm=identityfirst missed) agrees with the run",
         not against_run(per_line(lines, kinds, ks.lay(wrong, lines, kinds, TRT_TYPES))))
    bare = ks.scan(os.path.join(T, "trt", "demos", "xyzac_switchkins.ngc"), None, start_type=0, **TRT)
    twin("a scan without the remaps agrees with the run",
         not against_run(per_line(lines, kinds, ks.lay(bare, lines, kinds, TRT_TYPES))))

    # What the program did on the way to a vertex, read by hand from xyzac_switchkins_sub.ngc and helix_ac.ngc.
    # Vertex 1 is the jump record in front of the first helix: the sub's lines 16 to 18 and the helix's 13 and 14
    # (G53 G0 X0Y0 Z A0 C0, G10 L20, G0 X Y Z, G0 X[#<_x> - r], G10 L20) run under the identity type, the M428 of
    # line 15 comes where the record has no vertex, with A and C at the machine's zero by that G53 move, and
    # behind it only line 16 turns A and C.
    v19, v20 = lines.index(19), lines.index(20)
    v23 = lines.index(23)
    ok = [fits(laid, 0),
          fits(laid, 1, mode="TIP", ahead="xyz", mid=ks.WHY_G10, hidden=(0, 1, 0), via=0, switch=15, mark=1),
          fits(laid, 2, mode="TIP", own="z"),
          fits(laid, v19, own="xyz", switch=18, mark=1),
          fits(laid, v20, own="x", before=ks.WHY_READ),
          fits(laid, v23, own="xyz", switch=22, mark=1),
          fits(laid, v23 + 1, own="xyz", before=ks.WHY_G10),            # line 25 of the sub, behind its G10 L20
          fits(laid, v23 + 2, own="x", before=ks.WHY_READ, mark=1),     # helix line 13, behind an M429 that changes nothing
          fits(laid, v23 + 3, mode="TIP", before=ks.WHY_G10, switch=15, mark=1)]
    check("the way to the vertices around the first two quadrants: what was worded, read and offset, and where "
          "the type changed", all(ok) and laid.turned[1] and not laid.turned[v19], (ok, facts(laid, 1)))
    twin("the hidden M428 of the first quadrant found with A as at the vertex before",
         fits(laid, 1, mode="TIP", ahead="xyz", mid=ks.WHY_G10, hidden=(1, 1, 0), via=0, switch=15, mark=1))
    twin("line 20's read of #<_x> missed", fits(laid, v20, own="x"))

    # 4.3 rule 4: a vertex whose line the text does not have
    lines2 = list(lines)
    v19 = lines.index(19)
    for v in range(v19, v19 + 10):
        lines2[v] = 99
    laid2 = ks.lay(sc, lines2, kinds, TRT_TYPES)
    check("a vertex the text does not know with switches still ahead: UNKNOWN from there on",
          all(m == "UNKNOWN" for m in laid2.modes[v19:]) and laid2.modes[v19 - 1] == "TIP"
          and laid2.messages == [(4, "99 to 44", ks.WHY_TEXT)], (laid2.messages, laid2.notes))
    lines3, kinds3 = list(lines) + [99], list(kinds) + [0]          # a traverse after the last line of the text
    last = len(lines)
    laid3 = ks.lay(sc, lines3, kinds3, TRT_TYPES)
    check("the same with no switch ahead: the type in force is kept", laid3.modes[last] == "SLIDES"
          and not laid3.messages and laid3.notes, laid3.notes)


# ---------------------------------------------------------------------- 3. the probe's program: the interpreters' numbers
def probe():
    # (debug, ... #<_kins_type>) of item6_test.ngc as master's and the dev tree's preview printed them
    # (dist/5axis/harness/live/item6-master.callbacks.txt, item6-dev.callbacks.txt; the same in both)
    printed = [(6, 0), (10, 1), (12, 1), (14, 0), (17, 1), (22, 0), (26, 0), (29, 1), (32, 0), (37, 0), (45, 2)]
    prog = os.path.join(T, "probe", "item6_test.ngc")

    def at_lines(sc):
        out = []
        for line, _ in printed:
            before = [e for e in sc.entries if e.site < line]
            out.append((line, before[-1].type if before else sc.start_type))
        return out

    sc = ks.scan(prog, TRT_INI, start_type=0, **TRT)
    check("item6_test.ngc: the type at each debug line is the number the interpreters printed",
          at_lines(sc) == printed and not sc.unknown, at_lines(sc))
    twin("G13.1 taken as type 1 gives the printed numbers",
         at_lines(ks.scan(prog, TRT_INI, start_type=0, g13_type=1, tip_type=0, g434=True)) == printed)
    # the moves follow the debug lines in front of them; the loop of lines 38-39 runs twice
    want = [(4, "SLIDES"), (11, "TIP"), (15, "SLIDES"), (19, "TIP"), (23, "SLIDES"), (27, "SLIDES"), (30, "TIP"),
            (34, "SLIDES"), (38, "SLIDES"), (39, "SLIDES"), (38, "SLIDES"), (39, "SLIDES"), (43, "SLIDES"),
            (46, "UNKNOWN")]                          # type 2 of xyzac-trt-kins: neither tip nor slides
    for tree in ("master", "dev"):
        lines, kinds, turned = record("item6-%s-record.txt" % tree)
        laid = ks.lay(sc, lines, kinds, TRT_TYPES)
        got = per_line(lines, kinds, laid)
        got = [g for g in got if g[0] != 0]
        check("item6_test.ngc on %s's record: every move on the type of its line, the dwell and jumps too" % tree,
              got == want and all(laid.entry[v] >= 0 for v in range(len(lines)) if kinds[v] in (0, 1, 2))
              and laid.modes[lines.index(41)] == "SLIDES" and laid.modes[lines.index(27)] == "SLIDES"
              and laid.modes[lines.index(30) - 0] == "TIP", got)
    # item6c_test.ngc: the parse starts on the type the machine is on (master printed 1 there, the dev tree 0)
    prog_c = os.path.join(T, "probe", "item6c_test.ngc")
    for start in (1, 0):
        sc = ks.scan(prog_c, TRT_INI, start_type=start, **TRT)
        got = [(e.line, e.type) for e in sc.entries]
        check("item6c_test.ngc starting on type %d: line 4 on it, G13.1 at 5 -> 0, G12.1 P3 at 8 -> 3" % start,
              got == [(4, start), (5, 0), (7, 0), (8, 3), (10, 3)] and sc.start_matters, got)


# ---------------------------------------------------------------------- 4. what the text does not tell
def unknowns():
    d = os.path.join(T, "made")
    F, J = 1, 3

    def run(name, runs, want, messages, **kw):
        sc = ks.scan(os.path.join(d, name), TRT_INI, start_type=0, **dict(TRT, **kw.pop("scan", {})))
        lines, kinds, turned = made(runs)
        laid = ks.lay(sc, lines, kinds, TRT_TYPES)
        got = [g for g in per_line(lines, kinds, laid)]
        ok = got == want and laid.messages == messages
        return ok, (got, laid.messages, sc.notes)

    plain = [(2, J, 1, False), (2, F, 1, False)]
    ok, det = run("computed_p.ngc", plain + [(4, F, 1, False), (5, F, 1, False), (7, F, 1, False)],
                  [(2, "SLIDES"), (4, "UNKNOWN"), (5, "UNKNOWN"), (7, "SLIDES")], [(4, "4 to 5", ks.WHY_P)])
    check("G12.1 P#5399: UNKNOWN from line 4 to the M429, %r" % ks.WHY_P, ok, det)

    rec = plain + [(l, F, c, False) for l, c in ((5, 1), (7, 1), (9, 1), (13, 1), (17, 1), (19, 1), (17, 1), (19, 1),
                                                (21, 1), (23, 2), (26, 1), (28, 1))]
    want = [(2, "SLIDES"), (5, "UNKNOWN"), (7, "UNKNOWN"), (9, "SLIDES"), (13, "TIP"), (17, "TIP"), (19, "SLIDES"),
            (17, "TIP"), (19, "SLIDES"), (21, "SLIDES"), (23, "UNKNOWN"), (26, "UNKNOWN"), (28, "SLIDES")]
    ok, det = run("conditions.ngc", rec, want, [(4, "5 to 7", ks.WHY_COND), (4, "23 to 26", ks.WHY_COND)])
    check("a switch under an if the text cannot decide, and in a repeat it cannot count: UNKNOWN, %r; "
          "an if it can decide and a loop that ends on its own type: followed" % ks.WHY_COND, ok, det)

    # the rule switched off: a value the text does not set taken as 0, as if the walk knew it
    get = ks._Walk.get
    ks._Walk.get = lambda self, key: 0.0 if get(self, key) is None else get(self, key)
    try:
        twin("unset values taken as 0: G12.1 P#5399 gives the UNKNOWN stretch",
             run("computed_p.ngc", plain + [(4, F, 1, False), (5, F, 1, False), (7, F, 1, False)],
                 [(2, "SLIDES"), (4, "UNKNOWN"), (5, "UNKNOWN"), (7, "SLIDES")], [(4, "4 to 5", ks.WHY_P)])[0])
        twin("unset values taken as 0: the conditions give their UNKNOWN stretches", run("conditions.ngc", rec, want,
             [(4, "5 to 7", ks.WHY_COND), (4, "23 to 26", ks.WHY_COND)])[0])
    finally:
        ks._Walk.get = get

    ok, det = run("missing_file.ngc", plain + [(4, F, 1, False), (6, F, 1, False)],
                  [(2, "SLIDES"), (4, "UNKNOWN"), (6, "TIP")], [(4, "4", ks.WHY_FILE)])
    check("o<not_here> call: UNKNOWN from line 4 to the M428, %r" % ks.WHY_FILE, ok, det)

    rec = plain + [(4, F, 10, True)] + [(l, F, 1, True) for l in (6, 7, 8, 9, 10)] + [(12, F, 10, False),
                                                                                     (14, F, 1, False), (15, F, 1, False)]
    want = [(2, "SLIDES"), (4, "TIP"), (6, "UNKNOWN"), (7, "UNKNOWN"), (8, "UNKNOWN"), (9, "UNKNOWN"), (10, "SLIDES"),
            (12, "TIP"), (14, "SLIDES"), (15, "SLIDES")]
    # design 4.4 rule 6 is the machine model's to apply (check_poses.py part 4 does, on this file too): the scan
    # gives every vertex its type and says where the preview's own X Y Z feed into the program
    want = [(2, "SLIDES"), (4, "TIP"), (6, "SLIDES"), (7, "SLIDES"), (8, "SLIDES"), (9, "SLIDES"), (10, "SLIDES"),
            (12, "TIP"), (14, "SLIDES"), (15, "SLIDES")]
    ok, det = run("incremental.ngc", rec, want, [])
    check("incremental.ngc: every move on the type of its line, no message", ok, det)
    twin("incremental.ngc with lines 6 to 9 given as UNKNOWN by the scan itself",
         run("incremental.ngc", rec, [(l, "UNKNOWN" if 6 <= l <= 9 else m) for l, m in want], [])[0])
    sc = ks.scan(os.path.join(d, "incremental.ngc"), TRT_INI, start_type=0, **TRT)
    lines, kinds, _ = made(rec)

    def inc_facts(scan):
        laid = ks.lay(scan, lines, kinds, TRT_TYPES)
        return [fits(laid, lines.index(6), after=ks.WHY_INC, switch=5, mark=1), fits(laid, lines.index(7), after=ks.WHY_INC),
                fits(laid, lines.index(8), own="xy"), fits(laid, lines.index(9), own="xyz"), fits(laid, lines.index(10), own="x"),
                fits(laid, lines.index(12), mode="TIP", own="xyz", switch=11, mark=1),
                fits(laid, lines.index(14), after=ks.WHY_INC, switch=13, mark=1), fits(laid, lines.index(15), own="xyz")]

    check("incremental.ngc: lines 6, 7 and 14 are told as incremental moves behind the change of lines 5 and 13, "
          "and which of X Y Z the absolute ones word", all(inc_facts(sc)), inc_facts(sc))
    tmp = tempfile.mkdtemp()
    try:
        with open(os.path.join(d, "incremental.ngc")) as f, open(os.path.join(tmp, "incremental.ngc"), "w") as g:
            g.write(f.read().replace("G91 G1 X5", "G90 G1 X5"))
        twin("the same with line 6 written in G90", all(inc_facts(ks.scan(os.path.join(tmp, "incremental.ngc"), TRT_INI,
                                                                           start_type=0, **TRT))))
    finally:
        shutil.rmtree(tmp)

    rec = plain + [(4, J, 1, False), (4, F, 1, False), (6, J, 1, False), (6, F, 1, False), (8, J, 1, False),
                   (8, F, 1, False), (10, J, 1, False), (10, F, 1, False)]
    ok, det = run("g43_4.ngc", rec, [(2, "SLIDES"), (4, "TIP"), (6, "TIP"), (8, "TIP"), (10, "SLIDES")], [])
    check("master: G43.4 to the tip type, G43.1 no switch, G49 after G43.4 back to identity", ok, det)
    ok, det = run("g43_4.ngc", rec, [(2, "SLIDES"), (4, "SLIDES"), (6, "SLIDES"), (8, "SLIDES"), (10, "SLIDES")], [],
                  scan=dict(g434=False))
    check("a 2.10 without stat.kins_type: G43.4 switches nothing", ok, det)
    ok, det = run("g43_4.ngc", rec, [(2, "SLIDES"), (4, "TIP"), (6, "TIP"), (8, "TIP"), (10, "SLIDES")], [],
                  scan=dict(g434=False))
    twin("G43.4 counted where the status has no kins_type", ok)


def expressions():
    """The values the text fixes, as LinuxCNC's sample remap bodies use them."""
    tmp = tempfile.mkdtemp()
    try:
        prog = os.path.join(tmp, "e.ngc")
        with open(prog, "w") as f:
            f.write("#<k> = [2 * 3 - 5]\nG12.1 P#<k>\n#100 = [#<k> + 1 MOD 2]\nG12.1 P[#100 EQ 2]\n"
                    "o1 if [[#<_task> EQ 1] AND [#<_kins_type> NE 7]]\nM2\no1 endif\n"
                    "o2 if [#<_kins_type> EQ 1 OR #<_x> GT 0]\nG12.1 P0\no2 endif\nG12.1 P[fix[2.7] ** 2 / 4]\nM2\n")
        sc = ks.scan(prog, None, start_type=5, g13_type=0, tip_type=1)
        got = [(e.line, e.type) for e in sc.entries if e.kind == "switch"]
        check("expressions: a named parameter, MOD before +, EQ, AND with a known 0, OR with a known 1, FIX, **",
              got == [(2, 1), (4, 1), (9, 0), (11, 1)] and not sc.unknown, (got, sc.unknown, sc.notes))
    finally:
        shutil.rmtree(tmp)


# ---------------------------------------------------------------------- 5. what a review of the scan found
def review():
    """Small programs, their records as the renderer makes them (gcode_renderer.cc: a traverse in front of the
    first feed is not drawn, the first drawn move gets a jump record, G4 a dwell record), the expected
    entries and facts worked by hand from the text."""
    J, F, DWELL = ks.JUMP, ks.FEED, ks.DWELL
    tmp = tempfile.mkdtemp()

    def write(name, text):
        path = os.path.join(tmp, name)
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "w") as f:
            f.write(text)
        return path

    def laid_of(text, rec, moves=None):
        sc = ks.scan(write("p.ngc", text), TRT_INI, start_type=0, **TRT)
        return sc, ks.lay(sc, [r[0] for r in rec], [r[1] for r in rec], TRT_TYPES, moves=moves)

    try:
        # a read of the position on a line that only assigns: the value goes into the move of line 3
        text = "G21 G90 G1 F100 X0 Y0 Z0\n#<a> = #<_x>\nG1 X[#<a> + 1]\nM2\n"
        sc, laid = laid_of(text, [(1, J), (1, F), (3, F)])
        got = [(e.kind, e.line) for e in sc.entries]
        check("a line that only assigns #<_x> to a parameter is an entry \"reads\", and the move behind it is told so",
              got == [("move", 1), ("reads", 2), ("move", 3)] and fits(laid, 2, own="x", before=ks.WHY_READ), got)
        sc2, laid2 = laid_of(text.replace("#<_x>", "5"), [(1, J), (1, F), (3, F)])
        twin("the same with the parameter set to a number", fits(laid2, 2, own="x", before=ks.WHY_READ))

        # the interpreter looks for o<name> call in the ini file's folder, then PROGRAM_PREFIX, then
        # SUBROUTINE_PATH (rs274ngc_pre.cc, find_ngc_file)
        ini = write("cfg/m.ini", "[DISPLAY]\nPROGRAM_PREFIX = ../prefix\n[RS274NGC]\nSUBROUTINE_PATH = ../subs\n")
        for folder, code in (("prefix", "G12.1 P1"), ("subs", "G13.1")):
            write(folder + "/s.ngc", "o<s> sub\n%s\no<s> endsub\nM2\n" % code)
        main = write("else/q.ngc", "G21 G90 G1 F100 X0\no<s> call\nG1 X1\nM2\n")
        where = [(os.path.basename(os.path.dirname(e.file)), e.type) for e in ks.scan(main, ini, start_type=0, **TRT).switches()]
        check("o<s> call with s.ngc in PROGRAM_PREFIX and in SUBROUTINE_PATH: PROGRAM_PREFIX's is run", where == [("prefix", 1)], where)
        twin("SUBROUTINE_PATH's is run", where == [("subs", 0)])
        write("cfg/s.ngc", "o<s> sub\nG12.1 P2\no<s> endsub\nM2\n")
        where = [(os.path.basename(os.path.dirname(e.file)), e.type) for e in ks.scan(main, ini, start_type=0, **TRT).switches()]
        check("the same with s.ngc beside the ini file too: that one is run", where == [("cfg", 2)], where)

        # a dwell between a switch and the next move: its record stands under the new type, and the change
        # was made at the vertex in front of it
        sc, laid = laid_of("G21 G90 G1 F100 X0 Y0 Z0\nM428\nG4 P0.1\nG1 X1\nM2\n", [(1, J), (1, F), (3, DWELL), (4, F)])
        marks = [(e.kind, e.line, e.cls) for e in sc.entries if e.kind == "mark"]
        check("G4 is an entry \"mark\"; its dwell record takes the type the machine is on there",
              marks == [("mark", 3, DWELL)] and fits(laid, 2, mode="TIP", switch=2, mark=1) and fits(laid, 3, mode="TIP", own="x"),
              (marks, facts(laid, 2), facts(laid, 3)))
        twin("the dwell record under the type of the move before it", fits(laid, 2) and fits(laid, 3, mode="TIP", own="x", switch=2, mark=1))

        # traverses the renderer does not draw, a switch between them, one more in front of the feed: the jump
        # record stands where line 3 left the tool (tip type), the change of line 4 was made there
        sc, laid = laid_of("G21 G90 G0 X1 Y0 Z0\nM428\nG0 X2\nM429\nG1 X3 F100\nM2\n", [(5, J), (5, F)])
        check("a jump record takes the type behind the last move the record does not hold; a change between such "
              "moves is told as hidden, with what was worded in front of it and behind",
              fits(laid, 0, mode="TIP", pre="x", ahead="xyz", hidden=(1, 1, 1), via=0, switch=2, mark=1)
              and fits(laid, 1, own="x", switch=4, mark=1), (facts(laid, 0), facts(laid, 1)))
        twin("the jump record under the type of the drawn move behind it", fits(laid, 0, pre="x", ahead="xyz", switch=4, mark=1))

        # the same through a type the text does not tell: where the rotary axes stood at the changes is nothing to go by
        sc, laid = laid_of("G21 G90 G0 X1 Y0 Z0\nG12.1 P#5399\nG0 X2\nG12.1 P1\nG1 X3 F100\nM2\n", [(5, J), (5, F)])
        check("a hidden change to a type the text does not tell: the jump record stands under it (line 3 left the tool "
              "there), the feed is on the type of line 4, and the hidden change is told with every rotary axis not known",
              laid.modes == ["UNKNOWN", "TIP"] and laid.hidden[0] == (2, 2, 2) and laid.switch == [2, 4]
              and laid.messages == [(4, "5", ks.WHY_P)], (laid.modes, laid.hidden[0], laid.switch, laid.messages))
        sc, laid = laid_of("G21 G90 G0 X1 Y0 Z0\nG12.1 P0\nG0 X2\nG12.1 P1\nG1 X3 F100\nM2\n", [(5, J), (5, F)])
        twin("the same with a type the text tells in between", laid.hidden[0] == (2, 2, 2))

        # a subroutine of one move called twice with a switch between: two vertices with one line and kind
        write("one.ngc", "o<one> sub\nG1 X[#1]\no<one> endsub\nM2\n")
        text = "G21 G90 G1 F100 X0 Y0 Z0\no<one> call [1]\nM428\no<one> call [2]\nG1 Y1\nM2\n"
        rec = [(1, J), (1, F), (2, F), (2, F), (5, F)]
        sc, laid = laid_of(text, rec, moves=[0, 0, 1, 2, 3])
        check("a line that runs twice in a row with a switch between: with the moves numbered each run has its type",
              laid.modes == ["SLIDES", "SLIDES", "SLIDES", "TIP", "TIP"] and laid.switch[3] == 3, laid.modes)
        sc, laid = laid_of(text, rec)
        twin("the same without the numbers of the moves", laid.modes == ["SLIDES", "SLIDES", "SLIDES", "TIP", "TIP"])

        # which rotary axes a move leaves at the machine's zero for sure: G53 to a whole turn only
        sc, laid = laid_of("G21 G90 G53 G0 X0 Y0 Z0 A0 C360\nG53 G0 A90\nG0 A0\nG1 X1 F100\nM2\n", [(4, J), (4, F)])
        got = [(e.line, e.rotary, e.zero) for e in sc.entries if e.kind == "move"]
        check("G53 G0 A0 C360 leaves A and C at the machine's zero; G53 G0 A90 and G0 A0 (a work offset may lie on it) do not",
              got == [(1, "ac", "ac"), (2, "a", ""), (3, "a", ""), (4, "", "")], got)
        twin("G0 A0 without G53 taken as the machine's zero", got == [(1, "ac", "ac"), (2, "a", ""), (3, "a", "a"), (4, "", "")])
    finally:
        shutil.rmtree(tmp)


def review2():
    """What the review of build 2 found (dist/5axis/build2/review-numbers and review-code): the records as the
    renderer makes them (gcode_renderer.cc: a tool offset code moves its point by the offset and the traverses
    behind it are not drawn; a move that does not begin at the last vertex gets a jump record; LinuxCNC's
    interpreter has counted a first line "%" when the GUI's own codes run, rs274ngc_pre.cc open()), the
    expected facts worked by hand from each text."""
    J, F, TOOL = ks.JUMP, ks.FEED, ks.TOOL
    tmp = tempfile.mkdtemp()

    def write(name, text):
        path = os.path.join(tmp, name)
        with open(path, "w") as f:
            f.write(text)
        return path

    def laid_of(text, rec, moves=None, **how):
        sc = ks.scan(write("p.ngc", text), TRT_INI, start_type=0, **dict(TRT, **how))
        return sc, ks.lay(sc, [r[0] for r in rec], [r[1] for r in rec], TRT_TYPES, moves=moves)

    def code(laid, v):
        return laid.code[v], "".join(a for a, b in zip("xyz", laid.early[v]) if b), laid.late[v], laid.codetype[v]

    try:
        # ---- a tool offset code among traverses the record does not hold (numbers F1, F3, F4)
        text = "G21 G90 G0 X1 Y2 A30\nG43 H2 Z5\nG0 X3\nG1 Z1 F100\nM2\n"
        sc, laid = laid_of(text, [(4, J), (4, F)])
        got = [(e.kind, e.line) for e in sc.entries]
        check("G43 is an entry \"length\", in front of the move of its own line; the jump record's way has it: A as the "
              "traverses left it (none behind the code turns it), Y worded in front of the code only, a move behind it",
              got == [("move", 1), ("length", 2), ("move", 2), ("move", 3), ("move", 4)]
              and code(laid, 0) == ((3, 1, 1), "y", True, 0) and fits(laid, 0, pre="xyz"), (got, code(laid, 0), facts(laid, 0)))
        sc, laid = laid_of("G21 G90 G43 H2\nG0 X1 Y2 A30\nG0 X3 Z5\nG1 Z1 F100\nM2\n", [(4, J), (4, F)])
        twin("the same with the code in front of every traverse", code(laid, 0) == ((3, 1, 1), "y", True, 0))
        check("a code in front of every traverse stood where the vertex before stands; no axis was worded in front of it",
              code(laid, 0) == ((1, 1, 1), "", True, 0), code(laid, 0))
        sc, laid = laid_of("G21 G90 G0 X1 Y2 A30\nG43 H2 Z5\nG0 A40\nG1 Z1 F100\nM2\n", [(4, J), (4, F)])
        check("a traverse behind the code turns A: where A stood at the code is not known",
              code(laid, 0) == ((2, 1, 1), "xy", True, 0), code(laid, 0))
        sc, laid = laid_of("G21 G90 G0 X1 Y2 A30\nG43 H2\nG0 Z5\nG49\nG0 X3\nG1 Z1 F100\nM2\n", [(6, J), (6, F)])
        check("two codes with a move between them: where they stood is not told", code(laid, 0) == ((2, 2, 2), "yz", True, 0), code(laid, 0))
        # a code behind the last traverse is the jump record's own (the renderer gives the new offset to the next
        # vertex it writes), a switch there the next way's; the type the TEXT is on at the code is kept
        sc, laid = laid_of("G21 G90 G0 X1 Y2\nM428\nG43 H2\nM429\nG1 Z1 F100\nM2\n", [(5, J), (5, F)])
        check("a tool offset code behind the last traverse, between two switches: the jump record has the code (the text is "
              "on the tip type there) and stands under the type in front of the switches; the feed's way has the switches",
              code(laid, 0) == ((1, 1, 1), "xy", False, 1) and fits(laid, 0, pre="xy") and fits(laid, 1, own="z", switch=4, mark=1)
              and laid.code[1] is None, (code(laid, 0), facts(laid, 0), facts(laid, 1)))
        twin("the code laid on the feed's way", laid.code[0] is None and laid.code[1] is not None)

        # ---- the GUI's own tool change in front of a program whose first line is "%" (demos-found 2)
        text = "%\nG21 G90\nM428\nG0 Z5\nT4 M6\nG0 X1 Y2\nG1 Z1 F100\n%\n"
        rec = [(1, TOOL), (5, TOOL), (7, J), (7, F)]
        sc, laid = laid_of(text, rec)
        check("a program that begins with \"%\": the tool change record of the GUI's own codes carries line 1 and is none "
              "of the program's; the change of line 3 was made where the machine stood",
              sc.percent and laid.hidden == [None] * 4 and fits(laid, 1, mode="TIP", pre="z", switch=3, mark=1)
              and fits(laid, 2, mode="TIP", pre="xy"), (sc.percent, laid.hidden, facts(laid, 1), facts(laid, 2)))
        sc, laid = laid_of(text, [(2, TOOL)] + rec[1:])
        twin("the same with a tool change record on line 2, which has no tool change", laid.hidden == [None] * 4)

        # ---- block delete (numbers F5): interp_read.cc read_text - with the switch on, a line that begins with
        # "/" is an empty line; AXIS starts with it on, and the preview's parse takes the status's switch
        text = "G21 G90 G1 F100 X0 Y0 Z0\n/G12.1 P1\nG1 X1\n/G1 Y5\nG1 X2\nM2\n"
        on = ks.scan(write("p.ngc", text), TRT_INI, start_type=0, block_delete=True, **TRT)
        off = ks.scan(write("p.ngc", text), TRT_INI, start_type=0, block_delete=False, **TRT)
        blind = ks.scan(write("p.ngc", text), TRT_INI, start_type=0, **TRT)
        moves = lambda sc: [(e.line, e.type, e.optional) for e in sc.entries if e.kind == "move"]      # noqa: E731
        check("block delete on: the lines that begin with \"/\" do not run: no switch, the moves of lines 1, 3 and 5 on type 0",
              not on.switches() and moves(on) == [(1, 0, False), (3, 0, False), (5, 0, False)], (switch_sites(on), moves(on)))
        check("block delete off: they run: the switch of line 2, lines 3 to 5 on type 1",
              [(e.line, e.type) for e in off.switches()] == [(2, 1)]
              and moves(off) == [(1, 0, False), (3, 1, False), (4, 1, False), (5, 1, False)], (switch_sites(off), moves(off)))
        twin("with block delete on the switch of line 2 is found", [(e.line, e.type) for e in on.switches()] == [(2, 1)])
        check("block delete not known: the type behind line 2 is not told (the reason says the slash), the move of line 4 may "
              "run or not", moves(blind) == [(1, 0, False), (3, None, False), (4, None, True), (5, None, False)]
              and [u[3] for u in blind.unknown] == [ks.WHY_SLASH], (moves(blind), blind.unknown))
        text = "G21 G90 G1 F100 X0 Y0 Z0\n/G1 Y5\nG1 X2\nM2\n"
        plain = ks.scan(write("p.ngc", text), TRT_INI, start_type=0, **TRT)
        check("block delete not known and no switch on such a line: every type is told", not plain.unknown
              and moves(plain) == [(1, 0, False), (2, 0, True), (3, 0, False)], (moves(plain), plain.unknown))

        # ---- a loop without a line in its body (code F7): every pass is counted
        keep, ks.LIMIT = ks.LIMIT, 3000
        try:
            for name, loop in (("while", "o100 while [1 EQ 1]\no100 endwhile"), ("repeat", "o100 repeat [2000000000]\no100 endrepeat"),
                               ("do", "o100 do\no100 while [1 EQ 1]")):
                sc = ks.scan(write("p.ngc", "G21 G90\n%s\nG1 F100 X1\nM2\n" % loop), TRT_INI, start_type=0, **TRT)
                check("a %s loop with an empty body that never ends: the walk stops at its limit" % name,
                      [u[3] for u in sc.unknown] == [ks.WHY_LONG], (sc.unknown, sc.notes))
            sc = ks.scan(write("p.ngc", "G21 G90\n#1 = 0\no100 while [#1 LT 5]\n#1 = [#1 + 1]\no100 endwhile\nG1 F100 X1\nM2\n"),
                         TRT_INI, start_type=0, **TRT)
            twin("a loop of five passes stops the walk", [u[3] for u in sc.unknown] == [ks.WHY_LONG])
        finally:
            ks.LIMIT = keep

        # ---- a line that runs twice in a row and is ONE move of the record (numbers F2, F2b): two turns of 100
        # degrees with one step fit the renderer's rule as one move of 200; two arcs of one line are one run of chords
        write("turn.ngc", "o<turn> sub\nG1 C[#1]\no<turn> endsub\nM2\n")
        text = "G21 G90 G1 F100 X0 Y0 Z0 C0\no<turn> call [100]\nM428\no<turn> call [200]\nG1 X1\nM2\n"
        rec = [(1, J), (1, F)] + [(2, F)] * 20 + [(5, F)]
        sc, laid = laid_of(text, rec, moves=[0, 0] + [1] * 20 + [2])
        check("two calls of a line as one move of the record, a switch between them: the move is told as joined with a change "
              "between its runs; the move behind it is on the new type",
              laid.joined == [0, 0] + [2] * 20 + [0] and laid.modes[-1] == "TIP" and laid.switch[-1] == 3, (laid.joined, laid.modes))
        sc, laid = laid_of(text, rec, moves=[0, 0] + [1] * 10 + [2] * 10 + [3])
        twin("the same where the record has the two calls as two moves", any(laid.joined))
        check("two moves of the record: each call has its type", laid.modes == ["SLIDES"] * 12 + ["TIP"] * 11, laid.modes)
        sc, laid = laid_of(text.replace("M428\n", ""), [(1, J), (1, F)] + [(2, F)] * 20 + [(4, F)], moves=[0, 0] + [1] * 20 + [2])
        check("the same without the switch: joined, nothing between the runs", laid.joined == [0, 0] + [1] * 20 + [0], laid.joined)

        # ---- one pass over a text that is too long to walk (code F1): can anything in it change the type?  Each text
        # read by hand against what LinuxCNC's interpreter takes for a line: blanks count nowhere, a comment is in
        # brackets or behind a semicolon, an o-word calls other text, sim.xyzac-trt remaps M428, M429 and M430
        def one(text, g434=False, cfg=TRT_INI):
            return ks.one_type(write("one.ngc", text), cfg, g434)
        nothing = ["G21 G90\nG1 X1 Y2 F100\n(a comment with o100, # and [1])\nG0 Z5 ; o100 call\nM2\n",
                   "%\nN10 G1 X1\n/N20 G1 Y1\nM30\n%\n", "G1 X12.1 Y13.1 Z43.4\nM4280\n", "G43.4 H1\nG1 X1\n"]
        something = ["G1 X1\ng 1 2 . 1 P1\n", "G1 X1\nG13.1\n", "G1 X1\nM428\n", "G1 X1\nm0429\n", "G1 X1\no100 if [1]\no100 endif\n",
                     "#1 = 5\nG1 X#1\n", "G1 X[1+1]\n", "G1 X1\nM98 P100\n", "G0 12.1\n", "G1 X1 (not closed\n", "G1 X1\nO<sub> CALL\n"]
        got = [one(t) for t in nothing], [one(t) for t in something]
        check("one pass over a text: plain words, comments, block numbers, the block delete slash and numbers that only look "
              "like a code change nothing; G12.1 with blanks in it, G13.1, a remapped M code, an o-word, a parameter, an "
              "expression, M98 and a comment that is not closed may", got == ([True] * len(nothing), [False] * len(something)), got)
        twin("a text with M428 passes as one that changes nothing", one("G1 X1\nM428\n"))
        check("G43.4 changes the type where the status has it (master) and not otherwise; without the ini file's remaps M428 "
              "is a code like any other; a file that is not there is a doubt",
              not one("G43.4 H1\nG1 X1\n", g434=True) and one("G43 H4\nG1 X43.4\n", g434=True) and one("G1 X1\nM428\n", cfg=None)
              and not ks.one_type(os.path.join(tmp, "none.ngc"), TRT_INI))
    finally:
        shutil.rmtree(tmp)


def build2c():
    """Build 2c.  R1: where the text itself makes the preview's X Y Z the machine's again in front of something
    its own X Y Z feed into (Entry.safe, Laid.harm).  The preview's interpreter is not synchronised at a change
    of the kinematics type (rs274ngc_pre.cc read_inputs clears the flag only; gcodemodule.cc SELECT_KINS_TYPE is
    empty) and an absolute move takes it to the number in the text in every axis it words (interp_find.cc,
    find_ends): the expected marks are worked from each text by that.  R2: linuxcnc-dev's preview keeps a tool
    change record of an M61 (its gcodemodule.cc, CHANGE_TOOL_NUMBER); master's keeps none."""
    J, F, TOOL = ks.JUMP, ks.FEED, ks.TOOL
    tmp = tempfile.mkdtemp()

    def scan_of(text, ini=TRT_INI, start=0, **how):
        path = os.path.join(tmp, "p.ngc")
        with open(path, "w") as f:
            f.write(text)
        return ks.scan(path, ini, start_type=start, **dict(TRT, **how))

    def marks(text, **how):
        """safe of every entry the preview's X Y Z feed into, in the text's order: "+" safe, "-" not."""
        return "".join("+" if e.safe else "-" for e in scan_of(text, **how).entries
                       if e.kind in ("offset", "reads") or (e.kind == "move" and ks._own(e)[1] is not None))

    try:
        # a feed, a change of type, then: what words X Y Z (%s), and an offset code, a read, an incremental move
        frame = "G21 G90\nG1 X1 Y1 Z1 F100\nG12.1 P1\n%s\n%s\nG1 X5 Y5 Z5\nM2\n"
        codes = ("G10 L20 P0 X0", "G92 X0", "G52 X1", "#1 = #<_x>", "#2 = #5421", "G91 G1 X1", "G81 X1 Y1 Z-1 R2 F50")
        worded = {"one line": "G1 X2 Y2 Z2", "three lines": "G0 X2\nG1 Y2\nG0 Z2", "G53": "G53 G0 X0 Y0 Z0",
                  "arc and feed": "G2 X2 Y2 I1 J0\nG1 Z2"}
        got = {(name, code): marks(frame % (words, code)) for name, words in worded.items() for code in codes}
        check("behind a change of type and absolute moves that word X, Y and Z (on one line, on three, by G53, by an arc "
              "and a feed) each of G10 L20, G92, G52, a read of #<_x>, a read of #5421, an incremental move and a canned "
              "cycle is safe (%d texts; the feed behind G91 is incremental too)" % len(got), all(v and set(v) == {"+"} for v in got.values()), got)
        not_worded = {"not worded": "(nothing)", "X and Y only": "G1 X2 Y2", "incrementally": "G91 G1 X2 Y2 Z2\nG90",
                      "under a condition": "o100 if [#5399 GT 0]\nG1 X2 Y2 Z2\no100 endif",
                      "in a loop the text cannot count": "o101 while [#5399 GT 0]\nG1 X2 Y2 Z2\no101 endwhile",
                      "worded in front of another change": "G1 X2 Y2 Z2\nG13.1", "worded in front of a tool change": "G1 X2 Y2 Z2\nT1 M6",
                      "worded in front of a probe": "G1 X2 Y2 Z2\nG38.2 Z-5 F10\nG1 Z2",
                      "X by a value read from the position": "G1 X[#<_x>+1] Y2 Z2",
                      "Z in front of a tool offset code on tip coordinates": "G1 Z2\nG43.1 Z5\nG1 X2 Y2"}
        got = {(name, code): marks(frame % (words, code)) for name, words in not_worded.items() for code in codes}
        check("... and none of them is where X Y Z are %s (%d texts)" % ("; ".join(not_worded), len(got)),
              all(v and v[-1] == "-" for v in got.values()), got)
        twin("a text that words only X and Y passes as one that words all three", marks(frame % ("G1 X2 Y2", codes[0])) == "+")
        # a tool offset code between the words: on the machine's frame it moves no axis by another
        late = "G21 G90\nG1 X1 Y1 Z1 F100\n%s\nG1 Z2\nG43.1 Z5\nG1 X2 Y2\nG10 L20 P0 X0\nG1 X5\nM2\n"
        check("a tool offset code between the words: safe behind a change to the machine's frame, not behind one to tip coordinates",
              marks(late % "G13.1", start=1) == "+" and marks(late % "G12.1 P1") == "-", (marks(late % "G13.1", start=1), marks(late % "G12.1 P1")))
        # G53 that does not word all three: a move of the slides on master with [RS274NGC] MACHINE_MOVES_IN_MACHINE_FRAME
        # off the machine's frame (interp_workplane.cc, machine_frame_codes: G53 is G53.5 there)
        ini = os.path.join(tmp, "frame.ini")
        with open(TRT_INI) as f:
            body = f.read()
        with open(ini, "w") as f:
            f.write(body.replace("[RS274NGC]", "[RS274NGC]\nMACHINE_MOVES_IN_MACHINE_FRAME = 1   # as the samples set it", 1))
        assert "MACHINE_MOVES_IN_MACHINE_FRAME" in open(ini).read() and ks.read_ini(ini)["machine_frame"] and not ks.read_ini(TRT_INI)["machine_frame"]
        part = frame % ("G1 X2 Y2\nG53 G0 Z0", codes[0])
        got = (marks(part, ini=ini), marks(part), marks(part, ini=ini, g434=False), marks(frame % ("G53 G0 X0 Y0 Z0", codes[0]), ini=ini),
               marks(part.replace("G12.1 P1", "G13.1"), ini=ini, start=1))
        check("X Y worded, then G53 G0 Z0: not safe where G53 moves the slides (master, the ini file's "
              "MACHINE_MOVES_IN_MACHINE_FRAME, on tip coordinates); safe without the setting, on a LinuxCNC without kins_type, "
              "with all three on the G53 line, and on the machine's frame (there the G53 move itself is one of the two marked)",
              got == ("--", "+", "+", "+", "+"), got)

        def g53(sc):
            return [(e.what, e.plain) for e in sc.entries if e.kind == "move" and e.g53]
        whole = frame % ("G53 G0 X0 Y0 Z0", codes[0])
        check("that G53 move has the reason '%s' where it moves the slides, and is a plain move elsewhere" % ks.WHY_G53,
              g53(scan_of(part, ini=ini)) == [(ks.WHY_G53, False)] and g53(scan_of(part)) == [(None, True)]
              and g53(scan_of(part, ini=ini, g434=False)) == [(None, True)] and g53(scan_of(whole, ini=ini)) == [(None, True)]
              and g53(scan_of(part.replace("G12.1 P1", "G13.1"), ini=ini, start=1)) == [(None, True)] and ks.WHY_G53 in ks.MESSAGE5)
        twin("a G53 move without the setting asked to have the reason", g53(scan_of(part)) == [(ks.WHY_G53, False)])
        # Laid: the fields of before hold every reason, harm only the ones that can do harm
        text = "G21 G90\nG1 X1 Y1 Z1 A30 F100\nG12.1 P1\nG1 X2 Y2 Z2\nG10 L20 P0 X0\nG1 X5\nG13.1\nG1 Y3\nG92 Y0\nG1 Y4\nM2\n"
        sc = scan_of(text)
        laid = ks.lay(sc, [2, 4, 6, 8, 10], [F] * 5, TRT_TYPES)
        got = [(laid.before[v], laid.mid[v], laid.after[v]) for v in range(5)], list(laid.harm)
        none = (None, None, None)
        check("the G10 L20 behind X Y Z worded (line 5) is in Laid.before of the next vertex as it was and not in Laid.harm; the "
              "G92 behind Y alone (line 9) is in both",
              got == ([none, none, (ks.WHY_G10, None, None), none, (ks.WHY_G92, None, None)],
                      [none, none, none, none, (ks.WHY_G92, None, None)]), got)
        # ---- R2: an M61 in the text
        text = "G21 G90\nG53 G0 X0 Y0 Z0\nM61 Q2 G43 H2\nG12.1 P1\nG0 X1 Y1 Z1\nG1 X2 F100\nM61 Q3\nG0 X3\nG0 Y3\nG1 X4\nM2\n"
        dev, master = scan_of(text, g434=False), scan_of(text)
        got = ([(e.line, e.cls, e.what) for e in dev.entries if e.kind == "mark"], [e for e in master.entries if e.kind == "mark"])
        check("an M61 is a mark of a tool change record where the status has no kins_type (linuxcnc-dev's preview keeps one), "
              "and none on master", got == ([(3, TOOL, "M61"), (7, TOOL, "M61")], []), got)
        # dev's record: the tool change records of lines 3 and 7, no traverse behind them until a feed (the renderer's
        # first_move_, gcode_renderer.cc ChangeTool); master's and an unpatched 2.10's: no such record, the traverses drawn
        rec_dev = [(3, TOOL), (6, J), (6, F), (7, TOOL), (10, J), (10, F)]
        rec_plain = [(6, J), (6, F), (8, 0), (9, 0), (10, F)]
        d = ks.lay(dev, [r[0] for r in rec_dev], [r[1] for r in rec_dev], TRT_TYPES)
        p = ks.lay(dev, [r[0] for r in rec_plain], [r[1] for r in rec_plain], TRT_TYPES)
        m = ks.lay(master, [r[0] for r in rec_plain], [r[1] for r in rec_plain], TRT_TYPES)
        got = (d.numbers, [d.hidden[v] for v in (1, 4)], fits(d, 4, mode="TIP", pre="xy"), d.switch[1], p.numbers, m.numbers, p.own[2:4], m.own[2:4],
               [e.recorded for e in dev.entries if e.kind == "move" and e.line in (8, 9)])
        check("laid on dev's record the M61 records have their lines: the change of type at line 4 is made at the first of them "
              "(not hidden), the traverses behind the second are moves the record does not hold; laid on a record without them "
              "(a LinuxCNC that keeps none) the traverses are the record's own, as on master; the scan itself is not altered",
              got == ([0, 1, 1, 1, 1, 1], [None, None], True, 4, [1, 1, 1, 1, 1], [1, 1, 1, 1, 1],
                      [(True, False, False), (False, True, False)], [(True, False, False), (False, True, False)], [True, True]), got)
        was = ks.lay(master, [r[0] for r in rec_dev], [r[1] for r in rec_dev], TRT_TYPES)
        twin("dev's record laid on a walk without the marks of M61 has the change of type in its place too",
             was.hidden[1] is None and was.numbers == d.numbers)
    finally:
        shutil.rmtree(tmp)


def main():
    for part in (samples, demo, probe, unknowns, expressions, review, review2, build2c):
        part()
    if failures:
        print("\n%d FAILED: %s" % (len(failures), "; ".join(failures)))
        return 1
    print("\ncheck_kinscan: all passed")
    return 0


if __name__ == "__main__":
    sys.exit(main())
