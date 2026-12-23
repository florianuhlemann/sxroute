#!/usr/bin/env python3
"""Adapter round trip for fixed copper, run with KiCad's Python:

  1. route the board with --keep none;
  2. lock the tracks and vias of every second net of the result;
  3. route that board again with --keep locked: every locked item must come back byte for byte (its s-expression
     in the .kicad_pcb file), and the open connections must not grow;
  negative control: route the same locked board with --keep none: the locked items are not kept.

usage: <KiCad python> test_keep.py <board.kicad_pcb> <work dir> [--bin sxroute]
The board's .kicad_pro / .kicad_dru (and router.json, if any) are copied next to the work files.
"""
import os
import re
import shutil
import subprocess
import sys

import pcbnew

HERE = os.path.dirname(os.path.abspath(__file__))
ADAPTER = next(p for p in (os.path.join(HERE, "..", "..", "board_route.py"), os.path.join(HERE, "..", "..", "kicad", "board_route.py"))
               if os.path.exists(p))


def blocks(path, locked_only=True):
    """top-level (segment / (arc / (via items of a .kicad_pcb, as text, the locked ones only"""
    s = open(path).read()
    out = []
    for m in re.finditer(r"\n\t\((segment|arc|via)\b", s):
        i, depth = m.start() + 2, 0
        for j in range(i, len(s)):
            if s[j] == "(":
                depth += 1
            elif s[j] == ")":
                depth -= 1
                if depth == 0:
                    break
        b = s[i:j + 1]
        if not locked_only or "(locked yes)" in b:
            out.append(b)
    return out


def route(src, dst, keep, binp):
    cmd = [sys.executable, ADAPTER, src, dst, "--keep", keep, "--retries", "0"]
    if binp:
        cmd += ["--bin", binp]
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode:
        sys.stderr.write(r.stdout[-3000:] + r.stderr[-3000:])
        raise SystemExit(f"adapter failed on {src}")
    m = re.search(r"unrouted pads (\d+)", r.stdout)
    return int(m.group(1)) if m else -1


def copy_rules(src, dst):
    sb, db = os.path.splitext(src)[0], os.path.splitext(dst)[0]
    for ext in (".kicad_pro", ".kicad_dru"):
        if os.path.exists(sb + ext):
            shutil.copy(sb + ext, db + ext)
    rj = os.path.join(os.path.dirname(os.path.abspath(src)), "router.json")
    if os.path.exists(rj) and os.path.dirname(os.path.abspath(dst)) != os.path.dirname(os.path.abspath(src)):
        shutil.copy(rj, os.path.join(os.path.dirname(os.path.abspath(dst)), "router.json"))


def main():
    board, work = sys.argv[1], sys.argv[2]
    binp = sys.argv[sys.argv.index("--bin") + 1] if "--bin" in sys.argv else None
    os.makedirs(work, exist_ok=True)
    src = os.path.join(work, "src.kicad_pcb")
    shutil.copy(board, src)
    copy_rules(board, src)
    r1 = os.path.join(work, "r1.kicad_pcb")
    open1 = route(src, r1, "none", binp)
    b = pcbnew.LoadBoard(r1)
    nets = sorted({t.GetNetname() for t in b.GetTracks() if t.GetNetname()})
    lock = set(nets[::2])
    n = 0
    for t in b.GetTracks():
        t.SetLocked(t.GetNetname() in lock)
        n += t.GetNetname() in lock
    in2 = os.path.join(work, "in2.kicad_pcb")
    b.Save(in2)
    copy_rules(src, in2)
    want = blocks(in2)
    out2 = os.path.join(work, "out2.kicad_pcb")
    open2 = route(in2, out2, "locked", binp)
    got = blocks(out2)
    missing = [x for x in want if x not in got]
    ctl = os.path.join(work, "ctl.kicad_pcb")
    route(in2, ctl, "none", binp)
    kept_ctl = [x for x in want if x in blocks(ctl, locked_only=False)]
    good = n > 0 and not missing and len(got) == len(want) and open2 <= open1 and len(kept_ctl) < len(want)
    print(f"locked {len(want)} items of {len(lock)} nets; back byte for byte: {len(want) - len(missing)}/{len(want)}; "
          f"open connections {open1} -> {open2}; control --keep none keeps {len(kept_ctl)}/{len(want)}: "
          f"{'PASS' if good else 'FAIL'}")
    sys.exit(0 if good else 1)


if __name__ == "__main__":
    main()
