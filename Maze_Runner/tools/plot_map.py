"""Draws the robot's maps from the run log saved in EEPROM (lib/EventLog).

Reads the newest "=== SAVED LOG" block in tools/serial_log.txt (tools/dump_log.ps1 puts it there)
and saves one picture per mapped maze to tools/map.png, then opens it.

    python tools/plot_map.py              (newest saved log)
    python tools/plot_map.py --no-open    (just save the picture)

What it shows, per maze (4x4 stage 1, 9x9 stage 3):
  - walls the robot mapped (thick black), cells it visited (grey), not visited (white)
  - the path it drove, numbered in order (blue), start S (green), goal / special cell G (gold)
  - w<cm>: white floor under the IR array on the way into that cell (orange; black maze ~0)
  - odd: a side distance of 6-20 cm in that cell (robot off the cell centre?) (red edge)
  - events: dead ends, exits blocked, stops, the special / white cell
"""
import os
import re
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
LOG = os.path.join(HERE, "serial_log.txt")
OUT = os.path.join(HERE, "map.png")

RE_CELL = re.compile(r"^c(\d+),(\d+)([NESW])(.*)$")
RE_MAP = re.compile(r"^map (\d+)x\d+ S(\d+),(\d+)(?: G(\d+),(\d+))?")
RE_ROW = re.compile(r"^([0-9a-f.]+)\s*$")
RE_SPECIAL = re.compile(r"^\*\*\* SPECIAL CELL.*? at (\d+),(\d+)")
RE_WHITE = re.compile(r"^\*\*\* WHITE CELL at (\d+),(\d+)")
RE_STAGE = re.compile(r"^STAGE (\d)")
DIRS = "NESW"


def newest_saved_log(path):
    with open(path, encoding="utf-8", errors="replace") as f:
        lines = f.read().splitlines()
    start = None
    for i, line in enumerate(lines):
        if "=== SAVED LOG" in line:
            start = i
    if start is None:
        sys.exit("No saved log in serial_log.txt: run  powershell -File tools\\dump_log.ps1  first")
    block = []
    for line in lines[start + 1:]:
        if "END SAVED LOG" in line:
            break
        block.append(line)
    return block


class Segment:
    """One mapping run (cells driven + the map printed at its end)."""

    def __init__(self, title):
        self.title = title
        self.path = []          # (x, y, heading, t, extras)
        self.events = []        # (x, y, text)
        self.size = None
        self.start = None
        self.goal = None
        self.rows = []          # map rows, top first
        self.special = None
        self.white = None
        self.summary = ""


def split_ts(line):
    """'[12] text' -> (12, 'text'); lines written before the hand signal have no time."""
    m = re.match(r"^\[(\d+)\] ?(.*)$", line)
    return (int(m.group(1)), m.group(2)) if m else (None, line.strip())


def parse(block):
    segs = []
    cur = None
    reading_rows = 0
    for raw in block:
        t, line = split_ts(raw)
        m = RE_STAGE.match(line)
        if m:
            stage = m.group(1)
            if line.endswith("ok") or "ok," in line or "FAILED" in line:
                if cur is not None:
                    cur.summary += line + "   "
            elif stage in ("1", "3") and "result" not in line:
                cur = Segment("Stage 1: small maze" if stage == "1" else "Stage 3: 9x9 maze")
                segs.append(cur)
            continue
        if cur is None:
            if RE_CELL.match(line):                 # log without a stage line (e.g. speed run)
                cur = Segment("Run")
                segs.append(cur)
            else:
                continue
        if reading_rows:
            m = RE_ROW.match(line)
            if m and len(m.group(1)) == cur.size:
                cur.rows.append(m.group(1))
                reading_rows -= 1
                continue
            reading_rows = 0
        m = RE_CELL.match(line)
        if m:
            cur.path.append((int(m.group(1)), int(m.group(2)), m.group(3), t, m.group(4).strip()))
            continue
        m = RE_MAP.match(line)
        if m:
            cur.size = int(m.group(1))
            cur.start = (int(m.group(2)), int(m.group(3)))
            if m.group(4):
                cur.goal = (int(m.group(4)), int(m.group(5)))
            reading_rows = cur.size
            continue
        m = RE_SPECIAL.match(line)
        if m:
            cur.special = (int(m.group(1)), int(m.group(2)))
            continue
        m = RE_WHITE.match(line)
        if m:
            cur.white = (int(m.group(1)), int(m.group(2)))
            continue
        if line.startswith("MAPPING"):
            cur.summary += line + "   "
        elif cur.path and any(k in line for k in ("dead end", "exit side", "STOP", "wall ahead")):
            cur.events.append((cur.path[-1][0], cur.path[-1][1], line))
    return [s for s in segs if s.path or s.rows]


def draw(ax, seg):
    cells = {(p[0], p[1]) for p in seg.path}
    walls = {}
    if seg.rows:
        n = seg.size
        for r, row in enumerate(seg.rows):
            y = n - 1 - r
            for x, ch in enumerate(row):
                if ch != ".":
                    walls[(x, y)] = int(ch, 16)
                    cells.add((x, y))
    if not cells:
        return
    xs = [c[0] for c in cells]
    ys = [c[1] for c in cells]
    x0, x1, y0, y1 = min(xs), max(xs), min(ys), max(ys)

    # cells
    for x in range(x0, x1 + 1):
        for y in range(y0, y1 + 1):
            visited = (x, y) in walls or (x, y) in {(p[0], p[1]) for p in seg.path}
            ax.add_patch(plt.Rectangle((x, y), 1, 1, facecolor="#e6e6e6" if visited else "white",
                                       edgecolor="#cccccc", lw=0.5))
    # walls (1 N, 2 E, 4 S, 8 W)
    for (x, y), w in walls.items():
        if w & 1: ax.plot([x, x + 1], [y + 1, y + 1], color="black", lw=4, solid_capstyle="round")
        if w & 2: ax.plot([x + 1, x + 1], [y, y + 1], color="black", lw=4, solid_capstyle="round")
        if w & 4: ax.plot([x, x + 1], [y, y], color="black", lw=4, solid_capstyle="round")
        if w & 8: ax.plot([x, x], [y, y + 1], color="black", lw=4, solid_capstyle="round")

    # start / goal / special / white
    def mark(cell, color, label):
        if cell:
            ax.add_patch(plt.Rectangle((cell[0] + 0.06, cell[1] + 0.06), 0.88, 0.88,
                                       facecolor=color, alpha=0.45, edgecolor="none"))
            ax.text(cell[0] + 0.08, cell[1] + 0.82, label, fontsize=9, weight="bold")

    start = seg.start or (seg.path[0][:2] if seg.path else None)
    mark(start, "#7fd17f", "S")
    mark(seg.goal or seg.special or seg.white, "#f2c94c", "G")

    # path, numbered
    if seg.path:
        px = [p[0] + 0.5 for p in seg.path]
        py = [p[1] + 0.5 for p in seg.path]
        ax.plot(px, py, color="#2f6fdf", lw=1.5, alpha=0.7)
        seen = {}
        for i, (x, y, h, t, extra) in enumerate(seg.path, 1):
            k = seen.get((x, y), 0)
            seen[(x, y)] = k + 1
            ax.text(x + 0.12 + 0.2 * (k % 4), y + 0.5 - 0.18 * (k // 4), str(i), fontsize=7,
                    color="#2f6fdf")
            m = re.search(r"\bw(\d+)", extra)
            if m:
                ax.text(x + 0.55, y + 0.1, "w" + m.group(1), fontsize=8, color="#e07b00", weight="bold")
            if "odd" in extra:
                ax.add_patch(plt.Rectangle((x + 0.03, y + 0.03), 0.94, 0.94, fill=False,
                                           edgecolor="red", lw=1.5))
    # events (stacked when a cell has several)
    count = {}
    for x, y, text in seg.events:
        k = count.get((x, y), 0)
        count[(x, y)] = k + 1
        short = ("dead end" if "dead end" in text else
                 "exit" if "exit side" in text else
                 "STOP" if "STOP" in text else
                 "wall!" if "wall ahead" in text else text[:8])
        ax.text(x + 0.5, y + 0.25 + 0.14 * k, short, fontsize=7, color="red", ha="center")

    ax.set_xlim(x0 - 0.2, x1 + 1.2)
    ax.set_ylim(y0 - 0.2, y1 + 1.2)
    ax.set_aspect("equal")
    ax.set_xticks([x + 0.5 for x in range(x0, x1 + 1)])
    ax.set_xticklabels([str(x) for x in range(x0, x1 + 1)])
    ax.set_yticks([y + 0.5 for y in range(y0, y1 + 1)])
    ax.set_yticklabels([str(y) for y in range(y0, y1 + 1)])
    ax.tick_params(length=0, labelsize=8)
    title = seg.title
    if not seg.rows:
        title += "  (no map saved - path only)"
    ax.set_title(title + "\n" + seg.summary.strip(), fontsize=9)


def main():
    segs = parse(newest_saved_log(LOG))
    if not segs:
        sys.exit("The saved log has no cells to draw.")
    fig, axes = plt.subplots(1, len(segs), figsize=(6 * len(segs), 6.5), squeeze=False)
    for ax, seg in zip(axes[0], segs):
        draw(ax, seg)
    fig.suptitle("North up.  Blue = path in order.  Orange w = white floor seen (cm).\n"
                 "Red box = odd side distance (off centre?).  S = start, G = goal / special cell.",
                 fontsize=8)
    fig.tight_layout()
    fig.savefig(OUT, dpi=130)
    print("Saved " + OUT)
    if "--no-open" not in sys.argv and os.name == "nt":
        os.startfile(OUT)


if __name__ == "__main__":
    main()
