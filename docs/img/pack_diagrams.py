"""Generate the 7S4P pack diagrams as SVG (docs/battery-pack.md uses them).

    python docs/img/pack_diagrams.py

writes pack-top.svg, pack-bottom.svg and pack-schematic.svg next to this script.
To render PNGs at 2x, open each SVG in a headless Chromium-based browser, e.g.

    <chrome or msedge> --headless --disable-gpu --hide-scrollbars \
        --force-device-scale-factor=2 --window-size=W,H \
        --screenshot=pack-top.png pack-top.svg

with W,H from the SVG's width/height attributes.
"""
from pathlib import Path

OUT = Path(__file__).resolve().parent

INK = "#121212"
MUT = "#4a5459"
POS = "#e3120b"
NEG = "#2e6f8e"
NI = "#a7b0b5"
CELL = "#e3ecf0"
FONT = "Arial, Helvetica, sans-serif"

P, R, OX, OY, C, N = 60, 25, 60, 132, 7, 4


def cx(k):
    return OX + k * P


def cy(r):
    return OY + r * P


def svg(w, h, body):
    return (
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" '
        f'viewBox="0 0 {w} {h}" font-family="{FONT}">\n'
        f'<rect width="{w}" height="{h}" fill="#ffffff"/>\n{body}</svg>\n'
    )


def text(x, y, s, size=13, fill=INK, anchor="middle", bold=False):
    weight = ' font-weight="bold"' if bold else ""
    return (f'<text x="{x}" y="{y}" text-anchor="{anchor}" font-size="{size}" '
            f'fill="{fill}"{weight}>{s}</text>\n')


def face(top):
    w, h = OX * 2 + (C - 1) * P, OY + (N - 1) * P + 72
    groups = [[0, 1], [2, 3], [4, 5], [6]] if top else [[0], [1, 2], [3, 4], [5, 6]]
    taps = ["B1", "B3", "B5", "B7"] if top else ["B0", "B2", "B4", "B6"]
    s = text(OX - R, 24, "Top face" if top else "Bottom face, seen through from above",
             15, INK, "start", True)
    s += text(OX - R, 44, "sense taps along this edge, BMS side", 12, MUT, "start")
    for k in range(C):
        for r in range(N):
            plus = (k % 2 == 0) == top
            x, y = cx(k), cy(r)
            s += f'<circle cx="{x}" cy="{y}" r="{R}" fill="{CELL}" stroke="{INK}" stroke-width="1.5"/>\n'
            if plus:
                s += f'<circle cx="{x}" cy="{y}" r="9" fill="{POS}"/>\n'
            else:
                s += f'<circle cx="{x}" cy="{y}" r="16" fill="none" stroke="{NEG}" stroke-width="2"/>\n'
    for g, tap in zip(groups, taps):
        y0, hh = cy(0) - R - 6, (N - 1) * P + 2 * R + 12
        for k in g:
            s += f'<rect x="{cx(k) - 8}" y="{y0}" width="16" height="{hh}" rx="3" fill="{NI}" opacity="0.88"/>\n'
        if len(g) == 2:
            for r in range(N):
                s += f'<rect x="{cx(g[0])}" y="{cy(r) - 6}" width="{P}" height="12" fill="{NI}" opacity="0.88"/>\n'
        mx = (cx(g[0]) + cx(g[-1])) / 2
        s += f'<line x1="{mx}" y1="{y0}" x2="{mx}" y2="{y0 - 26}" stroke="{NEG}" stroke-width="2"/>\n'
        s += f'<circle cx="{mx}" cy="{y0}" r="4" fill="{NEG}"/>\n'
        s += text(mx, y0 - 32, tap, 15, NEG, bold=True)
        if len(g) == 1:
            k, my = g[0], (cy(1) + cy(2)) / 2
            out, col = (w - 6, POS) if top else (6, INK)
            s += (f'<line x1="{cx(k)}" y1="{my}" x2="{out}" y2="{my}" stroke="{col}" '
                  f'stroke-width="6" stroke-linecap="round"/>\n')
            s += text(out, my - 12, "B+" if top else "B−", 14, col,
                      "end" if top else "start", True)
    for k in range(C):
        up = k % 2 == 0
        s += text(cx(k), h - 34, f"G{k + 1}", 15, INK, bold=True)
        s += text(cx(k), h - 15, "+ up" if up else "− up", 12, POS if up else NEG)
    return svg(w, h, s)


def schematic():
    w, h, Y = 1100, 330, 90

    def gx(i):
        return 150 + i * 110

    def node(n):
        return gx(0) - 18 if n == 0 else gx(n - 1) + 98

    s = ('<defs><marker id="ar" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="14" '
         'markerHeight="14" markerUnits="userSpaceOnUse" orient="auto-start-reverse"><path d="M0 0L10 5L0 10z" '
         'fill="context-stroke"/></marker></defs>\n')
    s += f'<line x1="{node(0)}" y1="{Y}" x2="{node(7)}" y2="{Y}" stroke="{INK}" stroke-width="2"/>\n'
    for i in range(7):
        x = gx(i)
        s += f'<rect x="{x}" y="{Y - 30}" width="80" height="60" fill="{CELL}" stroke="{INK}" stroke-width="1.5"/>\n'
        s += text(x + 40, Y - 4, f"G{i + 1}", 16, INK, bold=True)
        s += text(x + 40, Y + 16, "4P", 12, MUT)
        s += text(x + 70, Y - 12, "+", 14, POS) + text(x + 10, Y - 12, "−", 14, NEG)
    for n in range(8):
        x = node(n)
        s += f'<circle cx="{x}" cy="{Y}" r="4" fill="{NEG}"/>\n'
        s += f'<line x1="{x}" y1="{Y}" x2="{x}" y2="200" stroke="{NEG}" stroke-width="1.5"/>\n'
        s += text(x, 218, f"B{n}", 13, NEG, bold=True)
    s += f'<rect x="110" y="200" width="830" height="60" fill="none" stroke="{INK}" stroke-width="2"/>\n'
    s += text(525, 246, "DALY 7S 40 A smart BMS, common port", 14)
    s += f'<path d="M{node(0)} {Y} H60 V240 H110" fill="none" stroke="{INK}" stroke-width="5"/>\n'
    s += text(66, 234, "B−", 13, INK, "start", True)
    s += f'<path d="M170 260 V300 H40" fill="none" stroke="{INK}" stroke-width="5" marker-end="url(#ar)"/>\n'
    s += text(180, 296, "P− → loads, charger −", 13, INK, "start")
    s += f'<path d="M{node(7)} {Y} V36 H960" fill="none" stroke="{POS}" stroke-width="5"/>\n'
    s += f'<rect x="960" y="26" width="44" height="20" fill="#ffffff" stroke="{POS}" stroke-width="2"/>\n'
    s += text(982, 20, "30 A fuse", 12, POS)
    s += f'<path d="M1004 36 H1050 V90" fill="none" stroke="{POS}" stroke-width="5" marker-end="url(#ar)"/>\n'
    s += text(1050, 114, "P+", 13, POS, bold=True)
    s += text(1050, 132, "loads,", 12, POS) + text(1050, 148, "charger +", 12, POS)
    s += f'<line x1="640" y1="260" x2="640" y2="300" stroke="{INK}" stroke-width="1.5"/>\n'
    s += text(650, 300, "NTC on cells", 13, INK, "start")
    s += f'<line x1="820" y1="260" x2="820" y2="300" stroke="{INK}" stroke-width="1.5" marker-end="url(#ar)"/>\n'
    s += text(830, 300, "RS485 → IOTA", 13, INK, "start")
    return svg(w, h, s)


if __name__ == "__main__":
    for name, content in (("pack-top.svg", face(True)),
                          ("pack-bottom.svg", face(False)),
                          ("pack-schematic.svg", schematic())):
        (OUT / name).write_text(content, encoding="utf-8")
        print("wrote", name)
