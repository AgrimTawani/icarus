#!/usr/bin/env python3
"""Build the documentation diagrams: charts.py -> editable .drawio files -> PNG images.

Every box is placed by hand on a grid and every line is straight with square corners.
Needs the draw.io desktop app: set DRAWIO to its program (and options) if it is not `drawio`.

    DRAWIO="drawio --no-sandbox" ./build.py [chart-name ...]
"""
import os
import shlex
import subprocess
import sys
from html import escape
from pathlib import Path

HERE = Path(__file__).resolve().parent
FONT = "Helvetica"
COLOURS = {  # fill, border, text
    "person": ("#FFFFFF", "#334155", "#0F172A"),
    "ai": ("#EEF0FF", "#4F46E5", "#1E1B4B"),
    "code": ("#EAF2FF", "#2563EB", "#0B2559"),
    "auto": ("#E8F8F1", "#059669", "#064E3B"),
    "sim": ("#F3F5F8", "#64748B", "#1E293B"),
    "stop": ("#FDECEC", "#DC2626", "#7F1D1D"),
    "ask": ("#FFF7E0", "#D97706", "#6B3B05"),
    "note": ("#FFFFFF", "#CBD5E1", "#475569"),
}
SIDES = {"l": (0, 0.5), "r": (1, 0.5), "t": (0.5, 0), "b": (0.5, 1)}


def port(code):
    """'r' is the middle of the right side; 'r.25' is a quarter of the way along it."""
    x, y = SIDES[code[0]]
    if len(code) > 1:
        part = float("0" + code[1:])
        x, y = (x, part) if code[0] in "lr" else (part, y)
    return x, y


def text(label, size=15, plain=False):
    head, *rest = label.split("\n")
    if plain:
        return escape("<b>" + "<br>".join(escape(line) for line in (head, *rest)) + "</b>", quote=True)
    html = f"<b>{escape(head)}</b>"
    if rest:
        html += f'<br><font style="font-size:{size - 2}px">' + "<br>".join(map(escape, rest)) + "</font>"
    return escape(html, quote=True)


class Page:
    def __init__(self):
        self.cells, self.count = [], 1

    def add(self, value, style, geometry, kind="vertex", ends=""):
        self.count += 1
        ident = f"c{self.count}"
        self.cells.append(f'<mxCell id="{ident}" value="{value}" style="{style}" {kind}="1" parent="1" {ends}>'
                          f"{geometry}</mxCell>")
        return ident

    def box(self, label, colour, x, y, w, h, shape="rounded=0;", size=15):
        fill, line, ink = COLOURS[colour]
        style = (f"{shape}whiteSpace=wrap;html=1;fillColor={fill};strokeColor={line};fontColor={ink};strokeWidth=1.8;"
                 f"fontFamily={FONT};fontSize={size};spacing=6;")
        return self.add(text(label, size, colour == "ask"), style,
                        f'<mxGeometry x="{x}" y="{y}" width="{w}" height="{h}" as="geometry"/>')

    def zone(self, label, x, y, w, h):
        style = (f"rounded=0;html=1;fillColor=#FAFBFD;strokeColor=#B6C2D1;strokeWidth=1.2;verticalAlign=top;"
                 f"align=right;spacingRight=10;spacingTop=5;fontFamily={FONT};fontSize=13;fontColor=#526175;labelBackgroundColor=#FAFBFD;")
        self.add(text(label, 13), style, f'<mxGeometry x="{x}" y="{y}" width="{w}" height="{h}" as="geometry"/>')

    def words(self, label, x, y, w, h, align="left", size=13, colour="#526175"):
        style = f"text;html=1;whiteSpace=wrap;align={align};verticalAlign=middle;fontFamily={FONT};fontSize={size};fontColor={colour};"
        self.add(escape(escape(label).replace("\n", "<br>"), quote=True), style,
                 f'<mxGeometry x="{x}" y="{y}" width="{w}" height="{h}" as="geometry"/>')

    def line(self, style, label="", source=None, target=None, points=(), start=None, end=None, shift=0, offset=(0, 0)):
        pts = "".join(f'<mxPoint x="{x}" y="{y}"/>' for x, y in points)
        geo = f'<mxGeometry x="{shift}" relative="1" as="geometry">'
        if start:
            geo += f'<mxPoint x="{start[0]}" y="{start[1]}" as="sourcePoint"/>'
        if end:
            geo += f'<mxPoint x="{end[0]}" y="{end[1]}" as="targetPoint"/>'
        if pts:
            geo += f'<Array as="points">{pts}</Array>'
        geo += f'<mxPoint x="{offset[0]}" y="{offset[1]}" as="offset"/></mxGeometry>'
        ends = (f'source="{source}" ' if source else "") + (f'target="{target}"' if target else "")
        value = escape(escape(label).replace("\n", "<br>"), quote=True)
        return self.add(value, style, geo, "edge", ends)

    def xml(self, name):
        return (f'<mxfile><diagram name="{name}"><mxGraphModel grid="1" gridSize="10" page="0" background="#FFFFFF"><root>'
                '<mxCell id="0"/><mxCell id="1" parent="0"/>' + "\n".join(self.cells)
                + "</root></mxGraphModel></diagram></mxfile>")


def line_style(kind=""):
    colour = {"bad": "#DC2626", "data": "#059669"}.get(kind, "#475569")
    return (f"html=1;rounded=0;curved=0;edgeStyle=orthogonalEdgeStyle;jettySize=auto;strokeColor={colour};strokeWidth=1.8;"
            f"endArrow=block;endFill=1;endSize=7;fontFamily={FONT};fontSize=13;fontColor={colour};labelBackgroundColor=#FFFFFF;"
            + ("dashed=1;dashPattern=6 4;" if kind in ("bad", "reply") else ""))


def flow(name, spec):
    """Boxes at grid centres (column, row); lines leave and enter at named sides."""
    page, cw, rh = Page(), spec.get("cw", 270), spec.get("rh", 130)
    bw, bh, ids = spec.get("w", 200), spec.get("h", 70), {}
    for label, c0, r0, c1, r1 in spec.get("zones", []):
        page.zone(label, c0 * cw, r0 * rh, (c1 - c0) * cw, (r1 - r0) * rh)
    for key, (label, colour, col, row, *size) in spec["boxes"].items():
        w, h = size if size else ((190, 104) if colour == "ask" else (bw, bh))
        shape = "rhombus;" if colour == "ask" else "rounded=0;"
        ids[key] = page.box(label, colour, col * cw - w / 2, row * rh - h / 2, w, h, shape, 14 if colour == "ask" else 15)
    for src, dst, label, leave, enter, *more in spec["lines"]:
        opt = more[0] if more else {}
        (ox, oy), (ix, iy) = port(leave), port(enter)
        style = line_style(opt.get("kind", "")) + (
            f"exitX={ox};exitY={oy};exitDx=0;exitDy=0;entryX={ix};entryY={iy};entryDx=0;entryDy=0;")
        if opt.get("both"):
            style += "startArrow=block;startFill=1;startSize=7;"
        page.line(style, label, ids[src], ids[dst], [(c * cw, r * rh) for c, r in opt.get("via", [])],
                  shift=opt.get("shift", 0), offset=opt.get("offset", (0, 0)))
    for label, col, row, w, h in spec.get("notes", []):
        page.words(label, col * cw - w / 2, row * rh - h / 2, w, h, "center")
    return page.xml(name)


def sequence(name, spec):
    """Actors across the top, numbered messages down the page."""
    page, gap, row, head = Page(), spec.get("gap", 215), spec.get("row", 46), 54
    actors = {key: i for i, (key, _, _) in enumerate(spec["actors"])}
    x = {key: i * gap for key, i in actors.items()}
    steps = spec["steps"]
    heights, y = [], head + 46
    first, last = {g[1] for g in spec.get("groups", [])}, {g[2] for g in spec.get("groups", [])}
    for i, step in enumerate(steps):
        y += 40 if i in first else 0
        heights.append(y)
        y += 18 if i in last else 0
        y += row + (18 if step[0] == step[1] else 0) + (6 if step[0] == "note" else 0)
    bottom = y
    for label, first, last, left, right in spec.get("groups", []):
        page.zone(label, x[left] - 95, heights[first] - 54, x[right] - x[left] + 190, heights[last] - heights[first] + 74)
    for key, label, colour in spec["actors"]:
        line = COLOURS[colour][1]
        page.line(f"html=1;rounded=0;endArrow=none;dashed=1;dashPattern=4 4;strokeColor={line};strokeWidth=1.2;",
                  start=(x[key], head), end=(x[key], bottom))
        page.box(label, colour, x[key] - 82, 0, 164, head)
        page.box(label, colour, x[key] - 82, bottom, 164, head)
    number = 0
    base = (f"html=1;rounded=0;strokeColor=#334155;strokeWidth=1.8;endArrow=block;endFill=1;endSize=7;"
            f"fontFamily={FONT};fontSize=14;fontColor=#1E293B;labelBackgroundColor=#FFFFFF;")
    for (src, dst, label, *more), y in zip(steps, heights, strict=True):
        if src == "note":
            left, right = dst
            page.box(label, "note", x[left] - 70, y - 17, x[right] - x[left] + 140, 34, size=13)
            continue
        number += 1
        label = f"{number}. {label}"
        dash = "dashed=1;dashPattern=6 4;" if more else ""
        if src == dst:
            a = x[src]
            page.line(base + dash, start=(a, y - 8), end=(a, y + 18), points=[(a + 42, y - 8), (a + 42, y + 18)])
            page.words(label, a + 48, y - 16, gap - 62, 42, size=14, colour="#1E293B")
        else:
            page.line(base + dash + "verticalAlign=bottom;", label, start=(x[src], y), end=(x[dst], y), offset=(0, -3))
    return page.xml(name)


def main():
    sys.path.insert(0, str(HERE))
    from charts import CHARTS

    tool = shlex.split(os.environ.get("DRAWIO", "drawio"))
    names = sys.argv[1:] or list(CHARTS)
    for name in names:
        kind, spec = CHARTS[name]
        source = HERE / f"{name}.drawio"
        source.write_text({"flow": flow, "sequence": sequence}[kind](name, spec))
        subprocess.run([*tool, "-x", "-f", "png", "--scale", "1.6", "--border", "24", "-o",
                        str(HERE / f"{name}.png"), str(source)], check=True, capture_output=True, timeout=120)
        print(name)


if __name__ == "__main__":
    main()
