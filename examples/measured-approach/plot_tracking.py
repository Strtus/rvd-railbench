"""Draw the measured approach in SVG using only the Python standard library."""

import math
import statistics
from pathlib import Path
from xml.etree import ElementTree as ET


INK = "#233146"
GRID = "#dce2e9"
REFERENCE = "#526070"
MEASURED = ("#176697", "#a64816")


def _element(parent, tag, **attributes):
    return ET.SubElement(parent, tag, {
        key.replace("_", "-"): str(value) for key, value in attributes.items()
    })


def _text(parent, x, y, label, **attrs):
    _element(parent, "text", x=x, y=y, **attrs).text = label


def _scale(values, divisions, start, end):
    low, high = min(values), max(values)
    if low == high:
        low, high = low - 0.5, high + 0.5
    unit = 10 ** math.floor(math.log10((high - low) / divisions))
    step = min(s * unit for s in (1, 2, 2.5, 5, 10)
               if s * unit >= (high - low) / divisions)
    # Keep the data away from the border and draw ticks at round data values.
    pad = (high - low) * 0.025
    low, high = low - pad, high + pad
    ticks = [n * step for n in range(math.ceil(low / step), math.floor(high / step) + 1)]
    return lambda v: start + (v - low) / (high - low) * (end - start), ticks


def _chart(svg, x, y, w, h, title, xlabel, ylabel, xs, ys, gaps=()):
    sx, xticks = _scale(xs, 7, x, x + w)
    sy, yticks = _scale(ys, 4, y + h, y)
    _text(svg, x, y - 17, title, font_size=16, font_weight=650)
    for before, after in gaps:
        _element(svg, "rect", x=sx(before), y=y, width=sx(after) - sx(before),
                 height=h, fill="#eff1f4")
        if sx(after) - sx(before) > 160:
            _text(svg, (sx(before) + sx(after)) / 2, y + 18,
                  "Between recorded segments", text_anchor="middle", fill=REFERENCE)
    for tick in xticks:
        px = sx(tick)
        _element(svg, "line", x1=px, y1=y, x2=px, y2=y + h, stroke=GRID)
        _text(svg, px, y + h + 17, f"{tick:g}", text_anchor="middle")
    for tick in yticks:
        py = sy(tick)
        _element(svg, "line", x1=x, y1=py, x2=x + w, y2=py, stroke=GRID)
        _text(svg, x - 9, py + 4, f"{tick:g}", text_anchor="end")
    _text(svg, x + w / 2, y + h + 39, xlabel, text_anchor="middle")
    _text(svg, 0, 0, ylabel, transform=f"translate({x - 53} {y + h / 2}) rotate(-90)",
          text_anchor="middle")
    return sx, sy


def _line(svg, scales, points, color, breaks=(), dashed=False):
    sx, sy = scales
    breaks = set(breaks)
    path = " ".join(
        f"{'M' if i == 0 or i in breaks else 'L'}{sx(x):.2f},{sy(y):.2f}"
        for i, (x, y) in enumerate(points)
    )
    attrs = {"stroke_dasharray": "7 4"} if dashed else {}
    _element(svg, "path", d=path, fill="none", stroke=color, stroke_width=2, **attrs)


def write_plot(path: Path, segments: list[dict], original_path: list[tuple], endpoint: tuple):
    """Draw optical samples and references; all times share the first segment's clock."""
    svg = ET.Element("svg", xmlns="http://www.w3.org/2000/svg", viewBox="0 0 970 747",
                     width="970", height="747", role="img", fill=INK)
    svg.set("aria-labelledby", "plot-title plot-description")
    svg.set("font-family", "Inter, Arial, sans-serif")
    svg.set("font-size", "12")
    _element(svg, "title", id="plot-title").text = "Measured 500 mm approach"
    _element(svg, "desc", id="plot-description").text = (
        "Three plots show the horizontal rail path, rail X against elapsed time, and the "
        "three-dimensional distance between the optical position and the reference at each "
        "measured time. The interrupted and resumed runs share a single origin."
    )
    _element(svg, "rect", width=970, height=747, fill="white")
    _text(svg, 82, 31, "Measured 500 mm approach", font_size=22, font_weight=650)
    keys = [(REFERENCE, "Reference"), (MEASURED[0], "First optical segment"),
            (MEASURED[1], "Resumed optical segment")]
    for x, (color, label) in zip((82, 231, 432), keys):
        attrs = {"stroke_dasharray": "7 4"} if color == REFERENCE else {}
        _element(svg, "line", x1=x, x2=x + 29, y1=58, y2=58, stroke=color,
                 stroke_width=2.5, **attrs)
        _text(svg, x + 36, 62, label)
    _element(svg, "circle", cx=697, cy=58, r=4.5, fill="white", stroke=INK, stroke_width=2)
    _text(svg, 708, 62, "Settled mean")

    measured = [p for seg in segments for p in seg["measured_mm"]]
    extent = [*original_path, *measured, endpoint]
    xy = _chart(svg, 82, 105, 853, 147, "Horizontal path", "Rail X (mm)", "Rail Y (mm)",
                [p[0] for p in extent], [p[1] for p in extent])
    _line(svg, xy, ((p[0], p[1]) for p in original_path), REFERENCE, dashed=True)

    times = [t for seg in segments for t in seg["time_s"]]
    gaps = [(a["time_s"][-1], b["time_s"][0]) for a, b in zip(segments, segments[1:])]
    references = [p for seg in segments for p in seg["reference_mm"]]
    errors = [math.dist(p, ref) for p, ref in zip(measured, references)]
    xt = _chart(svg, 82, 335, 853, 133, "Along-track position", "Elapsed node time (s)",
                "Rail X (mm)", times, [p[0] for p in measured + references], gaps)
    et = _chart(svg, 82, 553, 853, 138, "Time-matched position error", "Elapsed node time (s)",
                "3D error (mm)", times, [0, *errors], gaps)
    for idx, seg in enumerate(segments):
        ts = seg["time_s"]
        points, targets = seg["measured_mm"], seg["reference_mm"]
        deltas = [b - a for a, b in zip(ts, ts[1:]) if b > a]
        gap_limit = max(0.25, 4 * statistics.median(deltas)) if deltas else 0.25
        breaks = [i for i in range(1, len(ts)) if ts[i] - ts[i - 1] > gap_limit]
        color = MEASURED[idx % len(MEASURED)]
        _line(svg, xy, ((p[0], p[1]) for p in points), color, breaks)
        _line(svg, xt, zip(ts, (p[0] for p in targets)), REFERENCE, breaks, dashed=True)
        _line(svg, xt, zip(ts, (p[0] for p in points)), color, breaks)
        _line(svg, et, zip(ts, (math.dist(p, ref) for p, ref in zip(points, targets))),
              color, breaks)
    _element(svg, "circle", cx=xy[0](endpoint[0]), cy=xy[1](endpoint[1]), r=4.5,
             fill="white", stroke=INK, stroke_width=2)
    ET.ElementTree(svg).write(path, encoding="utf-8", xml_declaration=True)
