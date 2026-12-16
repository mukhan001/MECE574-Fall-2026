"""
text_path.py - Convert a text string into laser marking strokes expressed in
the plate coordinate frame {P}.

Pipeline (one generic method for any text, no hand-made target lists):
  1. Look up every character in the single-stroke font (stroke_font.py) and
     place glyphs one after another -> polylines in font units.
  2. Compute the bounding box of the whole text block (multi-line supported).
  3. Uniform scale so the block fits in the usable marking rectangle
     (plate minus edge margins minus gripper strip), limited by MAX_CHAR_HEIGHT.
  4. Translate so the block is centred in that rectangle.
  5. Verify every point lies inside the rectangle (hard check).

Output: list of strokes, each stroke = list of (x, y) in mm in {P}. Between two
strokes the laser is OFF; inside a stroke the laser is ON.

This module does not need RoboDK, so it can be tested on any computer:
    python text_path.py "MECE 574"
"""
import math

try:
    from . import config, stroke_font
except ImportError:          # executed as a plain script / from RoboDK
    import config
    import stroke_font


class TextPathError(ValueError):
    pass


def _layout_font_units(text):
    """Place glyphs; return strokes in font units (y up, first baseline y=0)."""
    bad = stroke_font.supported(text)
    if bad:
        raise TextPathError("Characters not available in the stroke font: %s" % "".join(bad))
    strokes = []
    lines = text.split("\n")
    pitch = stroke_font.CAP_HEIGHT * config.LINE_SPACING
    line_widths = []
    for li, line in enumerate(lines):
        x_cursor = 0.0
        y_base = -li * pitch
        line_strokes = []
        for ch in line:
            width, glyph_strokes = stroke_font.GLYPHS[ch]
            for s in glyph_strokes:
                line_strokes.append([(x_cursor + x, y_base + y) for (x, y) in s])
            x_cursor += width + config.CHAR_SPACING
        line_widths.append(x_cursor)
        strokes.append(line_strokes)
    # centre every line horizontally inside the block
    block_w = max(line_widths) if line_widths else 0.0
    out = []
    for line_strokes, w in zip(strokes, line_widths):
        dx = (block_w - w) / 2.0
        out.extend([[(x + dx, y) for (x, y) in s] for s in line_strokes])
    if not out:
        raise TextPathError("Text produces no strokes (empty or only spaces).")
    return out


def _bbox(strokes):
    xs = [p[0] for s in strokes for p in s]
    ys = [p[1] for s in strokes for p in s]
    return min(xs), min(ys), max(xs), max(ys)


def _resample(stroke, max_step):
    """Insert points on long segments so the visual trace is smooth while the
    robot moves (geometry is unchanged: points lie on the same lines)."""
    out = [stroke[0]]
    for (x0, y0), (x1, y1) in zip(stroke[:-1], stroke[1:]):
        d = math.hypot(x1 - x0, y1 - y0)
        n = max(1, int(math.ceil(d / max_step)))
        for k in range(1, n + 1):
            out.append((x0 + (x1 - x0) * k / n, y0 + (y1 - y0) * k / n))
    return out


def text_to_plate_strokes(text, resample=True):
    """Main entry point. Returns (strokes_mm, info_dict)."""
    raw = _layout_font_units(text)
    # drop zero-length strokes (single dots are kept as tiny segments)
    raw = [s for s in raw if len(s) >= 2]
    x0, y0, x1, y1 = _bbox(raw)
    w_units, h_units = (x1 - x0), (y1 - y0)
    area_w = config.MARK_X_MAX - config.MARK_X_MIN
    area_h = config.MARK_Y_MAX - config.MARK_Y_MIN
    scale_w = area_w / w_units if w_units > 0 else float("inf")
    scale_h = area_h / h_units if h_units > 0 else float("inf")
    scale_cap = config.MAX_CHAR_HEIGHT / stroke_font.CAP_HEIGHT
    scale = min(scale_w, scale_h, scale_cap)
    cx_area = (config.MARK_X_MIN + config.MARK_X_MAX) / 2.0
    cy_area = (config.MARK_Y_MIN + config.MARK_Y_MAX) / 2.0
    cx_text = (x0 + x1) / 2.0
    cy_text = (y0 + y1) / 2.0
    strokes = []
    for s in raw:
        pts = [((x - cx_text) * scale + cx_area, (y - cy_text) * scale + cy_area) for (x, y) in s]
        if resample:
            pts = _resample(pts, config.CURVE_STEP_MAX)
        strokes.append(pts)
    # hard bounds check (tolerance 1e-6 mm)
    bx0, by0, bx1, by1 = _bbox(strokes)
    eps = 1e-6
    inside = (bx0 >= config.MARK_X_MIN - eps and bx1 <= config.MARK_X_MAX + eps and
              by0 >= config.MARK_Y_MIN - eps and by1 <= config.MARK_Y_MAX + eps)
    if not inside:
        raise TextPathError("Generated path leaves the marking area: bbox=%s" % str((bx0, by0, bx1, by1)))
    mark_len = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for s in strokes for a, b in zip(s[:-1], s[1:]))
    travel = 0.0
    for a, b in zip(strokes[:-1], strokes[1:]):
        travel += math.hypot(b[0][0] - a[-1][0], b[0][1] - a[-1][1])
    info = {
        "text": text,
        "scale_mm_per_unit": scale,
        "cap_height_mm": scale * stroke_font.CAP_HEIGHT,
        "limited_by": min((scale_w, "width"), (scale_h, "height"), (scale_cap, "max_char_height"))[1],
        "bbox_mm": [round(v, 3) for v in (bx0, by0, bx1, by1)],
        "marking_area_mm": [config.MARK_X_MIN, config.MARK_Y_MIN, config.MARK_X_MAX, config.MARK_Y_MAX],
        "inside_area": inside,
        "strokes": len(strokes),
        "points": sum(len(s) for s in strokes),
        "laser_on_length_mm": round(mark_len, 2),
        "laser_off_travel_mm": round(travel, 2),
    }
    return strokes, info


if __name__ == "__main__":
    import sys, json
    txt = sys.argv[1] if len(sys.argv) > 1 else config.COLOR_TEXT_MAP[0]["text"]
    _, inf = text_to_plate_strokes(txt)
    print(json.dumps(inf, indent=2))
