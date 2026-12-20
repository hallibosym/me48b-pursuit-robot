#!/usr/bin/env python3
"""Approximate PNG preview of slides.pptx (no LibreOffice needed) to catch overflowing text/tables.

Draws rectangles, pictures, text boxes and tables with Liberation Sans (metric-compatible with Arial,
the font the deck uses), wraps text like PowerPoint does, and prints a warning for any text or table
that runs past its box or the slide.
"""
import io
import os
import sys

from PIL import Image, ImageDraw, ImageFont
from pptx import Presentation
from pptx.util import Emu

SCALE = 96 / 914400  # EMU -> px at 96 dpi
FONT = '/usr/share/fonts/truetype/liberation/LiberationSans-Regular.ttf'
BOLD = '/usr/share/fonts/truetype/liberation/LiberationSans-Bold.ttf'


def px(v):
    return int(round(Emu(v) * SCALE))


def font(size_pt, bold):
    return ImageFont.truetype(BOLD if bold else FONT, max(int(size_pt * 96 / 72), 6))


def wrap(text, f, width):
    lines = []
    for para in text.replace('\v', '\n').split('\n'):
        cur = ''
        for w in para.split(' '):
            t = (cur + ' ' + w).strip() if cur else w
            if f.getlength(t) <= width or not cur:
                cur = t
            else:
                lines.append(cur)
                cur = w
        lines.append(cur)
    return lines


def color(run, default=(85, 85, 85)):
    try:
        c = run.font.color.rgb
        return tuple(int(str(c)[i:i + 2], 16) for i in (0, 2, 4))
    except Exception:  # noqa: BLE001
        return default


def draw_text_frame(d, tf, x, y, w, inset=(7, 4)):
    yy = y + inset[1]
    for p in tf.paragraphs:
        if not p.runs:
            yy += 12
            continue
        r = p.runs[0]
        size = r.font.size.pt if r.font.size else 18
        f = font(size, bool(r.font.bold))
        lh = int(size * 96 / 72 * 1.2)
        for ln in wrap(p.text, f, w - 2 * inset[0]):
            d.text((x + inset[0], yy), ln, fill=color(r), font=f)
            yy += lh
        yy += int((p.space_after.pt if p.space_after else 0) * 96 / 72)
    return yy


def render(path, out_dir):
    prs = Presentation(path)
    W, H = px(prs.slide_width), px(prs.slide_height)
    os.makedirs(out_dir, exist_ok=True)
    warnings = []
    for i, s in enumerate(prs.slides, 1):
        img = Image.new('RGB', (W, H), 'white')
        d = ImageDraw.Draw(img)
        for sh in s.shapes:
            x, y, w, h = px(sh.left), px(sh.top), px(sh.width), px(sh.height)
            if sh.shape_type == 13:  # picture
                im = Image.open(io.BytesIO(sh.image.blob)).convert('RGB').resize((max(w, 1), max(h, 1)))
                img.paste(im, (x, y))
                if y + h > H + 2 or x + w > W + 2:
                    warnings.append(f'slide {i}: picture runs off the slide')
            elif sh.has_table:
                tbl = sh.table
                yy = y
                for r_i, row in enumerate(tbl.rows):
                    xx = x
                    row_h = px(row.height)
                    cells = []
                    for c_i, col in enumerate(tbl.columns):
                        cell = row.cells[c_i]
                        cw = px(col.width)
                        r = cell.text_frame.paragraphs[0].runs[0] if cell.text_frame.paragraphs[0].runs else None
                        size = r.font.size.pt if r and r.font.size else 14
                        f = font(size, bool(r and r.font.bold))
                        n = len(wrap(cell.text, f, cw - 14))
                        row_h = max(row_h, int(n * size * 96 / 72 * 1.2) + 10)
                        cells.append((xx, cw, cell, f, r))
                        xx += cw
                    for (cx, cw, cell, f, r) in cells:
                        fill = (31, 58, 95) if r_i == 0 else (242, 244, 247)
                        try:
                            c = cell.fill.fore_color.rgb
                            fill = tuple(int(str(c)[k:k + 2], 16) for k in (0, 2, 4))
                        except Exception:  # noqa: BLE001
                            pass
                        d.rectangle([cx, yy, cx + cw, yy + row_h], fill=fill, outline='white')
                        draw_text_frame(d, cell.text_frame, cx, yy, cw)
                    yy += row_h
                if yy > H - 30:
                    warnings.append(f'slide {i}: table bottom at {yy}px runs into the footer/off the slide')
                sh._bottom = yy
            elif sh.has_text_frame:
                try:
                    if sh.fill.type == 1:
                        c = sh.fill.fore_color.rgb
                        d.rectangle([x, y, x + w, y + h], fill=tuple(int(str(c)[k:k + 2], 16) for k in (0, 2, 4)))
                except Exception:  # noqa: BLE001
                    pass
                if sh.text_frame.text.strip():
                    bottom = draw_text_frame(d, sh.text_frame, x, y, w)
                    if bottom > y + h + 4 and bottom > H - 30:
                        warnings.append(f'slide {i}: text "{sh.text_frame.text[:40]}" overflows the slide')
                    elif bottom > y + h + 4:
                        warnings.append(f'slide {i}: text "{sh.text_frame.text[:40]}" taller than its box '
                                        f'({bottom - y}px > {h}px)')
        img.save(os.path.join(out_dir, f'slide_{i:02d}.png'))
    for w in warnings:
        print('WARNING', w)
    print(f'{len(prs.slides)} slides rendered to {out_dir}')


if __name__ == '__main__':
    render(sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(__file__), 'slides.pptx'),
           sys.argv[2] if len(sys.argv) > 2 else '/tmp/slides_preview')
