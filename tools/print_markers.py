#!/usr/bin/env python3
"""Print-ready marker sheets at true size, as vector PDF: every black cell is a rectangle in mm.

    usage: print_markers.py [docs/print]

markers_A4.pdf: the 50 mm and 150 mm markers on one A4 page each, the 300 mm marker as four
A4 tiles of whole cells; marker_3_300mm_A2.pdf: the 300 mm marker on a single A2 page.
Print at 100 % ("actual size"), never "fit to page"; the 100 mm bar on every page is the
check. Sheets follow config.yaml: 8 x 8 cells, 6-cell code plus a 1-cell white quiet zone.
"""
import os, sys
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.patches import Rectangle

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from landing import config, vision

A4, A2 = (210.0, 297.0), (420.0, 594.0)
MM = 1 / 25.4


def bits(marker_id):
    """6 x 6 cells, True where black: the code and its 1-cell black border."""
    return vision._draw(vision._DICT, marker_id, 6) < 128


def page(paper, marker_id, size_mm, tile=None):
    """One page: the sheet, or one of its 2 x 2 tiles, centred; crop marks, 100 mm bar, caption."""
    W, H = paper; cell = size_mm / 6.0; sheet = 8 * cell
    tw = sheet if tile is None else sheet / 2
    ox, oy = (0.0, 0.0) if tile is None else (tile[0] * tw, tile[1] * tw)
    x0, y0 = (W - tw) / 2, (H - tw) / 2 + 10
    fig = plt.figure(figsize=(W * MM, H * MM)); ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(0, W); ax.set_ylim(0, H); ax.set_aspect('equal'); ax.axis('off')
    b = bits(marker_id)
    for r in range(6):                                    # image row 0 is the top row of the code
        for c in range(6):
            sx, sy = (c + 1) * cell, (6 - r) * cell       # sheet mm from its bottom-left corner
            if b[r, c] and ox <= sx < ox + tw and oy <= sy < oy + tw:
                ax.add_patch(Rectangle((x0 + sx - ox, y0 + sy - oy), cell, cell, fc='k', ec='k', lw=0))
    for cx, dx in ((x0, -1), (x0 + tw, 1)):               # crop marks, only where they fit on the paper
        for cy, dy in ((y0, -1), (y0 + tw, 1)):
            if 2 <= cx + dx * 7 <= W - 2:
                ax.plot([cx + dx * 1, cx + dx * 7], [cy, cy], 'k', lw=0.4)
            if 2 <= cy + dy * 7 <= H - 2:
                ax.plot([cx, cx], [cy + dy * 1, cy + dy * 7], 'k', lw=0.4)
    ax.plot([W / 2 - 50, W / 2 + 50], [30, 30], 'k', lw=0.8)
    for x in (W / 2 - 50, W / 2 + 50):
        ax.plot([x, x], [28, 32], 'k', lw=0.8)
    ax.text(W / 2, 25, '100 mm', ha='center', va='top', fontsize=8)
    what = f'ArUco DICT_4X4_50 id {marker_id}, black square {size_mm:.0f} mm'
    if tile is not None:
        what += f' - tile {"top" if tile[1] else "bottom"}-{"right" if tile[0] else "left"} of 4, cut on the crop marks'
    ax.text(W / 2, 15, what + '. Print at 100 % (actual size), no scaling.', ha='center', va='top', fontsize=8)
    return fig


def main(out='docs/print'):
    os.makedirs(out, exist_ok=True)
    mk = {m['id']: m['size'] * 1000 for m in config.get(config.load(), os.environ.get('MARKERS', 'markers'))}   # MARKERS=<list>: another deck
    big = max(mk, key=mk.get)
    with PdfPages(os.path.join(out, 'markers_A4.pdf')) as pdf:
        for i in sorted(mk, key=mk.get):
            if i != big:
                pdf.savefig(page(A4, i, mk[i])); plt.close('all')
        for ty in (1, 0):
            for tx in (0, 1):
                pdf.savefig(page(A4, big, mk[big], tile=(tx, ty))); plt.close('all')
    with PdfPages(os.path.join(out, f'marker_{big}_{mk[big]:.0f}mm_A2.pdf')) as pdf:
        pdf.savefig(page(A2, big, mk[big])); plt.close('all')
    print(f'wrote {out}/markers_A4.pdf and {out}/marker_{big}_{mk[big]:.0f}mm_A2.pdf')


if __name__ == '__main__':
    main(*sys.argv[1:2])
