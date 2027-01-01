"""Draw two scenario_eval path traces side by side as a GIF. Disk model only, not a robot.

python3 render_traces.py cbf.csv brake.csv out.gif --labels "CBF" "New controller" --lang en
"""
import argparse
import csv
import math

from PIL import Image, ImageColor, ImageDraw, ImageFont

CARD, LINE, INK, SOFT = '#101e30', '#36475b', '#eff6ff', '#c5d4e6'
COLORS = ('#c98500', '#19a98a')  # the same controller colors as docs/media/crossing-results.svg
RADIUS, TOLERANCE = 0.30, 0.12  # m: half the minimum center distance, and the goal tolerance of scenario_eval
PANEL, TOP, FOOT, EXTENT, SS = 400, 48, 46, 2.25, 2  # px, px, px, m, supersampling
WORDS = {'ko': ('{t:.0f}초', '도착 {a}/{n}', '시간 초과'), 'en': ('{t:.0f} s', 'arrived {a}/{n}', 'timed out')}


def load(path):
    robots = {}
    with open(path, encoding='utf-8') as f:
        for r in csv.DictReader(f):
            robots.setdefault(r['robot'], []).append([float(r[k]) for k in ('time_s', 'x_m', 'y_m', 'goal_x_m', 'goal_y_m')])
    return list(robots.values())


def panel(draw, left, robots, color, label, t, limit, font, words):
    scale = PANEL / (2 * EXTENT) * 0.94

    def at(x, y):
        return (left + PANEL / 2 + x * scale) * SS, (TOP + PANEL / 2 - y * scale) * SS

    def circle(x, y, r, **style):
        cx, cy = at(x, y)
        draw.ellipse([cx - r * scale * SS, cy - r * scale * SS, cx + r * scale * SS, cy + r * scale * SS], **style)

    shown = [[row for row in rows if row[0] <= t + 1e-6] or rows[:1] for rows in robots]
    for rows in shown:
        circle(rows[0][3], rows[0][4], TOLERANCE, outline=SOFT, width=2 * SS)
        if len(rows) > 1:
            draw.line([at(r[1], r[2]) for r in rows[::5] + rows[-1:]], fill=color, width=2 * SS, joint='curve')
    for rows in shown:
        circle(rows[-1][1], rows[-1][2], RADIUS, fill=color, outline=CARD, width=2 * SS)
    done = sum(math.hypot(r[-1][1] - r[-1][3], r[-1][2] - r[-1][4]) <= TOLERANCE for r in shown)
    clock = min(t, robots[0][-1][0])
    text = '  ·  '.join([words[0].format(t=clock), words[1].format(a=done, n=len(robots))]
                        + ([words[2]] if clock >= limit and done < len(robots) else []))
    draw.text(((left + 20) * SS, 12 * SS), label, font=font, fill=INK)
    draw.text(((left + 20) * SS, (TOP + PANEL - 2) * SS), text, font=font, fill=SOFT)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('traces', nargs=2)
    p.add_argument('out')
    p.add_argument('--labels', nargs=2, required=True)
    p.add_argument('--lang', choices=WORDS, default='ko')
    p.add_argument('--font', default='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
    p.add_argument('--speed', type=float, default=6)
    p.add_argument('--limit', type=float, default=60, help='time limit of the layout, s')
    a = p.parse_args()
    robots, font = [load(x) for x in a.traces], ImageFont.truetype(a.font, 25 * SS)
    end, step = max(r[0][-1][0] for r in robots), 0.08 * a.speed
    frames = []
    for k in range(math.ceil(end / step) + 1):
        big = Image.new('RGB', (2 * PANEL * SS, (TOP + PANEL + FOOT) * SS), CARD)
        draw = ImageDraw.Draw(big)
        for i in range(2):
            panel(draw, i * PANEL, robots[i], COLORS[i], a.labels[i], min(k * step, end), a.limit, font, WORDS[a.lang])
        draw.line([(PANEL * SS, 14 * SS), (PANEL * SS, (TOP + PANEL + FOOT - 14) * SS)], fill=LINE, width=SS)
        frames.append(big.resize((2 * PANEL, TOP + PANEL + FOOT), Image.LANCZOS))
    blends = [ImageColor.getrgb(c) for c in (INK, SOFT, LINE, *COLORS)]  # fixed palette: each ink fading into the card
    card = ImageColor.getrgb(CARD)
    steps = [[round(b + (c - b) * i / 9) for b, c in zip(card, ink)] for ink in blends for i in range(10)]
    palette = Image.new('P', (1, 1))
    palette.putpalette(sum(steps, []))
    frames = [f.quantize(palette=palette, dither=Image.Dither.NONE) for f in frames]
    frames[0].save(a.out, save_all=True, append_images=frames[1:], duration=[80] * (len(frames) - 1) + [2500], loop=0, optimize=True)


if __name__ == '__main__':
    main()
