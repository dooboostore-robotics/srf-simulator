#!/usr/bin/env python3
"""Draw the generated textures (screens, exit sign, keyboard) with the standard library only.
Writes PPM files and converts them to PNG with sips (macOS) or ffmpeg.  ./make_generated.py"""
import os, random, shutil, subprocess

HERE = os.path.dirname(os.path.abspath(__file__))


class Img:
    def __init__(self, w, h, color):
        self.w, self.h = w, h
        self.px = [list(color) for _ in range(w * h)]

    def rect(self, x0, y0, x1, y1, color):
        for y in range(max(0, int(y0)), min(self.h, int(y1))):
            row = y * self.w
            for x in range(max(0, int(x0)), min(self.w, int(x1))):
                self.px[row + x] = list(color)

    def poly(self, pts, color):  # filled polygon (even-odd scanline)
        ys = [p[1] for p in pts]
        for y in range(max(0, int(min(ys))), min(self.h, int(max(ys)) + 1)):
            xs = []
            for (ax, ay), (bx, by) in zip(pts, pts[1:] + pts[:1]):
                if (ay <= y < by) or (by <= y < ay):
                    xs.append(ax + (y - ay) * (bx - ax) / (by - ay))
            xs.sort()
            for a, b in zip(xs[::2], xs[1::2]):
                self.rect(a, y, b + 1, y + 1, color)

    def disc(self, cx, cy, r, color):
        for y in range(int(cy - r), int(cy + r) + 1):
            for x in range(int(cx - r), int(cx + r) + 1):
                if (x - cx) ** 2 + (y - cy) ** 2 <= r * r and 0 <= x < self.w and 0 <= y < self.h:
                    self.px[y * self.w + x] = list(color)

    def save(self, name):
        ppm = os.path.join(HERE, name + '.ppm')
        with open(ppm, 'wb') as f:
            f.write(b'P6 %d %d 255\n' % (self.w, self.h))
            f.write(bytes(c for p in self.px for c in p))
        png = os.path.join(HERE, name + '.png')
        if shutil.which('sips'):
            subprocess.run(['sips', '-s', 'format', 'png', ppm, '--out', png], check=True, capture_output=True)
        else:
            subprocess.run(['ffmpeg', '-loglevel', 'error', '-y', '-i', ppm, png], check=True)
        os.remove(ppm)
        print(name)


def text_lines(img, x0, y0, x1, y1, rng, color, line=9, height=3):
    y = y0
    while y + height < y1:
        indent = rng.choice([0, 0, 12, 24, 36])
        width = rng.uniform(0.25, 0.95) * (x1 - x0 - indent)
        img.rect(x0 + indent, y, x0 + indent + width, y + height, color)
        y += line


def desktop(seed, dark):
    """A 16:9 desktop: menu bar, a big app window (code editor or document) and a smaller one, a dock."""
    rng = random.Random(seed)
    w, h = 512, 288
    img = Img(w, h, (38, 70, 110) if dark else (120, 150, 185))
    for y in range(h):  # wallpaper gradient
        k = y / h
        img.rect(0, y, w, y + 1, (int(30 + 40 * k), int(60 + 50 * k), int(100 + 40 * k)))
    img.rect(0, 0, w, 10, (230, 230, 232))  # menu bar
    text_lines(img, 8, 3, 160, 9, rng, (90, 90, 95), line=6, height=3)
    # main window
    bg = (30, 32, 38) if dark else (250, 250, 248)
    ink = [(200, 120, 220), (120, 200, 140), (230, 200, 110), (150, 180, 230)] if dark else [(60, 60, 64)]
    img.rect(24, 22, 360, 262, bg)
    img.rect(24, 22, 360, 34, (60, 62, 70) if dark else (215, 216, 220))
    for i, c in enumerate([(240, 90, 80), (240, 190, 60), (90, 200, 90)]):
        img.disc(32 + i * 9, 28, 3, c)
    if dark:
        img.rect(24, 34, 84, 262, (40, 43, 50))  # file tree
        text_lines(img, 30, 40, 80, 255, rng, (130, 135, 145), line=10, height=3)
        y = 40
        while y < 254:
            x = 92 + rng.choice([0, 0, 12, 24])
            for _ in range(rng.randint(1, 4)):
                seg = rng.uniform(10, 50)
                img.rect(x, y, x + seg, y + 3, rng.choice(ink))
                x += seg + 4
            y += 8
    else:
        for r in range(12):  # spreadsheet grid
            img.rect(30, 40 + r * 18, 354, 41 + r * 18, (205, 205, 210))
        for c in range(7):
            img.rect(30 + c * 46, 40, 31 + c * 46, 256, (205, 205, 210))
        for r in range(11):
            for c in range(7):
                if rng.random() < 0.7:
                    img.rect(34 + c * 46, 47 + r * 18, 34 + c * 46 + rng.uniform(10, 36), 51 + r * 18, (70, 70, 75))
        img.rect(30, 40, 354, 58, (60, 120, 200))
    # second window (chat / browser)
    img.rect(300, 60, 490, 230, (245, 245, 247))
    img.rect(300, 60, 490, 72, (210, 211, 215))
    img.rect(306, 80, 484, 120, (90, 140, 210) if seed % 2 else (230, 120, 70))
    text_lines(img, 306, 128, 484, 225, rng, (110, 110, 115), line=8, height=3)
    # dock
    img.rect(150, 270, 362, 286, (220, 222, 228))
    for i in range(10):
        img.rect(156 + i * 21, 272, 172 + i * 21, 284, [(240, 90, 80), (80, 160, 240), (90, 200, 120), (250, 200, 60), (160, 110, 220)][i % 5])
    return img


def exit_sign():
    """Green panel, white running man stepping out of a door, white arrow (ISO 7010 style, drawn here)."""
    w, h = 512, 192
    img = Img(w, h, (20, 150, 70))
    img.rect(40, 30, 150, 162, (245, 255, 245))  # door
    img.rect(52, 42, 138, 162, (20, 150, 70))
    img.disc(215, 48, 16, (245, 255, 245))  # head
    img.poly([(200, 70), (232, 72), (245, 120), (228, 124)], (245, 255, 245))  # torso
    img.poly([(228, 118), (244, 116), (275, 150), (295, 145), (298, 158), (268, 166)], (245, 255, 245))  # front leg
    img.poly([(230, 120), (240, 128), (205, 160), (180, 165), (178, 152), (198, 150)], (245, 255, 245))  # back leg
    img.poly([(205, 78), (214, 90), (180, 110), (172, 100)], (245, 255, 245))  # back arm
    img.poly([(228, 80), (262, 98), (256, 108), (224, 92)], (245, 255, 245))  # front arm
    img.poly([(330, 86), (420, 86), (420, 60), (470, 96), (420, 132), (420, 106), (330, 106)], (245, 255, 245))  # arrow
    return img


def keyboard():
    w, h = 512, 256
    img = Img(w, h, (40, 41, 44))
    rows = [(14, 1.0), (13, 1.0), (12, 1.0), (11, 1.0)]
    y = 20
    for count, _ in rows:
        kw = (w - 40) / 14.0
        x = 20 + (14 - count) * kw / 2
        for _ in range(count):
            img.rect(x + 2, y + 2, x + kw - 2, y + 44, (18, 18, 20))
            img.rect(x + kw / 2 - 4, y + 18, x + kw / 2 + 4, y + 24, (150, 150, 155))  # legend
            x += kw
        y += 48
    img.rect(150, y + 2, 362, y + 40, (18, 18, 20))  # space bar
    return img


if __name__ == '__main__':
    desktop(1, True).save('screen_1')
    desktop(2, False).save('screen_2')
    desktop(3, True).save('screen_3')
    exit_sign().save('exit_sign')
    keyboard().save('keyboard')
