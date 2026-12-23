#!/usr/bin/env python3
"""Draw the generated textures (screens, exit sign, keyboard, town / room set) with the standard library only, and the
normal (_normal, OpenGL: green = up) and roughness (_rough) maps of those with real relief. The relief is drawn from the
same shapes as the colour (bricks, joints, keys), never from the brightness of the picture: print and shadows stay flat.
Writes PPM files and converts them to PNG with sips (macOS) or ffmpeg.  ./make_generated.py [--maps]  (--maps: only the maps)"""
import math, os, random, shutil, subprocess, sys

HERE = os.path.dirname(os.path.abspath(__file__))


class Img:
    def __init__(self, w, h, color):
        self.w, self.h = w, h
        self.px = [list(color) for _ in range(w * h)]
        self.relief = None  # Relief: also saved as <name>_normal and <name>_rough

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

    def save(self, name, ext='png'):
        if self.relief:
            self.relief.save(name, ext)
            if '--maps' in sys.argv:
                return
        elif '--maps' in sys.argv and not name.endswith(('_normal', '_rough')):
            return
        ppm = os.path.join(HERE, name + '.ppm')
        with open(ppm, 'wb') as f:
            f.write(b'P6 %d %d 255\n' % (self.w, self.h))
            f.write(bytes(max(0, min(255, int(c))) for p in self.px for c in p))
        out = os.path.join(HERE, name + '.' + ext)
        if shutil.which('sips'):
            subprocess.run(['sips', '-s', 'format', 'png' if ext == 'png' else 'jpeg', ppm, '--out', out], check=True, capture_output=True)
        else:
            subprocess.run(['ffmpeg', '-loglevel', 'error', '-y', '-i', ppm] + (['-q:v', '3'] if ext == 'jpg' else []) + [out], check=True)
        os.remove(ppm)
        print(name)


class Relief:
    """Height (mm) and roughness (0..1) of a picture w x h, pixel = mm. Neighbours wrap around, so a tileable picture gets
    tileable maps. Roughness values follow the measured maps (*_rough.jpg) of the same kind of material."""

    def __init__(self, w, h, mm, rough):
        self.w, self.h, self.mm = w, h, mm
        self.z = [0.0] * (w * h)
        self.r = [rough] * (w * h)

    def rect(self, x0, y0, x1, y1, z, rough=None):  # same pixels as Img.rect
        for y in range(max(0, int(y0)), min(self.h, int(y1))):
            for x in range(max(0, int(x0)), min(self.w, int(x1))):
                i = y * self.w + x
                self.z[i] = z(x, y) if callable(z) else z
                if rough is not None:
                    self.r[i] = rough

    def soften(self, times=1):  # bevel the edges (binomial 1 2 1 both ways)
        for _ in range(times):
            for step, count, lines in ((1, self.w, self.h), (self.w, self.h, self.w)):
                other = self.w if step == 1 else 1
                src = self.z[:]
                for line in range(lines):
                    base = line * other
                    for k in range(count):
                        i = base + k * step
                        self.z[i] = 0.25 * src[base + (k - 1) % count * step] + 0.5 * src[i] + 0.25 * src[base + (k + 1) % count * step]

    def grain(self, mm, seed, where=lambda x, y: 1.0, period=None):  # fine unevenness, softened over a few pixels
        rng = random.Random(seed)
        p = period or self.w
        noise = Relief(p, p, self.mm, 0.0)
        noise.z = [rng.uniform(-mm, mm) for _ in range(p * p)]
        noise.soften()
        for y in range(self.h):
            for x in range(self.w):
                self.z[y * self.w + x] += noise.z[y % p * p + x % p] * where(x, y)

    def normals(self):
        w, h, z, k = self.w, self.h, self.z, 0.5 / self.mm
        for y in range(h):
            up, down = (y - 1) % h * w, (y + 1) % h * w
            for x in range(w):
                nx = (z[y * w + (x - 1) % w] - z[y * w + (x + 1) % w]) * k
                ny = (z[down + x] - z[up + x]) * k  # green: towards the top of the picture
                n = (nx * nx + ny * ny + 1.0) ** 0.5
                yield [round(127.5 + 127.5 * c / n) for c in (nx, ny, 1.0)]

    def save(self, name, ext='png'):
        for suffix, px in (('_normal', list(self.normals())), ('_rough', [[round(255 * min(1.0, max(0.0, r)))] * 3 for r in self.r])):
            img = Img(1, 1, (0, 0, 0))
            img.w, img.h, img.px = self.w, self.h, px
            img.save(name + suffix, ext)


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
    img.relief = Relief(w, h, 0.55, 0.36)
    key = lambda x0, y0, x1, y1: img.relief.rect(x0, y0, x1, y1, 0.9, 0.5)  # keys stand 0.9 mm out, matt; the legend is print
    rows = [(14, 1.0), (13, 1.0), (12, 1.0), (11, 1.0)]
    y = 20
    for count, _ in rows:
        kw = (w - 40) / 14.0
        x = 20 + (14 - count) * kw / 2
        for _ in range(count):
            img.rect(x + 2, y + 2, x + kw - 2, y + 44, (18, 18, 20))
            key(x + 2, y + 2, x + kw - 2, y + 44)
            img.rect(x + kw / 2 - 4, y + 18, x + kw / 2 + 4, y + 24, (150, 150, 155))  # legend
            x += kw
        y += 48
    img.rect(150, y + 2, 362, y + 40, (18, 18, 20))  # space bar
    key(150, y + 2, 362, y + 40)
    img.relief.soften(2)
    return img


def brick(bond='running'):
    """Red clay brick, 6 courses per 0.4 m tile (tileable). Brick 0.2 x 0.065 m, mortar 5 mm.
    bond: running (stretcher courses, half offset) · english (stretcher course, then header course) · flemish (stretcher + 2 headers per course, alternate offset)."""
    rng = random.Random(11)
    n = 256
    img = Img(n, n, (196, 192, 184))  # mortar
    relief = img.relief = Relief(n, n, 400.0 / n, 0.85)
    chips = []
    course = n / 6.0
    for row in range(6):
        y0 = row * course
        if bond == 'english':
            spans = [(x0, x0 + 128) for x0 in range(0, n, 128)] if row % 2 == 0 else [(x0, x0 + 64) for x0 in range(0, n, 64)]
        elif bond == 'flemish':
            off = 128 if row % 2 else 0
            spans = []
            for x0 in range(-off, n, 256):
                spans += [(x0, x0 + 128), (x0 + 128, x0 + 192), (x0 + 192, x0 + 256)]
        else:
            offset = 64 if row % 2 else 0
            spans = [(x0, x0 + 128) for x0 in range(-offset, n, 128)]
        for x0, x1 in spans:
            c = (rng.uniform(128, 168), rng.uniform(62, 78), rng.uniform(46, 60))
            img.rect(max(0, x0 + 3), y0 + 2, min(n, x1 - 3), y0 + course - 2, c)
            out = random.Random(x0 % n * 8 + row).uniform(2.6, 3.4)  # stands about 3 mm out of the joint (a brick cut by the edge: same on both sides)
            relief.rect(max(0, x0 + 3), y0 + 2, min(n, x1 - 3), y0 + course - 2, out, 0.7)
            for _ in range(10):  # 흠집 · 밝은 자리
                px, py = x0 + rng.uniform(8, 110), y0 + rng.uniform(6, course - 6)
                long = rng.uniform(2, 6)
                img.rect(px, py, px + long, py + 1, (rng.uniform(150, 190), rng.uniform(90, 110), rng.uniform(70, 90)))
                chips.append((px, py, px + long, py + 1, out - 1.0))
    for chip in chips:
        relief.rect(*chip)
    relief.soften(2)
    relief.grain(0.5, 21)
    return img


def roof_tile():
    """Clay roof tiles (기와), 4 rows per 0.3 m tile, staggered, tileable."""
    rng = random.Random(12)
    n = 256
    img = Img(n, n, (80, 30, 26))
    relief = img.relief = Relief(n, n, 300.0 / n, 0.7)
    row_h = n / 4.0
    for row in range(4):
        offset = 64 if row % 2 else 0
        for x0 in range(-offset, n, 128):
            c = (rng.uniform(165, 200), rng.uniform(62, 80), rng.uniform(44, 58))
            img.rect(max(0, x0 + 4), row * row_h + 3, min(n, x0 + 124), row * row_h + row_h - 2, c)
            # arched across, rising towards the lower edge that lies on the next row
            relief.rect(max(0, x0 + 4), row * row_h + 3, min(n, x0 + 124), row * row_h + row_h - 2,
                        lambda x, y: 8.0 * math.sin(math.pi * (x - x0 - 3.5) / 120.0) + 4.0 * (y - row * row_h) / row_h, 0.5)
            img.rect(max(0, x0 + 20), row * row_h + 3, min(n, x0 + 108), row * row_h + 9, (c[0] * 1.12, c[1] * 1.1, c[2] * 1.1))  # 윗 줄 밝은 자리
    relief.soften(2)
    relief.grain(0.3, 22)
    return img


def poster():
    """Poster card: yellow frame, red / white checker inside (same as the old room poster)."""
    n = 256
    img = Img(n, n, (240, 200, 40))
    inner = 200  # 포스터 안쪽 (틀 28 px)
    s = inner / 4.0
    for i in range(4):
        for j in range(4):
            img.rect(28 + i * s, 28 + j * s, 28 + (i + 1) * s, 28 + (j + 1) * s, (200, 40, 40) if (i + j) % 2 else (240, 240, 240))
    return img


def tile_floor():
    """Floor tile 0.3 m (2 x 2 tiles of 15 cm, checker of blue-grey and white, grout), tileable."""
    n = 256
    img = Img(n, n, (205, 205, 200))
    img.relief = Relief(n, n, 300.0 / n, 0.85)  # grout
    half = n / 2.0
    for i in range(2):
        for j in range(2):
            c = (60, 90, 120) if (i + j) % 2 else (232, 232, 226)
            img.rect(i * half + 2, j * half + 2, (i + 1) * half - 2, (j + 1) * half - 2, c)
            img.relief.rect(i * half + 2, j * half + 2, (i + 1) * half - 2, (j + 1) * half - 2, 1.5, 0.2)  # glazed, 1.5 mm above the grout
    img.relief.soften()
    return img


def grass():
    """Grass for a hill: green speckles and short blades, tileable (0.5 m)."""
    rng = random.Random(13)
    n = 256
    img = Img(n, n, (70, 140, 60))
    img.relief = Relief(n, n, 500.0 / n, 0.85)
    for _ in range(3000):
        x, y = rng.uniform(0, n), rng.uniform(0, n)
        g = rng.uniform(0.7, 1.15)
        c = (int(60 * g), int(140 * g), int(55 * g))
        img.rect(x, y, x + 2, y + 2, c)
        img.relief.rect(x, y, x + 2, y + 2, 10.0 * (g - 0.7))  # the later blade lies on top
    img.relief.soften()
    return img


def rug():
    """Rectangular rug (plate of one picture): navy border, beige field with red / beige rings."""
    n = 512
    img = Img(n, n, (30, 40, 110))
    img.relief = Relief(n, n, 2.5, 0.85)
    img.relief.rect(5, 5, n - 5, n - 5, 4.0)  # pile inside a bound edge; the rings are dyed, not carved
    img.relief.soften(2)
    img.relief.grain(3.0, 23, period=128)
    for y in range(n):
        for x in range(n):
            u, v = (x - n / 2) / (n / 2), (y - n / 2) / (n / 2)
            r = (u * u + v * v) ** 0.5
            if max(abs(u), abs(v)) > 0.9:
                continue
            ring = int(r * 6)
            img.px[y * n + x] = [30, 40, 110] if max(abs(u), abs(v)) > 0.86 else ([170, 30, 40] if ring % 2 == 0 else [230, 200, 120])
    return img


def stripes(a, b):
    """Diagonal stripes, period 64 px (tileable). Used for pillars and hazard ramps."""
    n = 256
    img = Img(n, n, a)
    for y in range(n):
        for x in range(n):
            if ((x + y) // 32) % 2:
                img.px[y * n + x] = list(b)
    return img


def balloon(variant=1):
    """Hot-air balloon envelope, equirectangular (u = around, v = bottom → top): dark mouth at the bottom.
    1 = 12 gores (red, yellow, blue) with a white band; 2 = 8 gores red / cream with a blue band near the top;
    3 = 6 gores green / yellow / orange with a thin white band."""
    w, h = 512, 256
    if variant == 1:
        img = Img(w, h, (40, 90, 190))
        gores = [(220, 50, 45), (245, 200, 50), (40, 90, 190)]
        for x in range(w):
            gore = int(x / (w / 12.0)) % 12
            for y in range(h):
                if 0.42 * h < y < 0.5 * h:
                    c = (245, 245, 240)
                elif y > 0.9 * h:
                    c = (60, 40, 35)
                else:
                    c = gores[gore % 3]
                img.px[y * w + x] = list(c)
    elif variant == 2:
        img = Img(w, h, (200, 40, 40))
        for x in range(w):
            gore = int(x / (w / 8.0)) % 8
            for y in range(h):
                if 0.15 * h < y < 0.25 * h:
                    c = (35, 70, 160)
                elif y > 0.92 * h:
                    c = (50, 36, 30)
                else:
                    c = (235, 225, 200) if gore % 2 else (200, 40, 40)
                img.px[y * w + x] = list(c)
    else:
        img = Img(w, h, (60, 150, 80))
        gores = [(60, 150, 80), (245, 220, 60), (240, 140, 40)]
        for x in range(w):
            gore = int(x / (w / 6.0)) % 6
            for y in range(h):
                if 0.6 * h < y < 0.63 * h:
                    c = (245, 245, 240)
                elif y > 0.94 * h:
                    c = (40, 40, 40)
                else:
                    c = gores[gore % 3]
                img.px[y * w + x] = list(c)
    return img


def town_ground():
    """Town ground, 12 x 12 m at 80 px/m (north up): grass, 30 cm sidewalk tiles, asphalt roads with
    yellow dashes, white edge lines and zebra crossings at the crossroads (the old scene.hpp town layout)."""
    rng = random.Random(15)
    n = 960
    img = Img(n, n, (70, 140, 65))
    relief = img.relief = Relief(n, n, 12.5, 0.85)
    rough_ground = [1.0] * (n * n)  # how much of the grain: grass 1 · asphalt 0.4 · paint 0.2 · paving 0.1
    for py in range(n):
        for px in range(n):
            x, y = (px + 0.5) / 80.0 - 6.0, 6.0 - (py + 0.5) / 80.0
            ax, ay = abs(x), abs(y)
            ew, ns = ay < 0.75, ax < 0.75
            if ew or ns:
                g = rng.uniform(0.9, 1.1)
                c = (62 * g, 64 * g, 70 * g)
                if not (ew and ns):
                    across, along = (y, ax) if ew else (x, ay)
                    if 0.85 < along < 1.35:
                        c = (235, 235, 235) if int((across + 0.75) / 0.15) % 2 else c
                    elif abs(across) < 0.03:
                        c = (235, 200, 40) if (along % 0.6) < 0.35 else c
                    elif abs(across) > 0.68:
                        c = (225, 225, 225)
                img.px[py * n + px] = [int(c[0]), int(c[1]), int(c[2])]
                paint = c[0] > 100
                rough_ground[py * n + px] = 0.2 if paint else 0.4
                relief.r[py * n + px] = 0.5 if paint else 0.8
            elif ax < 1.2 or ay < 1.2:
                i, j = int(x // 0.3), int(y // 0.3)
                edge = (x % 0.3) < 0.012 or (y % 0.3) < 0.012
                g = 0.85 + 0.25 * ((i * 73 + j * 151) % 97) / 97.0
                c = (140, 138, 132) if edge else (160 * g, 154 * g, 144 * g)
                img.px[py * n + px] = [int(c[0]), int(c[1]), int(c[2])]
                rough_ground[py * n + px] = 0.1
                relief.z[py * n + px] = 0.0 if edge else 6.0
                relief.r[py * n + px] = 0.66
    relief.grain(12.0, 24, lambda x, y: rough_ground[y * n + x], period=160)
    return img


def window_facade():
    """Building facade tile 0.5 m: grey wall, one window (white frame, blue glass with a sheen), dark base band."""
    n = 256
    img = Img(n, n, (172, 174, 178))
    img.rect(0, 0, n, 30, (70, 72, 78))
    img.rect(40, 70, 216, 200, (240, 240, 236))
    img.rect(52, 82, 204, 188, (70, 120, 170))
    img.rect(120, 82, 134, 188, (240, 240, 236))
    img.rect(52, 130, 204, 136, (240, 240, 236))
    img.rect(60, 90, 90, 110, (150, 190, 225))
    relief = img.relief = Relief(n, n, 500.0 / n, 0.65)
    relief.rect(0, 0, n, 30, 6.0)  # ledge
    relief.rect(40, 70, 216, 200, 6.0, 0.36)  # frame
    for x0, x1 in ((52, 120), (134, 204)):
        for y0, y1 in ((82, 130), (136, 188)):
            relief.rect(x0, y0, x1, y1, -6.0, 0.05)  # panes, set back (kept shallow: a normal map cannot show the depth)
    relief.soften(2)
    return img


def cardboard(w, h, mm, flute):
    """Corrugated board (maps only): the flutes (6.5 mm, upright) press through the liner by a few hundredths of a mm, and
    paper fibre. Not taken from the photo: its print, label and shading are flat."""
    img = Img(w, h, (0, 0, 0))
    img.relief = Relief(w, h, mm, 0.75)
    img.relief.rect(0, 0, w, h, lambda x, y: 0.06 * math.sin(2.0 * math.pi * x / flute))
    img.relief.grain(0.05, 25)
    return img


def carpet_photo(name, w, h, mm):
    """Loop pile of our carpet photo (maps only). Here brightness does follow height (loops catch the light, gaps are dark),
    but only from loop to loop: the yarn's light and dark patches are taken out with a local mean and spread."""
    raw = subprocess.run(['ffmpeg', '-loglevel', 'error', '-i', os.path.join(HERE, name + '.jpg'), '-f', 'rawvideo', '-pix_fmt', 'gray', '-'], check=True, capture_output=True).stdout
    img = Img(w, h, (0, 0, 0))
    relief = img.relief = Relief(w, h, mm, 0.8)
    relief.z = [float(v) for v in raw]
    relief.soften()
    mean = Relief(w, h, mm, 0.0)
    mean.z = relief.z[:]
    mean.soften(12)
    high = [a - b for a, b in zip(relief.z, mean.z)]
    spread = Relief(w, h, mm, 0.0)
    spread.z = [abs(v) for v in high]
    spread.soften(12)
    relief.z = [0.8 * max(-1.0, min(1.0, v / (2.5 * s + 4.0))) for v, s in zip(high, spread.z)]
    relief.r = [0.8 - 0.1 * z for z in relief.z]
    return img


def check():
    """A dome must face right on its right side and up on its upper side (as the simulator reads it), across the edge too."""
    n = 32
    dome = Relief(n, n, 1.0, 0.5)
    dome.rect(0, 0, n, n, lambda x, y: 4.0 * math.cos(2.0 * math.pi * x / n) + 4.0 * math.cos(2.0 * math.pi * y / n))  # top at the corner
    px = list(dome.normals())
    assert px[n // 4][0] > 160 and px[n * 3 // 4][0] < 95 and px[n // 4 * n][1] < 95 and px[n * 3 // 4 * n][1] > 160


if __name__ == '__main__':
    check()
    desktop(1, True).save('screen_1')
    desktop(2, False).save('screen_2')
    desktop(3, True).save('screen_3')
    exit_sign().save('exit_sign')
    keyboard().save('keyboard')
    brick().save('brick')
    brick('english').save('brick_english')
    brick('flemish').save('brick_flemish')
    roof_tile().save('roof_tile')
    poster().save('poster')
    tile_floor().save('tile_floor')
    grass().save('grass')
    rug().save('rug')
    stripes((210, 40, 40), (240, 240, 240)).save('stripes_red')
    stripes((235, 200, 40), (25, 25, 25)).save('hazard')
    balloon(1).save('balloon_1')
    balloon(2).save('balloon_2')
    balloon(3).save('balloon_3')
    town_ground().save('town_ground')
    window_facade().save('window_facade')
    if '--maps' in sys.argv:  # relief of our photos (the colour comes from the photo: LICENSE.md)
        cardboard(512, 330, 0.53, 512 / 42.0).save('cardboard_big', 'jpg')
        cardboard(150, 320, 0.47, 150 / 11.0).save('cardboard_side', 'jpg')
        cardboard(256, 256, 0.47, 16.0).save('cardboard_plain', 'jpg')
        carpet_photo('carpet_floor', 512, 512, 600.0 / 512).save('carpet_floor', 'jpg')
