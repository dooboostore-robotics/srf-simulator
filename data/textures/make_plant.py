#!/usr/bin/env python3
"""Draw the pictures of the recycling plant (signs, bin labels, bales, bag, walkway, wall panel, wire mesh). No third-party
picture is used; the words are set in Noto Sans CJK KR (SIL OFL 1.1). Needs Pillow and that font.  ./make_plant.py"""
import math, os, random
from PIL import Image, ImageDraw, ImageFilter, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
BOLD = '/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc'  # index 1 = KR


def words(draw, box, text, color, size):
    font = ImageFont.truetype(BOLD, size, index=1)
    while max(draw.textlength(line, font) for line in text.split('\n')) > box[2] - box[0]:
        size -= 2
        font = ImageFont.truetype(BOLD, size, index=1)
    draw.multiline_text(((box[0] + box[2]) / 2, (box[1] + box[3]) / 2), text, color, font, anchor='mm', align='center', spacing=size // 5)


def speckle(img, amount, seed, blur=0.0):
    """Uneven paint: every pixel a little lighter or darker."""
    rng = random.Random(seed)
    noise = Image.frombytes('L', img.size, bytes(rng.randrange(256) for _ in range(img.width * img.height)))
    if blur:
        noise = noise.filter(ImageFilter.GaussianBlur(blur))
        low, high = noise.getextrema()
        noise = noise.point(lambda v: 255 * (v - low) // max(1, high - low))
    grey = Image.merge('RGB', (noise,) * 3)
    return Image.blend(img, Image.composite(img.point(lambda v: min(255, int(v * 1.5))), img.point(lambda v: v // 2), grey.convert('L')), amount)


def save(img, name):
    img.save(os.path.join(HERE, name), **({'quality': 88} if name.endswith('.jpg') else {}))
    print(name)


SIGNS = {
    'sorting_cell': ('로봇 분리수거 구역  ROBOT SORTING CELL', '#1e5aa8', '#ffffff'), 'keep_clear': ('작업 중 접근 주의  KEEP CLEAR', '#f2c21b', '#1a1a1a'),
    'can': ('캔류  CAN', '#c62828', '#ffffff'), 'pet': ('페트병  PET', '#1565c0', '#ffffff'), 'paper': ('종이류  PAPER', '#2e7d32', '#ffffff'),
    'receiving': ('하역장  RECEIVING', '#37474f', '#ffffff'), 'sorting_line': ('선별 라인  SORTING LINE', '#37474f', '#ffffff'),
    'bales': ('압축품 보관  BALES', '#37474f', '#ffffff'), 'baler': ('압축기  BALER', '#f2c21b', '#1a1a1a'), 'office': ('사무실  OFFICE', '#37474f', '#ffffff'),
    'exit': ('비상구  EXIT', '#2e7d32', '#ffffff'), 'extinguisher': ('소화기  FIRE EXTINGUISHER', '#c62828', '#ffffff'),
}
LABELS = {'plastic': ('플라스틱\nPLASTIC', '#1d4a86'), 'glass': ('유리병\nGLASS', '#1d5c2c'), 'paper': ('종이류\nPAPER', '#6b4722'), 'can': ('캔 · 고철\nCAN · METAL', '#6e5404'), 'film': ('비닐류\nFILM', '#1d5c2c'), 'general': ('일반쓰레기\nGENERAL', '#3f4448'), 'extinguisher': ('소화기\n분말 ABC', '#a01a14')}


def sign(text, back, front):
    img = Image.new('RGB', (1024, 256), back)
    draw = ImageDraw.Draw(img)
    draw.rounded_rectangle((14, 14, 1010, 242), 20, outline=front, width=8)
    words(draw, (50, 20, 974, 236), text, front, 104)
    return img


def label(text, ink):
    img = Image.new('RGB', (384, 256), '#f4f4f0')
    draw = ImageDraw.Draw(img)
    draw.rounded_rectangle((8, 8, 376, 248), 18, outline=ink, width=6)
    words(draw, (24, 16, 360, 240), text, ink, 72)
    return img


def walkway():
    """2 x 2 m, the same 1 m strip twice."""
    img = Image.new('RGB', (1024, 512), (52, 120, 74))
    draw = ImageDraw.Draw(img)
    draw.polygon([(300, 205), (600, 205), (600, 150), (740, 235), (600, 320), (600, 265), (300, 265)], '#e8e8e2')
    words(draw, (120, 380, 904, 480), '보행자 통로  WALKWAY', '#e8e8e2', 60)
    strip = speckle(speckle(img, 0.25, 1), 0.3, 2, 14)
    twice = Image.new('RGB', (1024, 1024))
    twice.paste(strip, (0, 0)), twice.paste(strip, (0, 512))
    # shortcut: a box face shows its picture upside down (v grows upwards there), so this one is stored flipped; undo it if metric_box and Scene::add_box are changed
    return twice.transpose(Image.Transpose.FLIP_TOP_BOTTOM)


def bale(colors, seed, size=(12, 60, 3, 11), count=5200):
    """1.1 m: layers of flattened pieces pressed from above."""
    n, rng = 512, random.Random(seed)
    img = Image.new('RGB', (n, n), colors[0])
    draw = ImageDraw.Draw(img)
    for _ in range(count):
        x, y, w, h = rng.uniform(-size[1], n), rng.uniform(-6, n), rng.uniform(*size[:2]), rng.uniform(*size[2:])
        k, color, lean = rng.uniform(0.55, 1.15), rng.choice(colors), rng.uniform(-5, 5)
        shade = tuple(min(255, int(c * k)) for c in color)
        draw.polygon([(x, y), (x + w, y + lean), (x + w + rng.uniform(-5, 5), y + h + lean), (x + rng.uniform(-5, 5), y + h)], shade)
        draw.line([(x, y + h), (x + w, y + h + lean)], tuple(int(c * 0.35) for c in shade), 1)
    return img


def woven():
    """0.1 m of woven polypropylene tape, 3 mm wide."""
    img = Image.new('RGB', (256, 256))
    for y in range(256):
        for x in range(256):
            over = (x // 8 + y // 8) % 2 == 0
            u = (x if over else y) % 8
            img.putpixel((x, y), tuple(int(c * (0.86 + 0.14 * math.sin(math.pi * (u + 0.5) / 8))) for c in ((226, 224, 214) if over else (214, 212, 202))))
    return img


def bag_print():
    img = Image.new('RGB', (512, 320), (222, 220, 210))
    draw = ImageDraw.Draw(img)
    words(draw, (20, 20, 492, 300), '혼합 재활용품\nMIXED RECYCLABLES', '#28407c', 84)
    return speckle(img, 0.2, 5)


def wire_mesh():
    """0.2 m: welded wire, 50 mm pitch, 4 mm wire, the rest is clear."""
    img = Image.new('RGBA', (256, 256), (150, 155, 160, 0))
    draw = ImageDraw.Draw(img)
    for i in range(4):
        a = 32 + 64 * i
        draw.rectangle((0, a - 2, 255, a + 2), (176, 180, 184, 255))
        draw.rectangle((a - 2, 0, a + 2, 255), (150, 155, 160, 255))
    return img


def wall_panel():
    """Ribbed steel cladding, 0.8 m wide: four ribs. Colour and normal map from the same profile (flat 100 · slope 25 · top 50 · slope 25 mm, 30 mm deep)."""
    n = 256
    color, normal = Image.new('RGB', (n, 8)), Image.new('RGB', (n, 8))
    for x in range(n):
        at = (x + 0.5) / n * 4 % 1.0 * 200.0  # mm in one rib
        slope = 1.2 if 100 <= at < 125 else -1.2 if 175 <= at else 0.0
        k = 1.0 / math.hypot(slope, 1.0)
        shade = 0.82 if 100 <= at < 125 or at >= 175 else 1.0
        for y in range(8):
            color.putpixel((x, y), tuple(int(c * shade) for c in (196, 200, 204)))
            normal.putpixel((x, y), (round(127.5 - 127.5 * slope * k), 128, round(127.5 + 127.5 * k)))
    return color.resize((n, n), Image.NEAREST), normal.resize((n, n), Image.NEAREST)


PLAIN = [  # goods of no real brand: name, name in English, main colour, second colour, ink
    (('탄산수', 'SPARKLING WATER'), (22, 104, 140), (214, 232, 238), '#ffffff'),
    (('보리차', 'BARLEY TEA'), (150, 96, 34), (240, 224, 190), '#fff6e0'),
    (('과일즙', 'FRUIT JUICE'), (196, 84, 30), (250, 214, 120), '#ffffff'),
]


def plain(which, size, text=True, clear=False):
    """One side of a can, bottle or carton. clear: the bottle, see-through above and below its sleeve."""
    (name, english), main, second, ink = PLAIN[which]
    w, h = size
    img = Image.new('RGB', size, main)
    draw = ImageDraw.Draw(img)
    draw.polygon([(0, h * 0.78), (w * 0.5, h * 0.66), (w, h * 0.78), (w, h), (0, h)], second)
    for i in range(5):
        x, r = w * (0.1 + 0.2 * i), h * (0.02 + 0.012 * ((i * 7) % 4))
        draw.ellipse((x - r, h * 0.86 - r, x + r, h * 0.86 + r), main)
    if text:
        words(draw, (w * 0.08, h * 0.2, w * 0.92, h * 0.5), name, ink, int(h * 0.26))
        words(draw, (w * 0.08, h * 0.52, w * 0.92, h * 0.64), english, ink, int(h * 0.1))
    img = speckle(img, 0.08, 20 + which)
    if clear:
        img.putalpha(Image.new('L', size, 235))
    return img


def twice(img):
    """The same side on both halves of a wrap."""
    out = Image.new(img.mode, (img.width * 2, img.height))
    out.paste(img, (0, 0)), out.paste(img, (img.width, 0))
    return out


if __name__ == '__main__':
    for k in range(3):
        save(twice(plain(k, (256, 256))), f'plain_can_{k + 1}.jpg')
        save(twice(plain(k, (256, 256), clear=True)), f'plain_bottle_{k + 1}.png')
        save(plain(k, (250, 550)), f'plain_carton_{k + 1}_front.jpg')
        save(plain(k, (185, 550)), f'plain_carton_{k + 1}_side.jpg')
        save(plain(k, (250, 185), text=False), f'plain_carton_{k + 1}_top.jpg')
    for name, (text, back, front) in SIGNS.items():
        save(sign(text, back, front), 'sign_' + name + '.png')
    for name, (text, ink) in LABELS.items():
        save(label(text, ink), 'label_' + name + '.png')
    save(walkway(), 'walkway.jpg')
    save(bale([(176, 134, 88), (150, 112, 72), (200, 172, 130), (120, 90, 60)], 3, (70, 260, 5, 13), 900), 'bale_cardboard.jpg')
    save(bale([(190, 215, 226), (90, 150, 200), (226, 234, 238), (150, 190, 170)], 4), 'bale_pet.jpg')
    save(bale([(188, 190, 194), (176, 48, 44), (140, 145, 150), (60, 90, 140)], 5), 'bale_can.jpg')
    save(woven(), 'woven.jpg')
    save(bag_print(), 'bag_print.jpg')
    save(wire_mesh(), 'wire_mesh.png')
    panel, relief = wall_panel()
    save(panel, 'wall_panel.png'), save(relief, 'wall_panel_normal.png')
