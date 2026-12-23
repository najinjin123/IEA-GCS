"""IEA GCS instrumentation. All positions are in logical display pixels."""

from functools import lru_cache
from math import sin, cos, pi, radians
from PySide6.QtCore import Qt, QPointF as Pt, QRectF as Rect
from PySide6.QtGui import (
    QPainter,
    QColor,
    QPen,
    QFont,
    QPainterPath,
    QPolygonF,
    QLinearGradient,
    QRadialGradient,
    QFontDatabase,
)

BG = "#0a0f16"
CARD = "#121a24"
EDGE = "#263341"
MUT = "#94a7bb"
DIM = "#758b9f"
FG = "#eef5fa"
MINT = "#4de6cd"
BLUE = "#61acff"
ORANGE = "#ffbe65"
RED = "#ff7f77"
VIOLET = "#ba9bff"
NONE = Qt.PenStyle.NoPen
EMPTY = Qt.BrushStyle.NoBrush


def fonts():
    if not QFontDatabase.families():
        for f in ["malgun", "malgunbd", "segoeui", "seguisb", "segoeuib", "consola", "consolab"]:
            QFontDatabase.addApplicationFont("C:/Windows/Fonts/" + f + ".ttf")


@lru_cache(maxsize=200)
def font(size, bold=False, face="Segoe UI"):
    f = QFont(face)
    f.setPixelSize(size)
    f.setWeight(QFont.Weight.Bold if bold else QFont.Weight.Normal)
    return f


def color(c):
    return QColor(c) if isinstance(c, str) else c


def fade(c, a):
    v = QColor(c)
    v.setAlpha(a)
    return v


def pen(c, w=1):
    return QPen(color(c), w, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap, Qt.PenJoinStyle.RoundJoin)


def grad(x, y, w, h, *stops):
    g = QLinearGradient(x, y, x + w, y + h)
    for i, v in enumerate(stops):
        g.setColorAt(i / (len(stops) - 1), color(v))
    return g


class Draw:
    def __init__(self, p):
        self.p = p
        p.setRenderHint(QPainter.RenderHint.Antialiasing)

    def txt(self, x, y, value, size=14, c=FG, b=False, align="l", mono=False):
        p = self.p
        s = str(value)
        face = (
            "Malgun Gothic"
            if any("가" <= i <= "힣" for i in s)
            else ("Consolas" if mono else "Segoe UI")
        )
        p.setFont(font(size, b, face))
        p.setPen(color(c))
        m = p.fontMetrics()
        width = m.horizontalAdvance(s)
        p.drawText(
            Pt(x - width * {"l": 0, "c": 0.5, "r": 1}[align], y + (m.ascent() - m.descent()) / 2), s
        )
        return width

    def box(self, x, y, w, h, r=9, c=CARD, edge=None):
        p = self.p
        p.setPen(pen(edge) if edge else NONE)
        p.setBrush(color(c) if c else EMPTY)
        p.drawRoundedRect(Rect(x, y, w, h), r, r)

    def line(self, x, y, x2, y2, c=EDGE, w=1):
        self.p.setPen(pen(c, w))
        self.p.drawLine(Pt(x, y), Pt(x2, y2))

    def circle(self, x, y, r, c=None, stroke=None, w=1, ry=None):
        self.p.setPen(pen(stroke, w) if stroke else NONE)
        self.p.setBrush(color(c) if c else EMPTY)
        self.p.drawEllipse(Pt(x, y), r, r if ry is None else ry)

    def poly(self, points, c, edge=None, w=1):
        self.p.setBrush(color(c) if c else EMPTY)
        self.p.setPen(pen(edge, w) if edge else NONE)
        self.p.drawPolygon(QPolygonF([Pt(*v) for v in points]))

    def glow(self, x, y, r, c, alpha=95):
        g = QRadialGradient(x, y, r)
        g.setColorAt(0, fade(c, alpha))
        g.setColorAt(1, fade(c, 0))
        self.circle(x, y, r, g)

    def logo(self, x, y, r):
        # North-facing navigation mark with a split wing.
        def path(points, fill):
            self.poly([(x+r*a, y+r*b) for a,b in points], fill)
        path([(0,-.99),(-.91,.79),(-.18,.47)], MINT)
        path([(0,-.99),(.91,.79),(.18,.47)], "#c3fff3")
        path([(0,-.08),(-.09,.48),(0,.94),(.09,.48)], MINT)

    def icon(self, name, x, y, c=MUT, s=1.0):
        p = self.p
        p.save()
        p.translate(x, y)
        p.scale(s, s)
        ln = lambda a, b, d, e: self.line(a, b, d, e, c, 1.65)
        if name == "cross":
            self.circle(0, 0, 7, None, c, 1.6)
            for i in range(4):
                ln(0, 5, 0, 10)
                p.rotate(90)
            self.circle(0, 0, 1.6, c)
        elif name == "cube":
            self.poly([(0, -9), (8, -4.5), (8, 4.5), (0, 9), (-8, 4.5), (-8, -4.5)], None, c, 1.45)
            ln(-8, -4, 0, 0)
            ln(0, 0, 8, -4)
            ln(0, 0, 0, 9)
        elif name == "signal":
            for i in range(4):
                self.box(i * 4 - 7, 5 - i * 4, 2.5, 3 + i * 4, 1, c)
        elif name == "wave":
            for a, b in zip(
                [(-10, 1), (-5, 1), (-2, -8), (2, 8), (5, 1)],
                [(-5, 1), (-2, -8), (2, 8), (5, 1), (10, 1)],
            ):
                ln(*a, *b)
        elif name == "path":
            self.circle(-6, 6, 2.7, None, c, 1.4)
            self.circle(6, -6, 2.7, None, c, 1.4)
            ln(-6, 3, -6, -5)
            ln(-6, -5, 3, -5)
            ln(-1, 5, 6, 5)
            ln(6, 5, 6, 1)
        elif name == "sliders":
            for dy, a in [(-6, -3), (0, 4), (6, -1)]:
                ln(-9, dy, a - 3, dy)
                ln(a + 3, dy, 9, dy)
                self.circle(a, dy, 2.2, None, c, 1.5)
        elif name == "pause":
            self.box(-5.5, -6.8, 3.8, 13.6, 1, c)
            self.box(1.7, -6.8, 3.8, 13.6, 1, c)
        elif name == "play":
            self.poly([(-5, -8), (7, 0), (-5, 8)], c)
        elif name == "reset":
            p.setPen(pen(c, 1.6))
            p.setBrush(EMPTY)
            p.drawArc(Rect(-7, -7, 14, 14), -135 * 16, 280 * 16)
            ln(-6, -9, -6, -3)
            ln(-6, -3, -1, -3)
        elif name == "battery":
            self.box(-10, -5.3, 17, 10.6, 2, None, c)
            self.box(-7.8, -3, 11.5, 6, 1, c)
            ln(9, -1, 9, 1)
        elif name == "down":
            ln(0, -8, 0, 3)
            ln(-4, -1, 0, 3)
            ln(4, -1, 0, 3)
            ln(-7, 4, -7, 8)
            ln(-7, 8, 7, 8)
            ln(7, 4, 7, 8)
        elif name == "key":
            self.box(-10, -6.5, 20, 13, 2, None, c)
            for i in range(-2, 3):
                self.circle(i * 3.3, -2, 1, c)
            ln(-4, 2, 4, 2)
        p.restore()

    def attitude(self, x, y, r, roll, pitch):
        p = self.p
        p.save()
        p.translate(x, y)
        p.scale(r / 90, r / 90)
        self.circle(0, 0, 91, "#0c121b", "#334355", 1.1)
        self.circle(0, 0, 84, None, "#405063")
        clip = QPainterPath()
        clip.addEllipse(Pt(0, 0), 81, 81)
        p.save()
        p.setClipPath(clip)
        p.rotate(-roll)
        p.translate(0, pitch * 1.48)
        self.box(-200, -400, 400, 400, 0, grad(0, -90, 0, 90, "#174e88", "#519ed6"))
        self.box(-200, 0, 400, 400, 0, grad(0, 0, 0, 90, "#856552", "#4a342c"))
        self.line(-110, 0, 110, 0, "#f3faff", 1.8)
        for i in range(-90, 91, 5):
            if not i or abs(i - pitch) > 33:
                continue
            yy = -i * 1.48
            ll = 17 if i % 10 == 0 else 8
            self.line(-ll, yy, ll, yy, fade(FG, 190))
            if i % 10 == 0:
                self.txt(-ll - 5, yy, abs(i), 10, FG, True, "r")
                self.txt(ll + 5, yy, abs(i), 10, FG, True)
        p.restore()
        p.save()
        p.rotate(-roll)
        for i in (-60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60):
            p.save()
            p.rotate(i)
            self.line(0, -79, 0, -68 if i % 30 == 0 else -74, FG, 1.55)
            p.restore()
        p.restore()
        self.poly([(0, -80), (-5, -70), (5, -70)], ORANGE)
        for col, w in [("#312616", 5), ("#ffcd64", 3)]:
            for sign in (-1, 1):
                self.line(sign * 56, 0, sign * 18, 0, col, w)
                self.line(sign * 18, 0, sign * 18, 8, col, w)
        self.circle(0, 0, 3, ORANGE, "#493119")
        p.restore()

    def drone(self, x, y, w, h, roll, pitch, heading, clock, top=False):
        """Orthographic projection from body right-forward-up through bank, pitch and yaw."""
        p = self.p
        p.save()
        p.translate(x, y)
        scale = min(
            w / 528, h / (534 if top else 292 + min(225, 4.5 * max(0, abs(roll) + abs(pitch) - 4)))
        )
        p.scale(scale, scale)
        r, a, b, v = map(radians, (roll, pitch, heading, 90 if top else 30))
        cr, sr, cp, sp, cy, sy, cv, sv = cos(r), sin(r), cos(a), sin(a), cos(b), sin(b), cos(v), sin(v)

        def project(X, Y, Z):
            X, Z = cr * X + sr * Z, -sr * X + cr * Z
            Y, Z = cp * Y - sp * Z, sp * Y + cp * Z
            X, Y = cy * X + sy * Y, -sy * X + cy * Y
            return X, -sv * Y - cv * Z, cv * Y - sv * Z

        def pt(*u):
            return project(*u)[:2]

        def shape(outline, z, c, edge=None):
            self.poly([pt(i, j, z) for i, j in outline], c, edge, 0.75)

        def solid(outline, z0, z1, topcol, light="#496076", dark="#243447"):
            sides = []
            for l, m in zip(outline, outline[1:] + outline[:1]):
                dep = project(*l, 0)[2] + project(*m, 0)[2]
                sides.append(
                    (
                        dep,
                        [pt(*l, z0), pt(*m, z0), pt(*m, z1), pt(*l, z1)],
                        light if abs(m[0] - l[0]) > abs(m[1] - l[1]) else dark,
                    )
                )
            for _, points, c in sorted(sides, key=lambda q: -q[0]):
                self.poly(points, c, "#1d2939", 0.6)
            shape(outline, z1, topcol, "#87a0b1")

        def ring(X, Y, Z, R, n=32):
            return [(X + R * cos(i * 2 * pi / n), Y + R * sin(i * 2 * pi / n)) for i in range(n)]

        # Floor level and bearing scale, fixed to geographic north.
        self.circle(0, 11, 212, fade("#20455e", 52), "#304557", 1, 212 * sv)
        self.circle(0, 11, 187, None, "#243c50", 1, 187 * sv)
        for i in range(0, 360, 3):
            t = radians(i)
            k = 201 if i % 30 == 0 else 208
            self.line(
                k * sin(t),
                11 - k * sv * cos(t),
                212 * sin(t),
                11 - 212 * sv * cos(t),
                "#688398" if i % 30 == 0 else "#3e5769",
                1,
            )
        for i, label in enumerate("NESW"):
            self.txt(
                226 * sin(i * pi / 2),
                11 - 226 * sv * cos(i * pi / 2),
                label,
                11,
                MINT if not i else DIM,
                True,
                "c",
                True,
            )
        self.poly(
            [
                (d * sy + s * cy, 11 + sv * (-d * cy + s * sy))
                for d, s in [(215, 0), (198, 7), (201, 0), (198, -7)]
            ],
            MINT,
        )
        self.circle(0, 13, 71, fade("#03080e", 80), None, 1, 71 * sv)
        # Motor centers and carbon arms
        motors = [(-104, 104), (104, 104), (104, -104), (-104, -104)]
        order = sorted(range(4), key=lambda i: -project(*motors[i], 0)[2])
        for idx in order:
            X, Y = motors[idx]
            s = 1 if X > 0 else -1
            u = 1 if Y > 0 else -1
            wing = [(i * s, j * u) for i, j in [(6, 29), (25, 9), (111, 95), (96, 111)]]
            solid(wing, -9, 1, grad(-50, -70, 140, 165, "#435367", "#718396", "#344559"))
            shape([(i * s, j * u) for i, j in [(26, 32), (34, 26), (99, 94), (94, 99)]], 1, "#1b2936")
            self.line(*pt(44 * s, 42 * u, 2), *pt(91 * s, 89 * u, 2), "#455b72", 1.7)
            for a0 in (56, 62):
                self.line(
                    *pt((a0 - 7) * s, (a0 + 6) * u, 2),
                    *pt((a0 + 6) * s, (a0 - 7) * u, 2),
                    MINT if u > 0 else ORANGE,
                    2.7,
                )
            for t in (39, 84):
                self.circle(*pt(t * s, t * u, 2), 1.8, "#a4b1bf", "#1b2632")
        body = [(-29, -48), (29, -48), (42, -31), (38, 29), (24, 54), (-24, 54), (-38, 29), (-42, -31)]
        solid(body, -20, 7, grad(-22, -35, 60, 80, "#606f82", "#364455"), "#263849", "#172735")
        for s in (-1, 1):
            self.line(*pt(34 * s, -33, -20), *pt(39 * s, -40, -29), "#263644", 5)
            self.line(*pt(39 * s, -46, -29), *pt(39 * s, 26, -29), "#40505d", 4)
            strip = [(s * i, j) for i, j in [(27, -32), (36, -30), (34, 25), (26, 41)]]
            shape(strip, 8, "#171f2b")
            for yy in range(-26, 24, 7):
                self.line(*pt(s * 29, yy, 9), *pt(s * 34, yy + 2, 9), "#798b99", 1.3)
        cover = [(-18, -42), (18, -42), (29, -25), (23, 35), (12, 48), (-12, 48), (-23, 35), (-29, -25)]
        solid(
            cover, 8, 20, grad(-23, -10, 48, 43, "#eff6ff", "#b6c7d4", "#f4fcff"), "#90a7b7", "#6e8498"
        )
        shape(
            [(-14, -33), (14, -33), (18, -14), (13, 24), (0, 37), (-13, 24), (-18, -14)],
            21,
            "#213346",
            "#698190",
        )
        shape([(-9, -6), (0, 14), (9, -6), (0, -1)], 22, MINT)
        for yy in (-17, -22, -27):
            self.line(*pt(-7, yy, 22), *pt(7, yy, 22), "#536778", 1.8)
        for s in (-1, 1):
            self.line(*pt(s * 12, -48, -3), *pt(s * 24, -48, -3), ORANGE, 3)
            self.line(*pt(s * 23, 21, 21), *pt(s * 13, 42, 21), "#008e91", 3)
        for idx in order:
            X, Y = motors[idx]
            accent = MINT if Y > 0 else ORANGE
            for z, radius, rim in [
                (-14, 14, "#111c28"),
                (-10, 15, "#435263"),
                (-7, 14, accent),
                (-4, 15, "#202f40"),
                (0, 14, "#394958"),
                (5, 14, "#bc8051"),
                (8, 14, "#223647"),
                (12, 14, "#556b7e"),
                (14, 12, "#152231"),
            ]:
                shape(ring(X, Y, z, radius, 20), z, rim)
            for n in range(8):
                t = n * pi / 4
                self.line(
                    *pt(X + 7 * cos(t), Y + 7 * sin(t), 15),
                    *pt(X + 11 * cos(t), Y + 11 * sin(t), 15),
                    "#c88b52",
                    1.8,
                )
            self.glow(*pt(X, Y, -5), 22, accent, 48)
            shape(ring(X, Y, 17, 93, 68), 17, fade("#b8e4ff", 13), fade("#9ec8df", 76))
            for j in (0, pi):
                t = clock * (2.9 if idx % 2 else -2.9) + idx * 1.27 + j
                for z in range(8):
                    angle = t - z * 0.14
                    self.line(
                        *pt(X + 91 * cos(angle), Y + 91 * sin(angle), 18),
                        *pt(X + 91 * cos(angle - 0.135), Y + 91 * sin(angle - 0.135), 18),
                        fade(accent, 165 - z * 18),
                        1.7,
                    )
                blade = [
                    (X + i * cos(t) - j1 * sin(t), Y + i * sin(t) + j1 * cos(t))
                    for i, j1 in [
                        (3, -3),
                        (24, -6),
                        (65, -7),
                        (90, -2),
                        (91, 3),
                        (76, 6),
                        (49, 8),
                        (16, 4),
                        (3, 3),
                    ]
                ]
                shape(blade, 19, fade("#859fb3", 161), fade("#d2e9f5", 128))
            shape(ring(X, Y, 20, 7, 12), 20, "#adbfcf", "#506376")
            shape(ring(X, Y, 23, 4, 6), 23, "#304357")
            self.circle(*pt(X, Y, 24), 1.5, FG)
        p.restore()
