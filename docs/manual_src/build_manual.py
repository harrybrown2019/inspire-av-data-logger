"""Build the INSPIRE AV Data Logger user manual (PDF) from the screenshots in shots/."""
import json
import os
import sys

from PIL import Image, ImageDraw, ImageFont
from reportlab.lib import colors
from reportlab.lib.enums import TA_CENTER, TA_LEFT
from reportlab.lib.pagesizes import letter
from reportlab.lib.styles import ParagraphStyle
from reportlab.lib.units import inch
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.platypus import (BaseDocTemplate, CondPageBreak, Flowable, Frame, Image as RLImage,
                                KeepTogether, NextPageTemplate, PageBreak, PageTemplate, Paragraph, Spacer,
                                Table, TableStyle)
from reportlab.platypus.tableofcontents import TableOfContents

HERE = os.path.dirname(os.path.abspath(__file__))
SHOTS = os.path.join(HERE, "shots")
ANN = os.path.join(HERE, "annotated")
os.makedirs(ANN, exist_ok=True)
OUT = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, "manual.pdf")
BOXES = json.load(open(os.path.join(SHOTS, "boxes.json")))

# ------------------------------------------------------------------ fonts
FD = "/usr/share/fonts/truetype"
pdfmetrics.registerFont(TTFont("Body", f"{FD}/noto/NotoSans-Regular.ttf"))
pdfmetrics.registerFont(TTFont("Body-Bold", f"{FD}/noto/NotoSans-Bold.ttf"))
pdfmetrics.registerFont(TTFont("Body-Italic", f"{FD}/noto/NotoSans-Italic.ttf"))
pdfmetrics.registerFont(TTFont("Body-BoldItalic", f"{FD}/noto/NotoSans-BoldItalic.ttf"))
pdfmetrics.registerFontFamily("Body", normal="Body", bold="Body-Bold", italic="Body-Italic",
                              boldItalic="Body-BoldItalic")
pdfmetrics.registerFont(TTFont("Sym", f"{FD}/dejavu/DejaVuSans.ttf"))
pdfmetrics.registerFont(TTFont("Sym-Bold", f"{FD}/dejavu/DejaVuSans-Bold.ttf"))
pdfmetrics.registerFont(TTFont("Mono", f"{FD}/dejavu/DejaVuSansMono.ttf"))
SYMS = "▶■●◀⬇⟳✓→←▾"

INK = colors.HexColor("#0f172a")
MUTED = colors.HexColor("#475569")
ACCENT = colors.HexColor("#2563eb")
AMBER = colors.HexColor("#f59e0b")
LIGHT = colors.HexColor("#eef2ff")
RULE = colors.HexColor("#cbd5e1")
RED = colors.HexColor("#dc2626")


def _unnest(items):
    for f in items:
        if isinstance(f, list):
            yield from _unnest(f)
        elif isinstance(f, KeepTogether):
            yield from _unnest(f._content)
        else:
            yield f


def KT(items):
    """KeepTogether without nesting (a nested KeepTogether reports a huge height and forces a page break)."""
    return KeepTogether(list(_unnest(items)))


def sym(text):
    out = []
    for ch in text:
        out.append(f'<font name="Sym">{ch}</font>' if ch in SYMS else ch)
    return "".join(out)


S = {
    "body": ParagraphStyle("body", fontName="Body", fontSize=10, leading=14.2, textColor=INK, spaceAfter=6),
    "small": ParagraphStyle("small", fontName="Body", fontSize=8.6, leading=11.5, textColor=MUTED),
    "cap": ParagraphStyle("cap", fontName="Body-Italic", fontSize=8.6, leading=11.5, textColor=MUTED,
                          spaceBefore=3, spaceAfter=8),
    "h1": ParagraphStyle("h1", fontName="Body-Bold", fontSize=20, leading=25, textColor=INK, spaceBefore=4,
                         spaceAfter=10),
    "h2": ParagraphStyle("h2", fontName="Body-Bold", fontSize=13.5, leading=18, textColor=ACCENT, spaceBefore=12,
                         spaceAfter=5),
    "h3": ParagraphStyle("h3", fontName="Body-Bold", fontSize=11, leading=15, textColor=INK, spaceBefore=8,
                         spaceAfter=3),
    "cell": ParagraphStyle("cell", fontName="Body", fontSize=9, leading=12.2, textColor=INK),
    "cellb": ParagraphStyle("cellb", fontName="Body-Bold", fontSize=9, leading=12.2, textColor=INK),
    "bullet": ParagraphStyle("bullet", fontName="Body", fontSize=10, leading=14.2, textColor=INK,
                             leftIndent=14, bulletIndent=3, spaceAfter=2.5),
    "num": ParagraphStyle("num", fontName="Body", fontSize=10, leading=14.2, textColor=INK,
                          leftIndent=20, bulletIndent=2, spaceAfter=3.5),
    "note": ParagraphStyle("note", fontName="Body", fontSize=9.4, leading=13.2, textColor=INK),
    "code": ParagraphStyle("code", fontName="Mono", fontSize=8.4, leading=11.5, textColor=INK,
                           backColor=colors.HexColor("#f1f5f9"), borderPadding=(4, 5, 4, 5), spaceBefore=3,
                           spaceAfter=8, leftIndent=5, rightIndent=5),
}
AVAIL_W = letter[0] - 1.5 * inch


def P(text, st="body"):
    return Paragraph(sym(text), S[st])


def bullets(items, st="bullet"):
    return [Paragraph(sym(t), S[st], bulletText="•") for t in items]


def steps(items):
    return [Paragraph(sym(t), S["num"], bulletText=f"{i}.") for i, t in enumerate(items, 1)]


def code(text):
    return Paragraph(text.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;").replace("\n", "<br/>"),
                     S["code"])


def table(rows, widths, head=True, zebra=True):
    data = [[c if isinstance(c, Flowable) else Paragraph(sym(str(c)), S["cellb" if (head and r == 0) else "cell"])
             for c in row] for r, row in enumerate(rows)]
    t = Table(data, colWidths=widths, repeatRows=1 if head else 0, hAlign="LEFT")
    st = [("VALIGN", (0, 0), (-1, -1), "TOP"), ("LINEBELOW", (0, 0), (-1, -1), 0.4, RULE),
          ("TOPPADDING", (0, 0), (-1, -1), 4), ("BOTTOMPADDING", (0, 0), (-1, -1), 4),
          ("LEFTPADDING", (0, 0), (-1, -1), 5), ("RIGHTPADDING", (0, 0), (-1, -1), 5)]
    if head:
        st += [("BACKGROUND", (0, 0), (-1, 0), LIGHT), ("LINEBELOW", (0, 0), (-1, 0), 0.8, ACCENT)]
    t.setStyle(TableStyle(st))
    return t


def callout(text, kind="note"):
    col = {"note": (colors.HexColor("#eff6ff"), ACCENT), "warn": (colors.HexColor("#fef2f2"), RED),
           "tip": (colors.HexColor("#f0fdf4"), colors.HexColor("#16a34a"))}[kind]
    label = {"note": "Note", "warn": "Safety", "tip": "Tip"}[kind]
    t = Table([[Paragraph(sym(f"<b>{label}.</b> {text}"), S["note"])]], colWidths=[AVAIL_W])
    t.setStyle(TableStyle([("BACKGROUND", (0, 0), (-1, -1), col[0]), ("LINEBEFORE", (0, 0), (0, -1), 3, col[1]),
                           ("LEFTPADDING", (0, 0), (-1, -1), 10), ("RIGHTPADDING", (0, 0), (-1, -1), 8),
                           ("TOPPADDING", (0, 0), (-1, -1), 6), ("BOTTOMPADDING", (0, 0), (-1, -1), 6)]))
    return KeepTogether([Spacer(1, 3), t, Spacer(1, 7)])


# ------------------------------------------------------------------ screenshots with numbered callouts
BADGE_FONT = f"{FD}/dejavu/DejaVuSans-Bold.ttf"


def annotate(name, keys, width_pt, badge_pt=6.2):
    """Draw an amber outline + numbered badge on each marked widget. Returns (path, w_px, h_px)."""
    im = Image.open(os.path.join(SHOTS, name + ".png")).convert("RGB")
    if not keys:
        return os.path.join(SHOTS, name + ".png"), im.width, im.height
    scale = width_pt / im.width                       # pt per px once placed in the PDF
    r = max(9, int(badge_pt / scale))
    pad = r + 2
    canvas = Image.new("RGB", (im.width + 2 * pad, im.height + 2 * pad), (255, 255, 255))
    canvas.paste(im, (pad, pad))
    d = ImageDraw.Draw(canvas)
    lw = max(2, int(1.2 / scale))
    font = ImageFont.truetype(BADGE_FONT, int(r * 1.25))
    marks = BOXES[name]["marks"]
    for n, k in enumerate(keys, 1):
        x, y, w, h = marks[k]
        x, y = x + pad, y + pad
        d.rounded_rectangle((x - lw, y - lw, x + w + lw, y + h + lw), radius=max(4, lw * 3), outline=(245, 158, 11),
                            width=lw)
    for n, k in enumerate(keys, 1):
        x, y, w, h = marks[k]
        cx, cy = x + pad, y + pad
        d.ellipse((cx - r, cy - r, cx + r, cy + r), fill=(245, 158, 11), outline=(255, 255, 255), width=max(2, lw))
        d.text((cx, cy + 1), str(n), fill=(15, 23, 42), font=font, anchor="mm")
    path = os.path.join(ANN, name + ".png")
    canvas.save(path)
    return path, canvas.width, canvas.height


class Badge(Flowable):
    def __init__(self, n, r=7.2):
        super().__init__()
        self.n, self.r = n, r
        self.width = self.height = 2 * r

    def draw(self):
        c = self.canv
        c.setFillColor(AMBER)
        c.circle(self.r, self.r, self.r, stroke=0, fill=1)
        c.setFillColor(INK)
        c.setFont("Body-Bold", 8.5)
        c.drawCentredString(self.r, self.r - 3, str(self.n))


def figure(name, caption, legend=None, width=AVAIL_W, keys=None):
    """Screenshot (annotated if legend is given) + caption + numbered legend, kept together."""
    keys = keys if keys is not None else ([k for k, _ in legend] if legend else [])
    path, wpx, hpx = annotate(name, keys, width)
    h = width * hpx / wpx
    img = RLImage(path, width=width, height=h)
    img.hAlign = "CENTER"
    parts = [Spacer(1, 4), _framed(img, width, h), Paragraph(sym(caption), S["cap"])]
    if not legend:
        return KeepTogether(parts)
    rows = [[Badge(i), Paragraph(sym(t), S["cell"])] for i, (_, t) in enumerate(legend, 1)]
    t = Table(rows, colWidths=[22, AVAIL_W - 22], hAlign="LEFT")
    t.setStyle(TableStyle([("VALIGN", (0, 0), (-1, -1), "TOP"), ("TOPPADDING", (0, 0), (-1, -1), 2.5),
                           ("BOTTOMPADDING", (0, 0), (-1, -1), 2.5), ("LEFTPADDING", (0, 0), (-1, -1), 0)]))
    # the screenshot stays with its caption and the first legend lines; the rest of the legend may flow on
    first = t.split(AVAIL_W, 60)
    if len(first) == 2:
        return [KeepTogether(parts + [first[0]]), first[1], Spacer(1, 8)]
    return [KeepTogether(parts + [t]), Spacer(1, 8)]


def _framed(img, w, h):
    t = Table([[img]], colWidths=[w + 2], rowHeights=[h + 2], hAlign="CENTER")
    t.setStyle(TableStyle([("BOX", (0, 0), (-1, -1), 0.6, RULE), ("LEFTPADDING", (0, 0), (-1, -1), 1),
                           ("RIGHTPADDING", (0, 0), (-1, -1), 1), ("TOPPADDING", (0, 0), (-1, -1), 1),
                           ("BOTTOMPADDING", (0, 0), (-1, -1), 1), ("ALIGN", (0, 0), (-1, -1), "CENTER")]))
    return t


def plain(name, caption, width):
    return figure(name, caption, None, width=width, keys=[])


# ------------------------------------------------------------------ document with TOC + header / footer
class Doc(BaseDocTemplate):
    def __init__(self, path, **kw):
        super().__init__(path, pagesize=letter, leftMargin=0.75 * inch, rightMargin=0.75 * inch,
                         topMargin=0.85 * inch, bottomMargin=0.8 * inch, **kw)
        frame = Frame(self.leftMargin, self.bottomMargin, self.width, self.height, id="f")
        self.addPageTemplates([PageTemplate("cover", [frame], onPage=self._cover),
                               PageTemplate("body", [frame], onPage=self._page)])
        self.h1n = 0

    def afterFlowable(self, f):
        if isinstance(f, Paragraph) and f.style.name in ("h1", "h2"):
            text = f.getPlainText()
            level = 0 if f.style.name == "h1" else 1
            key = f"k{id(f)}"
            self.canv.bookmarkPage(key)
            self.canv.addOutlineEntry(text, key, level=level, closed=level > 0)
            self.notify("TOCEntry", (level, text, self.page, key))

    def _cover(self, c, doc):
        c.saveState()
        c.setFillColor(colors.HexColor("#0b1120"))
        c.rect(0, letter[1] - 3.1 * inch, letter[0], 3.1 * inch, stroke=0, fill=1)
        c.restoreState()

    def _page(self, c, doc):
        c.saveState()
        c.setStrokeColor(RULE)
        c.setLineWidth(0.5)
        c.line(doc.leftMargin, letter[1] - 0.6 * inch, letter[0] - doc.rightMargin, letter[1] - 0.6 * inch)
        c.setFont("Body", 8)
        c.setFillColor(MUTED)
        c.drawString(doc.leftMargin, letter[1] - 0.52 * inch, "INSPIRE AV Data Logger  ·  User manual")
        c.drawRightString(letter[0] - doc.rightMargin, letter[1] - 0.52 * inch, "December 2026")
        c.line(doc.leftMargin, 0.6 * inch, letter[0] - doc.rightMargin, 0.6 * inch)
        c.drawRightString(letter[0] - doc.rightMargin, 0.45 * inch, f"Page {doc.page}")
        c.restoreState()


def h1(t):
    return [CondPageBreak(2.2 * inch), Paragraph(t, S["h1"])]


def h2(t):
    return [CondPageBreak(1.4 * inch), Paragraph(t, S["h2"])]


def h3(t):
    return [Paragraph(sym(t), S["h3"])]


# ------------------------------------------------------------------ the workflow diagram
class Flow(Flowable):
    STEPS = [("1", "Run folder", "Data control"), ("2", "Drive", "Road test tab"),
             ("3", "Data download", "LeafSpy · comma"), ("4", "Process", "20 Hz + merge"),
             ("", "View data", "plots · map · cameras")]

    def __init__(self, width):
        super().__init__()
        self.width, self.height = width, 78

    def draw(self):
        c = self.canv
        n = len(self.STEPS)
        gap = 16
        bw = (self.width - gap * (n - 1)) / n
        for i, (num, title, sub) in enumerate(self.STEPS):
            x = i * (bw + gap)
            c.setFillColor(LIGHT if num else colors.HexColor("#ecfdf5"))
            c.setStrokeColor(ACCENT if num else colors.HexColor("#16a34a"))
            c.setLineWidth(1)
            c.roundRect(x, 8, bw, 62, 8, stroke=1, fill=1)
            if num:
                c.setFillColor(ACCENT)
                c.circle(x + 14, 56, 8, stroke=0, fill=1)
                c.setFillColor(colors.white)
                c.setFont("Body-Bold", 8.5)
                c.drawCentredString(x + 14, 53, num)
            c.setFillColor(INK)
            c.setFont("Body-Bold", 10)
            c.drawCentredString(x + bw / 2, 34, title)
            c.setFont("Body", 8)
            c.setFillColor(MUTED)
            c.drawCentredString(x + bw / 2, 20, sub)
            if i < n - 1:
                ax = x + bw + 2
                c.setStrokeColor(MUTED)
                c.setFillColor(MUTED)
                c.line(ax, 39, ax + gap - 5, 39)
                p = c.beginPath()
                p.moveTo(ax + gap - 4, 39)
                p.lineTo(ax + gap - 9, 42.5)
                p.lineTo(ax + gap - 9, 35.5)
                p.close()
                c.drawPath(p, stroke=0, fill=1)


# ------------------------------------------------------------------ content
story = []
cover_title = ParagraphStyle("ct", fontName="Body-Bold", fontSize=30, leading=36, textColor=colors.white)
cover_sub = ParagraphStyle("cs", fontName="Body", fontSize=13, leading=18, textColor=colors.HexColor("#cbd5e1"))
story += [Spacer(1, 0.55 * inch), Paragraph("INSPIRE AV Data Logger", cover_title), Spacer(1, 6),
          Paragraph("User manual: recording a road test, collecting the logs, and viewing the data", cover_sub),
          Spacer(1, 1.15 * inch)]
path, wpx, hpx = annotate("11_road_running", [], AVAIL_W)
story += [_framed(RLImage(path, width=AVAIL_W, height=AVAIL_W * hpx / wpx), AVAIL_W, AVAIL_W * hpx / wpx),
          Spacer(1, 14),
          P("This manual walks through every part of the AV logger window with screenshots: the <b>Collect data</b> "
            "tab (<b>Data control</b> and <b>Road test</b>) and the <b>View data</b> tab. Section 5 is a "
            "step-by-step checklist for a complete road test."),
          P("Covers the version of 16 December 2026.", "small"),
          NextPageTemplate("body"), PageBreak()]

toc = TableOfContents()
toc.levelStyles = [
    ParagraphStyle("t0", fontName="Body-Bold", fontSize=11, leading=14.6, leftIndent=0, textColor=INK),
    ParagraphStyle("t1", fontName="Body", fontSize=9.4, leading=11.6, leftIndent=16, textColor=MUTED),
]
story += [Paragraph("Contents", ParagraphStyle("ctitle", parent=S["h1"])), toc, PageBreak()]

# Quick start ----------------------------------------------------------
story += h1("Quick start: collecting data manually")
story += [P("The short version of a drive driven by hand, recorded with ROS, the comma and LeafSpy Pro. "
            "Details are in sections 3 and 4.")]
story += h3("Start")
story += steps([
    "Start the logger: double-click <b>INSPIRE AV Data Logger</b> on the desktop (section 2).",
    "<b>Collect data › Data control › 1 Run folder › + New run</b>, then <b>Create</b>. Check that the new run is "
    "selected: everything below goes into it (3.1).",
    "LeafSpy Pro on the iPhone, adapter in the OBD-II port: check that <b>Settings › Model year</b> is set to "
    "<b>BMS</b>, needed for the 2 Hz log rate. Keep the app open for the whole drive (3.3).",
    "<b>2 Drive › road_test</b>, then <b>▶ Start road test</b>. It starts the sensor drivers; for a manual drive "
    "you never engage. Wait until the rows in <b>Background processes</b> turn green (4.1).",
])
story += h3("Record")
story += steps([
    "<b>Restart the car</b> (power off, then on) so the comma starts a new route, and wait until the comma is "
    "active (its screen shows the camera view).",
    "Wait until the pill left of <b>● Record</b> says <b>comma clock synced</b> (green). The comma has no "
    "battery clock, so its time is only right once it is synced; without it the merge fails.",
    "<b>ROS bag recording › ● Record</b>. Wait for <b>24/24 topics</b> (4.2).",
    "Drive the test.",
    "After the test: <b>ROS bag recording › ■ Stop</b>.",
    "<b>Restart the car</b> again. This ends the comma route, so the test is one route of its own.",
])
story += h3("Download")
story += steps([
    "comma: open <b>connect.comma.ai</b> and find the route by its start time and the dash cam picture.",
    "Upload it: <b>upload all logs</b>, and optionally the <b>3 cameras</b>.",
    "Make the route <b>public</b> and turn on <b>preserve</b>, so it can be downloaded without a login and is "
    "not deleted.",
    "Copy the route ID. In <b>3 Data download › comma route ID</b>, paste it with the last <b>/</b> and the "
    "number after it removed (<font name='Mono'>dongle/route</font>), so the whole route is downloaded, not "
    "one segment. Click <b>⬇ Download from comma connect</b> (3.3).",
    "LeafSpy: close LeafSpy Pro and open it again, which makes it upload the log to Dropbox at once, or just "
    "wait 1 minute.",
    "Download the newest LeafSpy log from Dropbox into <font name='Mono'>~/Downloads</font>.",
    "<b>3 Data download › ⬇ Latest from Downloads</b>: it loads the most recent download into the run.",
    "<b>4 Process › ▶ Run selected</b> with all four steps ticked, ending with <b>Merge</b>. Wait until it "
    "reports done; the result is <font name='Mono'>&lt;run&gt;/merged_data_20hz.csv</font> (3.4).",
    "<b>View data</b> to check the result (section 6).",
])

# Common issues --------------------------------------------------------
story += [PageBreak()]
story += h1("Common issues and solutions")
story += h3("1. Red brake warning light after the car sat for several days")
story += steps([
    "Turn the car off.",
    "Press <b>OFF</b> on the battery remote fob, wait a few seconds, then press <b>ON</b>.",
    "Power the car on.",
    "If the red brake light is still there, repeat: car off, battery remote OFF then ON, car on. It should go "
    "away after 1 to 3 tries.",
])
story += h3("2. The camping battery in the trunk is dead or not charging")
story += steps([
    "Power the car on and check the <b>red indicator light</b> on the plug in the cigarette lighter socket of "
    "the driver-seat console.",
    "If it is off, push the plug in fully and rotate it a little to help the contact, until the light comes on.",
    "If the light is on and the battery still does not show charging, check the red wire-to-wire plug at the "
    "<b>front right corner of the trunk</b>. It is buried under the thick black lidar cable. Push the plug "
    "together firmly so the battery charges.",
])
story += h3("3. The merge fails")
story += bullets([
    "Almost always the three sources (ROS, LeafSpy, comma) do not overlap in time. The error in the <b>Log</b> "
    "lists each source's start and end time: find the one that is off. A comma time in 1970 or 2023 means the "
    "comma clock was not synced when recording started (see the Quick start).",
    "Once you know which source is the problem, you may need to collect the data again.",
    "If you collected only 1 or 2 sources, you don't need the merge: untick <b>Merge</b> (and the missing "
    "sources) in <b>4 Process</b>. The 20 Hz table of each source is still made.",
    "A 2-source merge is a small code change, easy to make with Claude Code or Codex.",
])
story += h3("4. GPS navigation mode: the speed drops to 6–9 mph and stops following the target")
story += bullets([
    "If the actual speed suddenly drops to 6–9 mph and no longer follows the orange target line in the "
    "<b>Speed view</b>, press the <b>brake pedal</b> to take over.",
    "Drive the car back to the start by hand, restart the car, stop and start the road test, and test again.",
    "Why: it happens now and then when the acceleration command rises faster than the car allows. The car then "
    "cuts the acceleration power for safety.",
])
story += h3("5. Background process lights are not the right colour")
story += [P("Check the lights in <b>Road test › Background processes</b> before driving (4.4). If any light is "
            "not what you want, click <b>■ Stop road test</b>, then <b>▶ Start road test</b> again to reset them.")]
story += [table([["Light", "What it should be"],
                 ["All rows", "<b>Green</b> during GPS navigation mode. <b>BEV cameras</b> must be green for any road test."],
                 ["route_speed", "May be <b>grey</b> for a manual-driving data collection (no route running)."],
                 ["Ouster lidar", "May be <b>grey or yellow</b> if the lidar power was unplugged on purpose to "
                                  "save storage."]],
                [1.4 * inch, AVAIL_W - 1.4 * inch]), Spacer(1, 6)]
story += [PageBreak()]

# 1 ------------------------------------------------------------------
story += h1("1. About the AV logger")
story += [P("The INSPIRE AV Data Logger runs a whole test drive of the Nissan Leaf from one window. It starts the "
            "car and sensor software, controls the drive-by-wire (DBW) system, records the data, collects the "
            "LeafSpy and comma logs, turns everything into one 20 Hz table, and shows the result as plots, a GPS "
            "map and camera images."),
          P("A drive goes through these steps. Each one is a card or tab in the window:"),
          Flow(AVAIL_W), Spacer(1, 8)]
story += h2("Where things are")
story += [table([["What", "Where"],
                 ["The program", "<font name='Mono'>~/data_acquisition/code/gui/</font> (start it with the desktop icon)"],
                 ["Each drive's data", "<font name='Mono'>~/data_acquisition/data/&lt;run&gt;/</font>, one folder per drive "
                                       "(a <i>run</i>)"],
                 ["Road test scripts", "<font name='Mono'>~/Downloads/PS5_Serial/</font> "
                                       "(<font name='Mono'>road_test.sh</font>, car_serial, speed_pid, …)"],
                 ["BEV cameras", "<font name='Mono'>~/data_acquisition/code/CamBEV/run_bev.sh</font>"]],
                [1.45 * inch, AVAIL_W - 1.45 * inch])]
story += h2("About the screenshots")
story += [P("The screenshots use the default dark theme. Screenshots of the <b>Road test</b> tab while a test is "
            "running show <b>example values</b> (speeds, rates, process IDs); on the car you will see live values "
            "in the same places. Numbered amber circles in a screenshot match the numbered list under it.")]

# 2 ------------------------------------------------------------------
story += h1("2. Starting the logger")
story += bullets(["Double-click <b>INSPIRE AV Data Logger</b> on the desktop. The same entry is in the app menu.",
                  "Or, from a terminal: <font name='Mono'>~/data_acquisition/code/gui/run_gui.sh</font>",
                  "The window opens maximized. When started from the icon, the logger writes its messages to "
                  "<font name='Mono'>~/data_acquisition/gui.log</font>, and any startup error appears in a dialog."])
story += [figure("02_header", "The header at the top of the window.", [
    ("tabs", "<b>Collect data</b> and <b>View data</b>: the two main tabs. Collect data is for the drive and the "
             "logs; View data is the data viewer (section 6)."),
    ("subtabs", "The two sub-tabs of Collect data: <b>Data control</b> (section 3) and <b>Road test</b> "
                "(section 4). The blue elbow line shows that they belong to Collect data; they are hidden on "
                "View data."),
    ("theme", "<b>Dark / light theme</b> switch. Next to it is the clock.")])]
story += h2("Closing the window")
story += bullets(["If a recording started from the logger is running, it asks: <b>Yes</b> stops the recording, "
                  "<b>No</b> keeps recording in the background, <b>Cancel</b> keeps the window open.",
                  "Processing jobs keep running in the background after the window closes (it asks first).",
                  "The road test session keeps running too: closing the window does not stop the car software. "
                  "Open the logger again to get back to it.",
                  "The BEV camera window is handed back to the desktop; the next start of the logger takes it in "
                  "again."])

# 3 ------------------------------------------------------------------
story += h1("3. Data control page")
story += [P("<b>Collect data › Data control</b> holds the cards for one run, from top to bottom in the order you "
            "use them."),
          figure("01_main_data_control", "Collect data › Data control.", [
              ("tabs", "Main tabs (Collect data is selected)."),
              ("subtabs", "Sub-tabs: Data control is selected."),
              ("card0", "<b>1 Run folder</b>: pick or create the folder for this drive (3.1)."),
              ("card1", "<b>2 Drive</b>: opens the Road test tab (3.2)."),
              ("card2", "<b>3 Data download</b>: bring in the LeafSpy log and download the comma route (3.3)."),
              ("card3", "<b>4 Process</b>: make the 20 Hz tables and the merged table (3.4)."),
              ("card4", "<b>Log</b>: the output of every job (3.5)."),
          ], keys=["tabs", "subtabs", "card0", "card1", "card2", "card3", "card4"])]

story += h2("3.1 Run folder")
story += [P("Every drive gets its own folder in <font name='Mono'>~/data_acquisition/data/</font>. All "
            "recordings, logs and results for the drive go into it. Pick the run first: the ROS bag, the LeafSpy "
            "log, the comma download and processing all use the run selected here."),
          figure("03_card_run", "Card 1, Run folder, with a finished run selected.", [
              ("combo", "The selected run. Click to pick another one."),
              ("new", "<b>+ New run</b>: create a new run folder (dialog below)."),
              ("open", "<b>Open folder</b>: open the run folder in the file manager."),
              ("refresh", "<b>⟳ Refresh</b>: read the list of runs and their contents again."),
              ("tiles", "What the run already holds, for <b>ROS</b>, <b>LeafSpy</b>, <b>comma</b> and "
                        "<b>Merged</b>: a badge (for example <b>20 Hz ✓</b> once the 20 Hz table exists) and "
                        "details such as row counts, file names and the bag size."),
          ]),
          KT([P("<b>New run</b> suggests a name that starts with the date and time, which keeps runs in "
                          "order. Use only letters, digits, <b>.</b>, <b>_</b> and <b>-</b>. "
                          "<b>Create</b> makes the folder with its sub-folders "
                          "(<font name='Mono'>ros/</font>, <font name='Mono'>leafspy/</font>, "
                          "<font name='Mono'>comma/realdata/</font>, <font name='Mono'>logs/</font>) and selects it."),
                        plain("32_new_run", "The New run dialog.", 3.4 * inch)])]

story += h2("3.2 Drive")
story += [figure("03_card_drive", "Card 2, Drive.", [
    ("btn", "<b>road_test</b>: opens the <b>Road test</b> sub-tab, where everything for the drive is: starting and "
            "stopping the road test, ROS bag recording, engage / disengage, the control modes and the process "
            "monitor (section 4).")])]

story += h2("3.3 Data download")
story += [figure("03_card_download", "Card 3, Data download.", [
    ("latest", "<b>⬇ Latest from Downloads</b>: finds the newest LeafSpy log in <font name='Mono'>~/Downloads</font>, "
               "shows its name, time and size (with a warning if it is more than 12 hours old) and, once you "
               "confirm, copies it into <font name='Mono'>&lt;run&gt;/leafspy/</font>."),
    ("choose", "<b>Choose CSV…</b>: pick any LeafSpy file instead."),
    ("route", "<b>comma route ID</b>: the route to download, as <font name='Mono'>dongle/route</font>. Add "
              "<font name='Mono'>/1</font> or <font name='Mono'>/1:3</font> for only some segments."),
    ("fetch", "<b>⬇ Download from comma connect</b>: downloads the route into "
              "<font name='Mono'>&lt;run&gt;/comma/realdata/</font>. Progress shows in the Log."),
    ("driver", "<b>driver camera</b>: on = also download the driver camera video; off = skip it (smaller, faster)."),
])]
story += h3("LeafSpy: one-time setup (iPhone)")
story += [P("LeafSpy Pro on an iPhone records the car's battery, motor and inverter data over the OBD-II port.")]
story += steps(["Buy <b>LeafSpy Pro</b> in the iOS App Store.",
                "Turn the car on and plug the black OBD-II adapter into the car's OBD-II port.",
                "Open LeafSpy Pro and set it up:"])
story += [table([["Settings section", "Set this"],
                 ["Model year", "<b>BMS</b>, needed for the 2 Hz log rate"],
                 ["Logging", "Turn on <b>Enable data logging</b>, set the interval to <b>&lt; 1 sec</b>, and turn on "
                             "<b>Append YYMMDD to line name</b>, <b>Enable GPS</b>, <b>Always keep GPS active</b> and "
                             "<b>Log cell voltages</b>."],
                 ["Dropbox", "Turn on <b>Enable</b>, set <b>Sync interval</b> to <b>1 min</b>, and turn on "
                             "<b>Log files</b>, <b>Charge &amp; elevation files</b> and <b>Trace &amp; error files</b>."]],
                [1.3 * inch, AVAIL_W - 1.3 * inch]), Spacer(1, 6)]
story += h3("LeafSpy: every drive")
story += bullets(["With the car on and the adapter plugged in, open LeafSpy Pro <b>before</b> you start driving and "
                  "keep it open until the drive ends. The log syncs to Dropbox every minute.",
                  "After the drive, download the log from Dropbox into <font name='Mono'>~/Downloads</font> on this "
                  "computer, then click <b>⬇ Latest from Downloads</b>."])
story += h3("comma")
_cb = bullets(["Camera videos are on comma connect only after <b>Upload all files</b> has been used there; the "
               "logs upload by themselves over Wi-Fi.",
               "A route that isn't public needs a one-time login. Run this in a terminal:"])
story += [_cb[0], KT([_cb[1], code("cd ~/openpilot && source .venv/bin/activate && "
                                   "python -m openpilot.tools.lib.auth google")])]

story += h2("3.4 Process")
story += [figure("03_card_process", "Card 4, Process.", [
    ("steps", "The steps, in the order they run: <b>ROS 20 Hz</b> (replays the bag), <b>LeafSpy 20 Hz</b>, "
              "<b>comma 20 Hz</b> and <b>Merge</b>. Untick a step to skip it."),
    ("run", "<b>▶ Run selected</b>: run the ticked steps."),
    ("stop", "<b>■ Stop</b>: stops the running step and skips the steps after it."),
    ("status", "Status: idle, or the step that is running (with its time) and the steps still to come."),
    ("bar", "Progress of the run."),
])]
story += bullets(["The steps run in order and stop at the first one that fails.",
                  "The merge lines the sources up in real time and keeps the time in which they overlap. The "
                  "result is <font name='Mono'>&lt;run&gt;/merged_data_20hz.csv</font>.",
                  "Processing keeps running while you use the other tabs, and even after the window closes."])
story += h2("3.5 Log")
story += [figure("03_card_log", "The Log card after a merge (example).", None, keys=[])]
story += bullets(["Each job's lines are marked with its name in colour; errors are red, finished steps green.",
                  "Every job's output is also saved in <font name='Mono'>&lt;run&gt;/logs/&lt;job&gt;_&lt;time&gt;.log</font>. "
                  "If something fails, look there first."])

# 4 ------------------------------------------------------------------
story += h1("4. Road test tab")
story += [P("<b>Collect data › Road test</b> runs the whole road test without a command line. All car and sensor "
            "programs run in the background, in a tmux session named <b>dbw</b>; this tab starts and stops it, "
            "records the ROS bag, engages and disengages the DBW, sets the speed or the pedals, and shows the "
            "status of every background program."),
          callout("Anyone in the driver's seat must be ready to take over at all times. DBW drops out when you press "
                  "the brake pedal, press <b>F12</b> anywhere in the logger, or click <b>DISENGAGE</b>.", "warn"),
          figure("10_road_idle", "The Road test tab before the road test is started: everything is grey and "
                                 "\"not running\".", None, keys=[]),
          figure("11_road_running", "The Road test tab during a drive (example values): the road test is running, "
                                    "the bag is recording, DBW is engaged and following a route.", [
              ("ctl", "<b>Road test control</b>: start and stop the road test session (4.1)."),
              ("rec", "<b>ROS bag recording</b> (4.2). It comes before DBW control because the bag is started "
                      "before engaging."),
              ("dbw", "<b>DBW control</b>: engage, disengage, control mode, target speed or pedals, settings (4.3)."),
              ("mon", "<b>Background processes</b>: the status of every program of the road test (4.4)."),
              ("msgs", "One block with three tabs: <b>Messages</b> (every command and reply, state changes and "
                       "warnings, 4.5), <b>BEV view</b> (the BEV cameras, 4.6) and <b>Speed view</b> (target and "
                       "actual speed, live, 4.7)."),
          ])]

story += h2("4.1 Road test control")
story += [figure("12_block_control", "Road test control.", [
    ("start", "<b>▶ Start road test</b>: starts the session in the background (it runs "
              "<font name='Mono'>road_test.sh start</font>). It starts the Xsens GPS/IMU and Ouster lidar drivers, "
              "the BEV cameras, car_serial (the link to the ESP32 DBW board), speed_pid, the ESP32 status monitor, "
              "route_speed and the GUI bridge. It never engages by itself."),
    ("stop", "<b>■ Stop road test</b>: closes the whole session after you confirm (dialog below)."),
    ("term", "<b>Terminal view (debug)</b>: opens the tmux session in a terminal, to see the full output of each "
             "program. Not needed for a normal drive."),
    ("dis", "<b>DISENGAGE (F12)</b>: drops DBW at once. F12 works anywhere in the logger."),
    ("pill", "Session status: <i>not running</i>, <i>starting…</i>, or <i>session 'dbw' running in the "
             "background</i>."),
]),
    KT([P("<b>■ Stop road test</b> asks first. Only stop the session with the car <b>stopped</b>, in "
                    "<b>Park</b> and <b>disengaged</b>:"),
                  plain("31_stop_confirm", "Confirmation before the session is closed.", 3.9 * inch)])]

story += h2("4.2 ROS bag recording")
story += [figure("13_block_rosbag", "ROS bag recording (example: recording for 12 min 34 s).", [
    ("rec", "<b>● Record</b>: starts a ROS 2 bag in <font name='Mono'>&lt;run&gt;/ros/rosbag2_&lt;date-time&gt;</font>. "
            "If the road test or the BEV is not running yet, it asks first, because their topics would be missing "
            "from the bag until they start."),
    ("stop", "<b>■ Stop</b>: ends the recording and closes the bag."),
    ("status", "<b>REC</b> elapsed time · bag size · topics subscribed. Check that it reaches <b>24/24 topics</b> "
               "before driving."),
    ("dest", "Where the bag goes: the run picked on the Data control page."),
])]
story += [callout("Pick or create the run folder on the Data control page <b>before</b> recording. The bag always "
                  "goes into the run that is selected there.", "tip")]

story += h2("4.3 DBW control")
story += [figure("14_block_dbw_pid", "DBW control in PID speed control mode (example: engaged, following a route).", [
    ("badge", "ESP32 state: <b>DBW</b> (green) = the car is under DBW control, <b>SAFE</b> = not engaged, "
              "<b>TRIP</b> (red) = a safety trip, <b>—</b> = road test not running."),
    ("engage", "<b>▶ ENGAGE</b>: hands the pedals to DBW at once (there is no confirmation dialog); Messages "
               "logs the mode it engaged with. Next to it, <b>DISENGAGE</b> drops DBW at once."),
    ("info", "ENGAGED / not engaged, speed, and how far the driver presses the brake pedal."),
    ("mode", "<b>Control mode</b>: <b>PID speed control</b> or <b>Manual pedal positions</b>."),
    ("state", "What speed_pid is doing: mode, target or set pedals, measured speed and the pedal outputs."),
    ("pid", "PID speed control: type a <b>Target speed</b> and click <b>Set target</b>, or follow a route: pick a "
            "route CSV (<b>Browse…</b>), set <b>scale</b> (1.0 = the recorded speeds) and <b>lookahead</b> "
            "(seconds), then <b>▶ Start route</b>. <b>■ Stop route</b> sets the target to 0 and goes back to the "
            "typed target. The line below says whether route_speed is running."),
    ("profile", "<b>Create profile ▾</b>: makes a route from a recorded drive and loads it into the route box "
                "(below)."),
    ("settings", "<b>Settings</b> of speed_pid (table below). Edit, then <b>Apply settings</b>: only the changed "
                 "values are sent."),
])]
story += [table([["Setting", "Meaning", "Default"],
                 ["accel cap %", "Highest accelerator position the controller may use", "20"],
                 ["brake cap %", "Highest brake position the controller may use", "30"],
                 ["accel rise /s", "How fast the accelerator may rise (pedal fraction per second)", "0.06"],
                 ["accel step", "The accelerator rises in steps of this size (pedal fraction)", "0.03"],
                 ["step hold s", "Shortest time between two accelerator steps", "1"],
                 ["kp, ki", "PID gains", "0.02, 0.02"]],
                [1.25 * inch, AVAIL_W - 2.15 * inch, 0.9 * inch]),
          Spacer(1, 6),
          P("The accelerator rises in small steps with a pause between them because the Leaf cuts the throttle when "
            "the accelerator jumps.", "small"), Spacer(1, 6)]
story += [callout("<b>▶ ENGAGE</b> does not ask first: it engages as soon as it is clicked. Before clicking it, "
                  "take your foot <b>off</b> the brake and keep your hands still for about 1 s.", "warn")]
story += h3("Create profile: a route from a recorded drive")
story += [figure("26_create_profile", "Create profile ▾ lists the recorded bags, newest first.", [
    ("btn", "<b>Create profile ▾</b>, right of <b>■ Stop route</b>."),
    ("list", "The 15 newest bags from the run folders and <font name='Mono'>~/Downloads/PS5_Serial</font>: date, "
             "bag, run (or folder) and size. <b>✓ route made</b> marks bags that already have a route. "
             "<b>Other bag folder…</b> at the bottom picks any other bag."),
], width=5.6 * inch)]
story += bullets(["Click a bag. Its route is made in the background, in about a second (the button shows "
                  "<i>Creating…</i>), and loaded into the route box. Messages says how many points and minutes it has.",
                  "The route is saved next to the bag as <font name='Mono'>route_&lt;bag date-time&gt;.csv</font>, "
                  "for example <font name='Mono'>&lt;run&gt;/ros/route_2026_12_12-01_11_08.csv</font>. It holds time, "
                  "latitude, longitude and speed (mph), 10 points a second, from the Xsens GPS position and speed in "
                  "the bag (<font name='Mono'>export_route_csv.py</font>).",
                  "A bag that already has a route just loads it. A bag recorded without the Xsens running has no "
                  "GPS; a message says so.",
                  "Then set <b>scale</b> and <b>lookahead</b> and click <b>▶ Start route</b> as usual. A bag that is "
                  "still being recorded is not listed."])
story += h3("Manual pedal positions")
story += [figure("15_block_dbw_manual", "DBW control in manual mode (example: accelerator held at 10 %).", [
    ("mode", "<b>Manual pedal positions</b> selected."),
    ("man", "Choose <b>Accelerator</b> or <b>Brake</b>, type the <b>pedal position</b> in %, and click "
            "<b>Apply</b>. <b>Release (both 0 %)</b> lets go of both pedals. The caps from Settings still apply."),
])]
story += bullets(["Only one pedal at a time: setting the accelerator releases the brake, and the other way round.",
                  "The accelerator rises in 3 % steps, at most one change per second, and settles on the exact "
                  "value. The brake applies at once.",
                  "Route targets are ignored in manual mode."])
story += [callout("Changing the control mode sets the target to 0 and both manual pedals to 0; if you are engaged, "
                  "the car slows down. Disengaging (DISENGAGE, F12, brake pedal, GPS loss) also sets the manual "
                  "pedals to 0, so ENGAGE never resumes an old pedal position by itself. The PID target is kept.",
                  "warn")]

story += h2("4.4 Background processes")
story += [figure("16_block_monitor", "Background processes (example values): every row is green.", [
    ("viewbev", "<b>View BEV</b>: opens the <b>BEV view</b> tab next to Messages (4.6)."),
], width=5.6 * inch)]
story += [P("Each row is one program of the road test. The dot is <font color='#16a34a'><b>green</b></font> when it "
            "works, <font color='#d97706'><b>amber</b></font> when it is waiting, <font color='#dc2626'><b>red</b>"
            "</font> when something is wrong, and grey when the road test is not running. The second line is the "
            "last line that program printed."),
          table([["Row", "Green means", "If not green"],
                 ["Xsens GPS/IMU", "Velocity and position arrive (rates and speed shown)", "Check the Xsens USB and "
                                                                                           "GPS antenna"],
                 ["Ouster lidar", "The lidar IMU arrives", "Amber until the sensor answers on the network; "
                                                           "check its power and cable"],
                 ["BEV cameras", "The BEV runs; path clear / OBJECT IN PATH", "Amber while starting. A browser tab "
                                                                              "holding a camera stops it"],
                 ["car_serial (ESP32)", "The ESP32 link works; DBW state and telemetry rate",
                  "\"no ESP32 telemetry\": turn the ignition ON, check the USB; it reconnects by itself"],
                 ["speed_pid", "Mode, target and pedal outputs", "Stop and start the road test"],
                 ["ESP32 status", "The ESP32 status line, shortened", "Same as car_serial"],
                 ["route_speed", "Following a route CSV, with its target", "Grey = idle: the typed target is used"],
                 ["GUI bridge", "The logger's link to the car software (heartbeat 20 Hz)", "Stop and start the "
                                                                                          "road test"]],
                [1.3 * inch, 2.75 * inch, AVAIL_W - 4.05 * inch])]

story += h2("4.5 Messages")
story += [figure("17_block_messages", "Messages (example).", [
    ("tabs", "<b>Messages</b> | <b>BEV view</b> | <b>Speed view</b>: the three tabs of this block. Click one to "
             "switch; the other two keep running in the background."),
], width=4.2 * inch)]
story += bullets(["Every command the logger sends (lines starting with <b>&gt;</b>) and its reply (green = OK, "
                  "red = refused or failed).",
                  "ESP32 state changes (SAFE → DBW, trips) and warnings printed by the background programs."])

story += h2("4.6 BEV view")
story += [figure("18_bev_view", "The BEV view tab. (In this screenshot the BEV picture is a stand-in, made by the "
                                "BEV's own code from three recorded camera images; on the car the BEV program's live "
                                "window appears here.)", [
    ("tabs", "<b>BEV view</b> selected. While it is shown the block takes two thirds of the width."),
    ("state", "BEV status: running (with its process ID) or not running."),
    ("viewbev", "<b>View BEV</b> in Background processes also opens this tab."),
])]
story += bullets(["The BEV window never floats on the desktop: as soon as it opens, the logger moves it into this "
                  "tab and scales it to fill the block, keeping its shape.",
                  "The BEV picture: the left, middle and right cameras with their detections, and the fused BEV "
                  "beside them, from 50 m ahead to 10 m behind the car.",
                  "The BEV starts and stops with the road test.",
                  "If the logger is closed normally, the window goes back to the desktop and the next start of the "
                  "logger takes it in again. If the logger crashes, the BEV keeps running (cameras and recording are "
                  "fine) but its window is lost until the road test is stopped and started again."])

story += h2("4.7 Speed view")
story += [figure("19_speed_view", "The Speed view tab (example values: a minute of a route, with the BEV safety cap "
                                  "on from about 38 to 30 s ago).", [
    ("tabs", "<b>Speed view</b> selected. While it is shown the block takes two thirds of the width."),
    ("hist", "<b>History</b>: how far back the plot goes: 10, 30, 60, 120 or 300 s. To the right: the latest "
             "<b>original</b> target, target <b>after BEV</b> and <b>actual</b> speed, in mph."),
    ("plot", "The live plot. <font color='#64748b'><b>Dashed</b></font>: the target (original), the route's speed. "
             "<font color='#d97706'><b>Orange</b></font>: the target after the BEV safety cap, the one speed_pid "
             "gets. <font color='#16a34a'><b>Green</b></font>: the actual speed (Xsens). 0 on the time axis is now."),
])]
story += bullets(["Where the orange line drops below the dashed one, the BEV safety cap was on: a road user or stop "
                  "sign in the BEV's path box (or the BEV silent) caps the route target at 10 mph until the path is "
                  "clear.",
                  "The path box starts at the front bumper and bends with the steering wheel. It is 35 m long and "
                  "7 m wide (±3.5 m from the centre line), narrow enough that cars parked at the kerb stay "
                  "outside it.",
                  "Only a person (pedestrian), car, truck, bus, motorcycle or stop sign in the box turns the cap on. "
                  "Other traffic signs, traffic lights, bicycles and other detections never do. Both settings are "
                  "in the <b>trajectory:</b> block of CamBEV/configs/three_camera_bev_local.yaml "
                  "(<b>width_m</b>, <b>obstacle_classes</b>).",
                  "With a typed target (no route) both targets are that target: the BEV cap applies to routes only.",
                  "The data keep being collected while another tab is shown, so the history is there when you open "
                  "the tab. It needs the road test (the GUI bridge) running; without it the plot says so."])

# 5 ------------------------------------------------------------------
story += h1("5. A road test, step by step")
story += h2("Before you start")
story += bullets(["<b>e-Pedal OFF.</b>",
                  "<b>No browser tab using a camera</b>: it stops the BEV from opening the camera.",
                  "<b>Ignition OFF</b> while plugging in or unplugging the ESP32 USB cable.",
                  "LeafSpy Pro open on the iPhone, adapter plugged in (3.3)."])
story += h2("The drive")
story += steps([
    "<b>Data control › 1 Run folder › + New run</b>. Check that the new run is selected.",
    "<b>2 Drive › road_test</b> (or the <b>Road test</b> sub-tab).",
    "<b>▶ Start road test</b>. Wait until the rows in <b>Background processes</b> turn green. car_serial needs the "
    "ignition ON.",
    "<b>ROS bag recording › ● Record</b>. Wait for <b>24/24 topics</b>.",
    "<b>DBW control</b>: choose the control mode and set it up, for example <b>PID speed control</b>, target "
    "<b>5</b> mph, <b>Set target</b>; or pick a route CSV, or make one from an earlier drive with "
    "<b>Create profile ▾</b>.",
    "Foot off the brake, hands still, then <b>▶ ENGAGE</b>: it engages at once, without a dialog. The badge "
    "turns <b>DBW</b>.",
    "Following a route: <b>▶ Start route</b>.",
    "Drive. Watch the badge and <b>Messages</b>, <b>BEV view</b> or <b>Speed view</b>. To take over at any "
    "time: brake pedal, <b>F12</b> or <b>DISENGAGE</b>.",
    "At the end: disengage, stop the car, put it in <b>Park</b>.",
    "<b>ROS bag recording › ■ Stop</b>.",
    "<b>■ Stop road test</b> and confirm.",
    "<b>Ignition OFF</b> before unplugging the ESP32 USB.",
])
story += h2("After the drive")
story += steps(["LeafSpy: download the log from Dropbox into <font name='Mono'>~/Downloads</font>, then "
                "<b>3 Data download › ⬇ Latest from Downloads</b>.",
                "comma: type the route ID and click <b>⬇ Download from comma connect</b>.",
                "<b>4 Process › ▶ Run selected</b> with all four steps ticked. Wait until it reports done.",
                "<b>View data</b> to check the result (section 6)."])

# 6 ------------------------------------------------------------------
story += h1("6. View data")
story += [P("<b>View data</b> plots any file of a run against time, shows the drive on a GPS map, and plays the "
            "camera images. It opens with the run picked on the Data control page."),
          figure("20_viewer_plots", "View data with five signals of the merged file.", [
              ("run", "<b>Run</b>: which run to look at."),
              ("file", "<b>File</b>: ROS 20 Hz, comma 20 Hz, LeafSpy 20 Hz, the raw LeafSpy log, or the merged file."),
              ("open", "<b>Open folder</b>: opens the folder that holds the selected file."),
              ("layout", "<b>Layout</b>: <b>Separate panels</b> (one plot per signal, each with min, max and mean) "
                         "or <b>One panel</b> (all signals in one plot)."),
              ("xmode", "<b>Time axis</b>: clock time (US Central) or seconds from the start of the file."),
              ("sig", "<b>choose signals ▾</b>: opens the signal list (6.1)."),
              ("chips", "The chosen signals, in their plot colours."),
              ("view", "<b>Bottom area shows</b>: <b>Signal plot</b> or <b>Image view</b> (6.4)."),
              ("map", "GPS map with the cursor position (6.3)."),
              ("grid", "Plot tools: reset, pan, zoom, save, time window and grid (6.2)."),
              ("plot", "The plots, with the yellow cursor line and the value of every signal at the cursor."),
          ])]
story += h2("6.1 Choosing signals")
story += [Table([[RLImage(os.path.join(SHOTS, "23_signal_picker.png"), width=2.9 * inch, height=2.9 * inch),
                  [P("<b>choose signals ▾</b> opens this list."),
                   *bullets(["Type in <b>Search</b> to filter, for example <i>pack</i> or <i>speed</i>.",
                             "Click a row to tick or untick it. Up to <b>12</b> signals.",
                             "<b>Clear</b> unticks all; <b>Done</b> (or Esc) closes the list.",
                             "Each signal keeps its colour while it is selected."])]]],
                colWidths=[3.05 * inch, AVAIL_W - 3.05 * inch], style=[("VALIGN", (0, 0), (-1, -1), "TOP"),
                                                                      ("LEFTPADDING", (0, 0), (-1, -1), 0)]),
          Paragraph("The signal list, filtered with \"pack\". Selected signals are highlighted.", S["cap"]),
          figure("24_viewer_one_panel", "The same signals with Layout set to One panel.", None, keys=[])]
story += h2("6.2 Plot tools")
story += [figure("21_viewer_toolbar", "The plot tools.", [
    ("from", "<b>From</b> and <b>to</b> (seconds from the start of the file), then Enter or <b>Apply</b>: zoom every "
             "plot to that time window. Blank = file start / file end."),
    ("grid", "<b>Grid</b> rows × cols, then Enter or <b>Set</b>: arrange the plots in a grid. Leave both blank for "
             "one column. Drag a plot by its title to another cell to move it, or onto another plot to swap them."),
])]
story += bullets(["<b>Reset view</b> clears the time window and redraws the plots.",
                  "<b>Pan</b> and <b>Zoom box</b>: drag to pan, or drag a box to zoom. The mouse wheel zooms the "
                  "time axis. From and to follow what you see.",
                  "<b>Save PNG</b> saves the plots as a picture."])
story += bullets(["All plots share one time axis; the lowest plot in each column shows the time labels.",
                  "Each y axis shows the signal's unit. Where the logger stopped for more than 1 s, the line breaks "
                  "instead of joining across the gap."])
story += h2("6.3 Cursor and GPS map")
story += [Table([[RLImage(os.path.join(SHOTS, "22_viewer_map.png"), width=2.6 * inch, height=2.6 * inch * 173 / 308),
                  bullets(["The whole route is grey; the start is green, the end red, the part inside the "
                           "From / To window blue.",
                           "The yellow dot is the cursor. Drag it along the route to move the cursor.",
                           "The caption names the GPS source and the track length; latitude and longitude at the "
                           "cursor appear above the map."])]],
                colWidths=[2.75 * inch, AVAIL_W - 2.75 * inch], style=[("VALIGN", (0, 0), (-1, -1), "TOP"),
                                                                      ("LEFTPADDING", (0, 0), (-1, -1), 0)]),
          Spacer(1, 6)]
story += bullets(["Move the cursor by clicking or dragging in a plot (with Pan and Zoom box off), by dragging the "
                  "dot on the map, or with <b>←</b> / <b>→</b> (one row, 0.05 s).",
                  "Where the yellow line crosses each signal, a label gives the value and unit; a yellow tag at the "
                  "bottom gives the time."])
story += h2("6.4 Image view")
story += [figure("25_viewer_images", "Image view: the six camera images at the cursor.", [
    ("view", "<b>Image view</b> selected; <b>Signal plot</b> goes back to the plots, with the cursor where it was."),
    ("play", "<b>▶ Play</b> (or the space bar) plays all six cameras from the cursor; the map dot follows. "
             "<b>◀◀ 1 s</b>, <b>◀ frame</b>, <b>frame ▶</b>, <b>1 s ▶▶</b> step through the drive."),
    ("speed", "<b>Speed</b>: 0.25× to 4×. 1× is real time; if the computer can't keep up, frames are skipped."),
])]
story += bullets(["Top row: BEV left, middle and right cameras. Bottom row: comma road, wide and driver cameras.",
                  "Each caption shows the file name; BEV captions also show how far the photo's time is from the "
                  "cursor. \"no frame within 0.5 s\" means no camera image was taken near that moment."])
story += [callout("The viewer also runs on its own, from a terminal: <font name='Mono'>~/data_acquisition/code/gui/"
                  ".venv/bin/python ~/data_acquisition/code/gui/data_viewer.py [run]</font>", "tip")]

# 7 ------------------------------------------------------------------
story += h1("7. If something goes wrong")
story += [table([["Problem", "What to do"],
                 ["The desktop icon does nothing", "Look at <font name='Mono'>~/data_acquisition/gui.log</font>."],
                 ["The desktop icon is missing or untrusted", "Copy <font name='Mono'>gui/data_acquisition.desktop</font> "
                                                             "to <font name='Mono'>~/Desktop/</font>, right-click it, "
                                                             "<b>Allow Launching</b>."],
                 ["ENGAGE says the GUI bridge or speed_pid is not reporting", "Wait until those rows in Background "
                                                                              "processes are green. If they stay red, "
                                                                              "stop and start the road test."],
                 ["car_serial: \"no ESP32 telemetry\"", "Turn the ignition ON and check the ESP32 USB cable. It "
                                                       "reconnects by itself within about 5 s."],
                 ["Ouster lidar stays amber", "The lidar is not answering on the network yet: check its power and "
                                              "Ethernet cable."],
                 ["BEV row not running, or no BEV window", "Close any browser tab using a camera, then stop and start "
                                                           "the road test."],
                 ["The bag shows fewer than 24 topics", "Start the road test (and wait for the BEV) before "
                                                        "recording; missing programs mean missing topics."],
                 ["Create profile: \"not in bag (no Xsens GPS recorded)\"", "That bag was recorded without the "
                                                                          "Xsens running. Pick a bag recorded "
                                                                          "during a road test."],
                 ["Speed view: \"no speed data\"", "The road test (GUI bridge) is not running. The original "
                                                    "target appears after the road test was started with this "
                                                    "version."],
                 ["A processing step failed", "Open its log in <font name='Mono'>&lt;run&gt;/logs/</font>; the last "
                                              "lines say why."],
                 ["Warning lights or USB drops when the car starts", "The ESP32 USB cable must go through the USB "
                                                                    "isolator."],
                 ["The logger's Python environment is broken", "Recreate it with the two commands below."]],
                [2.3 * inch, AVAIL_W - 2.3 * inch])]
story += [code("python3 -m venv ~/data_acquisition/code/gui/.venv\n"
               "~/data_acquisition/code/gui/.venv/bin/pip install customtkinter pillow matplotlib pandas python-xlib")]

# 8 ------------------------------------------------------------------
story += [CondPageBreak(3.2 * inch)]
story += h1("8. Files and folders")
story += h2("Inside a run folder")
story += [table([["Path", "What it holds"],
                 ["ros/rosbag2_&lt;date-time&gt;/", "The ROS 2 bag of the drive"],
                 ["ros/route_&lt;date-time&gt;.csv", "A route made from that bag (Create profile)"],
                 ["ros/ros_data_20hz.csv", "The bag as a 20 Hz table (Process › ROS 20 Hz)"],
                 ["ros/camera_left|middle|right/", "BEV camera images taken from the bag"],
                 ["leafspy/Log_….csv", "The raw LeafSpy log, and its 20 Hz table (…_20hz.csv)"],
                 ["comma/realdata/", "The downloaded comma route"],
                 ["comma/…_export/", "comma tables and camera frames (comma 20 Hz)"],
                 ["merged_data_20hz.csv", "All sources in one 20 Hz table (Process › Merge)"],
                 ["logs/", "The log of every job (record, download, processing, BEV)"]],
                [2.3 * inch, AVAIL_W - 2.3 * inch])]
story += h2("The program")
story += [table([["Path", "What it is"],
                 ["~/data_acquisition/code/gui/", "The logger: acquisition_gui.py (main window), data_viewer.py, "
                                                  "x11embed.py (BEV view), run_gui.sh, GUI_README.md"],
                 ["~/data_acquisition/code/ros, leafspy, comma, merge/", "The processing scripts behind Process"],
                 ["~/Downloads/PS5_Serial/", "The road test: road_test.sh, car_serial.py, speed_pid.py, "
                                             "route_speed.py, dbw_gui_bridge.py, export_route_csv.py, "
                                             "ROAD_TEST_INSTRUCTIONS.md (copied to code/road_test/)"],
                 ["~/data_acquisition/code/CamBEV/", "The BEV cameras: run_bev.sh, bev_depth/, configs/ "
                                                     "(BEV range, path box)"],
                 ["~/data_acquisition/code/docs/", "This manual; manual_src/ rebuilds it"]],
                [2.6 * inch, AVAIL_W - 2.6 * inch])]

# Appendix ------------------------------------------------------------
story += h1("Appendix: console commands")
story += [P("The Road test tab sends these commands for you. They are listed for <b>Terminal view (debug)</b> or "
            "<font name='Mono'>python3 dbw_console.py</font> in a terminal."),
          table([["Command", "Meaning"],
                 ["e / d", "Engage / disengage"],
                 ["mode pid / mode manual", "Speed PID (default) / constant pedal positions"],
                 ["s 15", "PID mode: target 15 mph"],
                 ["ap 10 / bp 15 / p0", "Manual mode: accelerator 10 % / brake 15 % / both 0"],
                 ["amax 20 / bmax 30", "Accelerator / brake cap, %"],
                 ["arate 0.06", "Accelerator rise limit, pedal fraction per second"],
                 ["astep 0.03 / ahold 1.0", "Accelerator step size / hold time between steps"],
                 ["kp 0.02 / ki 0.02", "PID gains"],
                 ["h", "Help"]],
                [1.9 * inch, AVAIL_W - 1.9 * inch])]

def flatten(items):
    for f in items:
        if isinstance(f, list):
            yield from flatten(f)
        else:
            yield f


def glue(items):
    """Keep every heading on the same page as the flowable after it."""
    items = list(flatten(items))
    out, i = [], 0
    while i < len(items):
        f = items[i]
        if (isinstance(f, Paragraph) and f.style.name in ("h1", "h2", "h3") and i + 1 < len(items)
                and not isinstance(items[i + 1], (PageBreak, CondPageBreak))):
            group = [f]
            j = i + 1
            while j < len(items) and isinstance(items[j], Paragraph) and items[j].style.name in ("h2", "h3"):
                group.append(items[j])
                j += 1
            if j < len(items):
                group.append(items[j])
            out.append(KT(group))
            i = j + 1
        else:
            out.append(f)
            i += 1
    return out


story = glue(story)
doc = Doc(OUT, title="INSPIRE AV Data Logger: User manual", author="INSPIRE Lab",
          subject="How to use the INSPIRE AV Data Logger")
doc.multiBuild(story)
print("wrote", OUT)
