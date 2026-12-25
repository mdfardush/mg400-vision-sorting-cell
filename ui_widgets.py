"""Light theme, icons, sliders and scrollable pages."""
import tkinter as tk
from tkinter import ttk

from PIL import Image, ImageDraw, ImageFont, ImageTk

BG, SOFT, INK, MUTED, LINE = '#ffffff', '#f6f7fb', '#1f2937', '#6b7280', '#e3e7f0'
BLUE, TINT = '#4f46e5', '#eef2ff'  # accent colour
GREEN, AMBER, RED, SLATE = '#059669', '#d97706', '#dc2626', '#475569'
# (background, text) for the status banner and the small status pills
BANNERS = {RED: (RED, 'white'), AMBER: ('#fef3c7', '#92400e'), GREEN: ('#dcfce7', '#166534'), SLATE: (TINT, '#3730a3')}
PILLS = {GREEN: ('#ecfdf5', '#047857'), SLATE: ('#f1f5f9', MUTED), RED: ('#fee2e2', '#b91c1c'),
         AMBER: ('#fef3c7', '#92400e')}


def picture(root, width, height, paint):
    """Draw at 4x size and scale down, so edges stay smooth. Tk needs the reference kept."""
    big = Image.new('RGBA', (width * 4, height * 4))
    paint(ImageDraw.Draw(big), width * 4, height * 4)
    image = ImageTk.PhotoImage(big.resize((width, height), Image.LANCZOS), master=root)
    if not hasattr(root, 'theme_images'):
        root.theme_images = []
    root.theme_images.append(image)
    return image


def box(root, fill, outline, radius=10, size=26):
    return picture(root, size, size, lambda d, w, h: d.rounded_rectangle(
        (0, 0, w - 1, h - 1), radius * 4, fill=fill, outline=outline, width=5))


def switch(root, on, faded=False):
    track = ('#a5b4fc' if faded else BLUE) if on else ('#e5e7eb' if faded else '#cbd5e1')

    def paint(d, w, h):
        d.rounded_rectangle((0, 0, 143, h - 1), h // 2, fill=track)
        left = 68 if on else 8
        d.ellipse((left, 8, left + 68, h - 9), fill='white')
    return picture(root, 46, 21, paint)


def icon(root, name, selected=False):
    """Small round icons for the side menu: step numbers, a tick, LiDAR, beam, help."""
    colour = 'white' if selected else BLUE

    def paint(d, w, h):
        if name == 'done':
            d.ellipse((2, 2, w - 3, h - 3), fill='white' if selected else GREEN)
            d.line([(24, 46), (38, 60), (64, 30)], fill=GREEN if selected else 'white', width=9, joint='curve')
        elif name == 'lidar':
            for r in (40, 27, 14):
                d.arc((44 - r, 44 - r, 44 + r, 44 + r), 200, 340, fill=colour, width=7)
            d.ellipse((36, 42, 52, 58), fill=colour)
        elif name == 'beam':
            d.rounded_rectangle((6, 28, 26, 60), 5, fill=colour)
            for x in (36, 52, 68):
                d.line((x, 44, x + 9, 44), fill=colour, width=8)
            d.ellipse((74, 36, 88, 52), fill=colour)
        else:
            d.ellipse((3, 3, w - 4, h - 4), outline=colour, width=7)
            d.text((w / 2, h / 2), name, fill=colour, anchor='mm', font=ImageFont.load_default(46))
    return picture(root, 22, 22, paint)


def pill_style(kind, colour):
    return f'{colour[1:]}.{kind}.TLabel'


def apply_theme(root):
    style = ttk.Style(root)
    style.theme_use('clam')
    root.configure(background=BG)
    root.option_add('*Canvas.background', BG)
    style.configure('.', background=BG, foreground=INK, font=('Segoe UI', 10), bordercolor=LINE,
                    lightcolor=BG, darkcolor=BG, focuscolor=BLUE)

    def element(name, images, border=0, **options):
        style.element_create(name, 'image', *images, border=border, padding=0, **options)

    def nest(*parts):
        inner = []
        for name, options in reversed(parts):
            inner = [(name, dict(options, **({'children': inner} if inner else {})))]
        return inner

    fill = {'sticky': 'nsew'}
    # Buttons: (fill, outline, hover, disabled, text, background behind the corners)
    buttons = {'TButton': ('white', '#cfd6e4', TINT, '#f8fafc', INK, BG),
               'Start.TButton': (GREEN, GREEN, '#047857', '#cbd5e1', 'white', BG),
               'Stop.TButton': (RED, RED, '#b91c1c', '#cbd5e1', 'white', BG),
               'Nav.TButton': (SOFT, SOFT, TINT, SOFT, INK, SOFT),
               'NavOn.TButton': (BLUE, BLUE, BLUE, BLUE, 'white', SOFT)}
    for name, (face, edge, hover, off, text, behind) in buttons.items():
        key = name.replace('.', '') + 'Box'
        element(key, [box(root, face, edge), ('disabled', box(root, off, LINE if face == 'white' else off)),
                      ('active', box(root, hover, BLUE if face == 'white' else hover)),
                      ('focus', box(root, face, BLUE if face == 'white' else edge))], 11, sticky='nsew')
        style.layout(name, nest((key, fill), ('Button.padding', fill), ('Button.label', fill)))
        style.configure(name, background=behind, foreground=text, padding=(12, 5))
        style.map(name, background=[(s, behind) for s in ('disabled', 'pressed', 'active')],
                  foreground=[('disabled', '#9ca3af' if face in ('white', SOFT) else 'white')])
    for name in ('Start.TButton', 'Stop.TButton'):
        style.configure(name, font=('Segoe UI', 11, 'bold'), padding=(18, 6))
    for name in ('Nav.TButton', 'NavOn.TButton'):
        style.configure(name, anchor='w', padding=(10, 5))
    for kind, colours, size, font, pad in (('Banner', BANNERS, 34, ('Segoe UI', 14, 'bold'), (16, 7)),
                                           ('Chip', PILLS, 24, ('Segoe UI', 9, 'bold'), (10, 3))):
        for colour, (face, text) in colours.items():
            name = pill_style(kind, colour)
            key = colour[1:] + kind + 'Box'
            element(key, [box(root, face, face, size // 2 - 3, size)], size // 2 - 2, sticky='nsew')
            style.layout(name, nest((key, fill), ('Label.padding', fill), ('Label.label', fill)))
            style.configure(name, background=BG, foreground=text, font=font, padding=pad)

    # Rounded text fields, lists and number boxes.
    element('RoundField', [box(root, 'white', '#cfd6e4', 9, 24), ('focus', box(root, 'white', BLUE, 9, 24)),
                           ('disabled', box(root, '#f8fafc', LINE, 9, 24))], 10, sticky='nsew')
    style.layout('TEntry', nest(('RoundField', fill), ('Entry.padding', fill), ('Entry.textarea', fill)))
    for name, arrows, part in (
            ('TCombobox', [('Combobox.downarrow', {'side': 'right', 'sticky': 'ns'})], 'Combobox'),
            ('TSpinbox', [('Spinbox.downarrow', {'side': 'right', 'sticky': 'ns'}),
                          ('Spinbox.uparrow', {'side': 'right', 'sticky': 'ns'})], 'Spinbox')):
        style.layout(name, [('RoundField', {'sticky': 'nsew', 'children': arrows + nest(
            (f'{part}.padding', {'sticky': 'nsew'}), (f'{part}.textarea', fill))})])
    for name in ('TEntry', 'TCombobox', 'TSpinbox'):
        style.configure(name, padding=(8, 3), arrowsize=13, arrowcolor=MUTED, background=BG)

    # On/off switches instead of tick boxes.
    element('Toggle', [switch(root, False), ('disabled', 'selected', switch(root, True, True)),
                       ('disabled', switch(root, False, True)), ('selected', switch(root, True))], sticky='')
    style.layout('TCheckbutton', [('Checkbutton.padding', {'sticky': 'nsew', 'children': [
        ('Toggle', {'side': 'left', 'sticky': ''}), ('Checkbutton.label', {'side': 'left', 'sticky': 'w'})]})])
    style.map('TCheckbutton', background=[('disabled', BG), ('active', BG)])

    # Rounded cards around the setup sections.
    element('Card', [box(root, 'white', LINE, 14, 36)], 16, sticky='nsew')
    style.layout('TLabelframe', [('Card', fill)])
    style.configure('TLabelframe', labelmargins=(14, 8, 0, 0))
    style.configure('TLabelframe.Label', foreground=BLUE, font=('Segoe UI', 10, 'bold'), background=BG)

    for orient, sticky in (('Vertical', 'ns'), ('Horizontal', 'ew')):  # slim scrollbars without arrows
        style.layout(f'{orient}.TScrollbar', [(f'{orient}.Scrollbar.trough', {'sticky': sticky, 'children': [
            (f'{orient}.Scrollbar.thumb', {'expand': '1', 'sticky': 'nsew'})]})])
    style.configure('TScrollbar', background='#cbd5e1', troughcolor=SOFT, bordercolor=SOFT, lightcolor='#cbd5e1',
                    darkcolor='#cbd5e1', arrowsize=10, gripcount=0)
    style.configure('TNotebook', borderwidth=0)
    style.configure('Treeview', rowheight=27, background='white', fieldbackground='white', bordercolor=LINE)
    style.configure('Treeview.Heading', font=('Segoe UI', 9, 'bold'), padding=5, background=SOFT, foreground=MUTED,
                    relief='flat')
    style.map('Treeview', background=[('selected', BLUE)], foreground=[('selected', 'white')])


class Slider(tk.Canvas):
    """A rounded slider with the same set, get and command use as tk.Scale."""

    def __init__(self, parent, from_, to, resolution=1, length=300, colour=BLUE, fmt='{:.0f}', label=''):
        self.tall = 50 if label else 30
        super().__init__(parent, width=length + 76, height=self.tall, background=BG, highlightthickness=0)
        self.low, self.high, self.step, self.length = from_, to, resolution, length
        self.colour, self.fmt, self.label = colour, fmt, label
        self.value, self.command, self.state = from_, None, 'normal'
        self.knob = picture(self.winfo_toplevel(), 20, 20, lambda d, w, h: d.ellipse(
            (2, 2, w - 3, h - 3), fill='white', outline=colour, width=17))
        for event in ('<ButtonPress-1>', '<B1-Motion>'):
            self.bind(event, self.drag)
        self.redraw()

    def set(self, value):
        value = min(max(float(value), self.low), self.high)
        value = round(round(value / self.step) * self.step, 4)
        if value != self.value:
            self.value = value
            self.redraw()
            if self.command and self.state == 'normal':
                self.command(value)

    def get(self):
        return self.value

    def drag(self, event):
        if self.state == 'normal':
            self.set(self.low + (event.x - 12) / (self.length - 24) * (self.high - self.low))

    def configure(self, **options):
        if 'command' in options:
            self.command = options.pop('command')
        if 'state' in options:
            self.state = options.pop('state')
            self.redraw()
        if options:
            super().configure(**options)

    def cget(self, key):
        return self.state if key == 'state' else super().cget(key)

    def redraw(self):
        self.delete('all')
        y = self.tall - 15
        x = 12 + (self.length - 24) * (self.value - self.low) / (self.high - self.low)
        active = self.state == 'normal'
        if self.label:
            self.create_text(2, 10, anchor='w', text=self.label, fill=INK, font=('Segoe UI', 10))
        self.create_line(12, y, self.length - 12, y, width=6, capstyle='round', fill=LINE)
        self.create_line(12, y, x, y, width=6, capstyle='round', fill=self.colour if active else '#cbd5e1')
        self.create_image(x, y, image=self.knob)
        self.create_text(self.length + 4, y, anchor='w', text=self.fmt.format(self.value), fill=INK,
                         font=('Segoe UI', 10, 'bold'))


class ScrollableTab(ttk.Frame):
    """Keep naturally sized controls reachable on small or scaled displays."""
    def __init__(self, parent):
        super().__init__(parent)
        self.rowconfigure(0, weight=1)
        self.columnconfigure(0, weight=1)
        self.canvas = tk.Canvas(self, highlightthickness=0, width=1, height=1)
        self.canvas.grid(row=0, column=0, sticky="nsew")
        self.vertical = ttk.Scrollbar(self, orient="vertical", command=self.canvas.yview)
        self.vertical.grid(row=0, column=1, sticky="ns")
        self.horizontal = ttk.Scrollbar(self, orient="horizontal", command=self.canvas.xview)
        self.horizontal.grid(row=1, column=0, sticky="ew")
        self.canvas.configure(yscrollcommand=self.vertical.set, xscrollcommand=self.horizontal.set)
        self.content = ttk.Frame(self.canvas, padding=8)
        self.window_id = self.canvas.create_window(0, 0, window=self.content, anchor="nw")
        self.content.bind("<Configure>", self.resize_content)
        self.canvas.bind("<Configure>", self.resize_content)
        self.bind_all("<MouseWheel>", self.wheel, add="+")
        self.bind_all("<Button-4>", self.wheel, add="+")
        self.bind_all("<Button-5>", self.wheel, add="+")

    def resize_content(self, event=None):
        width = max(self.canvas.winfo_width(), self.content.winfo_reqwidth())
        height = max(self.canvas.winfo_height(), self.content.winfo_reqheight())
        self.canvas.itemconfigure(self.window_id, width=width, height=height)
        self.canvas.configure(scrollregion=(0, 0, width, height))
        for bar, needed in ((self.vertical, self.content.winfo_reqheight() > self.canvas.winfo_height()),
                            (self.horizontal, self.content.winfo_reqwidth() > self.canvas.winfo_width())):
            bar.grid() if needed else bar.grid_remove()  # show a scrollbar only when it can scroll

    def wheel(self, event):
        widget = event.widget
        # Tk's internal pop-down widgets arrive as Tcl paths, without Python wrappers.
        if isinstance(widget, str):
            return
        if not self.winfo_ismapped() or not str(widget).startswith(str(self) + "."):
            return
        # Tables and dropdowns keep their own native wheel behaviour.
        if widget.winfo_class() in ("Treeview", "TCombobox", "TSpinbox", "Text"):
            return
        delta = (-1 if event.num == 4 else 1) if getattr(event, "num", None) in (4, 5) else (-1 if event.delta > 0 else 1)
        self.canvas.yview_scroll(delta * 3, "units")
        return "break"
