"""Live LiDAR map with drag-and-drop zone editing."""
import math
import tkinter as tk

from lidar_monitor import SAFE, WARNING, DANGER, validate_zones

COLOURS = {SAFE: '#e3f4e8', WARNING: '#ffe7a3', DANGER: '#f6c1c1'}


def octagon(radius):
    k = radius / math.cos(math.pi / 8)  # covers the whole circle
    return [[k * math.cos(math.tau * (i + .5) / 8), k * math.sin(math.tau * (i + .5) / 8)] for i in range(8)]


class ZoneEditor(tk.Canvas):
    """shape[0] is the emergency polygon, shape[1] the warning polygon, in metres."""

    def __init__(self, parent, on_change, message):
        super().__init__(parent, width=520, height=360, background='white', highlightthickness=0)
        self.on_change, self.message = on_change, message
        self.shape = [octagon(.5), octagon(1)]
        self.boundary = self.shape
        self.points, self.state, self.locked = (), SAFE, False
        self.drag, self.extent, self.scale = None, 1.5, 100
        for event, action in (('<Configure>', self.redraw), ('<Map>', self.redraw),
                              ('<ButtonPress-1>', self.press), ('<B1-Motion>', self.motion),
                              ('<ButtonRelease-1>', self.release), ('<Double-Button-1>', self.add),
                              ('<Button-2>', self.remove), ('<Button-3>', self.remove)):
            self.bind(event, action)

    def to_px(self, point):
        return (self.winfo_width() / 2 + point[0] * self.scale,
                self.winfo_height() / 2 - point[1] * self.scale)

    def to_m(self, x, y):
        x = min(max(x, 8), self.winfo_width() - 8)
        y = min(max(y, 8), self.winfo_height() - 8)
        return [round((x - self.winfo_width() / 2) / self.scale, 3),
                round((self.winfo_height() / 2 - y) / self.scale, 3)]

    def nearest(self, event):
        for ring, polygon in enumerate(self.shape):
            for index, point in enumerate(polygon):
                if math.dist(self.to_px(point), (event.x, event.y)) <= 11:
                    return ring, index

    def attempt(self, shape):
        try:
            validate_zones(shape)
        except ValueError as error:
            self.message(str(error))
            return False
        self.shape = self.boundary = shape
        self.message('')
        return True

    def copy(self):
        return [[list(point) for point in polygon] for polygon in self.shape]

    def press(self, event):
        hit = None if self.locked else self.nearest(event)
        self.drag = [*hit, False] if hit else None

    def motion(self, event):
        if self.drag and not self.locked:
            ring, index, _ = self.drag
            shape = self.copy()
            shape[ring][index] = self.to_m(event.x, event.y)
            if self.attempt(shape):
                self.drag[2] = True
                self.redraw()

    def release(self, _event):
        moved, self.drag = self.drag and self.drag[2], None
        if moved:
            self.on_change(self.copy())

    def add(self, event):
        if self.locked or self.nearest(event):
            return
        for ring, polygon in enumerate(self.shape):
            for index, a in enumerate(polygon):
                (ax, ay), (bx, by) = self.to_px(a), self.to_px(polygon[(index + 1) % len(polygon)])
                length = (bx - ax) ** 2 + (by - ay) ** 2 or 1
                t = max(0, min(1, ((event.x - ax) * (bx - ax) + (event.y - ay) * (by - ay)) / length))
                if math.dist((event.x, event.y), (ax + t * (bx - ax), ay + t * (by - ay))) <= 8:
                    shape = self.copy()
                    shape[ring].insert(index + 1, self.to_m(event.x, event.y))
                    if self.attempt(shape):
                        self.on_change(self.copy())
                    return

    def remove(self, event):
        hit = None if self.locked else self.nearest(event)
        if hit:
            shape = self.copy()
            del shape[hit[0]][hit[1]]
            if self.attempt(shape):
                self.on_change(self.copy())

    def redraw(self, _event=None):
        self.delete('all')
        width, height = self.winfo_width(), self.winfo_height()
        if min(width, height) < 80:
            return
        if not self.drag:  # keep the scale still while dragging
            self.extent = max(1.0, 1.25 * max(abs(v) for ring in self.shape for p in ring for v in p))
        self.scale = (min(width, height) - 30) / 2 / self.extent
        self.create_rectangle(0, 0, width, height, outline='', fill=COLOURS[SAFE])
        for ring, state in ((1, WARNING), (0, DANGER)):
            self.create_polygon(*[v for p in self.boundary[ring] for v in self.to_px(p)],
                                fill=COLOURS[state], outline='#8a6d3b', width=2)
        for x, y in self.points:
            px, py = self.to_px((x, y))
            self.create_oval(px - 2, py - 2, px + 2, py + 2, fill='#0b5c80', outline='')
        self.create_text(width / 2, height / 2, text='+ LiDAR', font=('Segoe UI', 11, 'bold'))
        self.create_text(8, height - 8, anchor='sw', text=f'View: ±{self.extent:.1f} m')
        if not self.locked:
            for ring, colour in ((1, '#c98a00'), (0, '#c32626')):
                for point in self.shape[ring]:
                    px, py = self.to_px(point)
                    self.create_rectangle(px - 6, py - 6, px + 6, py + 6, fill='white', outline=colour, width=3)


class SensorZone(tk.Canvas):
    """Red, yellow and green zones along the straight-line sensor; drag the lines to resize."""

    def __init__(self, parent, on_change):
        super().__init__(parent, height=190, background='white', highlightthickness=0)
        self.on_change = on_change
        self.values, self.distance, self.locked = [20, 50], None, False
        self.drag, self.span = None, 100
        for event, handler in (('<Configure>', self.redraw), ('<Map>', self.redraw), ('<ButtonPress-1>', self.press),
                               ('<B1-Motion>', self.motion), ('<ButtonRelease-1>', self.release)):
            self.bind(event, handler)

    def px(self, cm):
        return 90 + (self.winfo_width() - 120) * cm / self.span

    def update_view(self, danger, warning, distance, locked):
        if self.drag is None and ([danger, warning], distance, locked) != (self.values, self.distance, self.locked):
            self.values, self.distance, self.locked = [danger, warning], distance, locked
            self.redraw()

    def press(self, event):
        if not self.locked:
            gaps = [abs(event.x - self.px(value)) for value in self.values]
            if min(gaps) <= 14:
                self.drag = gaps.index(min(gaps))

    def motion(self, event):
        if self.drag is not None:
            cm = round((event.x - 90) * self.span / max(1, self.winfo_width() - 120))
            low, high = (2, self.values[1] - 2) if self.drag == 0 else (self.values[0] + 2, 400)
            self.values[self.drag] = min(max(cm, low), high)
            self.redraw()

    def release(self, _event):
        if self.drag is not None:
            self.drag = None
            self.on_change(*self.values)
            self.redraw()

    def redraw(self, _event=None):
        self.delete('all')
        width = self.winfo_width()
        if width < 250:
            return
        if self.drag is None:  # keep the scale still while dragging
            self.span = max(100, round(self.values[1] * 1.5))
        danger, warning = self.values
        for start, end, colour, name in ((0, danger, '#f6c1c1', 'RED: stop'), (danger, warning, '#ffe7a3', 'YELLOW: slow'),
                                         (warning, self.span, '#e3f4e8', 'GREEN: run')):
            self.create_rectangle(self.px(start), 45, self.px(end), 130, fill=colour, outline='')
            self.create_text((self.px(start) + self.px(end)) / 2, 62, text=name, font=('Segoe UI', 10, 'bold'))
        self.create_rectangle(15, 70, 90, 110, fill='#3d4a5c', outline='')
        self.create_text(52, 90, text='Sensor', fill='white')
        self.create_line(90, 90, width - 30, 90, dash=(4, 3), fill='#3d4a5c')
        for value, colour in zip(self.values, ('#c32626', '#c98a00')):
            x = self.px(value)
            self.create_line(x, 40, x, 140, fill=colour, width=4)
            self.create_oval(x - 8, 134, x + 8, 150, fill='white', outline=colour, width=3)
            self.create_text(x, 166, text=f'{value} cm', fill=colour, font=('Segoe UI', 10, 'bold'))
        if self.distance is not None:
            x = self.px(min(self.distance, self.span))
            self.create_oval(x - 9, 81, x + 9, 99, fill='#0b5c80', outline='white', width=2)
            self.create_text(x, 25, text=f'Object {self.distance:.0f} cm', fill='#0b5c80')
