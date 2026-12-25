"""Camera acquisition and image panels for the MG400 Vision Sorting Cell."""

import queue
import sys
import threading
import time
import tkinter as tk
from tkinter import ttk

import cv2
from PIL import Image, ImageTk


DEFAULTS = {"r_min": 130, "r_max": 230, "g_min": 60, "g_max": 170,
            "b_min": 40, "b_max": 150}
KEYS = tuple(DEFAULTS)


def validate_limits(values):
    """Return six integer RGB bounds; never silently change configured limits."""
    if not isinstance(values, dict) or set(values) != set(KEYS):
        raise ValueError("Settings must contain exactly the six RGB limits.")
    result = {}
    for key in KEYS:
        value = values[key]
        if type(value) is str:
            try:
                value = int(value)
            except ValueError:
                raise ValueError("Enter whole numbers from 0 to 255.") from None
        if type(value) is not int or not 0 <= value <= 255:
            raise ValueError("Enter whole numbers from 0 to 255.")
        result[key] = value
    for channel in "rgb":
        if result[channel + "_min"] > result[channel + "_max"]:
            raise ValueError(f"{channel.upper()} minimum must be <= maximum.")
    return result


def fit_geometry(image_width, image_height, canvas_width, canvas_height):
    scale = min(canvas_width / image_width, canvas_height / image_height)
    width = max(1, round(image_width * scale))
    height = max(1, round(image_height * scale))
    return ((canvas_width - width) // 2, (canvas_height - height) // 2, width, height)


def map_pixel(x, y, geometry, image_width, image_height):
    left, top, width, height = geometry
    if not (left <= x < left + width and top <= y < top + height):
        return None
    return (min(image_width - 1, int((x - left) * image_width / width)),
            min(image_height - 1, int((y - top) * image_height / height)))


def open_camera(index):
    # DirectShow avoids long MSMF startup on many Windows USB webcams.
    return cv2.VideoCapture(index, cv2.CAP_DSHOW) if sys.platform == "win32" else cv2.VideoCapture(index)


class CameraWorker(threading.Thread):
    """Keep blocking camera I/O off Tk's thread; retain only the latest frame."""
    def __init__(self, index, camera_factory=open_camera):
        super().__init__(daemon=True)
        self.index = index
        self.camera_factory = camera_factory
        self.stop_event = threading.Event()
        self.messages = queue.Queue(maxsize=1)

    def publish(self, value):
        try:
            self.messages.get_nowait()
        except queue.Empty:
            pass
        self.messages.put_nowait(value)

    def run(self):
        camera = None
        missed = 0
        try:
            camera = self.camera_factory(self.index)
            if not camera.isOpened():
                raise RuntimeError("Camera could not open. Check index, cable and other camera apps.")
            frame_id = 0
            while not self.stop_event.is_set():
                ok, bgr = camera.read()
                if not ok or bgr is None:
                    missed += 1
                    if missed > 10:
                        raise RuntimeError("No frame received. Check the camera connection.")
                    time.sleep(.05)  # a single dropped frame is normal for USB cameras
                    continue
                missed = 0
                if self.stop_event.is_set():
                    break
                frame_id += 1
                self.publish(("frame", bgr, frame_id))
        except Exception as error:
            self.publish(("error", str(error)))
        finally:
            if camera is not None:
                camera.release()


class ImagePanel(ttk.Frame):
    def __init__(self, parent, title):
        super().__init__(parent)
        ttk.Label(self, text=title, font=("Segoe UI", 10, "bold")).pack(anchor="w", pady=(2, 3))
        self.canvas = tk.Canvas(self, background="#f1f5f9", highlightthickness=0, width=300, height=140)
        self.canvas.pack(fill="both", expand=True)
        self.photo = None
        self.geometry = None
        self.clear("Start the camera")

    def clear(self, message="No result"):
        self.canvas.delete("all")
        self.photo = None
        self.geometry = None
        self.canvas.create_text(max(150, self.canvas.winfo_width()) // 2,
                                max(90, self.canvas.winfo_height()) // 2,
                                text=message, fill="#334155", width=250)

    def show(self, picture):
        h, w = picture.shape[:2]
        cw, ch = max(1, self.canvas.winfo_width()), max(1, self.canvas.winfo_height())
        self.geometry = fit_geometry(w, h, cw, ch)
        left, top, width, height = self.geometry
        self.photo = ImageTk.PhotoImage(Image.fromarray(picture).resize((width, height)))
        self.canvas.delete("all")
        self.canvas.create_image(left, top, image=self.photo, anchor="nw")
