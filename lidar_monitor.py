"""RPLIDAR acquisition and zone classification for the MG400 Vision Sorting Cell."""

from dataclasses import dataclass
import math
import threading
import time


SAFE, WARNING, DANGER, UNKNOWN = "Safe", "Warning", "Danger", "Unknown"
ZONES = (SAFE, WARNING, DANGER)
MAX_SCAN_AGE = 0.5
EPSILON = 1e-9


def scan_to_xy(scan):
    """Convert valid (quality, angle in degrees, distance in mm) returns."""
    points = []
    for quality, angle, distance in scan:
        if quality > 0 and math.isfinite(angle) and math.isfinite(distance) and distance > 0:
            radians = math.radians(angle)
            points.append((distance / 1000 * math.cos(radians),
                           distance / 1000 * math.sin(radians)))
    return tuple(points)


def edges(polygon):
    return zip(polygon, polygon[1:] + polygon[:1])


def cross(a, b, point):
    return (b[0] - a[0]) * (point[1] - a[1]) - (b[1] - a[1]) * (point[0] - a[0])


def on_edge(point, a, b):
    return (abs(cross(a, b, point)) <= EPSILON * math.dist(a, b)
            and all(min(start, end) - EPSILON <= value <= max(start, end) + EPSILON
                    for value, start, end in zip(point, a, b)))


def intersects(a, b, c, d):
    if any((on_edge(a, c, d), on_edge(b, c, d), on_edge(c, a, b), on_edge(d, a, b))):
        return True
    return cross(a, b, c) * cross(a, b, d) < 0 and cross(c, d, a) * cross(c, d, b) < 0


def inside(point, polygon):
    """Test a closed polygon. Boundary points count as inside."""
    x, y = point
    hit = False
    for a, b in edges(polygon):
        if on_edge(point, a, b):
            return True
        if (a[1] > y) != (b[1] > y) and x < a[0] + (b[0] - a[0]) * (y - a[1]) / (b[1] - a[1]):
            hit = not hit
    return hit


def validate_zones(boundaries):
    """Validate and freeze the configured station boundaries."""
    try:
        inner, outer = (tuple(tuple(point) for point in polygon) for polygon in boundaries)
        finite = all(len(point) == 2 and all(math.isfinite(value) for value in point)
                     for polygon in (inner, outer) for point in polygon)
    except (TypeError, ValueError, OverflowError) as error:
        raise ValueError("Return two lists of finite (x, y) vertices.") from error
    if not finite:
        raise ValueError("Return two lists of finite (x, y) vertices.")
    for name, polygon in (("Danger", inner), ("Warning", outer)):
        if len(polygon) < 3 or len(set(polygon)) != len(polygon):
            raise ValueError(f"{name} needs at least three distinct vertices.")
        if abs(sum(cross((0, 0), a, b) for a, b in edges(polygon))) <= EPSILON:
            raise ValueError(f"{name} has zero area.")
        segments = list(edges(polygon))
        for i, (a, b) in enumerate(segments):
            if on_edge(segments[i - 1][0], a, b) or on_edge(b, *segments[i - 1]):
                raise ValueError(f"{name} boundary doubles back on itself.")
            if any(intersects(a, b, c, d) for c, d in segments[i + 2:len(segments) - (i == 0)]):
                raise ValueError(f"{name} boundary crosses or touches itself.")
    if (not all(inside(point, outer) for point in inner)
            or any(intersects(a, b, c, d) for a, b in edges(inner) for c, d in edges(outer))):
        raise ValueError("The Danger boundary must be wholly inside the Warning boundary.")
    return inner, outer


def classify(points, boundaries):
    if not points:
        return UNKNOWN
    inner, outer = boundaries
    state = SAFE
    for point in points:
        if inside(point, inner):
            return DANGER
        if state == SAFE and inside(point, outer):
            state = WARNING
    return state


def require_zone(monitor, previous_interruption):
    """Return a live usable zone, or stop dispatch after a LiDAR interruption."""
    if monitor is None or monitor.stop_event.is_set():
        raise RuntimeError("LiDAR Unknown: start the LiDAR and wait for a fresh scan.")
    scan, interruption = monitor.read()
    if interruption is not None and interruption is not previous_interruption:
        scan = interruption
    if scan.state == DANGER:
        raise RuntimeError("Someone is in the emergency zone. Clear it, then start the program.")
    if scan.state == UNKNOWN:
        raise RuntimeError(f"LiDAR Unknown: {scan.detail}.")
    return scan.state


@dataclass(frozen=True)
class Scan:
    state: str
    detail: str = ""
    stamp: float | None = None
    points: tuple = ()


class LidarMonitor(threading.Thread):
    """Publish the latest scan and retain the last interruption between reads."""

    def __init__(self, port, boundaries):
        super().__init__(daemon=True)
        self.port = port
        self.boundaries = boundaries
        self.stop_event = threading.Event()
        self._lock = threading.Lock()
        self._scan = Scan(UNKNOWN, "Waiting for a scan")
        self._interruption = None

    def publish(self, scan):
        with self._lock:
            previous = self._scan
            if scan.state in (DANGER, UNKNOWN):
                self._interruption = scan
            elif previous.stamp is not None and scan.stamp - previous.stamp > MAX_SCAN_AGE:
                self._interruption = Scan(UNKNOWN, "Gap between LiDAR scans")
            self._scan = scan

    def read(self):
        with self._lock:
            scan, interruption = self._scan, self._interruption
        if scan.stamp is not None and not 0 <= time.monotonic() - scan.stamp <= MAX_SCAN_AGE:
            scan = Scan(UNKNOWN, "LiDAR scan is stale (maximum age 0.5 s)")
        return scan, interruption

    def run(self):
        lidar = None
        try:
            from rplidar import RPLidar

            lidar = RPLidar(self.port, baudrate=115200, timeout=1)
            lidar.stop()         # end a scan left running by an earlier session
            lidar.clean_input()  # leftover bytes make the first read fail
            for raw in lidar.iter_scans(max_buf_meas=3000):
                if self.stop_event.is_set():
                    break
                stamp = time.monotonic()
                points = scan_to_xy(raw)
                state = classify(points, self.boundaries)
                self.publish(Scan(state, "No valid LiDAR returns" if not points else "", stamp, points))
            else:
                self.publish(Scan(UNKNOWN, "LiDAR stream ended"))
        except ImportError:
            self.publish(Scan(UNKNOWN, "Install rplidar-roboticia in the current Python environment"))
        except Exception as error:
            self.publish(Scan(UNKNOWN, f"LiDAR error: {error}"))
        finally:
            if self.stop_event.is_set():
                self.publish(Scan(UNKNOWN, "LiDAR stopped"))
            if lidar is not None:
                for action in (lidar.stop, lidar.stop_motor, lidar.disconnect):
                    try:
                        action()
                    except Exception:
                        # Attempt every cleanup step after a USB fault.
                        pass
