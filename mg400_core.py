"""Supplied MG400 transport, project model and sequential program runner."""
from copy import deepcopy
from datetime import datetime
import json
import math
from pathlib import Path
import re
import socket
import threading
import time
import uuid

import numpy as np
from vendor.dobot_api import DobotApiDashboard, DobotApiMove, MyType

MODES = {1: "Initializing", 2: "Brake open", 4: "Disabled", 5: "Enabled / idle",
         6: "Drag", 7: "Running", 8: "Recording", 9: "Error", 10: "Paused", 11: "Jogging"}
MAX_STEPS = 10000
ROLES = ("pick_approach", "pick", "place_approach", "place")


class Cancelled(RuntimeError):
    pass


class ControllerCommandError(RuntimeError):
    def __init__(self, code, command, data):
        self.code = code
        self.command = command
        super().__init__(f"Controller error {code}: {command}; data={data}")


def finite(value, name):
    if isinstance(value, bool):
        raise ValueError(f"Invalid {name}.")
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{name} must be finite.")
    return number


def integer(value, low, high, name):
    number = finite(value, name)
    if number != int(number) or not low <= number <= high:
        raise ValueError(f"{name} must be a whole number from {low} to {high}.")
    return int(number)


def parse_reply(reply, command):
    match = re.fullmatch(r"\s*(-?\d+)\s*,\s*\{(.*)\}\s*,\s*(.*?)\s*;\s*", reply, re.S)
    if not match or match[3] != command:
        raise RuntimeError(f"Malformed or unexpected controller reply: {reply!r}")
    code = int(match[1])
    if code != 0:
        raise ControllerCommandError(code, command, match[2])
    return match[2]


def require_default_frames(frame):
    user, tool = frame["user"], frame["tool"]
    if (user, tool) != (0, 0):
        raise ValueError(
            f"The robot reports User Frame {user} and Tool Frame {tool}.\n"
            "Vision Sorting Cell requires User Frame 0 and Tool Frame 0. "
            "Select both in DobotStudio Pro, then reconnect."
        )


class BoundedTransport:
    """Official SDK commands, with bounded, framed transport and checked replies."""
    def __init__(self, host, port, timeout=2):
        self.socket_dobot = None
        self.closed = False
        self.socket_dobot = socket.create_connection((host, port), timeout=timeout)
        self.socket_dobot.settimeout(.2)
        self.lock = threading.Lock()
        self.timeout = timeout
        self.closed = False

    def sendRecvMsg(self, command):
        with self.lock:
            if self.closed:
                raise ConnectionError('Robot connection is closed. Reconnect before running again.')
            try:
                self.socket_dobot.sendall(command.encode("ascii"))
            except OSError as error:
                raise ConnectionError('Robot command connection was interrupted. Reconnect before running again.') from error
            data = bytearray()
            deadline = time.monotonic() + (self.timeout if command == 'Sync()' else min(self.timeout, 2))
            while b";" not in data:
                if self.closed:
                    raise ConnectionError("Robot connection closed. Reconnect before running again.")
                hook = getattr(self, 'wait_hook', None)
                if hook and hook(command):  # held: do not count the pause as a timeout
                    deadline = time.monotonic() + self.timeout
                if time.monotonic() >= deadline:
                    raise TimeoutError(f"Reply timeout: {command}")
                try:
                    part = self.socket_dobot.recv(4096)
                except socket.timeout:
                    continue
                except OSError as error:
                    raise ConnectionError('Robot command connection was interrupted. Reconnect before running again.') from error
                if not part:
                    raise ConnectionError("Controller closed the connection.")
                data.extend(part)
                if len(data) > 16384:
                    raise RuntimeError("Controller reply too long.")
            reply = data.decode("ascii")
            parse_reply(reply, command)
            return reply

    def close(self):
        self.closed = True
        if self.socket_dobot is None:
            return
        try:
            self.socket_dobot.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        self.socket_dobot.close()


class Dashboard(BoundedTransport, DobotApiDashboard):
    pass


class Motion(BoundedTransport, DobotApiMove):
    pass


class RealRobot:
    source = "real"

    def __init__(self, host, ports=(29999, 30003, 30004)):
        self.host = host
        self.ports = ports
        self.dash = self.move = self.feedback_socket = None
        self.finish = threading.Event()
        self.lock = threading.Lock()
        self.latest = None
        self.error = ""
        self.monitor = None
        self.motion_start_timeout = 3.
        self.held = threading.Event()
        self.speed, self.scale = None, 1.0  # scale < 1 while someone is in a yellow zone
        self.speed_lock = threading.Lock()
        self.gate = threading.Lock()  # keeps a new move from racing a pause
        try:
            self.dash = Dashboard(host, ports[0])
            self.move = Motion(host, ports[1], timeout=60)
            self.feedback_socket = socket.create_connection((host, ports[2]), timeout=2)
            self.feedback_socket.settimeout(.2)
            self.monitor = threading.Thread(target=self.read_feedback, daemon=True)
            self.monitor.start()
            deadline = time.monotonic() + 3
            while self.latest is None and not self.error and time.monotonic() < deadline:
                time.sleep(.02)
            require_default_frames(self.status()["frame"])
        except Exception:
            self.close()
            raise

    def read_feedback(self):
        data = bytearray()
        try:
            while not self.finish.is_set():
                try:
                    part = self.feedback_socket.recv(MyType.itemsize - len(data))
                except socket.timeout:
                    continue
                if not part:
                    raise ConnectionError("Feedback connection closed.")
                data.extend(part)
                if len(data) != MyType.itemsize:
                    continue
                record = np.frombuffer(bytes(data), dtype=MyType)[0]
                if int(record["len"]) != MyType.itemsize or int(record["test_value"]) != 0x123456789ABCDEF:
                    raise RuntimeError("Unsupported feedback format; check firmware / SDK version.")
                packet = {"mode": int(record["robot_mode"]),
                          "pose": [float(v) for v in record["tool_vector_actual"][:4]],
                          "joints": [float(v) for v in record["q_actual"][:4]],
                          "frame": {"user": int(record["userCoordinate"][0]), "tool": int(record["toolCoordinate"][0])},
                          "di": int(record["digital_input_bits"]), "do": int(record["digital_outputs"]),
                          "stamp": time.monotonic(), "source": "real", "host": self.host}
                if not all(math.isfinite(v) for v in packet["pose"] + packet["joints"]):
                    raise RuntimeError("Non-finite robot feedback.")
                with self.lock:
                    self.latest = packet
                data.clear()
        except Exception as error:
            if not self.finish.is_set():
                self.error = str(error)

    def status(self):
        if self.finish.is_set() or (self.move is not None and self.move.closed):
            raise ConnectionError('Robot motion connection is closed. Reconnect before running again.')
        with self.lock:
            status = deepcopy(self.latest)
        if self.error or status is None or time.monotonic() - status["stamp"] > 1:
            raise ConnectionError(self.error or "Robot feedback is missing or over one second old.")
        return status

    def checkpoint(self, cancel):
        while self.held.is_set():
            if cancel.wait(.05):
                raise Cancelled("Program cancelled.")

    def pause(self):
        self.held.set()
        with self.gate:
            try:
                self.dash.pause()
            except ControllerCommandError:
                if self.status()["mode"] == 7:
                    raise
        deadline = time.monotonic() + .5
        while self.status()["mode"] == 7:
            if time.monotonic() > deadline:
                raise RuntimeError("The controller did not confirm the pause.")
            time.sleep(.02)

    def resume(self):
        try:
            self.dash.Continue()
        except ControllerCommandError:
            if self.status()["mode"] == 10:
                raise
        deadline = time.monotonic() + 2
        while self.status()["mode"] == 10:
            if time.monotonic() > deadline:
                raise RuntimeError("The robot stayed Paused.")
            time.sleep(.02)
        self.held.clear()

    def enable(self, speed):
        speed = integer(speed, 1, 20, "Speed (%)")
        if self.status()["mode"] != 4:
            raise RuntimeError("Enable is available only when the robot reports Disabled.")
        try:
            self.dash.SpeedFactor(speed)
        except ControllerCommandError as error:
            if error.code != -1:
                raise
        else:
            self.dash.EnableRobot()
            return

        # A controller may reject speed changes while disabled. Retry once after enable.
        if self.status()["mode"] != 4:
            raise RuntimeError("Robot mode changed while setting speed. Check its status before enabling.")
        try:
            self.dash.EnableRobot()
            self.wait_for_mode(5, (2, 4))
            self.set_speed(speed)
        except Exception as error:
            if isinstance(error, ControllerCommandError) and error.command == "EnableRobot()":
                raise RuntimeError(
                    "The controller rejected enable after rejecting the speed setting. "
                    f"Check TCP/IP secondary development mode and active alarms in DobotStudio Pro.\n{error}"
                ) from error
            try:
                self.dash.DisableRobot()
                self.wait_for_mode(4, (2, 5))
            except Exception as disable_error:
                self.close()
                raise RuntimeError(
                    f"Enable and speed setup failed: {error}\n"
                    f"Could not confirm the robot was disabled: {disable_error}\n"
                    "Check the robot at the station before reconnecting."
                ) from disable_error
            raise RuntimeError(f"Enable and speed setup failed. The robot is disabled.\n{error}") from error

    def disable(self):
        mode = self.status()["mode"]
        if mode == 4:
            return
        if mode != 5:
            raise RuntimeError(f"Disable requires an idle robot. The controller reports {MODES.get(mode, mode)}.")
        self.dash.DisableRobot()
        self.wait_for_mode(4, (2, 5))

    def wait_for_mode(self, target, transition_modes):
        started = time.monotonic()
        deadline = started + 2
        while True:
            state = self.status()
            mode = state["mode"]
            if state["stamp"] > started:
                if mode == target:
                    return
                if mode not in transition_modes:
                    raise RuntimeError(f"Expected {MODES[target]}. The controller reports {MODES.get(mode, mode)}.")
            if time.monotonic() >= deadline:
                raise TimeoutError(f"Timed out waiting for feedback confirming {MODES[target]}.")
            time.sleep(.05)

    def set_scale(self, scale):
        if scale != self.scale:
            self.scale = scale
            if self.speed:
                self.set_speed(self.speed)

    def set_speed(self, speed):
        try:
            with self.speed_lock:
                self.speed = integer(speed, 1, 20, "Speed (%)")
                self.dash.SpeedFactor(max(1, round(self.speed * self.scale)))
        except ControllerCommandError as error:
            if error.code != -1:
                raise
            raise RuntimeError(
                "The controller rejected the speed setting. "
                f"Check TCP/IP secondary development mode and active alarms in DobotStudio Pro.\n{error}"
            ) from error

    def motion(self, kind, point, cancel):
        self.checkpoint(cancel)
        self.check_point(point)
        if self.status()["mode"] != 5 and not self.held.is_set():
            raise RuntimeError("Robot must be enabled and idle before a movement.")
        if cancel.is_set():
            raise Cancelled("Cancelled before movement.")
        # MovJ uses a Cartesian endpoint with joint interpolation; not JointMovJ.
        method = self.move.MovJ if kind == "MoveJ" else self.move.MovL
        initial = self.status()
        waiting_since = time.monotonic()
        motion_seen = was_held = False
        def watch(command):
            nonlocal motion_seen, waiting_since, was_held
            if cancel.is_set():
                raise Cancelled('Movement cancelled.')
            state = self.status()
            if self.held.is_set():
                waiting_since, was_held = time.monotonic(), True
                return True
            if state['mode'] not in (5, 7):
                raise RuntimeError('Movement interrupted: robot mode is '+MODES.get(state['mode'],str(state['mode'])))
            changed = max(abs(a-b) for a,b in zip(state['pose'],initial['pose'])) > .05
            motion_seen = motion_seen or changed or state['mode'] == 7
            if command == 'Sync()' and not motion_seen and time.monotonic()-waiting_since > self.motion_start_timeout:
                raise RuntimeError('Movement did not start: the controller acknowledged the command but the robot remained idle and Sync() did not complete. Check TCP/IP control mode and the controller motion queue. Further application steps were cancelled; reconnect before retrying.')
        self.move.wait_hook = watch
        try:
            while True:
                self.checkpoint(cancel)
                with self.gate:
                    if not self.held.is_set():
                        method(*point["pose"])
                        break
            waiting_since = time.monotonic()
            self.move.Sync()
        except Exception:
            # A pending queue command must never be reused by a later run.
            self.move.close()
            raise
        finally:
            self.move.wait_hook = None
        deadline = time.monotonic() + 3
        while time.monotonic() < deadline:
            if cancel.is_set():
                raise Cancelled("Movement cancelled.")
            if self.held.is_set():
                was_held, deadline = True, time.monotonic() + 3
                time.sleep(.05)
                continue
            state = self.status()
            if was_held and state["mode"] == 7:
                deadline = time.monotonic() + 3
            if state["mode"] not in (5, 7) and not self.held.is_set():
                raise RuntimeError("Unexpected robot mode after movement.")
            position_error = max(abs(a-b) for a, b in zip(state["pose"][:3], point["pose"][:3]))
            angle_error = abs((state["pose"][3] - point["pose"][3] + 180) % 360 - 180)
            if state["mode"] == 5 and position_error <= 1 and angle_error <= 1:
                return
            time.sleep(.05)
        raise RuntimeError("Movement completion / endpoint not verified (1 mm, 1 degree tolerance).")

    def check_point(self, point):
        status = self.status()
        if point["source"] != "real" or point.get("host") != self.host:
            raise ValueError("This point was not taught on this real robot. Record it again.")
        if point["frame"] != status["frame"]:
            raise ValueError("Point user/tool frame differs from the robot's active frame.")

    def output(self, channel, value):
        while self.held.is_set():
            self.status()  # raises once Stop closes the connection
            time.sleep(.05)
        if self.status()["mode"] != 5 and not self.held.is_set():
            raise RuntimeError("Manual/program outputs require enabled, idle robot status.")
        self.dash.DOExecute(channel, value)
        deadline = time.monotonic() + 2
        while time.monotonic() < deadline:
            if bool(self.status()["do"] & (1 << (channel-1))) == bool(value):
                return
            time.sleep(.04)
        raise RuntimeError(f"DO{channel} feedback did not confirm the commanded level.")

    def stop(self):
        # ResetRobot is the official SDK's robot-stop command. This is a process stop.
        # Interrupt a blocked motion reply; reconnect is required before another run.
        if self.move:
            self.move.close()
        if self.dash:
            self.dash.ResetRobot()

    def close(self):
        self.finish.set()
        for connection in (self.feedback_socket, self.move, self.dash):
            if connection is not None:
                try:
                    if isinstance(connection, socket.socket):
                        connection.shutdown(socket.SHUT_RDWR)
                    connection.close()
                except OSError:
                    pass
        if self.monitor and self.monitor is not threading.current_thread():
            self.monitor.join(timeout=.5)


class DemoRobot:
    source = "demo"
    host = "DEMO"

    def __init__(self):
        self.pose = [200., 0., 80., 0.]
        self.mode = 4
        self.bits = 0
        self.history = []

    def status(self):
        return {"mode": self.mode, "pose": self.pose[:], "joints": [0.]*4,
                "frame": {"user": 0, "tool": 0}, "di": 0, "do": self.bits,
                "stamp": time.monotonic(), "source": "demo", "host": "DEMO"}

    def enable(self, speed):
        self.mode = 5

    def disable(self):
        if self.mode not in (4, 5):
            raise RuntimeError("Disable requires an idle robot.")
        self.mode = 4

    def set_speed(self, speed):
        integer(speed, 1, 20, "Speed (%)")

    def check_point(self, point):
        if point["source"] != "demo":
            raise ValueError("Demo mode uses demo points only.")

    def motion(self, kind, point, cancel):
        self.check_point(point)
        if self.mode != 5:
            raise RuntimeError("Enable demo first.")
        self.mode = 7
        if cancel.wait(.12):
            self.mode = 5
            raise Cancelled("Demo movement cancelled.")
        self.pose = point["pose"][:]
        self.mode = 5
        self.history.append((kind, point["id"]))

    def output(self, channel, value):
        self.bits = (self.bits | (1 << (channel-1))) if value else (self.bits & ~(1 << (channel-1)))
        self.history.append(("DO", channel, value))

    def stop(self):
        self.mode = 5

    def close(self):
        pass


def new_project():
    return {"version": 1, "points": [], "program": [],
            "transfer": [{"type": "MoveJ", "point": "@pick_approach"},
                         {"type": "MoveL", "point": "@pick"}, {"type": "Grip"},
                         {"type": "MoveL", "point": "@pick_approach"},
                         {"type": "MoveJ", "point": "@place_approach"},
                         {"type": "MoveL", "point": "@place"}, {"type": "Release"},
                         {"type": "MoveL", "point": "@place_approach"}],
            "assignments": [{role: "" for role in ROLES} for _ in range(4)],
            "settings": {"speed": 5, "vacuum_channel": 1, "pressure_channel": 2,
                         "vacuum_on": 1, "pressure_on": 1, "grip_wait": .3, "pressure_wait": .3}}


def record_point(name, status):
    name = name.strip()
    if not name or len(name) > 60:
        raise ValueError("Use a point name of 1-60 characters.")
    if not 0 <= time.monotonic() - status["stamp"] <= 1:
        raise ValueError("Cannot record without fresh robot feedback. Check the connection.")
    return {"id": uuid.uuid4().hex, "name": name, "pose": status["pose"][:],
            "joints": status["joints"][:], "frame": deepcopy(status["frame"]),
            "source": status["source"], "host": status["host"],
            "recorded_mode": status["mode"], "recorded_at": datetime.now().astimezone().isoformat()}


def validate_project(project):
    if not isinstance(project, dict) or project.get("version") != 1:
        raise ValueError("Unsupported project version.")
    settings = project["settings"]
    settings["speed"] = integer(settings["speed"], 1, 20, "Speed (%)")
    # This station is wired to base digital outputs 1 and 2 only.
    if settings["vacuum_channel"] != 1 or settings["pressure_channel"] != 2:
        raise ValueError("This lab uses DO1 vacuum and DO2 pressure.")
    for key in ("vacuum_on", "pressure_on"):
        settings[key] = integer(settings[key], 0, 1, key)
    for key in ("grip_wait", "pressure_wait"):
        if not 0 <= finite(settings[key], key) <= 10:
            raise ValueError("Gripper waits must be between 0 and 10 seconds.")
        settings[key] = finite(settings[key], key)
    points = project["points"]
    ids, names = set(), set()
    for point in points:
        if not isinstance(point["id"], str) or not point["id"] or point["id"] in ids:
            raise ValueError("Duplicate or invalid point ID.")
        if not isinstance(point["name"], str) or not point["name"].strip() or point["name"] in names:
            raise ValueError("Point names must be nonempty and unique.")
        ids.add(point["id"])
        names.add(point["name"])
        if point["source"] not in ("demo", "real") or not isinstance(point["host"], str):
            raise ValueError("Invalid point origin.")
        for key in ("pose", "joints"):
            if len(point[key]) != 4:
                raise ValueError("Points require four pose and four joint values.")
            for value in point[key]:
                finite(value, key)
            point[key] = [finite(value, key) for value in point[key]]
        for key in ("user", "tool"):
            point["frame"][key] = integer(point["frame"][key], 0, 9, key)
    if len(project["assignments"]) != 4:
        raise ValueError("Provide four transfer assignment rows.")
    for row in project["assignments"]:
        if set(row) != set(ROLES):
            raise ValueError("Invalid transfer assignment fields.")
        if any(value and value not in ids for value in row.values()):
            raise ValueError("Transfer assignment references a missing point.")
    for name in ("program", "transfer"):
        if not isinstance(project[name], list) or len(project[name]) > 1000:
            raise ValueError("Too many program rows.")
        validate_steps(project[name], ids, template=name == "transfer")
    return project


def validate_steps(steps, ids, template=False):
    depth = 0
    for step in steps:
        kind = step["type"]
        if kind in ("MoveJ", "MoveL"):
            target = step["point"]
            if target not in ids and not (template and target in ["@" + role for role in ROLES]):
                raise ValueError("Movement references a missing point.")
        elif kind == "DO":
            step["channel"] = integer(step["channel"], 1, 2, "DO channel")
            step["on"] = integer(step["on"], 0, 1, "DO logical state")
        elif kind == "Wait":
            if not 0 <= finite(step["seconds"], "Wait") <= 60:
                raise ValueError("Wait must be between 0 and 60 seconds.")
            step["seconds"] = finite(step["seconds"], "Wait")
        elif kind == "Repeat":
            step["count"] = integer(step["count"], 1, 100, "Repeat count")
            depth += 1
            if depth > 4:
                raise ValueError("At most four nested loops are allowed.")
        elif kind == "EndRepeat":
            depth -= 1
            if depth < 0:
                raise ValueError("EndRepeat has no matching Repeat.")
        elif kind == "ForEachTransfer":
            if template:
                raise ValueError("Transfer cannot call itself.")
        elif kind not in ("Grip", "Release"):
            raise ValueError(f"Unknown action: {kind}")
    if depth:
        raise ValueError("Repeat requires a matching EndRepeat.")


def compile_program(project, selected=None):
    validate_project(project)
    points = {p["id"]: p for p in project["points"]}
    output = []
    work = [0]

    def add(step, row, path):
        if len(output) >= MAX_STEPS:
            raise ValueError(f"Expanded program exceeds {MAX_STEPS} steps.")
        output.append({"action": deepcopy(step), "row": row, "path": path})

    def expand(steps, context=None, path="Program", origin=None):
        i = 0
        while i < len(steps):
            work[0] += 1
            if work[0] > 100000:
                raise ValueError("Loop expansion exceeds the finite work limit.")
            step = deepcopy(steps[i])
            row = i if origin is None else origin
            if step["type"] == "Repeat":
                depth, end = 1, i + 1
                while end < len(steps):
                    depth += (steps[end]["type"] == "Repeat") - (steps[end]["type"] == "EndRepeat")
                    if not depth:
                        break
                    end += 1
                if depth:
                    raise ValueError("Unmatched Repeat.")
                for iteration in range(integer(step["count"], 1, 100, "Repeat count")):
                    work[0] += 1
                    if work[0] > 100000:
                        raise ValueError("Loop expansion exceeds the finite work limit.")
                    expand(steps[i+1:end], context, f"{path} / Repeat {iteration+1}/{step['count']}", row)
                i = end + 1
                continue
            if step["type"] == "ForEachTransfer":
                if not project["transfer"]:
                    raise ValueError("Transfer function is empty.")
                for number, assignment in enumerate(project["assignments"], 1):
                    if not all(assignment.values()):
                        raise ValueError(f"Complete all four fields for transfer {number}.")
                    expand(project["transfer"], assignment, f"{path} / Transfer {number}/4", row)
            elif step["type"] in ("MoveJ", "MoveL"):
                target = step["point"]
                if target.startswith("@"):
                    target = context[target[1:]]
                step["target"] = deepcopy(points[target])
                add(step, row, path)
            elif step["type"] != "EndRepeat":
                add(step, row, path)
            i += 1

    if selected is None:
        expand(project["program"])
    else:
        step = project["program"][selected]
        if step["type"] in ("Repeat", "EndRepeat", "ForEachTransfer"):
            raise ValueError("Run selected step accepts individual actions; run loops as a program.")
        expand([step], origin=selected)
    if not output:
        raise ValueError("The program has no executable steps.")
    return output


def delete_point(project, point_id):
    if any(step.get("point") == point_id for name in ("program", "transfer") for step in project[name]):
        raise ValueError("This point is used by the program or Transfer function.")
    if any(point_id in row.values() for row in project["assignments"]):
        raise ValueError("This point is assigned to a transfer. Clear its assignment first.")
    project["points"] = [point for point in project["points"] if point["id"] != point_id]


def save_project(path, project):
    validate_project(project)
    Path(path).write_text(json.dumps(project, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def load_project(path):
    try:
        return validate_project(json.loads(Path(path).read_text(encoding="utf-8")))
    except (KeyError, TypeError, IndexError) as error:
        raise ValueError(f"Invalid project structure: {error}") from None


class Runner:
    def __init__(self, robot, project, notify=lambda event: None):
        self.robot = robot
        self.project = deepcopy(project)
        self.notify = notify
        self.cancel = threading.Event()
        self.output_lock = threading.Lock()

    def wait(self, seconds):
        if self.cancel.wait(seconds):
            raise Cancelled("Program cancelled.")

    def output(self, channel, on):
        with self.output_lock:
            if self.cancel.is_set():
                raise Cancelled("Output cancelled.")
            settings = self.project["settings"]
            other = 2 if channel == 1 else 1
            level = settings["vacuum_on" if channel == 1 else "pressure_on"]
            other_level = settings["pressure_on" if other == 2 else "vacuum_on"]
            if on:
                self.robot.output(other, 1-other_level)
                if self.cancel.is_set():
                    raise Cancelled("Output cancelled.")
            self.robot.output(channel, level if on else 1-level)

    def execute(self, commands):
        for item in commands:
            if item["action"]["type"] in ("MoveJ", "MoveL"):
                self.robot.check_point(item["action"]["target"])
        if self.robot.status()["mode"] != 5:
            raise RuntimeError("Enable the robot and wait for idle before running.")
        self.robot.set_speed(self.project["settings"]["speed"])
        for index, item in enumerate(commands):
            if self.cancel.is_set():
                raise Cancelled("Program cancelled.")
            self.notify({"kind": "step", "index": index+1, "total": len(commands), **item})
            step = item["action"]
            kind = step["type"]
            if kind in ("MoveJ", "MoveL"):
                self.robot.motion(kind, step["target"], self.cancel)
            elif kind == "DO":
                self.output(step["channel"], step["on"])
            elif kind == "Wait":
                self.wait(step["seconds"])
            elif kind == "Grip":
                self.output(1, 1)
                self.wait(self.project["settings"]["grip_wait"])
            elif kind == "Release":
                self.output(1, 0)
                self.output(2, 1)
                self.wait(self.project["settings"]["pressure_wait"])
                self.output(2, 0)
            self.notify({"kind": "completed", "index": index+1})


def demo_project():
    """Explicit demo-only coordinates. RealRobot rejects these points."""
    project = new_project()
    robot = DemoRobot()
    def point(name, pose):
        robot.pose = pose
        item = record_point(name, robot.status())
        project["points"].append(item)
        return item["id"]
    initial = point("Initial", [200, 0, 100, 0])
    for i, row in enumerate(project["assignments"]):
        row["pick"] = point(f"Pick{i+1}", [220, -100+i*40, 10, 0])
        row["pick_approach"] = point(f"Pick{i+1} approach", [220, -100+i*40, 60, 0])
        row["place"] = point(f"Place{i+1}", [300, -100+i*40, 10, 0])
        row["place_approach"] = point(f"Place{i+1} approach", [300, -100+i*40, 60, 0])
    project["program"] = [{"type": "MoveJ", "point": initial}, {"type": "ForEachTransfer"},
                          {"type": "MoveJ", "point": initial}]
    return project
