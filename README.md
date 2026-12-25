# MG400 Vision Sorting Cell

**Created by MD KHAIRUL ALOM FARDUSH**

A desktop app that turns a Dobot MG400 robot arm into a smart pick-and-place and sorting cell. USB cameras find parts by colour, you build the task without writing code, and a LiDAR and an ultrasonic sensor slow or stop the robot when something comes close.

![Camera signals](docs/screenshots/camera.png)
![LiDAR zone](docs/screenshots/lidar-zone.png)
![Sensor zone](docs/screenshots/sensor-zone.png)
![Program logic](docs/screenshots/logic.png)

The screenshots use simulated hardware.

## Features

- Several USB cameras, with as many colour signals as you need
- Block programming with If, While, Repeat and pick-and-place routes
- LiDAR zones you can reshape by drag and drop
- Green, yellow and red zones: normal speed, slow to 65%, or stop with an alarm and restart after 3 seconds
- LED and buzzer on a Raspberry Pi Pico 2 W
- Saves your settings and restores your last project

## Hardware

- Dobot MG400 and one or more USB RGB cameras
- Optional: RPLIDAR A1
- Optional: Raspberry Pi Pico 2 W with MicroPython

| Pico part | Pin |
| --- | --- |
| LED button | D16 (GP16) |
| Grove ultrasonic ranger | D18 (GP18) |
| Passive buzzer | D20 (GP20) |

## Run

Use Python 3.11 or newer with Tkinter available. From this folder:

```
python -m pip install -r requirements.txt
python main.py
```

## Configure the station

1. On **Setup**, connect the MG400. The app requires **User Frame 0** and **Tool Frame 0** at connection and at program start. If it reports a different frame, select both frames in DobotStudio Pro and reconnect. On **Teach points**, record the positions your task needs and apply the relevant speed and gripper settings.
2. If your task uses camera signals, start the USB camera on **Setup**. On **Camera and signals**, put the part in place and drag a box on it. The image freezes and the RGB limits and minimum matching pixels fill in. Give the signal a unique name, adjust the values if needed, and click **Add signal**. Add as many signals as you need. Return to live view and check that each signal follows the part in its area.
3. On **Teach points**, use the conveyor output controls with the robot enabled and idle. Start with a test load, confirm the MG400 readback, and verify the installed controller's signal levels. Confirm the belt is stationary before changing direction.

Use **+ Add camera** on **Setup** for more cameras. Start each one, choose it under **Show camera** on **Camera and signals**, and draw its signals. Every signal remembers its camera, and signal names must be different. A program only needs the cameras whose signals it uses. If a camera's resolution changes, draw its signals again.

| Output | Function |
| --- | --- |
| DO1 | Vacuum |
| DO2 | Pressure |
| DO3 · Conveyor CTL A | Run/Stop |
| DO4 · Conveyor CTL B | Direction |

## Build and run a program

- On **Logic**, design your own task by adding moves, digital outputs, or waits in the order you want. Actions can run directly or inside a loop. Use an **If** block when an action depends on a condition. A program without camera conditions can run with the camera off and no monitoring areas.
- For a camera-triggered pick, click **Add pick and place**. Choose a camera signal and four taught points for pickup, placement, and their approaches. The editor adds an editable `If signal = 1` block with movement, vacuum, release, and wait rows.
- Add one route for each signal. For example, assign `RedAtPick` to a red bin and `BlueAtPick` to a blue bin. Test each signal separately. If both signals are 1 in the same pass, the routes run one after the other in Logic order. **Check program** shows each condition against the current signals without running the routes.
- LiDAR and distance sensor zones need no logic. Switch on what they do on their zone pages.
- **Start program** runs one pass. Use **Repeat** for a fixed number of repetitions or add a **While** block around the program to repeat while a condition holds. Programs with camera conditions get a fresh camera snapshot for each pass. **Finish pass** ends the run at the next pass boundary.
- After the program ends, click **Disable servos** on **Setup** while the robot is idle. Wait for the app to confirm **Disabled**. The robot stays connected so you can enable it again from the same screen.
- Keep the station's physical safeguards and E-stop in service. Use the conveyor controller's verified stop control to stop the belt.
- **Add** puts a step below the selected row. **If**, **Repeat** and **While** add their End rows, and deleting one removes its pair.
- The app restores your last project when it opens.
- Use **Save project** to keep the camera areas, taught points, and program. Session logs are written to `logs/`.

## Zones: green, yellow and red

The **LiDAR zone** and **Sensor zone** pages each have switches for what the robot does:

| Zone | Buzzer | Robot (when switched on) |
| --- | --- | --- |
| Green (safe) | Silent | Normal speed |
| Yellow | Short beep each second | 65% of the normal speed (you can change the number) |
| Red | Fast two-tone alarm | Pauses, then restarts 3 s after the area stays clear |

The restart continues the interrupted move. **Stop program** during a pause ends the run. A program cannot start while something is in a red zone. A new speed may only take effect from the next move, depending on the controller firmware. The pause does not stop a running conveyor belt. Lost sensor data, or a pause the controller does not confirm, causes a full stop; reconnect the robot.

### LiDAR zone

1. Install the drivers with `python -m pip install -r requirements.txt`.
2. On **Setup**, choose the LiDAR USB port and click **Start LiDAR**. Its rules apply while it is running. If it is off, the app asks before it starts a program.
3. On **LiDAR zone**, set the red and yellow distances with the sliders, or draw your own shape: drag a square, double-click a line to add a point, right-click a square to remove it. The red shape must stay inside the yellow shape. **Load shape from zones.py** uses measured boundaries from that file.

### Sensor zone (straight line)

Connect the Grove ultrasonic ranger to D18 (GP18) on the Pico. On **Setup**, connect the Pico and switch on **Use the straight-line distance sensor**. On **Sensor zone**, drag the red and yellow lines or use the sliders (centimetres).

**This is not a certified safety system.** The LiDAR is a hobby sensor with a scan delay and blind spots. The distance sensor sees only a narrow line and can miss soft or angled objects. Keep guards and the physical E-stop in service, and test with an object at low speed first.

## Pico LED and buzzer

Connect the Blue LED Button to D16 (GP16) and the passive buzzer to D20 (GP20) on the Pico 2 W running MicroPython, with the VCC switch at 3V3. Choose its USB port on **Setup** and click **Connect Pico**. Close any notebook using that port first. The LED is at full brightness while the robot servos are enabled.

## Project files

| File | What it does |
| --- | --- |
| main.py | The window and the program flow |
| mg400_core.py | Robot connection and motion |
| vision_core.py, camera_tools.py | Cameras, signals and projects |
| lidar_monitor.py, zones.py, zone_editor.py | LiDAR and zone drawing |
| safety.py | Slow, stop and restart, Pico LED, buzzer and sensor |
| ui_widgets.py | Theme and controls |
| vendor/dobot_api.py | Dobot's Python SDK |

## Credits

Created by MD KHAIRUL ALOM FARDUSH. The file `vendor/dobot_api.py` is Dobot's [TCP-IP-4Axis-Python](https://github.com/Dobot-Arm/TCP-IP-4Axis-Python) SDK under the MIT License; its copyright notice is kept in the file.
