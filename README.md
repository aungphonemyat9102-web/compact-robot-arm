# Compact 5-Motor Robot Arm

A small desktop robot arm that is 3D printed, hides most of its wires inside, and is driven from a web page on a Mac.

![The arm in 3D](images/robot-arm-3d.png)

## What it does
- 5 motors: base, shoulder, elbow, wrist and gripper
- Gripper with two sliding jaws driven by one gear
- Wires run inside the arm
- Control page with hold-to-move buttons, a STOP button and a PIN for other computers
- Tilting camera holder on top (the camera is not fitted yet)

## What I did
- Set the requirements, chose the motors and layout, and directed the design
- Printed every part on a Bambu Lab A1 Mini, then assembled and wired it
- Found fit problems on the real arm and fixed them in the design (see below)
- Tested and tuned the motor speeds on the real arm

I used Claude (AI) as my CAD and coding assistant.

## Problems found and fixed
| Problem on the real arm | Fix |
|---|---|
| The forearm lid could not close over the motor wires | New forearm with room for the wires |
| The elbow jammed when the upper arm was screwed shut | Tested a 1 mm spacer, then made the left half 1 mm wider |
| A 1.4 mm gap stayed under the forearm lid | Made the forearm 1.4 mm deeper |
| The elbow was weak going up and too fast going down | Separate Up and Down speeds |

The two parts with built-in spacers (03 and 05) and the new base (00) were checked in CAD. They have not been printed yet.

## Files
- `robot-arm-assembly.stl`: the whole arm in one file, for viewing (not for printing)
- `print_files/`: every part, turned the right way up for printing
- `code/new_arm_control/`: Arduino program
- `code/control_panel/`: control page. Run `python3 server.py`, then open http://localhost:8765 (macOS)

## Printing
PETG, 0.2 mm layers, 3 walls, 20% infill, no supports.
Stronger settings: parts 08, 10, 11 and 12 use 4 walls and 40 to 100% infill. Horns (15 and 16) use 5 walls, 100% infill and 0.12 mm layers.
The base holds its motor with 4 M3 x 8 screws. If the turntable rubs on the rim, put thin washers under the motor's ears.
The horns have a 4.9 mm shaft hole. Test the fit on your own motors first.

## Electronics
- Arduino Uno R3
- MG996R servos for the base (pin 4) and shoulder (pin 5)
- SG90 continuous servos for the elbow (pin 6), wrist (pin 9) and gripper (pin 10)
- 4x AA NiMH battery pack (4.8 V) for the motors, with ground shared with the Arduino

## Safety
The elbow, wrist and gripper motors do not report their position, so the program cannot stop the arm from hitting something. Leaning the shoulder all the way forward pushes the gripper into the base. The arm can drop when power is off. Hold it when you start and stop it. This is a hobby project, and nobody qualified has checked the design.

## Credit
All the parts here were designed for this project. The first build stood on the base from "Arduino based Robot Arm" by FantaCitron
([Thingiverse 7322664](https://www.thingiverse.com/thing:7322664), CC BY-SA). The new base (00) replaces it, and no files from that design are included.
