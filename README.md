# DDR_2020

**Objective:** To build a simple Differential Drive Robot (DDR) using inexpensive components and involving a lot of hands-on experiments and implementing configuration parameter files for multiple robots using same software.

## Info
List of components used are
1. Arduino MEGA
2. Raspberry PI 3B v1.2 or Raspberry PI 3B+
3. Cytron encoder motor
4. Wheel (85 mm diameter)
5. Caster wheel (2 inch diameter)
6. L298N motor driver module
7. Turnigy multistar twin output SBEC (Input: 6-50V, Output_1: 5V/5A, Output_2: 12V/10A)
8. Acrylic sheet
9. Hex brass standoff
10. Barrel connectors
11. Soldiering setup
12. Solid core (single core) wires
13. Perforated PCB
14. Nose pliers etc.
15. LiIon Battery 3S

## Instructions for firmware
1. Use Visual Studio Code with PlatformIO extension
2. Connect Arduino MEGA to the PC using usb cable.
3. Upload the firmware

## Instructions for robot control interface without ROS
### Robot control using keyboard
1. Install python 3.12 in the pc
2. Open *py_interface* folder in Visual studio code
3. Create python virtual environment
```sh
python 3.12 -m venv venv
```

4. Activate the virtual environment
For Windows pc use the following command
```sh
venv/Scripts/activate
```

For Linux based pc use the following command
```sh
source .venv\Scripts\activate
```

5. Install requirements in the virtual environment
```sh
pip install -r requirements.txt
```

6. Run the python script *main.py*
7. The robot is controlled by following four keyboard arrow buttons
    1. Up arrow key: Forward
    2. Down arrow key: Reverse
    3. Left arrow key: Turn left
    4. Tight arrow key: Turn right

### Robot control using joystick
TODO

## Instructions for robot control interface using ROS
### Robot control using keyboard
TODO

### Robot control using joystick
TODO