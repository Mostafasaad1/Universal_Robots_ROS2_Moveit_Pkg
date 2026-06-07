# Universal_Robots_ROS2_Moveit_Pkg

This repository contains description files and meshes for *Universal Robots* manipulators.

## Build status

ROS2 Distro | Branch | Build status | Released packages
:---------: | :----: | :----------: | :---------------:
**Jazzy** | [`jazzy`](https://github.com/UniversalRobots/Universal_Robots_ROS2_Description/tree/jazzy) | [![Build Status](https://build.ros2.org/job/Jbin_uN64__ur_description__ubuntu_noble_amd64__binary/badge/icon)](https://build.ros2.org/job/Jbin_uN64__ur_description__ubuntu_noble_amd64__binary/) | [ur_description](https://index.ros.org/p/ur_description/#jazzy)

A more [detailed build status](ci_status.md) shows the state of all CI workflows inside this repo.
Please note that the detailed view is intended for developers, while the one here should give end
users an overview of the current released state.


## License
The [UR5 meshes](meshes/ur5) and [UR5e meshes](meshes/ur5e) constitutes “Graphical Documentation” the use of which is subject to and governed by our “[Terms and Conditions for use of Graphical Documentation](https://www.universal-robots.com/legal/terms-and-conditions/terms_and_conditions_for_use_of_graphical_documentation.txt)”.

Universal Robots' [Terms and Conditions for use of Graphical Documentation](https://www.universal-robots.com/legal/terms-and-conditions/terms_and_conditions_for_use_of_graphical_documentation.txt) do not fully comply with [OSI's definition of Open Source](https://opensource.org/osd/), but they do allow you to use, modify and share “Graphical Documentation”, including [UR5 meshes](meshes/ur5) and [UR5e meshes](meshes/ur5e), subject to certain restrictions.\
If you have any questions regarding this license or if this license doesn't fit your use-case, please contact [legal@universal-robots.com](mailto:legal@universal-robots.com).

All other content is licensed under the BSD-3-Clause license

## Testing description of a manipulator

To visualize the robot install this repository to you workspace and execute the following:

``` bash
ros2 launch ur_description view_ur.launch.xml ur_type:=ur5e
```

To test other descriptions change the `ur_type` argument.

## Pick and Place Demos

This repository includes two demonstrations of a complete pick and place sequence (approach, grasp, lift, avoid obstacle, place, retreat).

### 1. Sequential Demo (Non-Interactive)
This is the standard, hard-coded demonstration that executes the sequence automatically upon launch from start to finish.

```bash
ros2 launch ur_description pick_place_demo.launch.py ur_type:=ur5e
```

### 2. Interactive Demo (RViz Panel)
This version encapsulates the sequence into an asynchronous state machine, allowing you to control the execution flow live from RViz.

To launch the interactive demo and RViz:

```bash
ros2 launch ur_description pick_place_demo_interactive.launch.py ur_type:=ur5e
```

**Using the Custom RViz Panel:**
1. Once RViz opens, you will see a custom `DemoPanel` on the left.
2. Click **Play** to start the sequence.
3. Click **Stop** to immediately halt the robot mid-trajectory and pause the sequence.
4. Click **Play** again to resume, or **Restart** to reset the scene and return the robot to its Ready Pose.

**Interactive Demo Video:**
---
<video src="https://github.com/user-attachments/assets/9689c8be-a079-407a-a57b-5ea4e48b47f2" controls="controls" style="max-width: 100%;"></video>

---

### 3. Moveit Moveit Interactive Test
**Demo Video:**
---
<video src="https://github.com/user-attachments/assets/fc78b419-8c1a-4f64-a68e-bfd00f1872bd" controls="controls" style="max-width: 100%;"></video>

## Further documentation

For further documentation about this description, please see [doc/index.rst](doc/index.rst).
