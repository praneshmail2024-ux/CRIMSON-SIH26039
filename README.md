# CRIMSON rover · SIH26039

**Team CRIMSON · Team ID 167381 · Problem ID SIH26039**

CRIMSON brings together a physical rover prototype, a ROS 2 navigation simulation and a Blender animation of an underground mine. The animation shows the rover, a drone and relay robots in a tunnel. The prototype video shows the physical build in operation.

[Project overview](https://github.com/praneshmail2024-ux/CRIMSON-SIH26039/releases/download/v1.0/crimson-overview.mp4) · [Prototype demo](https://github.com/praneshmail2024-ux/CRIMSON-SIH26039/releases/download/v1.0/prototype.mov) · [Blender animation](https://github.com/praneshmail2024-ux/CRIMSON-SIH26039/releases/download/v1.0/blender-animation.mp4) · [CAD walkthrough](https://github.com/praneshmail2024-ux/CRIMSON-SIH26039/releases/download/v1.0/cad-walkthrough.mp4)

<img src="design/prototype.jpg" alt="Physical rover prototype" width="560">

## Explore the project

| Material | Contents |
| --- | --- |
| [Robot description](src/robot_description) | URDF, Gazebo worlds, saved map, localization and SLAM configuration |
| [Operator interface](src/amr_ui) | PyQt6 navigation panel and motion controls |
| [Bill of materials](design/BOM_Researched_Costs_Links.xlsx) | Component costs and supplier links |
| [CAD file](design/SOLIDWORKS_ROVER_CAD_FILE) | Original file supplied without a filename extension |
| [Blender scene](design/cave_mine) | Open `cave_mine.blend` in Blender 5.2.1 or newer and play the 40-second timeline |

## Run the ROS 2 simulation

Use a ROS 2 Humble environment with colcon, Gazebo Classic, the Gazebo ROS packages, robot_localization, SLAM Toolbox, Nav2 and RViz. The UI imports PyQt6, OpenCV, NumPy and PyYAML.

Build from the repository root.

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install
```

In each new terminal, start in the repository root and load the workspace.

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
```

Run each line in a separate terminal to navigate with the supplied map.

```bash
ros2 launch robot_description gazebo.launch.py
ros2 launch robot_description ekf.launch.py
ros2 launch nav2_bringup bringup_launch.py map:="$PWD/src/robot_description/maps/map.yaml" use_sim_time:=true
ros2 launch nav2_bringup rviz_launch.py use_sim_time:=true
ros2 launch amr_ui launch_ui.py
```

To create a new map, start Gazebo and the EKF, then launch SLAM in place of the saved-map navigation command.

```bash
ros2 launch robot_description slam.launch.py
```

The supplied Team 007 workspace includes [original launch notes](original-launch-notes.md) and [additional documentation](documentation.txt). Those files refer to paths on the original development machines.
