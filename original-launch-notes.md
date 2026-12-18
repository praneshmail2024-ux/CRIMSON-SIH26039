ros2 launch robot_description gazebo.launch.py  // to open gazebo

ros2 launch robot_description ekf.launch.py   // to start ekf

ros2 launch robot_description slam.launch.py  // to start mapping

ros2 launch nav2_bringup bringup_launch.py map:="/home/vishwa/Team 007/src/robot_description/maps/map.yaml" use_sim_time:=true   // to start nav2

ros2 launch nav2_bringup rviz_launch.py  // to vizualize nav2 in rviz

ros2 launch amr_ui launch_ui.py // to launch the ui
