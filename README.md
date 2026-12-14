# Holoagro reproducibility code (review package)

This package contains the project-specific code and one logged Go2 run needed to inspect the navigation and data-display examples. The QR-code implementation is referenced in the paper and remains in its upstream repository.

## Contents

```text
holoagro-code-release/
├── README.md
├── THIRD_PARTY.md
├── evaluation/
│   └── evaluate_run.py
├── data/
│   ├── run_2024-09-12-16-38-20.bag
│   ├── run_2024-09-12-16-38-20.csv
│   └── tree_data_demo.csv
├── ros1_ws/src/
│   ├── navigation_holoagro/{CMakeLists.txt,package.xml,scripts/navigation_holoagro.py}
│   ├── csv_graph_publisher/{CMakeLists.txt,package.xml,scripts/csv_graph_publisher.py}
│   └── unity_robotics_demo_msgs/{CMakeLists.txt,package.xml,msg/,srv/}
└── unity/Assets/ROSScripts/{DataRequest.cs,DataSubscriber.cs}
```

The ROS message definitions are included because the navigation node imports `PosRot` and `QRPose`. `DataSubscriber.cs` is included because the displayed graph needs a Unity-side subscriber. This package does not include a complete Unity scene, ROS bridge configuration, Unitree SDK, or robot firmware.

## Analyze the recorded run without ROS

Use Python 3 with `numpy`, `matplotlib`, and `rosbags`:

```sh
python3 -m venv .venv
. .venv/bin/activate
python -m pip install -r requirements-evaluation.txt
python evaluation/evaluate_run.py data/run_2024-09-12-16-38-20.bag --out results
```

`results/trajectory.png` plots the recorded robot and target coordinates. `results/goal_errors.csv` has a closest approach and last recorded distance for each target episode. All targets are retained. The script groups small target jitter within 0.2 m but applies **no coordinate offsets**. The CSV in `data/` is a direct export of every `robot_pos` and `target_pos` message in the bag, with bag and header timestamps. These are observational errors. This analysis does not reproduce any previously reported RMSE that relied on filtering or target shifts.

## Build and use the ROS 1 examples

The archived navigation and graph nodes are ROS 1 (`rospy`) code. A ROS 1 catkin installation is required, plus `geometry_msgs`, `sensor_msgs`, `std_msgs`, `cv_bridge`, `python3-numpy`, `python3-matplotlib`, `python3-pandas`, and OpenCV Python bindings. Install the external Unitree SDK 2 Python package from its upstream project for hardware use. From this repository root:

```sh
cd ros1_ws
catkin_make
. devel/setup.bash
```

To run the graph publisher with the included demonstration table, in a ROS 1 environment:

```sh
export HOLOAGRO_TREE_CSV="$PWD/../data/tree_data_demo.csv"
export HOLOAGRO_GRAPH_PNG="$PWD/graph.png"
roscore
# In another shell with the same ROS environment and variables:
rosrun csv_graph_publisher csv_graph_publisher.py
```

Use a **copy** of `tree_data_demo.csv` if publishing new messages: the publisher appends incoming rows. It subscribes to `tree_id`, `tree_width`, `tree_height`, and `avg_ndvi`, and publishes a line graph on `/image_topic/raw` and `/image_topic/compressed`. The included table is demonstration data; its NDVI values are not presented as measured vegetation results. `DataRequest.cs` randomly generates width, height, tree ID, and Avg. NDVI values for display. It does not calculate NDVI from sensor images.

For Unity display integration, add the two scripts under `unity/Assets/ROSScripts` to a Unity project containing the Unity Robotics ROS TCP Connector and generated `RosMessageTypes.Std` and `RosMessageTypes.Sensor` types. Configure the connector and a compatible ROS TCP endpoint for the ROS 1 graph node; assign UI buttons and image display objects in the Unity scene. There is no complete scene or prefab in this review package, so these steps require project-specific setup.

## Visualize Trajectory Map with RMSE

To visualize the trajectory of the robot on top of the georeferenced operating map, along with the computation of the RMSE, please use:

```sh
cd evaluation && python plot_trajectory.py
```

This command creates a new .png file of the visualisation and outputs the RMSE scores on the terminal window.

## Hardware navigation

`navigation_holoagro.py` is experimental source for a Unitree Go2. It depends on Unitree SDK 2, ROS 1, the custom message package here, and live `rt/sportmodestate` data. The release adds an explicit `send_robot` gate so the node commands zero velocity until an operator sends `std_msgs/Bool(data=True)`. The original archive did not enforce this gate in its control loop. The node has fixed speed and yaw parameters and must be validated in a controlled environment before hardware use. ROS topics are `pos_rot`, `qr_code_pose`, and `send_robot`; it publishes `/robot_qr_holo/robot_pos` and `/robot_qr_holo/target_pos`. The program takes an optional Unitree network interface argument. 
