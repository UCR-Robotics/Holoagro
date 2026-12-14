# Holoagro

Code and data accompanying "Integrating Augmented Reality and Mobile Sensing with Ground and Aerial Robots for Precision Agriculture" (Virtual Reality, Springer). The repository contains the legged-robot navigation node, the data-display nodes with stored demonstration values, the evaluation and plotting scripts, and the logged field run of 12 September 2024. The QR-code implementation is cited in the paper and remains in its upstream repository (see `THIRD_PARTY.md`).

## Contents

```text
.
├── README.md
├── LICENSE
├── THIRD_PARTY.md
├── requirements-evaluation.txt
├── data/
│   ├── run_2024-09-12-16-38-20.bag     # logged field run (ROS 1 bag)
│   ├── run_2024-09-12-16-38-20.csv     # export of all robot_pos and target_pos messages
│   ├── tree_data_demo.csv              # stored demonstration tree values
│   └── farm_assesment.png              # background image for the trajectory plot
├── evaluation/
│   ├── plot_trajectory.py              # reproduces Figure 8 and the reported stopping errors
│   └── evaluate_run.py                 # closest-approach and last-distance analysis
├── ros1_ws/src/
│   ├── navigation_holoagro/            # Go2 navigation node
│   ├── csv_graph_publisher/            # demonstration data display node
│   └── unity_robotics_demo_msgs/       # PosRot and QRPose message definitions
└── unity/Assets/ROSScripts/
    ├── DataRequest.cs                  # publishes random demonstration values
    └── DataSubscriber.cs               # displays the published graph
```

This repository does not include a complete Unity scene, the ROS bridge configuration, the Unitree SDK, or robot firmware.

## Reproduce the field results without ROS

Use Python 3:

```sh
python3 -m venv .venv
. .venv/bin/activate
python -m pip install -r requirements-evaluation.txt
cd evaluation
python plot_trajectory.py
```

`plot_trajectory.py` reads the bag, prints for each goal where the robot came to rest and its distance from the goal, prints the RMSE over the goals that were reached, and saves the trajectory plot shown in Figure 8. Positions are the robot's own odometry-based estimate registered to the AR world frame; they are not measured with an external reference. The background image is aligned approximately.

`evaluate_run.py` gives a complementary view, reporting the closest approach and the last recorded distance for each goal:

```sh
python evaluation/evaluate_run.py data/run_2024-09-12-16-38-20.bag --out results
```

## Demonstration data display (ROS 1)

The navigation and graph nodes are ROS 1 (`rospy`) code. A ROS 1 catkin installation is required, plus `geometry_msgs`, `sensor_msgs`, `std_msgs`, `cv_bridge`, `python3-numpy`, `python3-matplotlib`, `python3-pandas`, and OpenCV Python bindings. From the repository root:

```sh
cd ros1_ws
catkin_make
. devel/setup.bash
export HOLOAGRO_TREE_CSV="$PWD/../data/tree_data_demo.csv"
export HOLOAGRO_GRAPH_PNG="$PWD/graph.png"
roscore
# In another shell with the same environment and variables:
rosrun csv_graph_publisher csv_graph_publisher.py
```

Use a copy of `tree_data_demo.csv` if you publish new values: the node appends incoming rows to the file. It subscribes to `tree_id`, `tree_width`, `tree_height`, and `vari`, and republishes a line graph every 5 s on `/image_topic/raw` and `/image_topic/compressed`.

All tree values are demonstration data, not measurements. `tree_data_demo.csv` holds stored values for trees 1 to 28, and `DataRequest.cs` publishes randomly generated width, height, and vegetation-index values with a randomly drawn tree ID. The displayed values are not linked to the robot's navigation goal. The vegetation-index field was labelled "Average NDVI" in the interface shown in Figure 7 of the paper and has been renamed VARI in this release; no NDVI is computed.

For Unity integration, add the two scripts under `unity/Assets/ROSScripts` to a Unity project with the Unity Robotics ROS TCP Connector, configure a compatible ROS TCP endpoint, and assign the UI buttons (`PublishTreeWidth`, `PublishTreeHeight`, `PublishVari`) and image display objects in the scene.

## Hardware navigation

`navigation_holoagro.py` is experimental code for a Unitree Go2. It depends on Unitree SDK 2 (Python), ROS 1, the message package in this repository, and live `rt/sportmodestate` data. It subscribes to `pos_rot`, `qr_code_pose`, and `send_robot`, and publishes `/robot_qr_holo/robot_pos` and `/robot_qr_holo/target_pos`. It accepts an optional Unitree network interface argument.

This release adds an explicit `send_robot` gate, so the node commands zero velocity until an operator sends `std_msgs/Bool(data=True)`; the version used in the field did not enforce this gate in its control loop. The node uses fixed speed and yaw-rate parameters and must be validated in a controlled environment before use on hardware.
