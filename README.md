# ROS 2 LiDAR Motor Calibration

![ROS 2 Jazzy](https://img.shields.io/badge/ROS_2-Jazzy-22314E)
![Recommended Ubuntu 24.04](https://img.shields.io/badge/Ubuntu-24.04_recommended-E95420)
![C++23](https://img.shields.io/badge/Language-C%2B%2B23-00599C)
![PCL](https://img.shields.io/badge/Point_clouds-PCL-287847)
![Eigen](https://img.shields.io/badge/Linear_algebra-Eigen-5263CE)

When a rotating LiDAR scans the same edge in both directions, the two passes should line up. In the first image below, the edge appears twice. A delay between the LiDAR measurements and the motor angle can cause that split.

I use this ROS 2 node to align the second sweep with the first using Iterative Closest Point (ICP). It converts the roll needed to align them into a timing estimate in milliseconds. It leaves the motor controller and timestamps unchanged.

**Author** Ayyappa Makireddi ([@ayyappamakireddi3](https://github.com/ayyappamakireddi3))

## Experimental results

| Before alignment | After alignment |
| --- | --- |
| ![Red guides mark two separated upper edges in the sweep](docs/images/icp-before.jpg) | ![Point cloud after alignment, viewed against a light background](docs/images/icp-after.jpg) |

The red lines mark the split near the top of the first scan. The two views use different camera angles, so I use them for a visual check. They don't give a numerical measure of the remaining error.

### Terminal output

Here’s the first complete result from an earlier session, with the repeated ROS process prefixes removed.

```text
Applied 1 ICP iteration in 171.131 ms

ICP has converged, score is 0.00818498
Rotation matrix :
    |  1.000 -0.011 -0.009 |
R = |  0.009  0.991 -0.133 |
    |  0.011  0.133  0.991 |
Translation vector :
t = < 0.007, -0.001, -0.044 >
```

ICP reported convergence in all six entries. Each covers one iteration. The log doesn't identify the sweep pairs, so I can't treat these as six independent measurements.

| Entry | ICP fitness | Iteration time (ms) |
| ---: | ---: | ---: |
| 1 | 0.00818498 | 171.131 |
| 2 | 0.00818499 | 177.17 |
| 3 | 0.00818499 | 253.94 |
| 4 | 0.00818499 | 157.515 |
| 5 | 0.008185 | 235.862 |
| 6 | 0.008185 | 146.041 |

The 171.131 ms in the first entry is how long ICP took to run. The earlier log didn't record the motor offset. To find it in the current version, look for `t_offset` in the `CALIB_RESULT` line.

## System architecture

```mermaid
flowchart LR
    Sensor["LiDAR sweep publisher"] -->|PointCloud2| Node["ROS 2 calibration node"]
    Launch["Launch parameters"] --> Node
    Node --> Log["CALIB_RESULT in the console"]
    Node --> Viewer["PCL viewer"]
```

The node listens on `/lidar/sweep_unaltered` by default. Set `input_topic` to your sweep publisher's topic. The other two launch parameters set the ICP iteration limit and the motor speed used in the delay calculation.

## Installation and execution

These instructions target **Ubuntu 24.04 LTS and ROS 2 Jazzy**. Start with the [ROS 2 Jazzy desktop installation for Ubuntu](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html), including the ROS apt repository. Run the node in a graphical desktop session so the PCL viewer can open.

### Install the build tools

The [build file](src/laser_motor_calibration_ros2/CMakeLists.txt) requires CMake 3.28.3 or newer and a compiler with C++23 support. PCL handles registration and visualization. Eigen provides the matrix and quaternion operations.

```bash
sudo apt update
sudo apt install git build-essential cmake libpcl-dev libeigen3-dev \
  ros-dev-tools ros-jazzy-pcl-ros ros-jazzy-pcl-conversions \
  ros-jazzy-launch-ros ros-jazzy-launch-xml
source /opt/ros/jazzy/setup.bash
cmake --version
g++ --version
```

### Clone and build

Run colcon from the repository root. If you extracted a ZIP, open the folder containing `src/` and start at the `source` command.

```bash
git clone https://github.com/ayyappamakireddi3/ROS2-LiDAR-Motor-Calibration.git
cd ROS2-LiDAR-Motor-Calibration
source /opt/ros/jazzy/setup.bash
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
  sudo rosdep init
fi
rosdep update
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-select laser_motor_calibration
source install/setup.bash
ros2 launch laser_motor_calibration laser_motor_calibration.launch --show-args
```

The ROS package name is `laser_motor_calibration`, even though its source folder ends in `_ros2`.

### Check the sweep publisher

Start your LiDAR driver and sweep publisher separately. The node expects one complete sweep per `sensor_msgs/msg/PointCloud2` message, with XYZ coordinates. If your driver uses another topic, substitute its name below.

```bash
ros2 topic info /lidar/sweep_unaltered --verbose
ros2 topic hz /lidar/sweep_unaltered
```

Check for an active publisher and a steady stream of messages. Press Ctrl+C to stop the rate check. Keep the base stationary while the motor sweeps in opposite directions.

### Run the calibration

In each new terminal, source `/opt/ros/jazzy/setup.bash` followed by `install/setup.bash` from the workspace root. To use the defaults, run

```bash
ros2 launch laser_motor_calibration laser_motor_calibration.launch
```

| Argument | Default | What to set |
| --- | --- | --- |
| `input_topic` | `/lidar/sweep_unaltered` | Topic carrying complete sweeps |
| `icp_max_iterations` | `30` | Positive integer limiting the initial alignment |
| `motor_speed` | `1.0` | Positive speed magnitude in rad/s, written as a floating-point number |

For example, if the motor runs at 1.5 rad/s and the publisher uses `/scanner/sweeps`, run

```bash
ros2 launch laser_motor_calibration laser_motor_calibration.launch \
  input_topic:=/scanner/sweeps \
  icp_max_iterations:=50 \
  motor_speed:=1.5
```

### Read the result

The node prints the point count for each captured sweep. On convergence it prints the transform, quaternion and Euler angles, then a summary in the following format. Angle brackets stand for values from your run.

```text
Captured cloud_in with <count> points
Captured cloud_tr with <count> points
ICP has converged, score is <score>
CALIB_RESULT fitness=<score> roll=<degrees>° pitch=<degrees>° yaw=<degrees>° t_offset=<milliseconds> ms
```

Compare the two panels in the PCL viewer, then close the window to exit. Relaunch to collect a fresh sweep pair.

### Troubleshooting

| Symptom | What to check |
| --- | --- |
| ROS cannot find the package | Confirm the build succeeded, then source the workspace in the terminal running the launch command. |
| The node waits after startup | Check the topic name, message type and publisher count. Empty clouds are skipped. |
| A parameter is rejected | Use an integer such as `30` for iterations and a positive decimal such as `1.0` for speed. |
| ICP does not converge | Check that both sweeps cover the same stationary scene and contain enough overlapping geometry. |
| The viewer fails to open | Run from a desktop session with a working OpenGL display. |
| The offset changes sign or varies between runs | Check sweep order, axis orientation and actual motor speed before applying a correction. |

## Capture two sweeps

The timing calculation assumes the motor rotates about the cloud's X axis. Set `motor_speed` to the measured speed magnitude in rad/s. The node has no encoder input, so it cannot verify the speed or direction. Changing the parameter only changes the estimate.

The [calibration node](src/laser_motor_calibration_ros2/src/laser_motor_calibration.cpp) converts each incoming **PointCloud2** message to XYZ points and skips empty clouds. It keeps the first two nonempty messages in arrival order.

| Sweep | PCL variable | Role |
| --- | --- | --- |
| First | `cloud_in` | Fixed reference |
| Second | `cloud_tr` | Copied into `cloud_icp` for alignment |

## Calibration workflow

```mermaid
flowchart TD
    Capture["Keep the first two nonempty sweeps"] --> ICP["Align sweep 2 to sweep 1 with ICP"]
    ICP --> Check{"Did ICP converge?"}
    Check -->|No| Fail["Log an error and exit without an offset"]
    Check -->|Yes| Transform["Extract rotation and translation"]
    Transform --> Angles["Normalize the rotation quaternion and extract XYZ angles"]
    Angles --> Adjust["Apply the roll threshold adjustment"]
    Adjust --> Delay["Divide adjusted roll by twice the motor speed"]
    Delay --> Report["Log fitness, angles and offset in milliseconds"]
    Report --> Compare["Compare both sweeps before and after alignment"]
```

In the live viewer, the first sweep appears in black in both panels. The second sweep appears in blue on the left before alignment and in red on the right after alignment. Look for edges that appear twice on the left and line up on the right.

## Align the second sweep to the first

PCL's Iterative Closest Point (ICP) algorithm alternates between finding nearby points and fitting a rigid transform. For a fixed set of matches, let $p_i$ be a point in the second sweep and $q_i$ its match in the first. The point-to-point objective is

$$
\min_{R\in SO(3),\,t\in\mathbb{R}^3}
\sum_i \left\|R p_i+t-q_i\right\|_2^2.
$$

The viewer shows the iteration limit (30 by default). ICP may converge earlier. If ICP fails to converge, the node exits without reporting an offset.

On convergence, the node prints the fitness score and the rotation and translation from the final transform. Its direction is **sweep 2 to sweep 1**.

$$
T_{1\leftarrow2} =
\begin{bmatrix}
R & t \\
0 & 1
\end{bmatrix},
\qquad
\begin{bmatrix}p'_i\\1\end{bmatrix}
= T_{1\leftarrow2}\begin{bmatrix}p_i\\1\end{bmatrix}.
$$

Here $R$ is the upper-left $3\times3$ rotation matrix and $t$ is the three-element translation column. Only the rotation enters the timing calculation.

## Extract the angular deviation

The node converts $R$ to a quaternion, normalizes it, then converts it back to a rotation matrix. Eigen's `eulerAngles(0, 1, 2)` returns the X, Y and Z angles in radians, in that order. Write these as $e=(\phi,\theta,\psi)$ for roll, pitch and yaw.

The implementation applies this adjustment before reporting the angles or calculating the delay.

$$
e_{\mathrm{adj}} =
\begin{cases}
e-(\pi,\pi,\pi) & \text{if } \phi > 1.0\ \mathrm{rad} \\
e & \text{otherwise}.
\end{cases}
$$

The threshold applies only to roll, but the subtraction affects all three angles. This is a rule specific to this implementation. The console prints the adjusted angles in radians, then converts each angle to degrees for `CALIB_RESULT` using $a_{\mathrm{deg}}=180a_{\mathrm{rad}}/\pi$.

## Estimate the motor timing offset

For equal and opposite sweeps, a delay shifts each sweep by approximately $\omega\Delta t$ in opposite directions. The relative angular displacement is therefore twice the single-sweep displacement. The code uses the adjusted roll $\phi_{\mathrm{adj}}$ in radians and the configured speed $\omega$ in rad/s.

$$
\Delta t_{\mathrm{s}}=\frac{\phi_{\mathrm{adj}}}{2\omega},
\qquad
\Delta t_{\mathrm{ms}}=1000\,\Delta t_{\mathrm{s}}.
$$

For example, an adjusted roll of $+0.020$ rad gives $+10$ ms at the default speed. The node reports this signed value as `t_offset`.

Before using the estimate as a correction, check the sweep order and the sign convention of the system that applies the offset.

## Limitations and future improvements

### What can affect the estimate

- **Motor speed.** The calculation assumes both sweeps run at the same constant speed in opposite directions. If the motor slows near a reversal, one speed value cannot describe the whole sweep.
- **Initial alignment.** ICP can converge on the wrong surfaces when the sweeps start far apart or contain repeated shapes. Check that distinct features, such as a doorway or a corner, line up in both views.
- **Scene changes.** A person crossing the scan or a door opening between sweeps can shift the fitted rotation. Repeat the capture with the base and scene stationary.
- **Two sweeps per estimate.** One pair gives one offset. It cannot show how much the result varies between runs. Repeated ICP iterations on the same pair do not measure repeatability.

### Future improvements

- **Estimate motor speed automatically.** Use timestamped encoder readings to estimate speed and direction for each sweep. Flag captures that include a reversal or substantial speed changes.
- **Measure repeatability across multiple sweeps.** Collect independent pairs in the same sweep order. Report the median offset, the spread of the estimates and how many pairs failed to converge.
- **Apply timing corrections automatically.** The current node only logs the offset. A future timestamp correction step could first verify the sign on a fresh sweep pair, then enable the correction only if it consistently reduces residual roll.
