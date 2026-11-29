⏱ 15 min

> **▶ Running**
>
> terminal 1:
>
> ```bash
> ros2 launch ohm_kalman_localization kalman.launch.py
> ```
>
> terminal 2: *not used yet: your node needs the code of task 1*

In terminal 3 ([tutorial: understanding topics](https://docs.ros.org/en/jazzy/Tutorials/Beginner-CLI-Tools/Understanding-ROS2-Topics/Understanding-ROS2-Topics.html)):

```bash
ros2 topic list
```

```bash
ros2 topic hz /muster/gps_cov
```

```bash
ros2 topic echo --once /muster/gps_cov
```

```bash
ros2 interface show geometry_msgs/msg/PoseWithCovarianceStamped
```

Do the same for `/muster/odom` (type `nav_msgs/msg/Odometry`). The definitions of both messages, with comments: [PoseWithCovarianceStamped](https://github.com/ros2/common_interfaces/blob/jazzy/geometry_msgs/msg/PoseWithCovarianceStamped.msg), [Odometry](https://github.com/ros2/common_interfaces/blob/jazzy/nav_msgs/msg/Odometry.msg) ([about messages](https://docs.ros.org/en/jazzy/Concepts/Basic/About-Interfaces.html)).

**Live plots.** [`rqt_plot`](https://github.com/ros-visualization/rqt_plot), one of the [rqt tools](https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-RQt.html), plots number fields of topics over time, while the robot drives. Start it in terminal 3:

```bash
ros2 run rqt_plot rqt_plot
```

Type a field into the box *Topic* at the top and press `+`. A field is the topic followed by the path of fields in the message, as `ros2 interface show` lists them; an index in brackets selects one entry of a list, e.g. `/muster/gps_cov/pose/covariance[0]`. Plot the speed of the odometry and the $`x`$ of the fixes for one lap:

```text
/muster/odom/twist/twist/linear/x
```

```text
/muster/gps_cov/pose/pose/position/x
```

Type the fields in the window, not on the command line: ROS 2 needs a moment to [discover](https://docs.ros.org/en/jazzy/Concepts/Basic/About-Discovery.html) the topics, and `rqt_plot` drops a field it does not find at its start without a message. The checkbox *autoscroll* follows the time.

Fill in table 2.

**Table 2:** The two sensors. Fill in.

|  | `/muster/gps_cov` | `/muster/odom` |
|---|---|---|
| message type |   |   |
| messages per second |   |   |
| frame of the position (`header.frame_id`) |   |   |
| frame of the velocity (`child_frame_id`) | — |   |
| $`\sigma`$ of the GPS position, from `covariance` |   | — |
| speed while the robot stands at the stop | — |   |

- The covariance of the GPS fix is a list of 36 numbers. Which of them is the variance of $`x`$, which the variance of $`y`$? You need them in [section 4.2](4-Task-1-GPS-alone#42-gps-fixes-into-the-filter).
- The window shows the GPS fixes (key `g`). Key `o` adds the pose of the odometry. Watch both for a lap: which one scatters, which one drifts?

> **✅ Checkpoint**
>
> $`\sigma`$ of the GPS is 0.5 m. The odometry gives the velocity in the frame of the robot, not in the world.
