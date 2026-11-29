[Handout as PDF](https://github.com/christianpfitzner/ohm-kalman-localization/blob/master/docs/kalman.pdf)

**Intelligent Robotics (ASY2) · Lab 3**

# Kalman filter

*Localization with GPS and odometry*

|  |  |  |  |
|---|---|---|---|
| ⏱ Duration | 180 minutes | 👥 Work in | pairs |
| 📖 Script | Cycle 3, section 3.1 | 📂 Files | `ohm-kalman-localization/student/` |

## 1 Overview

A robot drives a loop on an open field ([fig. 1](#1-overview)). A given node steers it. Your node estimates where the robot is. The robot has two sensors:

- **GPS**: 5 fixes per second, $`\sigma = 0.5`$ m in $`x`$ and $`y`$, no drift. No fix in the tunnel.
- **Odometry**: 50 messages per second. Good velocity, drifting position.

Task 1 uses GPS alone, task 2 GPS and the velocity of the odometry. Task 3 runs the extended Kalman filter (EKF) of the ROS package `robot_localization`, which estimates the heading too, and compares it with your filter. Task 4, for groups that are fast, is an EKF of your own.

**Linear filter, then EKF.** Tasks 1 and 2: state $`\vec x = (x, y, v_x, v_y){^{\mathsf{T}}}`$ in the world frame, constant-velocity model. GPS measures $`x, y`$. The odometry velocity is rotated into the world frame with the heading of the odometry and then measures $`v_x, v_y`$. Model and measurements are linear in the state. Tasks 3 and 4: an EKF with the heading in the state, e.g. $`\vec x = (x, y, \theta){^{\mathsf{T}}}`$. With the heading in the state, the model is non-linear.

<img src="images/field.png" alt="field">

*Figure 1: The hall `open` from above, 30 m $`\times`$ 20 m. The robot drives the red loop counter-clockwise at 0.5 m/s, about 70 s per lap. Every lap it brakes, stands for 4 s at the stop and starts again. Grey: the tunnel (`gps:=tunnel`).*

**Table 1:** Schedule.

| min | section | task | done when |
|---|---|---|---|
| 0–15 | [3](3-Task-0-the-sensors) | Task 0: the sensors | [table 2](3-Task-0-the-sensors) is filled in |
| 15–50 | [4.1](4-Task-1-GPS-alone#41-the-filter-tested-without-ros) | Task 1: the filter, without ROS | tests 1.1–1.4 pass |
| 50–65 | [4.2](4-Task-1-GPS-alone#42-gps-fixes-into-the-filter) | Task 1: GPS fixes into the filter | the red path follows the robot |
| 65–95 | [5.1](5-Task-2-GPS-and-odometry#51-odometry-as-a-second-measurement) | Task 2: odometry as measurement | [table 3](5-Task-2-GPS-and-odometry#the-measurement-model-of-the-odometry) is filled in |
| 95–105 |   | break |   |
| 105–120 | [5.2](5-Task-2-GPS-and-odometry#52-the-tunnel) | Task 2: the tunnel | [table 4](5-Task-2-GPS-and-odometry#52-the-tunnel) is filled in |
| 120–150 | [6](6-Task-3-the-EKF-of-robot_localization) | Task 3: `robot_localization` | [table 5](6-Task-3-the-EKF-of-robot_localization) is filled in |
| 150–180 | [7](7-Task-4-extra-your-own-EKF) | Task 4 (extra): your own EKF | if time is left |

**Notation** as in the script:

| script | code |  |
|---|---|---|
| $`\tilde{\vec x}_n`$, $`\tilde{\vec x}_n^+`$ | `self.x` | state before and after the correction |
| $`\tilde{{\mathbf{P}}}_n`$, $`\tilde{{\mathbf{P}}}_n^+`$ | `self.P` | its covariance, $`n \times n`$ |
| $`{\mathbf{A}}`$, $`{\mathbf{Q}}`$ | `A`, `Q` | model and process noise of one step of $`\Delta t`$ = `dt` seconds |
| $`\hat{\vec y}_n`$ | `z` | the measurement |
| $`\hat{\vec y}_n - \tilde{\vec y}_n`$ | `innovation` | measured minus predicted measurement |
| $`{\mathbf{H}}`$, $`{\mathbf{R}}`$, $`{\mathbf{K}}_n`$ | `H`, `R`, `K` | observation matrix, measurement noise, gain |

Everything is in metres and seconds, in the world frame `map`.
