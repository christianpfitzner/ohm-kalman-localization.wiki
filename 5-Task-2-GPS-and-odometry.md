The odometry adds a second measurement, 50 times per second. In [section 5.1](#51-odometry-as-a-second-measurement) you add it to the filter, in [section 5.2](#52-the-tunnel) you drive both filters through a tunnel without GPS.

## 5.1 Odometry as a second measurement

⏱ 30 min

> **▶ Running**
>
> terminal 1:
>
> ```bash
> ros2 launch ohm_kalman_localization kalman.launch.py
> ```
>
> terminal 2:
>
> ```bash
> ros2 run ohm_kalman_localization kalman_node.py --ros-args -p task:=2
> ```

Task 0 showed: the position of the odometry drifts, its velocity does not. The filter therefore uses only the velocity, as a second measurement of the same state $`\tilde{\vec x} = (x, y, v_x, v_y){^{\mathsf{T}}}`$. State, $`{\mathbf{A}}`$, $`{\mathbf{Q}}`$, `predict` and `correct` stay as they are.

### One filter, two sensors

The correction (3.10)–(3.12) is the same for every sensor. It works for every measurement $`\hat{\vec y}`$ that the filter can predict from its state as $`\tilde{\vec y} = {\mathbf{H}} \tilde{\vec x}`$. A sensor is described by what it measures ($`\hat{\vec y}`$), how that follows from the state ($`{\mathbf{H}}`$) and how exact it is ($`{\mathbf{R}}`$). With `task:=2` the node calls the same `correct` for both sensors, each time with $`\hat{\vec y}`$, $`{\mathbf{H}}`$ and $`{\mathbf{R}}`$ of that sensor and at its rate ([fig. 3](#one-filter-two-sensors)). Before each correction it predicts the filter to the time stamp of the message (`on_gps` and `on_odom` in `kalman_node.py`).

<img src="images/inline1.png" alt="figure">

*Figure 3: One filter, two sensors: 0.4 s of messages in task 2. Every message is one prediction and one correction of the same filter; only $`\hat{\vec y}`$, $`{\mathbf{H}}`$ and $`{\mathbf{R}}`$ differ.*

|  | GPS fix (task 1) | odometry message (task 2) |
|---|---|---|
| measures | position $`(x, y)`$ in the world frame | velocity in the frame of the robot |
| $`\hat{\vec y}`$ | $`(x_\text{GPS}, y_\text{GPS}){^{\mathsf{T}}}`$ | that velocity, rotated into the world frame |
| $`{\mathbf{H}} \tilde{\vec x}`$ | $`(x, y){^{\mathsf{T}}}`$ | $`(v_x, v_y){^{\mathsf{T}}}`$ |
| $`{\mathbf{R}}`$ | from the message, $`\sigma = 0.5`$ m | $`\sigma_v^2\,{\mathbf{I}}`$, $`\sigma_v`$ a parameter of the node |
| per second | 5 | 50 |

**Why $`{\mathbf{H}}`$?** The correction compares the measurement with what the filter expects to measure: the innovation $`\hat{\vec y} - {\mathbf{H}} \tilde{\vec x}`$. The odometry measures two values, the state has four. $`{\mathbf{H}}`$ ($`2 \times 4`$) takes from the state the two entries the sensor measures, so that both sides of the difference have the same size. $`{\mathbf{H}}`$ also decides which entries the correction changes directly: through $`{\mathbf{K}} = \tilde{{\mathbf{P}}} {\mathbf{H}}{^{\mathsf{T}}} {\mathbf{S}}^{-1}`$ the odometry corrects the velocity, and the position only through the correlation of position and velocity in $`\tilde{{\mathbf{P}}}`$, as in the covariance example of the script.

### The measurement model of the odometry

The odometry gives the velocity $`(v_x^R, v_y^R)`$ in the frame of the robot ([table 2](3-Task-0-the-sensors)); the state holds the velocity in the world frame. Rotated by the heading $`\theta`$ of the odometry, as in lab 1, it becomes the measurement:

```math
\hat{\vec y} = \begin{pmatrix} \cos\theta & -\sin\theta \\ \sin\theta & \cos\theta \end{pmatrix} \begin{pmatrix} v_x^R \\ v_y^R \end{pmatrix} . \qquad\qquad (2)
```

The filter predicts it from the velocity in its state. Both components have the standard deviation $`\sigma_v`$, a parameter of the node:

```math
\tilde{\vec y} = {\mathbf{H}} \tilde{\vec x} = \begin{pmatrix} v_x \\ v_y \end{pmatrix} , \qquad {\mathbf{R}} = \begin{pmatrix} \sigma_v^2 & 0 \\ 0 & \sigma_v^2 \end{pmatrix} . \qquad\qquad (3)
```

$`{\mathbf{H}}`$ is $`2 \times 4`$ again; it now takes $`v_x`$ and $`v_y`$ out of the state. The position is not measured by the odometry, but it profits: the prediction moves $`x`$ by $`v_x \Delta t`$ (first row of $`{\mathbf{A}}`$), so a correct velocity keeps the position correct between two fixes.

> ✏️ **STUDENT 2.1** &nbsp; 📄 [`student/models.py`, lines 104–108](https://github.com/christianpfitzner/ohm-kalman-localization/blob/master/student/models.py#L104-L108) &nbsp; 💡 `python3 hint.py 2.1`
>
> **where** `models.py`, `odom_measurement(msg, sigma_v)`
>
> **given** `theta` $`= \theta`$, `vx` $`= v_x^R`$, `vy` $`= v_y^R`$, already read from the message, and `sigma_v` $`= \sigma_v`$
>
> **write** `z` $`= \hat{\vec y}`$ of [eq. (2)](#the-measurement-model-of-the-odometry), `H` $`= {\mathbf{H}}`$ ($`2 \times 4`$) and `R` $`= {\mathbf{R}}`$ ($`2 \times 2`$) of [eq. (3)](#the-measurement-model-of-the-odometry), as numpy arrays
>
> **test** `python3 check.py 2.1`
>
> <details><summary>Placeholder 2.1 in <code>student/models.py</code></summary>
>
> ```python
> # z, H, R of the odometry (handout, STUDENT 2.1): z the velocity rotated into the world frame by theta,
> # H takes vx and vy out of the state, R = sigma_v^2 I
> # TODO STUDENT 2.1
> raise NotImplementedError("STUDENT 2.1")
> return z, H, R
> ```
>
> </details>

Run the values of $`\sigma_v`$ in [table 3](#the-measurement-model-of-the-odometry), one lap each.

**Table 3:** GPS and odometry, $`\sigma_a = 0.3`$ m/s$`^2`$, four values of $`\sigma_v`$. Fill in.

| $`\sigma_v`$ in m/s | filter in m | max in m | $`\sigma`$ in m | NEES |
|---|---|---|---|---|
| 0.01 |   |   |   |   |
| 0.05 |   |   |   |   |
| 0.2 |   |   |   |   |
| 0.5 |   |   |   |   |

- How much better than GPS alone (task 1)? Compare the velocity in `plot_run.py`.
- The odometry speed scatters by about 0.001 m/s ([table 2](3-Task-0-the-sensors)), but it is 3 % too high: 0.015 m/s, the same in every message. Why does $`\sigma_v = 0.01`$ give a large NEES? What follows for $`{\mathbf{R}}`$?

> **👁 What you should see**
>
> <img src="images/run_task2.png" alt="run_task2">
>
> $`\sigma_v = 0.05`$; the last 70 s: white the truth, green the fixes, red your estimate and its $`1\sigma`$ ellipse. Terminal 1, the monitor (the numbers change from lap to lap):
>
> ```text
> t  240.2 s | GPS 0.75 m | filter 0.18 m, max 0.25 m, 4.1x | sigma 0.04 m | NEES 10.6
> t  250.2 s | GPS 0.77 m | filter 0.20 m, max 0.25 m, 3.9x | sigma 0.04 m | NEES 12.3
> t  260.3 s | GPS 0.78 m | filter 0.19 m, max 0.25 m, 4.1x | sigma 0.04 m | NEES 11.3
> t  270.3 s | GPS 0.74 m | filter 0.16 m, max 0.22 m, 4.8x | sigma 0.04 m | NEES 7.7
> t  280.3 s | GPS 0.75 m | filter 0.15 m, max 0.21 m, 5.0x | sigma 0.04 m | NEES 7.1
> t  290.3 s | GPS 0.72 m | filter 0.16 m, max 0.21 m, 4.5x | sigma 0.04 m | NEES 8.1
> ```

> **✅ Checkpoint**
>
> `python3 check.py 2` passes. Name the $`\sigma_v`$ you keep, and why.

## 5.2 The tunnel

⏱ 20 min

> **▶ Running**
>
> terminal 1:
>
> ```bash
> ros2 launch ohm_kalman_localization kalman.launch.py gps:=tunnel
> ```
>
> terminal 2:
>
> ```bash
> ros2 run ohm_kalman_localization kalman_node.py --ros-args -p task:=1
> ```
>
> then:
>
> ```bash
> ros2 run ohm_kalman_localization kalman_node.py --ros-args -p task:=2 -p sigma_v:=0.2
> ```

Restart terminal 1 with `gps:=tunnel`. The tunnel covers the upper left corner and the stop ([fig. 1](Home#1-overview)): about 18 s without a fix. After each pass the monitor prints the largest error and the largest $`\sigma`$ inside.

Run task 1 for two laps, then task 2 for two laps. Fill in [table 4](#52-the-tunnel); the third column is for task 4, the extra task.

**Table 4:** Through the tunnel. Fill in.

|  | task 1, GPS alone | task 2, with odometry | task 4, EKF (extra) |
|---|---|---|---|
| largest error in the tunnel, lap 1 |   |   |   |
| largest error in the tunnel, lap 2 |   |   |   |
| largest $`\sigma`$ in the tunnel |   |   |   |

- In the tunnel the filter only predicts. What does the constant-velocity model assume the robot does there? What does the robot really do?
- Watch the uncertainty live while the robot passes the tunnel, once with task 1 and once with task 2. In `rqt_plot` ([section 3](3-Task-0-the-sensors)), add the fields

  ```text
  /muster/kf/pose/pose/covariance[0]
  ```

  ```text
  /muster/kf/pose/pose/covariance[7]
  ```

  These are $`P_{xx}`$ and $`P_{yy}`$, variances in m$`^2`$, not $`\sigma`$. How do they grow in the tunnel, with and without odometry? Compare with the error the monitor prints after the tunnel: does $`\sigma`$ fit the error in both cases?
- What happens at the first fix after the tunnel, with GPS alone? Why does this one fix move the estimate so much more than the fixes before the tunnel?

> **👁 What you should see**
>
> <img src="images/run_tunnel1.png" alt="run_tunnel1">
>
> task 1; the last 70 s: white the truth, green the fixes, red your estimate and its $`1\sigma`$ ellipse. Terminal 1, the monitor (the numbers change from lap to lap):
>
> ```text
> t  180.3 s | GPS 0.71 m | filter 0.36 m, max 0.79 m, 2.0x | sigma 0.22 m | NEES 1.3
> t  190.3 s | GPS 0.74 m | filter 0.36 m, max 0.79 m, 2.0x | sigma 0.22 m | NEES 1.3
> t  200.3 s | GPS 0.75 m | filter 0.45 m, max 1.65 m, 1.7x | sigma 0.35 m | NEES 1.1
> t  210.3 s | GPS 0.75 m | filter 2.98 m, max 7.51 m, 0.3x | sigma 1.24 m | NEES 0.9
> tunnel: 18.1 s inside, largest error 8.51 m, largest sigma 5.00 m
> t  220.3 s | GPS 0.73 m | filter 3.50 m, max 8.67 m, 0.2x | sigma 1.48 m | NEES 1.2
> ```

> **👁 What you should see**
>
> <img src="images/run_tunnel2.png" alt="run_tunnel2">
>
> task 2; the last 70 s: white the truth, green the fixes, red your estimate and its $`1\sigma`$ ellipse. Terminal 1, the monitor (the numbers change from lap to lap):
>
> ```text
> t  180.3 s | GPS 0.71 m | filter 0.12 m, max 0.20 m, 6.1x | sigma 0.08 m | NEES 1.1
> t  190.3 s | GPS 0.74 m | filter 0.13 m, max 0.20 m, 5.9x | sigma 0.08 m | NEES 1.3
> t  200.3 s | GPS 0.75 m | filter 0.13 m, max 0.20 m, 5.9x | sigma 0.08 m | NEES 1.1
> t  210.3 s | GPS 0.75 m | filter 0.15 m, max 0.21 m, 4.8x | sigma 0.10 m | NEES 1.2
> tunnel: 18.2 s inside, largest error 0.22 m, largest sigma 0.14 m
> t  220.3 s | GPS 0.73 m | filter 0.16 m, max 0.22 m, 4.5x | sigma 0.11 m | NEES 1.1
> ```

> **✅ Checkpoint**
>
> Explain [table 4](#52-the-tunnel): what does the filter know about the motion in the tunnel, in task 1 and in task 2?
