⏱ 30 min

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
> ros2 launch ohm_kalman_localization ekf.launch.py
> ```

Your filter of task 2 takes the heading $`\theta`$ from the odometry. An *extended Kalman filter* (EKF) has $`\theta`$ in its state and estimates it from the turn rate of the odometry and the GPS fixes. Its model is non-linear, because the velocity of the robot is rotated by $`\theta`$; the EKF linearizes the model at the current estimate and otherwise runs the prediction and correction of the script. Task 4, the extra task, builds an EKF of your own and explains it in detail ([section 7.1](7-Task-4-extra-your-own-EKF#71-theory-of-the-ekf)).

The standard EKF in ROS is the `ekf_node` of the package [`robot_localization`](https://docs.ros.org/en/rolling/p/robot_localization/). It is not programmed but configured, in `config/ekf.yaml`. Stop your node. The launch file of terminal 2 starts the `ekf_node` and a bridge node that republishes its estimate on `/muster/kf/pose`: monitor, RViz and `plot_run.py` work as before.

> The state of the `ekf_node` has 15 entries: position, orientation, velocity, angular velocity and acceleration in 3D. With `two_d_mode` it stays in the plane: $`x, y, \theta`$, their velocities and accelerations: the model of task 4 ([eq. (6)](7-Task-4-extra-your-own-EKF#the-model-of-the-robot)) with more states. $`{\mathbf{R}}`$ of every measurement is the covariance in the message.

1. Read `config/ekf.yaml`. Which entries of the GPS and of the odometry are fused? Compare with your $`{\mathbf{H}}`$ of 1.5 and 2.1. Which $`\sigma`$ of the velocity does the `ekf_node` use?

   ```bash
   ros2 topic echo --once /muster/odom --field twist.covariance
   ```
2. Copy your filter of task 2 from [section 5.2](5-Task-2-GPS-and-odometry#52-the-tunnel) into the first row of table 5; the monitor lines of that run give the RMSE and the NEES.
3. Start terminal 2. Where does the estimate start in RViz? Run two laps and fill in the second row.
4. Your filter of task 2 took the heading from the odometry. Do the same here: set `yaw` in `odom0_config` to `true`. Restart terminal 2 only. Third row.
5. Remove the `#` in front of `pose0_rejection_threshold`. The `ekf_node` then drops every fix whose innovation $`\vec\nu`$ is more than 3 standard deviations off its prediction, measured with $`{\mathbf{S}} = {\mathbf{H}} \tilde{{\mathbf{P}}} {\mathbf{H}}{^{\mathsf{T}}} + {\mathbf{R}}`$, the bracket of (3.10): $`\vec\nu{^{\mathsf{T}}} {\mathbf{S}}^{-1} \vec\nu > 3^2`$. Fourth row. What happens, and why? Then remove the `#` in front of `initial_estimate_covariance` and its 15 rows. Fifth row.

**Table 5:** Your filter of task 2 and `robot_localization`, both with `gps:=tunnel`. Fill in.

|  | filter in m | largest error in the tunnel | NEES |
|---|---|---|---|
| your filter of task 2, $`\sigma_v = 0.2`$ ([section 5.2](5-Task-2-GPS-and-odometry#52-the-tunnel)) |   |   |   |
| `ekf.yaml` as given |   |   |   |
| + `yaw` of the odometry |   |   |   |
| + `pose0_rejection_threshold` |   |   |   |
| + `initial_estimate_covariance` |   |   |   |

> **👁 What you should see**
>
> <img src="images/run_ekf.png" alt="run_ekf">
>
> `ekf.yaml` as given; the last 70 s: white the truth, green the fixes, red your estimate and its $`1\sigma`$ ellipse. Terminal 1, the monitor (the numbers change from lap to lap):
>
> ```text
> t  124.2 s | GPS 0.77 m | filter 0.29 m, max 0.64 m, 2.6x | sigma 0.25 m | NEES 0.7
> t  134.2 s | GPS 0.72 m | filter 0.31 m, max 0.59 m, 2.3x | sigma 0.27 m | NEES 0.7
> t  144.2 s | GPS 0.69 m | filter 0.57 m, max 1.12 m, 1.2x | sigma 0.67 m | NEES 0.5
> tunnel: 19.8 s inside, largest error 1.25 m, largest sigma 2.89 m
> t  154.2 s | GPS 0.69 m | filter 0.79 m, max 1.26 m, 0.9x | sigma 1.22 m | NEES 0.3
> t  164.2 s | GPS 0.76 m | filter 0.79 m, max 1.26 m, 1.0x | sigma 1.20 m | NEES 0.4
> ```

> **✅ Checkpoint**
>
> What does the `ekf_node` do that your filter of task 2 does not? What does your filter do that the `ekf_node` does not? Which default made it worse here, and how would you notice that on a real robot, without the truth?
