Task 1 has two steps. In [section 4.1](#41-the-filter-tested-without-ros) you write the Kalman filter itself: prediction, correction and the model $`{\mathbf{A}}`$. It knows no sensor yet; the tests check it without ROS and without the simulator. In [section 4.2](#42-gps-fixes-into-the-filter) you connect it to the GPS: one function turns a fix into $`\hat{\vec y}`$, $`{\mathbf{H}}`$ and $`{\mathbf{R}}`$, and the given node runs your filter in the simulator.

## 4.1 The filter, tested without ROS

⏱ 35 min

> **▶ Running**
>
> terminal 1: *may keep running; the tests do not need it*
>
> terminal 2: *not used yet: the tests run in terminal 3*

The class `KalmanFilter` in `kalman_filter.py` keeps the state in `self.x` and its covariance in `self.P`. `predict` and `correct` overwrite both, one step of the script each. The gain (3.10) is a function of its own, `kalman_gain`, which `correct` calls:

> **📖 Lecture script, section 3.1, prediction and correction**
>
> Prediction from step $`n-1`$ to step $`n`$, here without a known input ($`{\mathbf{B}} \hat{\vec u}_n = 0`$):
>
> ```math
> \tilde{\vec x}_n = {\mathbf{A}}\,\tilde{\vec x}_{n-1}^+ , \qquad \tilde{{\mathbf{P}}}_n = {\mathbf{A}}\,\tilde{{\mathbf{P}}}_{n-1}^+\,{\mathbf{A}}{^{\mathsf{T}}} + {\mathbf{Q}} . \qquad\qquad (3.6, 3.8)
> ```
>
> Correction with the measurement $`\hat{\vec y}_n`$ and the predicted measurement $`\tilde{\vec y}_n = {\mathbf{H}}\,\tilde{\vec x}_n`$ (3.7):
>
> ```math
> \begin{aligned}
> {\mathbf{K}}_n &= \tilde{{\mathbf{P}}}_n {\mathbf{H}}{^{\mathsf{T}}} \big({\mathbf{H}}\,\tilde{{\mathbf{P}}}_n {\mathbf{H}}{^{\mathsf{T}}} + {\mathbf{R}}\big)^{-1} , \qquad\qquad (3.10) \\
> \tilde{\vec x}_n^+ &= \tilde{\vec x}_n + {\mathbf{K}}_n \big(\hat{\vec y}_n - \tilde{\vec y}_n\big) , \qquad\qquad (3.11) \\
> \tilde{{\mathbf{P}}}_n^+ &= \big({\mathbf{I}} - {\mathbf{K}}_n {\mathbf{H}}\big)\,\tilde{{\mathbf{P}}}_n . \qquad\qquad (3.12)
> \end{aligned}
> ```
>
> The constant-velocity model of the worked example, here with a step of $`\Delta t`$ seconds:
>
> ```math
> \begin{pmatrix} x\\ y\\ v_x\\ v_y \end{pmatrix}_n = \underbrace{\begin{pmatrix} 1&0&\Delta t&0\\ 0&1&0&\Delta t\\ 0&0&1&0\\ 0&0&0&1 \end{pmatrix}}_{{\mathbf{A}}} \begin{pmatrix} x\\ y\\ v_x\\ v_y \end{pmatrix}_{n-1} . \qquad\qquad (3.13)
> ```

> **numpy for the filter.** Vectors and matrices are numpy arrays ([numpy for beginners](https://numpy.org/doc/stable/user/absolute_beginners.html)). Try the lines in `python3` in terminal 3:
>
> ```python
> import numpy as np
> B = np.array([[1.0, 2.0],      # a 2 x 2 matrix, row by row
>               [3.0, 4.0]])
> v = np.array([1.0, 1.0])       # a vector with two entries
> B @ v                          # matrix times vector: array([3., 7.])
> B @ B.T                        # matrix times matrix; B.T is the transpose
> B * B                          # NOT the matrix product: entry by entry
> np.linalg.inv(B)               # the inverse
> np.eye(4)                      # the 4 x 4 identity
> np.diag([0.25, 0.36])          # a diagonal matrix
> B.shape                        # (2, 2): rows, columns
> B[0, 1]                        # row 0, column 1: 2.0
> ```
>
> An equation becomes one line, the matrices in the same order: $`{\mathbf{C}} {\mathbf{D}}{^{\mathsf{T}}} \vec w`$ is `C @ D.T @ w`. A numpy error `matmul: Input operand ... has a mismatch` means the shapes do not fit: print the `.shape` of each factor.

> ✏️ **STUDENT 1.1** &nbsp; 📄 [`student/models.py`, lines 34–37](https://github.com/christianpfitzner/ohm-kalman-localization/blob/master/student/models.py#L34-L37) &nbsp; 💡 `python3 hint.py 1.1`
>
> **where** `models.py`, `cv_model(dt)`
>
> **given** `dt` $`= \Delta t`$, the length of the step in seconds
>
> **write** `A` $`= {\mathbf{A}}`$ of (3.13), a $`4 \times 4`$ numpy array
>
> **test** `cv_model(0.5) @ [0, 0, 2, 4]` gives `[1, 2, 2, 4]`; `python3 check.py 1.1`
>
> <details><summary>Placeholder 1.1 in <code>student/models.py</code></summary>
>
> ```python
> # A of eq. (3.13) for a step of dt seconds, 4 x 4
> # TODO STUDENT 1.1
> raise NotImplementedError("STUDENT 1.1")
> return A
> ```
>
> </details>

> ✏️ **STUDENT 1.2** &nbsp; 📄 [`student/kalman_filter.py`, lines 56–58](https://github.com/christianpfitzner/ohm-kalman-localization/blob/master/student/kalman_filter.py#L56-L58) &nbsp; 💡 `python3 hint.py 1.2`
>
> **where** `kalman_filter.py`, `predict(self, A, Q)`
>
> **given** `self.x` $`= \tilde{\vec x}^+_{n-1}`$, `self.P` $`= \tilde{{\mathbf{P}}}^+_{n-1}`$, `A` $`= {\mathbf{A}}`$, `Q` $`= {\mathbf{Q}}`$
>
> **write** `self.x` $`\leftarrow \tilde{\vec x}_n`$ of (3.6) and `self.P` $`\leftarrow \tilde{{\mathbf{P}}}_n`$ of (3.8)
>
> **test** `python3 check.py 1.2`
>
> <details><summary>Placeholder 1.2 in <code>student/kalman_filter.py</code></summary>
>
> ```python
> # overwrite self.x and self.P with the prediction, eq. (3.6) and (3.8), here without B u
> # TODO STUDENT 1.2
> raise NotImplementedError("STUDENT 1.2")
> ```
>
> </details>

> ✏️ **STUDENT 1.3** &nbsp; 📄 [`student/kalman_filter.py`, lines 104–107](https://github.com/christianpfitzner/ohm-kalman-localization/blob/master/student/kalman_filter.py#L104-L107) &nbsp; 💡 `python3 hint.py 1.3`
>
> **where** `kalman_filter.py`, `kalman_gain(P, H, R)`, the function below the class
>
> **given** `P` $`= \tilde{{\mathbf{P}}}_n`$, `H` $`= {\mathbf{H}}`$, `R` $`= {\mathbf{R}}`$; a function, so `P`, not `self.P`
>
> **write** first `S` $`= {\mathbf{H}} \tilde{{\mathbf{P}}}_n {\mathbf{H}}{^{\mathsf{T}}} + {\mathbf{R}}`$, the bracket of (3.10), then `K` $`= {\mathbf{K}}_n`$ of (3.10). For a GPS fix `K` is $`4 \times 2`$: one row per entry of the state, one column per measured value. The `return` is below your lines
>
> **test** `python3 check.py 1.3`: the covariance example of the script
>
> <details><summary>Placeholder 1.3 in <code>student/kalman_filter.py</code></summary>
>
> ```python
> # first S = H P H^T + R, the bracket of eq. (3.10), then K = P H^T S^-1
> # TODO STUDENT 1.3
> raise NotImplementedError("STUDENT 1.3")
> return K
> ```
>
> </details>

> ✏️ **STUDENT 1.4** &nbsp; 📄 [`student/kalman_filter.py`, lines 87–89](https://github.com/christianpfitzner/ohm-kalman-localization/blob/master/student/kalman_filter.py#L87-L89) &nbsp; 💡 `python3 hint.py 1.4`
>
> **where** `kalman_filter.py`, `correct(self, z, H, R)`
>
> **given** `K` $`= {\mathbf{K}}_n`$ from your `kalman_gain`, `self.x` $`= \tilde{\vec x}_n`$, `self.P` $`= \tilde{{\mathbf{P}}}_n`$, `innovation` $`= \hat{\vec y}_n - \tilde{\vec y}_n`$, all computed above your block
>
> **write** two lines: `self.x` $`\leftarrow \tilde{\vec x}^+_n`$ of (3.11), then `self.P` $`\leftarrow \tilde{{\mathbf{P}}}^+_n`$ of (3.12). On the right side `self.P` is still $`\tilde{{\mathbf{P}}}_n`$
>
> **test** `python3 check.py 1.4`: the covariance example and the worked example of the script
>
> <details><summary>Placeholder 1.4 in <code>student/kalman_filter.py</code></summary>
>
> ```python
> # two lines: self.x with eq. (3.11), then self.P with eq. (3.12)
> # TODO STUDENT 1.4
> raise NotImplementedError("STUDENT 1.4")
> ```
>
> </details>

> Given in `models.py`: `process_noise(dt, sigma_a)`. The model keeps the velocity constant, the robot brakes and turns. $`{\mathbf{Q}}`$ models this as an unknown acceleration with standard deviation $`\sigma_a`$, constant over the step: per axis $`{\mathbf{Q}} = \sigma_a^2 \, \vec g \vec g{^{\mathsf{T}}}`$ with $`\vec g = (\Delta t^2/2,\ \Delta t){^{\mathsf{T}}}`$. The node uses $`\sigma_a = 0.3`$ m/s$`^2`$: the robot brakes and starts with 0.3 m/s$`^2`$.

`python3 check.py 1` also tries two examples of the script: the covariance ellipse ($`\tilde{{\mathbf{P}}} = \big(\begin{smallmatrix}2.56 & 1.2\\ 1.2 & 1.0\end{smallmatrix}\big)`$, only $`x`$ measured with $`\sigma = 0.6`$, gives $`{\mathbf{K}} = (0.877,\ 0.411){^{\mathsf{T}}}`$), and the worked example (after 100 fixes the velocity is $`(1,\ 0.5)`$). Block 1.5 and the line *task 1 (all blocks together)* stay open until [section 4.2](#42-gps-fixes-into-the-filter).

> **✅ Checkpoint**
>
> `python3 check.py 1` shows 1.1 to 1.4 as *passes*. Why does a measurement of $`x`$ alone change the estimate of $`v_x`$? Look at $`\tilde{{\mathbf{P}}}`$ before the correction.

## 4.2 GPS fixes into the filter

⏱ 15 min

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
> ros2 run ohm_kalman_localization kalman_node.py --ros-args -p task:=1
> ```

For every fix on `/muster/gps_cov` the node calls your `correct(z, H, R)`. What is missing is the measurement model of the GPS. The GPS measures the position $`(x_\text{GPS}, y_\text{GPS})`$ with the variances $`\sigma_x^2`$ and $`\sigma_y^2`$. The filter predicts this measurement from the position in its state:

```math
\hat{\vec y} = \begin{pmatrix} x_\text{GPS} \\ y_\text{GPS} \end{pmatrix} , \qquad \tilde{\vec y} = {\mathbf{H}} \tilde{\vec x} = \begin{pmatrix} x \\ y \end{pmatrix} , \qquad {\mathbf{R}} = \begin{pmatrix} \sigma_x^2 & 0 \\ 0 & \sigma_y^2 \end{pmatrix} . \qquad\qquad (1)
```

With $`\tilde{\vec x} = (x, y, v_x, v_y){^{\mathsf{T}}}`$, $`{\mathbf{H}}`$ has two rows (the measured values) and four columns (the state). Write down which $`{\mathbf{H}}`$ gives $`{\mathbf{H}} \tilde{\vec x} = (x, y){^{\mathsf{T}}}`$ before you code it.

> ✏️ **STUDENT 1.5** &nbsp; 📄 [`student/models.py`, lines 77–81](https://github.com/christianpfitzner/ohm-kalman-localization/blob/master/student/models.py#L77-L81) &nbsp; 💡 `python3 hint.py 1.5`
>
> **where** `models.py`, `gps_measurement(msg)`
>
> **given** `msg`, one fix of type `PoseWithCovarianceStamped`: the position in `msg.pose.pose.position`, the covariance in `msg.pose.covariance`, a $`6 \times 6`$ matrix row by row in the order $`x, y, z`$, roll, pitch, yaw ([table 2](3-Task-0-the-sensors))
>
> **write** `z` $`= \hat{\vec y}`$, `H` $`= {\mathbf{H}}`$ ($`2 \times 4`$) and `R` $`= {\mathbf{R}}`$ ($`2 \times 2`$) of [eq. (1)](#42-gps-fixes-into-the-filter), as numpy arrays
>
> **test** `python3 check.py 1.5`
>
> <details><summary>Placeholder 1.5 in <code>student/models.py</code></summary>
>
> ```python
> # z, H, R of the GPS (handout, STUDENT 1.5): z the measured position, H takes x and y out of the state,
> # R the variances of x and y from msg.pose.covariance (6 x 6, row by row: x y z roll pitch yaw)
> # TODO STUDENT 1.5
> raise NotImplementedError("STUDENT 1.5")
> return z, H, R
> ```
>
> </details>

The node starts at the first fix with velocity 0 and $`\sigma_v = 1`$ m/s, predicts ten times per second and corrects with every fix. Every 5 s it prints the state, $`\sigma`$ and the gain $`K`$ of $`x`$.

- The red ellipse in RViz grows between two fixes and shrinks at every fix. Why?
- How long does it take until the velocity in terminal 2 is about 0.5 m/s?
- $`K`$ settles to a fixed value. Which one? What does it mean that it is not 1?

> **👁 What you should see**
>
> <img src="images/run_task1.png" alt="run_task1">
>
> the last 70 s: white the truth, green the fixes, red your estimate and its $`1\sigma`$ ellipse. Terminal 1, the monitor (the numbers change from lap to lap):
>
> ```text
> t  240.3 s | GPS 0.75 m | filter 0.38 m, max 0.84 m, 2.0x | sigma 0.22 m | NEES 1.5
> t  250.3 s | GPS 0.77 m | filter 0.36 m, max 0.84 m, 2.1x | sigma 0.22 m | NEES 1.4
> t  260.3 s | GPS 0.78 m | filter 0.38 m, max 0.84 m, 2.0x | sigma 0.22 m | NEES 1.5
> t  270.3 s | GPS 0.74 m | filter 0.29 m, max 0.74 m, 2.6x | sigma 0.22 m | NEES 0.9
> t  280.3 s | GPS 0.75 m | filter 0.33 m, max 0.76 m, 2.3x | sigma 0.22 m | NEES 1.2
> t  290.3 s | GPS 0.72 m | filter 0.33 m, max 0.80 m, 2.2x | sigma 0.22 m | NEES 1.2
> ```

> **✅ Checkpoint**
>
> `python3 check.py 1` passes. The filter is about two times better than the GPS, and the NEES is about 1.
