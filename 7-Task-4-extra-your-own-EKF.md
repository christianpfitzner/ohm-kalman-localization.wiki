For groups that are fast. [Section 7.1](#71-theory-of-the-ekf) explains the EKF; [section 7.2](#72-your-ekf) builds one into your filter: the model and its Jacobian (4.1 to 4.3), a service that restarts the filter (4.4, 4.5), then three runs.

## 7.1 Theory of the EKF

The filter of task 2 takes the heading $`\theta`$ from the odometry. A heading error of a few degrees rotates every velocity measurement, and only the GPS pulls the estimate back. An EKF estimates $`\theta`$ itself. With $`\theta`$ in the state the model is non-linear, and the Kalman filter of tasks 1 and 2 does not apply as it is.

### Why a linear model is needed

A normal distribution mapped by a linear function $`\vec x \mapsto {\mathbf{A}} \vec x`$ is again a normal distribution, with mean $`{\mathbf{A}} \vec x`$ and covariance $`{\mathbf{A}} {\mathbf{P}} {\mathbf{A}}{^{\mathsf{T}}}`$. This is why the Kalman filter only carries a mean and a covariance.

With the heading in the state this fails. Example: the robot stands at the origin, its heading is uncertain, $`\theta \sim \mathcal N(0, \sigma_\theta^2)`$, and it drives $`d = 3`$ m straight ahead. It ends at $`(d\cos\theta,\ d\sin\theta)`$: on a circular arc, not in an ellipse ([fig. 4](#why-a-linear-model-is-needed)). The mean of the samples lies closer to the start than $`(d, 0)`$, because $`\cos\theta < 1`$ for every $`\theta \neq 0`$.

<img src="images/banana.png" alt="banana">

*Figure 4: A heading uncertainty of $`\sigma_\theta = 0.45`$ rad (26°), driven 3 m straight ahead. Grey: 400 samples, they lie on an arc. Black: their mean. Red: what the EKF makes of it, the mean through $`\vec f`$ and the $`2\sigma`$ ellipse of $`{\mathbf{F}} {\mathbf{P}} {\mathbf{F}}{^{\mathsf{T}}}`$. The smaller $`\sigma_\theta`$, the better the ellipse fits the arc.*

### Linearization

The EKF replaces the non-linear function by its tangent at the current estimate $`\hat x`$, the Taylor series up to the first derivative:

```math
f(x) \approx f(\hat x) + f'(\hat x)\,(x - \hat x) . \qquad\qquad (4)
```

Close to $`\hat x`$ this is a straight line, and a straight line keeps a normal distribution normal: $`\mathcal N(\hat x, \sigma^2)`$ becomes $`\mathcal N\big(f(\hat x),\ f'(\hat x)^2 \sigma^2\big)`$. The mean goes through $`f`$ itself, the standard deviation is scaled by the slope. Example: $`y = d \sin\theta`$ with $`d = 3`$ m at $`\hat\theta = 0`$. The slope is $`f'(0) = d\cos 0 = 3`$ m, so $`\sigma_\theta = 0.1`$ rad becomes $`\sigma_y \approx 0.3`$ m.

With several inputs and outputs the slope becomes a matrix, the *Jacobian*: row $`i`$ belongs to output $`f_i`$, column $`j`$ to input $`x_j`$,

```math
{\mathbf{J}} = \frac{\partial \vec f}{\partial \vec x} , \qquad J_{ij} = \frac{\partial f_i}{\partial x_j} . \qquad\qquad (5)
```

A partial derivative $`\partial f_i / \partial x_j`$ is the ordinary derivative by $`x_j`$, with all other variables held constant. Example: a laser beam of length $`r`$ at the angle $`\varphi`$ ends at

```math
\vec h(r, \varphi) = \begin{pmatrix} r\cos\varphi \\ r\sin\varphi \end{pmatrix} , \qquad {\mathbf{J}} = \begin{pmatrix} \partial h_1/\partial r & \partial h_1/\partial\varphi \\ \partial h_2/\partial r & \partial h_2/\partial\varphi \end{pmatrix} = \begin{pmatrix} \cos\varphi & -r\sin\varphi \\ \sin\varphi & r\cos\varphi \end{pmatrix} .
```

$`{\mathbf{J}}`$ depends on where it is evaluated: it is the slope at one point. Near that point $`\vec f(\vec x) \approx \vec f(\hat{\vec x}) + {\mathbf{J}}\,(\vec x - \hat{\vec x})`$, and the covariance is propagated as with $`{\mathbf{A}}`$: $`{\mathbf{J}} {\mathbf{P}} {\mathbf{J}}{^{\mathsf{T}}}`$.

> **🎓 The extended Kalman filter (EKF)**
>
> The model and the measurement may be non-linear functions, $`\vec x_n = \vec f(\vec x_{n-1}, \vec u_n)`$ and $`\vec y_n = \vec h(\vec x_n)`$. The EKF uses the functions for the state and their Jacobians for the covariance:
>
> |  | Kalman filter | extended Kalman filter |
> |---|---|---|
> | state | $`\tilde{\vec x}_n = {\mathbf{A}} \tilde{\vec x}^+_{n-1} + {\mathbf{B}} \hat{\vec u}_n`$ | $`\tilde{\vec x}_n = \vec f(\tilde{\vec x}^+_{n-1}, \hat{\vec u}_n)`$ |
> | covariance | $`\tilde{{\mathbf{P}}}_n = {\mathbf{A}} \tilde{{\mathbf{P}}}^+_{n-1} {\mathbf{A}}{^{\mathsf{T}}} + {\mathbf{Q}}`$ | $`\tilde{{\mathbf{P}}}_n = {\mathbf{F}} \tilde{{\mathbf{P}}}^+_{n-1} {\mathbf{F}}{^{\mathsf{T}}} + {\mathbf{Q}}`$ |
> | predicted measurement | $`\tilde{\vec y}_n = {\mathbf{H}} \tilde{\vec x}_n`$ | $`\tilde{\vec y}_n = \vec h(\tilde{\vec x}_n)`$ |
> | gain, state, covariance | (3.10)–(3.12) | (3.10)–(3.12) |
> | matrices | $`{\mathbf{A}}`$, $`{\mathbf{H}}`$: constant | $`{\mathbf{F}} = \partial \vec f / \partial \vec x`$ at $`\tilde{\vec x}^+_{n-1}, \hat{\vec u}_n`$; $`{\mathbf{H}} = \partial \vec h / \partial \vec x`$ at $`\tilde{\vec x}_n`$ |
>
> Three rules:
>
> - The state always goes through $`\vec f`$ and $`\vec h`$ themselves. Only the covariance uses $`{\mathbf{F}}`$ and $`{\mathbf{H}}`$.
> - $`{\mathbf{F}}`$ belongs to the *old* estimate $`\tilde{\vec x}^+_{n-1}`$: compute it before the state is overwritten.
> - The EKF is an approximation. It holds while the uncertainty is small compared with the curvature of $`\vec f`$. A large heading uncertainty violates this ([fig. 4](#why-a-linear-model-is-needed)).

### The model of the robot

State and input:

```math
\vec x = \begin{pmatrix} x \\ y \\ \theta \end{pmatrix}, \qquad \vec u = \begin{pmatrix} v_x^R \\ v_y^R \\ \omega \end{pmatrix} \quad\text{(the odometry, frame of the robot).}
```

The odometry is no longer a measurement. It is the input $`\hat{\vec u}_n`$ of the model, the input of (3.6). Over $`\Delta t`$ seconds the robot moves by its velocity, rotated into the world frame, and turns by $`\omega\,\Delta t`$:

```math
\vec f(\vec x, \vec u) = \begin{pmatrix} x + (v_x^R \cos\theta - v_y^R \sin\theta)\,\Delta t \\ y + (v_x^R \sin\theta + v_y^R \cos\theta)\,\Delta t \\ \theta + \omega\,\Delta t \end{pmatrix} . \qquad\qquad (6)
```

Its Jacobian, [eq. (5)](#linearization) applied to [eq. (6)](#the-model-of-the-robot): $`x`$ appears only in $`f_1`$, with factor 1, $`y`$ only in $`f_2`$, $`\theta`$ in all three rows:

```math
{\mathbf{F}} = \frac{\partial \vec f}{\partial \vec x} = \begin{pmatrix} 1 & 0 & \partial f_1 / \partial\theta \\ 0 & 1 & \partial f_2 / \partial\theta \\ 0 & 0 & 1 \end{pmatrix} . \qquad\qquad (7)
```

The two entries $`\partial f_1/\partial\theta`$ and $`\partial f_2/\partial\theta`$ you derive yourself (question 3 at the end of this subsection).

**Process noise.** The model itself is exact; what is uncertain is the input. The odometry velocity has the standard deviation $`\sigma_v`$, the turn rate $`\sigma_\omega`$: $`{\mathbf{M}} = \mathrm{diag}(\sigma_v^2, \sigma_v^2, \sigma_\omega^2)`$. This noise reaches the state through the Jacobian by the input, $`{\mathbf{G}} = \partial \vec f / \partial \vec u`$: a velocity error of 0.1 m/s moves the position by $`0.1\,\Delta t`$ in the direction the robot is heading. So $`{\mathbf{Q}} = {\mathbf{G}} {\mathbf{M}} {\mathbf{G}}{^{\mathsf{T}}}`$. It is given: `input_noise(x, dt, sigma_v, sigma_w)`. As in task 2, $`\sigma_v`$ has to cover the 3 % error of the odometry, not only its noise.

**Correction.** The GPS measures $`x`$ and $`y`$: $`\vec h(\vec x) = (x, y){^{\mathsf{T}}}`$, linear, $`{\mathbf{H}} = \big(\begin{smallmatrix}1&0&0\\0&1&0\end{smallmatrix}\big)`$. Your `correct` of task 1 stays as it is.

### How a fix finds the heading

The GPS measures only $`x`$ and $`y`$, and still the heading improves. The third column of $`{\mathbf{F}}`$ carries an error of $`\theta`$ into $`x`$ and $`y`$. After a few prediction steps $`\tilde{{\mathbf{P}}}`$ has the entries $`P_{x\theta}`$ and $`P_{y\theta}`$: an error of the heading and an error of the position go together. Then the gain $`{\mathbf{K}} = \tilde{{\mathbf{P}}} {\mathbf{H}}{^{\mathsf{T}}} {\mathbf{S}}^{-1}`$ has a third row, and every innovation of $`x`$ and $`y`$ also corrects $`\theta`$. It is the same mechanism as in the covariance ellipse of the script: measuring only $`x`$ also sharpens $`v`$.

> **❓ Questions on the theory, before you code**
>
> 1. Why can the Kalman filter of tasks 1 and 2 not estimate $`\theta`$? Answer with [fig. 4](#why-a-linear-model-is-needed).
> 2. Compute $`{\mathbf{J}}`$ of the laser example for $`r = 2`$ m and $`\varphi = 90^\circ`$, and $`{\mathbf{J}} {\mathbf{P}} {\mathbf{J}}{^{\mathsf{T}}}`$ for $`{\mathbf{P}} = \mathrm{diag}(0.01\,\text{m}^2,\ 0.01\,\text{rad}^2)`$. Which standard deviation does the angle cause, and in which direction?
> 3. Derive $`\partial f_1/\partial\theta`$ and $`\partial f_2/\partial\theta`$ of [eq. (6)](#the-model-of-the-robot), the two open entries of $`{\mathbf{F}}`$ in [eq. (7)](#the-model-of-the-robot). You code them in 4.2.

## 7.2 Your EKF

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
> ros2 run ohm_kalman_localization kalman_node.py --ros-args -p task:=4 -p sigma_v:=0.2
> ```

> ✏️ **STUDENT 4.1** &nbsp; 📄 [`student/models.py`, lines 127–129](https://github.com/christianpfitzner/ohm-kalman-localization/blob/master/student/models.py#L127-L129) &nbsp; 💡 `python3 hint.py 4.1`
>
> **where** `models.py`, `motion_model(x, u, dt)`
>
> **given** `px`, `py`, `theta` $`= x, y, \theta`$; `vx`, `vy`, `omega` $`= v_x^R, v_y^R, \omega`$; `dt` $`= \Delta t`$
>
> **write** `x_new` $`= \vec f(\vec x, \vec u)`$ of [eq. (6)](#the-model-of-the-robot), a numpy array of three numbers. The line below your block keeps $`\theta`$ between $`-\pi`$ and $`\pi`$
>
> **test** `python3 check.py 4.1`
>
> <details><summary>Placeholder 4.1 in <code>student/models.py</code></summary>
>
> ```python
> # x_new = f(x, u) of the handout (STUDENT 4.1), a numpy array of three numbers
> # TODO STUDENT 4.1
> raise NotImplementedError("STUDENT 4.1")
> ```
>
> </details>

> ✏️ **STUDENT 4.2** &nbsp; 📄 [`student/models.py`, lines 150–153](https://github.com/christianpfitzner/ohm-kalman-localization/blob/master/student/models.py#L150-L153) &nbsp; 💡 `python3 hint.py 4.2`
>
> **where** `models.py`, `motion_jacobian(x, u, dt)`
>
> **given** `theta` $`= \theta`$, `vx`, `vy` $`= v_x^R, v_y^R`$, `dt` $`= \Delta t`$
>
> **write** `F` $`= {\mathbf{F}}`$ of [eq. (7)](#the-model-of-the-robot) ($`3 \times 3`$), with $`\partial f_1/\partial\theta`$ and $`\partial f_2/\partial\theta`$ from question 3 of [section 7.1](#71-theory-of-the-ekf)
>
> **test** `python3 check.py 4.2` compares your $`{\mathbf{F}}`$ with a numerical derivative of your $`\vec f`$
>
> <details><summary>Placeholder 4.2 in <code>student/models.py</code></summary>
>
> ```python
> # F = df/dx of the handout (STUDENT 4.2), 3 x 3: the identity plus the derivatives by theta
> # TODO STUDENT 4.2
> raise NotImplementedError("STUDENT 4.2")
> return F
> ```
>
> </details>

> ✏️ **STUDENT 4.3** &nbsp; 📄 [`student/kalman_filter.py`, lines 70–72](https://github.com/christianpfitzner/ohm-kalman-localization/blob/master/student/kalman_filter.py#L70-L72) &nbsp; 💡 `python3 hint.py 4.3`
>
> **where** `kalman_filter.py`, `predict_nonlinear(self, x_new, F, Q)`
>
> **given** `self.P` $`= \tilde{{\mathbf{P}}}^+_{n-1}`$; `x_new` $`= \vec f(\tilde{\vec x}^+_{n-1}, \hat{\vec u}_n)`$, `F` $`= {\mathbf{F}}`$ and `Q` $`= {\mathbf{Q}}`$, computed by the node
>
> **write** `self.x` $`\leftarrow \tilde{\vec x}_n`$ and `self.P` $`\leftarrow \tilde{{\mathbf{P}}}_n`$ of the EKF column of the table above
>
> **test** `python3 check.py 4.3`, then `python3 check.py 4`: all of task 4 together
>
> <details><summary>Placeholder 4.3 in <code>student/kalman_filter.py</code></summary>
>
> ```python
> # overwrite self.x with x_new = f(x, u) and self.P with the EKF covariance: as in predict, F in place of A
> # TODO STUDENT 4.3
> raise NotImplementedError("STUDENT 4.3")
> ```
>
> </details>

> The node predicts with every odometry message and corrects with every fix. It starts at the first fix with $`\theta_0 =`$ `theta0` and $`\sigma_{\theta 0} =`$ `sigma_theta0` (defaults 0 and 0.5 rad).

### Restarting the filter: a ROS service

For the experiments below the filter has to start at a given place with a given $`\theta_0`$. Restarting the node by hand at that moment is hard. A *service* can do it: a request to a node, answered by the node. A topic only sends; a service call waits for the answer ([tutorial: understanding services](https://docs.ros.org/en/jazzy/Tutorials/Beginner-CLI-Tools/Understanding-ROS2-Services/Understanding-ROS2-Services.html), [a service in Python](https://docs.ros.org/en/jazzy/Tutorials/Beginner-Client-Libraries/Writing-A-Simple-Py-Service-And-Client.html)). Your node will offer the service `/kalman/reset` of type `std_srvs/srv/Trigger`:

```bash
ros2 interface show std_srvs/srv/Trigger
```

The request is empty, the answer has the fields `success` and `message` ([definition](https://github.com/ros2/common_interfaces/blob/jazzy/std_srvs/srv/Trigger.srv)). The node answers by calling a function of yours, the *callback*: it drops the filter, and the filter starts again at the next fix. The [parameters](https://docs.ros.org/en/jazzy/Tutorials/Beginner-CLI-Tools/Understanding-ROS2-Parameters/Understanding-ROS2-Parameters.html) of the node can be changed while it runs; the callback reads them again, so they take effect with the reset:

```bash
ros2 param set /kalman theta0 1.5
```

```bash
ros2 service call /kalman/reset std_srvs/srv/Trigger
```

> ✏️ **STUDENT 4.4** &nbsp; 📄 [`student/kalman_node.py`, lines 123–125](https://github.com/christianpfitzner/ohm-kalman-localization/blob/master/student/kalman_node.py#L123-L125) &nbsp; 💡 `python3 hint.py 4.4`
>
> **where** `kalman_node.py`, `create_reset_service(self)`
>
> **given** `Trigger`, the service type, already imported; the callback `self.on_reset`
>
> **write** one call of `self.create_service` with the type, the name `" /reset"` (the ` ` puts it below the name of the node: `/kalman/reset`) and the callback
>
> **test** `python3 check.py 4.4`; with the node running, `ros2 service list` shows `/kalman/reset`
>
> <details><summary>Placeholder 4.4 in <code>student/kalman_node.py</code></summary>
>
> ```python
> # create the service: type Trigger, name "~/reset" (the node's own namespace), callback self.on_reset
> # TODO STUDENT 4.4
> raise NotImplementedError("STUDENT 4.4")
> ```
>
> </details>

> ✏️ **STUDENT 4.5** &nbsp; 📄 [`student/kalman_node.py`, lines 137–140](https://github.com/christianpfitzner/ohm-kalman-localization/blob/master/student/kalman_node.py#L137-L140) &nbsp; 💡 `python3 hint.py 4.5`
>
> **where** `kalman_node.py`, `on_reset(self, request, response)`
>
> **given** `self.read_parameters()` reads the current parameters into `self.p`; `self.kf`, the filter; `response`, an empty `Trigger.Response`
>
> **write** read the parameters, drop the filter (`self.kf = None`), set `response.success` and a short `response.message`. The `return` below your block sends the answer
>
> **test** `python3 check.py 4.5`; `ros2 service call` prints your message
>
> <details><summary>Placeholder 4.5 in <code>student/kalman_node.py</code></summary>
>
> ```python
> # read the parameters again, drop the filter (self.kf), fill the response; the return below sends it
> # TODO STUDENT 4.5
> raise NotImplementedError("STUDENT 4.5")
> return response
> ```
>
> </details>

1. Start the node. Terminal 2 prints $`\theta`$ and its $`\sigma`$, the monitor the error of the heading. In RViz the red arrow is now your estimated heading. Run one lap and fill in the first row of [table 6](#restarting-the-filter-a-ros-service).
2. Start with a wrong heading, 1.5 rad or 86°: set `theta0` to 1.5 and `sigma_theta0` to 2.0 with `ros2 param set`. Call `/kalman/reset` when the robot enters the lower straight: there it drives along $`x`$, $`\theta = 0`$, for 16 s. Note $`\theta`$ of terminal 2 after 5, 10 and 15 s. Next lap the same with `sigma_theta0` 0.05. Plot the variance of $`\theta`$ in `rqt_plot` during both runs and while the robot stands at the stop: `/muster/kf/pose/pose/covariance[35]`.
3. Restart terminal 1 with `gps:=tunnel`: third column of [table 4](5-Task-2-GPS-and-odometry#52-the-tunnel).

**Table 6:** The EKF: heading of terminal 2 in degrees, and the monitor after one lap. Fill in.

| start | 5 s | 10 s | 15 s | filter in m | NEES | heading |
|---|---|---|---|---|---|---|
| $`\theta_0 = 0`$, $`\sigma_{\theta 0} = 0.5`$ |   |   |   |   |   |   |
| $`\theta_0 = 1.5`$, $`\sigma_{\theta 0} = 2.0`$ |   |   |   |   |   |   |
| $`\theta_0 = 1.5`$, $`\sigma_{\theta 0} = 0.05`$ |   |   |   |   |   |   |

- Write down $`{\mathbf{F}}`$ for the robot on the lower straight ($`\theta = 0`$, $`v_x^R = 0.5`$ m/s, $`\Delta t = 0.02`$ s). Which entries of $`\tilde{{\mathbf{P}}}`$ does it couple?
- Why does the start with $`\sigma_{\theta 0} = 0.05`$ take so long? Look at the third row of $`{\mathbf{K}}`$.
- What happens to $`\sigma_\theta`$ while the robot stands at the stop? Why? Look at $`{\mathbf{F}}`$ for $`\vec u = 0`$.
- The start 86° off is far outside [fig. 4](#why-a-linear-model-is-needed). Why does the EKF still find the heading?

> **👁 What you should see**
>
> <img src="images/run_task4.png" alt="run_task4">
>
> the last 70 s: white the truth, green the fixes, red your estimate and its $`1\sigma`$ ellipse. Terminal 1, the monitor (the numbers change from lap to lap):
>
> ```text
> t  240.2 s | GPS 0.75 m | filter 0.16 m, max 0.28 m, 4.6x | sigma 0.09 m | NEES 2.0 | heading 1.0 deg
> t  250.2 s | GPS 0.77 m | filter 0.16 m, max 0.28 m, 4.8x | sigma 0.09 m | NEES 1.9 | heading 0.9 deg
> t  260.3 s | GPS 0.78 m | filter 0.14 m, max 0.28 m, 5.7x | sigma 0.09 m | NEES 1.4 | heading 0.7 deg
> t  270.3 s | GPS 0.74 m | filter 0.12 m, max 0.17 m, 6.3x | sigma 0.09 m | NEES 1.0 | heading 0.8 deg
> t  280.3 s | GPS 0.75 m | filter 0.13 m, max 0.24 m, 5.7x | sigma 0.09 m | NEES 1.3 | heading 1.0 deg
> t  290.3 s | GPS 0.72 m | filter 0.12 m, max 0.24 m, 5.8x | sigma 0.09 m | NEES 1.1 | heading 1.1 deg
> ```

> **✅ Checkpoint**
>
> `python3 check.py 4` passes. Explain with $`{\mathbf{F}}`$ why the heading becomes known only while the robot drives.
