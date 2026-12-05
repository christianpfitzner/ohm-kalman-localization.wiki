**Your own copy.** Fork `ohm-kalman-localization` on GitHub (button *Fork* at the top right), then clone your fork into the `src/` folder of your workspace and update the simulator:

```bash
git clone git@github.com:<your-name>/ohm-kalman-localization.git
```

```bash
git -C ir-mecanum-lab pull
```

Commit after every task and push, so nothing is lost at the end of the session.

**Build.** Task 3 needs the package `robot_localization`, the live plots need `rqt_plot`:

```bash
sudo apt install ros-$ROS_DISTRO-robot-localization ros-$ROS_DISTRO-rqt-plot
```

`$ROS_DISTRO` is set when ROS itself is sourced (`source /opt/ros/<distro>/setup.bash`), so the line works for every ROS 2 version. Build once, then source the workspace in every new terminal:

```bash
colcon build --symlink-install --packages-select mecanum_lab_interfaces mecanum_lab ohm_kalman_localization
```

```bash
source install/setup.bash
```

After a change to your code, start the node again; no new build.

**Simulator.** One launch file starts the simulator in the hall `open`, the driver, the monitor and RViz. The robot drives the loop on its own; you do not steer it.

```bash
ros2 launch ohm_kalman_localization kalman.launch.py
```

The driver and the monitor use the exact pose on `/muster/truth`. Your filter must not.

**Your files.** `student/kalman_filter.py` (prediction and correction) and `student/models.py` (the model and the two sensors). You write the lines marked

```python
# overwrite self.x and self.P with the prediction, eq. (3.6) and (3.8), here without B u
# TODO STUDENT 1.2
raise NotImplementedError("STUDENT 1.2")
```

Replace the `raise` line by your code. Each block has a red box in its task: *where* the block is, what is *given* there (variables already set, in the notation of the script), what to *write*, and the *test* that checks it. The matrices are numpy arrays; [section 4.1](4-Task-1-GPS-alone#41-the-filter-tested-without-ros) has a box with the numpy you need.

**The node.** `student/kalman_node.py` subscribes to the sensors, calls your functions and publishes the estimate. It is given, except two blocks of task 4. `task` selects the sensors:

```bash
ros2 run ohm_kalman_localization kalman_node.py --ros-args -p task:=1
```

A block that is still empty stops the node with `NotImplementedError: STUDENT 1.1`. Start the node from [section 4.2](4-Task-1-GPS-alone#42-gps-fixes-into-the-filter) on, when the blocks of task 1 are done.

**ROS documentation.** [ROS 2 documentation](https://docs.ros.org/en/jazzy/) (Jazzy, the version of the lab), with [beginner tutorials](https://docs.ros.org/en/jazzy/Tutorials/Beginner-CLI-Tools.html) on nodes, topics, services and parameters. Each task links the pages it uses.

**Self check.** Tests of your blocks, without the simulator. In the folder `ohm_kalman_localization`:

```bash
python3 check.py 1.3
```

The same from any folder:

```bash
ros2 run ohm_kalman_localization check.py 1.3
```

`check.py 1.3` runs the tests of block 1.3 and shows what went wrong, `check.py 1` lists every block of task 1 as *empty*, *fails* or *passes*, `check.py` alone every block of the lab.

**Three terminals.** All of them in the workspace, sourced.

|  |  |  |
|---|---|---|
| terminal 1 | simulator, driver, monitor, RViz | the monitor prints here every 10 s |
| terminal 2 | your node | Ctrl-C and start again after every change |
| terminal 3 | tests, hints, plots, `ros2 topic`, `rqt_plot` |   |

*Running*: what terminals 1 and 2 run. *What you should see*: the last 70 s and the monitor when the task is done. Colours as in RViz: white the truth, green the GPS fixes, red your estimate and its $`1\sigma`$ ellipse.

**Monitor and plots.** Every 10 s the monitor prints, over the last 30 s: the RMSE of GPS and filter against the truth, how many times better the filter is (`2.3x`), the largest error, the $`\sigma`$ of your filter, the NEES and, for an EKF, the error of the heading. The NEES (normalized estimation error squared) checks whether $`\sigma`$ fits the error:

```math
\text{NEES} = \tfrac12\,\vec e{^{\mathsf{T}}} {\mathbf{P}}_{xy}^{-1}\,\vec e , \qquad \vec e = \text{estimate} - \text{truth}.
```

About 1: $`\sigma`$ fits. Much larger: $`\sigma`$ is too small. Each start of your node is a new run in `runs/`. Path, velocity and diagonal of $`{\mathbf{P}}`$ of the last run:

```bash
ros2 run ohm_kalman_localization plot_run.py
```

**Hints.** Three per block: the idea, the Python, the code. Each call opens the next one:

```bash
python3 hint.py 1.3
```

`python3 hint.py` alone lists the hints you have opened. The first hint of a block opens at once, the next one only after a try of your own (the `raise` line is gone) and five minutes after the previous one.

<img src="images/nodegraph.png" alt="nodegraph">

*Figure 2: The nodes and topics of the lab. Red: your node. Grey: given.*
