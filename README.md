# Inverse Kinematics for Planar Robots (Python)

A simple Python script to solve **Inverse Kinematics (IK)** for planar robotic arms using **Cyclic Coordinate Descent (CCD)**. The script supports both **rotational and prismatic joints**, with configurable joint limits, and visualizes the iterative convergence of the end-effector toward a target point.

## Table of Contents

1. [Features](#1-features)
2. [Requirements](#2-requirements)
3. [Usage](#3-usage)
4. [Notes](#4-notes)

---

## **1. Features**

- CCD-based iterative IK solver
- Supports rotational and prismatic joints
- Configurable joint limits (angles and link lengths)
- Visualizes intermediate configurations in real-time
- Standalone Python script using `numpy` and `matplotlib`

## **2. Requirements**

- Python 3.x
- NumPy
- Matplotlib

Install dependencies with:

```bash
pip install numpy matplotlib
```

## **3. Usage**

Run the script from the command line, passing the **x** and **y** coordinates of the target:

```bash
python ccd.py <x_target> <y_target>
```

Example:

```bash
python ccd.py 10 5
```

The script will:

1. Check if the target is within reach
2. Iteratively move the end-effector toward the target using CCD
3. Print joint angles and prismatic lengths at each iteration
4. Visualize the robot's motion and convergence in real-time

User can adjust joint limits and initial configurations directly in the script.

### Example Output

```bash
=============================================================
Inverse kinematics using CCD (Cyclic Coordinate Descent)
=============================================================
Joint limits:
  θ1: [-60.00°, 60.00°]
  θ2: [-60.00°, 60.00°]
  θ3: [-60.00°, 60.00°]
  L1: [0.00, 10.00]
  L2: [0.00, 10.00]
  L3: [0.00, 10.00]

- Initial position:
Coordinate origins:
(O0)0   = [0.0, 0.0]
(O1)0   = [5.0, 0.0]
(O2)0   = [10.0, 0.0]
(O3)0   = [15.0, 0.0]

- Iteration 1:
Coordinate origins:
(O0)0   = [0.0, 0.0]
(O1)0   = [4.992, 0.275]
(O2)0   = [7.489, 0.412]
(O3)0   = [9.747, 4.873]
Distance to target = 0.28309

. . .

- Iteration 4:
Coordinate origins:
(O0)0   = [0.0, 0.0]
(O1)0   = [4.985, 0.383]
(O2)0   = [7.641, 0.587]
(O3)0   = [9.995, 4.998]
Distance to target = 0.00519

=============================================================
Final results of inverse kinematics:
=============================================================
4 iterations to converge.
- Convergence threshold epsilon: 0.01
- Final joint values:
  θ1 = 0.077
  θ2 = 0.000
  θ3 = 1.004
  L1 = 5.000
  L2 = 2.663
  L3 = 5.000
```

## **4. Notes**

- The script uses a simple CCD algorithm, which may not be suitable for all robotic configurations.
- Ensure that the target point is within the robot's reachable workspace.
- Currently implements CCD, but the structure allows adding other IK algorithms.
- Visualization pauses after each iteration for inspection of the robot's motion.
