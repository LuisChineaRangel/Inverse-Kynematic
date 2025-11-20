#!/usr/bin/env python
# -*- coding: utf-8 -*-
# ccd.py
# Author: Luis Chinea Rangel
# Inverse Kinematics solver using CCD (Cyclic Coordinate Descent)
# Supports planar robotic arms with rotational and prismatic joints.

import sys
from math import *
import numpy as np
import matplotlib.pyplot as plt
import colorsys as cs

# ******************************************************************************
# Function declarations
# ******************************************************************************


def show_origins(O, final=0):
    # Displays the coordinate origins for each joint
    print("Coordinate origins:")
    for i in range(len(O)):
        print("(O" + str(i) + ")0\t= " + str([float(round(j, 3)) for j in O[i]]))
    if final:
        print("E.Final = " + str([float(round(j, 3)) for j in final]))


def show_robot(O_list, obj, fig=None, ax=None):
    # Displays the robot graphically
    if fig is None or ax is None:
        fig, ax = plt.subplots()
    ax.clear()
    ax.set_xlim(-L, L)
    ax.set_ylim(-L, L)
    ax.set_aspect("equal", "box")

    n = len(O_list)
    for i, O in enumerate(O_list):
        O = np.array(O)
        x = O[:, 0]
        y = O[:, 1]

        c = cs.hsv_to_rgb(i / float(n), 1, 1)
        a = (i + 1) / float(n)
        ax.plot(x, y, "-o", markersize=4, color=c, alpha=a)
    ax.plot(obj[0], obj[1], "*")

    # Add a dashed gray line from origin to target and end-effector to target
    begin = O_list[0][0]
    end = O_list[-1][-1]
    ax.plot([begin[0], obj[0]], [begin[1], obj[1]], "--", color="gray", alpha=0.5)
    ax.plot([end[0], obj[0]], [end[1], obj[1]], "--", color="gray", alpha=0.5)

    # Set the origin point and the end-effector to different colors
    ax.plot(begin[0], begin[1], "o", color="black")
    ax.plot(end[0], end[1], "o", color="red")

    plt.pause(0.1)
    input()
    return fig, ax


def DH_matrix(al, th, a, d):
    # Homogeneous transformation matrix DH
    return [
        [cos(th), -sin(th) * cos(al), sin(th) * sin(al), a * cos(th)],
        [sin(th), cos(th) * cos(al), -sin(al) * cos(th), a * sin(th)],
        [0, sin(al), cos(al), d],
        [0, 0, 0, 1],
    ]


def compute_forward_kinematics(th, a):
    # Computes the forward kinematics
    # Let 'th' be the vector of thetas
    # Let 'a' be the vector of lengths
    T = np.identity(4)
    o = [[0, 0]]
    for i in range(len(th)):
        T = np.dot(T, DH_matrix(0, th[i], a[i], 0))
        tmp = np.dot(T, [0, 0, 0, 1])
        o.append([tmp[0], tmp[1]])
    return o


# ******************************************************************************
# Initial configuration for inverse kinematics
# ******************************************************************************

# Robot definition
prismatic = np.array([False, True, False, False], dtype=bool)
num_joints = len(prismatic)

# Initial joint values
th = np.array([15.0, 0.0, 25.0, 0.0]) * pi / 180.0
a = np.array([2.0, 1.0, 3.0, 1.0])

# Joint limits
thMin = np.array([-90.0, 0, -25.0, -90.0]) * pi / 180.0
thMax = np.array([90.0, 0, 65.0, 90.0]) * pi / 180.0

qMin = np.array([0.0, 0.0, 0.0, 0.0])
qMax = np.array([0.0, 3.0, 0.0, 0.0])

# Global variables for visualization and calculation
fig, ax = None, None
L = float(np.sum(a))
EPSILON = 0.01

# Input point for inverse kinematics
if len(sys.argv) != 3:
    sys.exit("python " + sys.argv[0] + " x y")
target = [float(i) for i in sys.argv[1:]]

# Check if the target is out of reach
if np.linalg.norm(target) > sum(a):
    sys.exit(f"Target {target} out of reach of the arm.")
# ******************************************************************************
# Inverse kinematics calculation iteratively using the CCD method
# ******************************************************************************

print("=============================================================")
print("Inverse kinematics using CCD (Cyclic Coordinate Descent)")
print("=============================================================")
print("Joint limits:")
for i, (tmin, tmax) in enumerate(zip(thMin, thMax), start=1):
    print(f"  θ{i}: [{np.degrees(tmin):.2f}°, {np.degrees(tmax):.2f}°]")
for i, (qmin, qmax) in enumerate(zip(qMin, qMax), start=1):
    print(f"  L{i}: [{qmin:.2f}, {qmax:.2f}]")

# ******************************************************************************
# Calculate the initial position
# ******************************************************************************

O = [compute_forward_kinematics(th, a)]
print("\n- Initial position:")
show_origins(O[0])
fig, ax = show_robot(O, target, fig, ax)

# ******************************************************************************
# Main loop of inverse kinematics using CCD
# ******************************************************************************
dist = float("inf")
prev = 0.0
iteration = 0
while dist > EPSILON and abs(prev - dist) > EPSILON / 100.0:
    iteration += 1
    prev = dist
    O = [compute_forward_kinematics(th, a)]
    # Save all changes produced in each iteration
    changes_iter = [O[0]]
    # Process of adjusting each joint, from the last to the first
    for i in reversed(range(num_joints)):
        # O[-1] is the last calculated configuration
        # art = position of joint i
        # end = position of the end effector
        art = O[-1][i]
        end = O[-1][-1]

        if not prismatic[i]:
            # ******************************************************************
            # Calculation of the adjustment of the rotational joint i
            # ******************************************************************

            # Vector from joint to end effector and from joint to target
            vec_end = np.array(end) - np.array(art)
            vec_obj = np.array(target) - np.array(art)

            # Angle between vectors
            offset = atan2(vec_obj[1], vec_obj[0]) - atan2(vec_end[1], vec_end[0])

            newThi = th[i] + offset
            newThi = atan2(sin(newThi), cos(newThi))  # Normalize to [-pi, pi]

            # Limit the angle within the established limits
            if newThi < thMin[i]:
                newThi = thMin[i]
            elif newThi > thMax[i]:
                newThi = thMax[i]

            # Update joint angle
            th[i] = newThi

        else:
            # ******************************************************************
            # Calculation of the adjustment of the prismatic joint i
            # ******************************************************************
            # Calculate omega = sum of previous thetas
            omega = float(np.sum(th[: i + 1]))

            # Calculate d = unit vector . ( R - Ox )
            direction = np.array([np.cos(omega), np.sin(omega)])
            d = np.dot(direction, np.subtract(target, end))
            a[i] += d

            # Limit L according to qMin and qMax
            a[i] = max(qMin[i], min(a[i], qMax[i]))

        # Recalculate positions with the new angles/lengths
        O[-1] = compute_forward_kinematics(th, a)
        changes_iter.append(O[-1])
        dist = np.linalg.norm(np.subtract(target, O[-1][-1]))

    # Change the origin for the next iteration
    O[0] = O[-1]

    # Show iteration results
    print("\n- Iteration " + str(iteration) + ":")
    show_origins(O[0])
    print("Distance to target = " + str(round(dist, 5)))
    fig, ax = show_robot(changes_iter, target, fig, ax)

print("=============================================================")
print("Final results of inverse kinematics:")
print("=============================================================")
if dist <= EPSILON:
    print(f"{iteration} iterations to converge.")
else:
    print(f"No convergence after {iteration} iterations.")

print(f"- Convergence threshold epsilon: {EPSILON}")
print(f"- Distance to target:          {dist:.5f}")
print("- Final joint values:")

# Rotational angles
for i, theta in enumerate(th, start=1):
    print(f"  θ{i} = {theta:.3f} -> {np.rad2deg(theta):.3f}°")

# Prismatic lengths
for i, L_i in enumerate(a, start=1):
    print(f"  L{i} = {L_i:.3f}")
