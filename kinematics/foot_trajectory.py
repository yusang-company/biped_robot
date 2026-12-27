import math
import numpy as np
from leg_kinematics import inverse_kinematics

T = 0.8
dt = 0.02

x0 = -0.05
xf = 0.05
z0 = -0.16
h = 0.04


def foot_trajectory(t):
    s = np.clip(t / T, 0.0, 1.0)

    x = x0 + (xf - x0) * (3*s**2 - 2*s**3)
    z = z0 + h * np.sin(np.pi * s)**2

    return x, z


for t in np.linspace(0, T, round(T/dt) + 1):

    x, z = foot_trajectory(t)

    q1, q2 = inverse_kinematics(x, z)

    print(
        f"t={t:.2f}s | "
        f"x={x:.4f} | z={z:.4f} | "
        f"q1={math.degrees(q1):.2f}° | "
        f"q2={math.degrees(q2):.2f}°"
    )
