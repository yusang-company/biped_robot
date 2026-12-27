import math

L1 = 0.1
L2 = 0.1


def forward_kinematics(q1, q2):
    x = L1 * math.sin(q1) + L2 * math.sin(q1 + q2)
    z = -L1 * math.cos(q1) - L2 * math.cos(q1 + q2)

    return x, z


q1 = math.radians(30)
q2 = math.radians(-60)

x, z = forward_kinematics(q1, q2)

print(f"x: {x:.4f} m")
print(f"z: {z:.4f} m")
def inverse_kinematics(x, z):
    D = (x**2 + z**2 - L1**2 - L2**2) / (2 * L1 * L2)

    if abs(D) > 1 + 1e-10:
        raise ValueError("도달할 수 없는 위치")

    D = max(-1.0, min(1.0, D))

    if math.hypot(x, z) < 1e-10 and L1 == L2:
        raise ValueError("고관절각을 유일하게 결정할 수 없는 위치")

    q2 = -math.acos(D)

    q1 = math.atan2(x, -z) - math.atan2(
        L2 * math.sin(q2),
        L1 + L2 * math.cos(q2)
    )

    return q1, q2

target_x = 0.05
target_z = -0.15

q1, q2 = inverse_kinematics(target_x, target_z)

x, z = forward_kinematics(q1, q2)

error = math.hypot(target_x - x, target_z - z)

print(f"q1: {math.degrees(q1):.4f} deg")
print(f"q2: {math.degrees(q2):.4f} deg")
print(f"FK x: {x:.4f} m")
print(f"FK z: {z:.4f} m")
print(f"Error: {error:.10f} m")

import numpy as np


def jacobian(q1, q2):
    J = np.array([
        [
            L1 * math.cos(q1) + L2 * math.cos(q1 + q2),
            L2 * math.cos(q1 + q2)
        ],
        [
            L1 * math.sin(q1) + L2 * math.sin(q1 + q2),
            L2 * math.sin(q1 + q2)
        ]
    ])

    return J

q1 = math.radians(30)
q2 = math.radians(-60)

J = jacobian(q1, q2)

q_dot = np.array([0.5, -0.4])

p_dot = J @ q_dot

print("Jacobian:\n", J)
print("Foot velocity:", p_dot)

p_dot_des = np.array([0.05, 0.02])

q_dot_des = np.linalg.solve(J, p_dot_des)

print("Joint velocity:", q_dot_des)
