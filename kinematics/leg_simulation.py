import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

from leg_kinematics import (
    L1,
    forward_kinematics,
    inverse_kinematics
)
from foot_trajectory import foot_trajectory, T, dt


times = np.linspace(0, T, round(T / dt) + 1)

# 전체 목표 궤적 계산
targets = np.array([
    foot_trajectory(t) for t in times
])

# 그래프 설정
fig, ax = plt.subplots()     

ax.set_xlim(-0.22, 0.22)
ax.set_ylim(-0.22, 0.05)
ax.set_aspect("equal")
ax.set_xlabel("X [m]")
ax.set_ylabel("Z [m]")
ax.grid()

# 지면과 목표 궤적
ax.axhline(-0.16, color="black", alpha=0.4)

ax.plot(
    targets[:, 0], targets[:, 1],
    "g--", label="Target trajectory"
)

# 움직이는 다리
leg, = ax.plot([], [], "o-", lw=5)

ax.legend()


def update(i):

    t = times[i]

    # 1. 목표 발끝 위치
    xd, zd = targets[i]

    # 2. IK 계산
    q1, q2 = inverse_kinematics(xd, zd)

    # 3. 무릎 위치 계산
    knee_x = L1 * np.sin(q1)
    knee_z = -L1 * np.cos(q1)

    # 4. FK로 발끝 위치 계산
    x, z = forward_kinematics(q1, q2)

    # 5. 다리 자세 갱신
    leg.set_data(
        [0, knee_x, x],
        [0, knee_z, z]
    )

    ax.set_title(f"Time: {t:.2f} s")

    return leg,


ani = FuncAnimation(
    fig,
    update,
    frames=len(times),
    interval=dt * 1000,
    repeat=False
)

plt.show()
