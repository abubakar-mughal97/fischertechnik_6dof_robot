import numpy as np
import math


theta1 = 0
theta2 = 0
theta3 = 0
theta4 = 0
theta5 = 0
theta6 = 0


d1 = 67.5  # distance between first and second joint
d2 = 150.0  # distance between second and third joint
d3 = 140.0  # distance between third and wrist
d6 = 100.5  # distance between wrist and end effector
x_desired = 210.0
y_desired = 115.0
z_desired = -15.0


R0_6 = np.array(
    [[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]]
)  # desired end-effector orientation in base frame
# print("\nR0_6:\n", R0_6)

p0_6 = np.array(
    [[x_desired], [y_desired], [z_desired]]
)  # desired position in base frame
# print("\np0_6:\n", p0_6)

z6 = np.array(R0_6[:, 2]).reshape(3, 1)  # z-axis of end-effector in base frame
# print("\nz6:\n", z6)

W_desired = np.array([[0], [0], [0]])
W_desired = p0_6 - d6 * z6
# print("\nW_desired:\n", W_desired)

r = math.sqrt(W_desired[0, 0] ** 2 + W_desired[1, 0] ** 2)
s = W_desired[2, 0] - d1
# print("\nr:", r)
# print("\ns:", s)

theta1 = math.atan2(W_desired[1, 0], W_desired[0, 0])
# print(math.degrees(theta1))

theta3 = math.acos((r**2 + s**2 - d2**2 - d3**2) / (2 * d2 * d3))
# print(math.degrees(theta3))

theta2 = math.asin(
    (s * (d2 + d3 * math.cos(theta3)) - r * d3 * math.sin(theta3)) / (r**2 + s**2)
)
print("\n")
print("theta1 in degrees:", math.degrees(theta1))
print("theta2 in degrees:", math.degrees(theta2))
print("theta3 in degrees:", math.degrees(theta3))

# print(math.degrees(theta2))

# -----------------------------------------------------------------------------------------
# Finding angle theta4, theta5, and theta6)

alpha1 = np.pi / 2
alpha2 = 0
alpha3 = -np.pi / 2
alpha4 = np.pi / 2
alpha5 = -np.pi / 2
alpha6 = 0

R0_1 = np.array(
    [
        [
            np.cos(theta1),
            -np.sin(theta1) * np.cos(alpha1),
            np.sin(theta1) * np.sin(alpha1),
        ],
        [
            np.sin(theta1),
            np.cos(theta1) * np.cos(alpha1),
            -np.cos(theta1) * np.sin(alpha1),
        ],
        [0, np.sin(alpha1), np.cos(alpha1)],
    ]
)
R1_2 = np.array(
    [
        [
            np.cos(theta2),
            -np.sin(theta2) * np.cos(alpha2),
            np.sin(theta2) * np.sin(alpha2),
        ],
        [
            np.sin(theta2),
            np.cos(theta2) * np.cos(alpha2),
            -np.cos(theta2) * np.sin(alpha2),
        ],
        [0, np.sin(alpha2), np.cos(alpha2)],
    ]
)
R2_3 = np.array(
    [
        [
            np.cos(theta3),
            -np.sin(theta3) * np.cos(alpha3),
            np.sin(theta3) * np.sin(alpha3),
        ],
        [
            np.sin(theta3),
            np.cos(theta3) * np.cos(alpha3),
            -np.cos(theta3) * np.sin(alpha3),
        ],
        [0, np.sin(alpha3), np.cos(alpha3)],
    ]
)
R0_3 = R0_1 @ R1_2 @ R2_3
# print("\nR0_3:\n", R0_3)

inv_R0_3 = np.linalg.inv(R0_3)


R3_6 = np.dot(inv_R0_3, R0_6)

# R0_3_direct = np.array(
#     [
#         [
#             np.cos(theta1) * np.cos(theta2 + theta3),
#             -np.cos(theta1) * np.sin(theta2 + theta3),
#             np.sin(theta1),
#         ],
#         [
#             np.sin(theta1) * np.cos(theta2 + theta3),
#             -np.sin(theta1) * np.sin(theta2 + theta3),
#             -np.cos(theta1),
#         ],
#         [np.sin(theta2 + theta3), np.cos(theta2 + theta3), 0],
#     ]
# )

# print("\nR0_3_direct:\n", R0_3_direct)
# inv_R0_3_direct = np.linalg.inv(R0_3_direct)
# R3_6_direct = np.dot(inv_R0_3_direct, R0_6)

theta4 = math.atan2(
    -math.cos(theta1) * np.sin(theta2 + theta3) * R0_6[0][2]
    - math.sin(theta1) * np.sin(theta2 + theta3) * R0_6[1][2]
    + np.cos(theta2 + theta3) * R0_6[1][2],
    math.cos(theta1) * np.cos(theta2 + theta3) * R0_6[0][2]
    + math.sin(theta1) * np.cos(theta2 + theta3) * R0_6[1][2]
    + np.sin(theta2 + theta3) * R0_6[1][2],
)


theta5 = math.atan2(
    math.sqrt(1 - (math.sin(theta1) * R0_6[0][2] - math.cos(theta1) * R0_6[1][2]) ** 2),
    math.sin(theta1) * R0_6[0][2] - math.cos(theta1) * R0_6[1][2],
)

theta6 = math.atan2(
    math.sin(theta1) * R0_6[0][1] - math.cos(theta1) * R0_6[1][1],
    math.sin(theta1) * R0_6[0][0] + math.cos(theta1) * R0_6[1][1],
)



print("theta4 in degrees:", math.degrees(theta4))
print("theta5 in degrees:", math.degrees(theta5))
print("theta6 in degrees:", math.degrees(theta6))
