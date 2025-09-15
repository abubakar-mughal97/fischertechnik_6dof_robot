import numpy as np

theta1 = 38.26
theta2 = 107.89
theta3 = -135.23
theta4 = 0
theta5 = 116.94
theta6 = 37.98

# Convert angles to radians
theta1 = np.radians(theta1)
theta2 = np.radians(theta2)
theta3 = np.radians(theta3)
theta4 = np.radians(theta4)
theta5 = np.radians(theta5)
theta6 = np.radians(theta6)

PT = np.array(
    [
        [theta1 + np.pi, np.pi / 2, 0, 67.5],
        [theta2 + (np.pi / 2), 0, 150, 0],
        [theta3, -np.pi / 2, 0, 0],
        [theta4, np.pi / 2, 0, 140],
        [theta5, -np.pi / 2, 0, 0],
        [theta6, 0, 0, 100.5],
    ]
)
# print("DH Parameter Table:\n", PT)
T0_1 = np.array(
    [
        [
            np.cos(PT[0][0]),
            -np.sin(PT[0][0]) * np.cos(PT[0][1]),
            np.sin(PT[0][0]) * np.sin(PT[0][1]),
            PT[0][2] * np.cos(PT[0][0]),
        ],
        [
            np.sin(PT[0][0]),
            np.cos(PT[0][0]) * np.cos(PT[0][1]),
            -np.cos(PT[0][0]) * np.sin(PT[0][1]),
            PT[0][2] * np.sin(PT[0][0]),
        ],
        [0, np.sin(PT[0][1]), np.cos(PT[0][1]), PT[0][3]],
        [0, 0, 0, 1],
    ]
)


T1_2 = np.array(
    [
        [
            np.cos(PT[1][0]),
            -np.sin(PT[1][0]) * np.cos(PT[1][1]),
            np.sin(PT[1][0]) * np.sin(PT[1][1]),
            PT[1][2] * np.cos(PT[1][0]),
        ],
        [
            np.sin(PT[1][0]),
            np.cos(PT[1][0]) * np.cos(PT[1][1]),
            -np.cos(PT[1][0]) * np.sin(PT[1][1]),
            PT[1][2] * np.sin(PT[1][0]),
        ],
        [0, np.sin(PT[1][1]), np.cos(PT[1][1]), PT[1][3]],
        [0, 0, 0, 1],
    ]
)

T2_3 = np.array(
    [
        [
            np.cos(PT[2][0]),
            -np.sin(PT[2][0]) * np.cos(PT[2][1]),
            np.sin(PT[2][0]) * np.sin(PT[2][1]),
            PT[2][2] * np.cos(PT[2][0]),
        ],
        [
            np.sin(PT[2][0]),
            np.cos(PT[2][0]) * np.cos(PT[2][1]),
            -np.cos(PT[2][0]) * np.sin(PT[2][1]),
            PT[2][2] * np.sin(PT[2][0]),
        ],
        [0, np.sin(PT[2][1]), np.cos(PT[2][1]), PT[2][3]],
        [0, 0, 0, 1],
    ]
)

T3_4 = np.array(
    [
        [
            np.cos(PT[3][0]),
            -np.sin(PT[3][0]) * np.cos(PT[3][1]),
            np.sin(PT[3][0]) * np.sin(PT[3][1]),
            PT[3][2] * np.cos(PT[3][0]),
        ],
        [
            np.sin(PT[3][0]),
            np.cos(PT[3][0]) * np.cos(PT[3][1]),
            -np.cos(PT[3][0]) * np.sin(PT[3][1]),
            PT[3][2] * np.sin(PT[3][0]),
        ],
        [0, np.sin(PT[3][1]), np.cos(PT[3][1]), PT[3][3]],
        [0, 0, 0, 1],
    ]
)

T4_5 = np.array(
    [
        [
            np.cos(PT[4][0]),
            -np.sin(PT[4][0]) * np.cos(PT[4][1]),
            np.sin(PT[4][0]) * np.sin(PT[4][1]),
            PT[4][2] * np.cos(PT[4][0]),
        ],
        [
            np.sin(PT[4][0]),
            np.cos(PT[4][0]) * np.cos(PT[4][1]),
            -np.cos(PT[4][0]) * np.sin(PT[4][1]),
            PT[4][2] * np.sin(PT[4][0]),
        ],
        [0, np.sin(PT[4][1]), np.cos(PT[4][1]), PT[4][3]],
        [0, 0, 0, 1],
    ]
)

T5_6 = np.array(
    [
        [
            np.cos(PT[5][0]),
            -np.sin(PT[5][0]) * np.cos(PT[5][1]),
            np.sin(PT[5][0]) * np.sin(PT[5][1]),
            PT[5][2] * np.cos(PT[5][0]),
        ],
        [
            np.sin(PT[5][0]),
            np.cos(PT[5][0]) * np.cos(PT[5][1]),
            -np.cos(PT[5][0]) * np.sin(PT[5][1]),
            PT[5][2] * np.sin(PT[5][0]),
        ],
        [0, np.sin(PT[5][1]), np.cos(PT[5][1]), PT[5][3]],
        [0, 0, 0, 1],
    ]
)
# print("Transformation Matrix T0_1:\n", T0_1)
# print("\nTransformation Matrix T1_2:\n", T1_2)
# print("\nTransformation Matrix T2_3:\n", T2_3)
# print("\nTransformation Matrix T3_4:\n", T3_4)
# print("\nTransformation Matrix T4_5:\n", T4_5)
# print("\nTransformation Matrix T5_6:\n", T5_6)

T0_6 = T0_1 @ T1_2 @ T2_3 @ T3_4 @ T4_5 @ T5_6
print("\nTransformation Matrix T0_6:\n", T0_6)
