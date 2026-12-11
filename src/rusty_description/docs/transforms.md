# Transformation Matrices - rusty

Homogeneous transformation matrices between consecutive frames.
Convention: URDF RPY (XYZ extrinsic / ZYX intrinsic).

## Notation

### Frames

| Index | Link |
|-------|------|
| $L_{0}$ | base_link |
| $L_{1}$ | right_wheel_link |
| $L_{2}$ | left_wheel_link |
| $L_{3}$ | imu_link |
| $L_{4}$ | 00_LD19_TOF_WAIFA |

### Joint Variables

| Variable | Joint | Type | From | To |
|----------|-------|------|------|----|
| $q_{1}$ | right_wheel_joint | continuous (rad) | $L_{0}$ | $L_{1}$ |
| $q_{2}$ | left_wheel_joint | continuous (rad) | $L_{0}$ | $L_{2}$ |

Shorthand: $c_i = \cos(q_i)$, $s_i = \sin(q_i)$

### Kinematic Tree

```
L0: base_link
  |-- [continuous] right_wheel_joint (q1)
  |   L1: right_wheel_link
  |-- [continuous] left_wheel_joint (q2)
  |   L2: left_wheel_link
  |-- [fixed] base_imu_joint
  |   L3: imu_link
  +-- [fixed] base_lidar_joint
      L4: 00_LD19_TOF_WAIFA
```

## Transforms

## right_wheel_joint

$L_{0}$ **base_link** -> $L_{1}$ **right_wheel_link** (continuous)
  Variable: $q_{1}$

- **origin xyz**: (-0.000564, -0.117, -0.065436) m
- **origin rpy**: (0, 0, 0) rad
- **axis**: (0, 1, 0)

### Local Transform

$$
T^{0}_{1}(q_{1}) = \begin{bmatrix}
c_{1} & 0 & s_{1} & -0.000564 \\
0 & 1 & 0 & -0.117 \\
-s_{1} & 0 & c_{1} & -0.065436 \\
0 & 0 & 0 & 1 \\
\end{bmatrix}
$$

---

## left_wheel_joint

$L_{0}$ **base_link** -> $L_{2}$ **left_wheel_link** (continuous)
  Variable: $q_{2}$

- **origin xyz**: (-0.000564, 0.117, -0.065436) m
- **origin rpy**: (0, 0, 0) rad
- **axis**: (0, 1, 0)

### Local Transform

$$
T^{0}_{2}(q_{2}) = \begin{bmatrix}
c_{2} & 0 & s_{2} & -0.000564 \\
0 & 1 & 0 & 0.117 \\
-s_{2} & 0 & c_{2} & -0.065436 \\
0 & 0 & 0 & 1 \\
\end{bmatrix}
$$

---

## base_imu_joint

$L_{0}$ **base_link** -> $L_{3}$ **imu_link** (fixed)

- **origin xyz**: (0, 0, 0.00002) m
- **origin rpy**: (0, 0, 0) rad

### Local Transform

$$
T^{0}_{3} = \begin{bmatrix}
1 & 0 & 0 & 0 \\
0 & 1 & 0 & 0 \\
0 & 0 & 1 & 0.00002 \\
0 & 0 & 0 & 1 \\
\end{bmatrix}
$$

---

## base_lidar_joint

$L_{0}$ **base_link** -> $L_{4}$ **00_LD19_TOF_WAIFA** (fixed)

- **origin xyz**: (0.02, 0, 0.1198) m
- **origin rpy**: (0, 0, 0) rad

### Local Transform

$$
T^{0}_{4} = \begin{bmatrix}
1 & 0 & 0 & 0.02 \\
0 & 1 & 0 & 0 \\
0 & 0 & 1 & 0.1198 \\
0 & 0 & 0 & 1 \\
\end{bmatrix}
$$

---

## Global Transform Chains

Transform from root $L_0$ to any link, as product of local transforms along the kinematic chain.

