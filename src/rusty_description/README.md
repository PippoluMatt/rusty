# rusty — Robot Description

![rusty](images/robot.png)

## Overview

| Property | Value |
|----------|-------|
| Total mass | 2.321 kg |
| Links | 5 |
| Joints | 4 (2 movable) |
| Assemblies | 329 |
| Root link | `base_link` |

## Table of Contents

- [Kinematic Tree](#kinematic-tree)
- [Link Properties](#link-properties)
- [Joint Properties](#joint-properties)
- [Assembly Breakdown](#assembly-breakdown)
- [Quick Start (ROS 2)](#quick-start-ros-2)
- [Files](#files)

## Kinematic Tree

```
base_link
  └─ right_wheel_joint [continuous]
    right_wheel_link
  └─ left_wheel_joint [continuous]
    left_wheel_link
  └─ base_imu_joint [fixed]
    imu_link
  └─ base_lidar_joint [fixed]
    00_LD19_TOF_WAIFA
```

## Link Properties

| Link | Mass (kg) | Material | Collision | Bodies |
|------|-----------|----------|-----------|--------|
| `00_LD19_TOF_WAIFA` | 0.1103 | Steel | visual_reuse | 4 |
| `base_link` | 1.8922 | base_link_bottom | visual_reuse | 6 |
| `imu_link` | 0.0123 | Steel | visual_reuse | 529 |
| `left_wheel_link` | 0.1529 | Wheel | visual_reuse | 1 |
| `right_wheel_link` | 0.1529 | Wheel | visual_reuse | 1 |

## Joint Properties

| Joint | Type | Parent → Child | Axis | Limits |
|-------|------|---------------|------|--------|
| `base_imu_joint` | fixed | `base_link` → `imu_link` | (0,0,1) | — |
| `base_lidar_joint` | fixed | `base_link` → `00_LD19_TOF_WAIFA` | (0,0,1) | — |
| `left_wheel_joint` | continuous | `base_link` → `left_wheel_link` | (-0,1,0) | — |
| `right_wheel_joint` | continuous | `base_link` → `right_wheel_link` | (0,1,0) | — |

## Assembly Breakdown

### 42D

- **Links**: 
- **Total mass**: 0.000 kg

### 42D_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### 5947844496

- **Links**: 
- **Total mass**: 0.000 kg

### 5947844496_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### 5950547440

- **Links**: 
- **Total mass**: 0.000 kg

### 5950547440_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### 5950547840

- **Links**: 
- **Total mass**: 0.000 kg

### 5950547840_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### 5950843040

- **Links**: 
- **Total mass**: 0.000 kg

### 5950843040_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### 5950844960

- **Links**: 
- **Total mass**: 0.000 kg

### 5950844960_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### 5950847280

- **Links**: 
- **Total mass**: 0.000 kg

### 5950847280_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### 5950850960

- **Links**: 
- **Total mass**: 0.000 kg

### 5950850960_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### 6004800592

- **Links**: 
- **Total mass**: 0.000 kg

### 6004800592_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### 6004800752

- **Links**: 
- **Total mass**: 0.000 kg

### 6004800752_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### 6004801152

- **Links**: 
- **Total mass**: 0.000 kg

### 6004801152_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### 6004801232

- **Links**: 
- **Total mass**: 0.000 kg

### 6004801232_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### 6004801312

- **Links**: 
- **Total mass**: 0.000 kg

### 6004801312_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### 6004801392

- **Links**: 
- **Total mass**: 0.000 kg

### 6004801392_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### 6017693760

- **Links**: 
- **Total mass**: 0.000 kg

### 6017693760_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### 6017694000

- **Links**: 
- **Total mass**: 0.000 kg

### 6017694000_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### 6018509200

- **Links**: 
- **Total mass**: 0.000 kg

### 6018509200_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### 6018517760

- **Links**: 
- **Total mass**: 0.000 kg

### 6018517760_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### 6018517920

- **Links**: 
- **Total mass**: 0.000 kg

### 6018517920_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### 6018518080

- **Links**: 
- **Total mass**: 0.000 kg

### 6018518080_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### 6018518240

- **Links**: 
- **Total mass**: 0.000 kg

### 6018518240_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### Board

- **Links**: 
- **Total mass**: 0.000 kg

### Board_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### C1

- **Links**: 
- **Total mass**: 0.000 kg

### C10

- **Links**: 
- **Total mass**: 0.000 kg

### C10_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### C11

- **Links**: 
- **Total mass**: 0.000 kg

### C11_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### C12

- **Links**: 
- **Total mass**: 0.000 kg

### C12_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### C13

- **Links**: 
- **Total mass**: 0.000 kg

### C13_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### C14

- **Links**: 
- **Total mass**: 0.000 kg

### C14_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### C15

- **Links**: 
- **Total mass**: 0.000 kg

### C15_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### C16

- **Links**: 
- **Total mass**: 0.000 kg

### C16_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### C17

- **Links**: 
- **Total mass**: 0.000 kg

### C17_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### C18

- **Links**: 
- **Total mass**: 0.000 kg

### C18_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### C19

- **Links**: 
- **Total mass**: 0.000 kg

### C19_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### C1_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### C2

- **Links**: 
- **Total mass**: 0.000 kg

### C20

- **Links**: 
- **Total mass**: 0.000 kg

### C20_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### C21

- **Links**: 
- **Total mass**: 0.000 kg

### C21_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### C22

- **Links**: 
- **Total mass**: 0.000 kg

### C22_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### C23

- **Links**: 
- **Total mass**: 0.000 kg

### C23_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### C24

- **Links**: 
- **Total mass**: 0.000 kg

### C24_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### C26

- **Links**: 
- **Total mass**: 0.000 kg

### C26_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### C27

- **Links**: 
- **Total mass**: 0.000 kg

### C27_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### C28

- **Links**: 
- **Total mass**: 0.000 kg

### C28_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### C29

- **Links**: 
- **Total mass**: 0.000 kg

### C29_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### C2_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### C30

- **Links**: 
- **Total mass**: 0.000 kg

### C30_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### C32

- **Links**: 
- **Total mass**: 0.000 kg

### C32_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### C33

- **Links**: 
- **Total mass**: 0.000 kg

### C33_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### C34

- **Links**: 
- **Total mass**: 0.000 kg

### C34_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### C35

- **Links**: 
- **Total mass**: 0.000 kg

### C35_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### C36

- **Links**: 
- **Total mass**: 0.000 kg

### C36_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### C37

- **Links**: 
- **Total mass**: 0.000 kg

### C37_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### C38

- **Links**: 
- **Total mass**: 0.000 kg

### C38_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### C39

- **Links**: 
- **Total mass**: 0.000 kg

### C39_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### C4

- **Links**: 
- **Total mass**: 0.000 kg

### C40

- **Links**: 
- **Total mass**: 0.000 kg

### C40_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### C41

- **Links**: 
- **Total mass**: 0.000 kg

### C41_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### C4_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### C5

- **Links**: 
- **Total mass**: 0.000 kg

### C5_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### C6

- **Links**: 
- **Total mass**: 0.000 kg

### C67

- **Links**: 
- **Total mass**: 0.000 kg

### C67_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### C68

- **Links**: 
- **Total mass**: 0.000 kg

### C68_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### C6_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### C7

- **Links**: 
- **Total mass**: 0.000 kg

### C70

- **Links**: 
- **Total mass**: 0.000 kg

### C70_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### C71

- **Links**: 
- **Total mass**: 0.000 kg

### C71_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### C72

- **Links**: 
- **Total mass**: 0.000 kg

### C72_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### C73

- **Links**: 
- **Total mass**: 0.000 kg

### C73_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### C7_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### C8

- **Links**: 
- **Total mass**: 0.000 kg

### C8_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### C9

- **Links**: 
- **Total mass**: 0.000 kg

### C9_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### CONN_TH_DB125_2_54_5P_GN

- **Links**: 
- **Total mass**: 0.000 kg

### CONN_TH_DB125_2_54_5P_GN_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### CONN_TH_DB125_2_54_6P_GN

- **Links**: 
- **Total mass**: 0.000 kg

### CONN_TH_DB125_2_54_6P_GN_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### D1

- **Links**: 
- **Total mass**: 0.000 kg

### D1_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### D2

- **Links**: 
- **Total mass**: 0.000 kg

### D2_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### D3

- **Links**: 
- **Total mass**: 0.000 kg

### D3_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### D4

- **Links**: 
- **Total mass**: 0.000 kg

### D4_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### Enter1

- **Links**: 
- **Total mass**: 0.000 kg

### Enter1_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### F1

- **Links**: 
- **Total mass**: 0.000 kg

### F1_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### F2

- **Links**: 
- **Total mass**: 0.000 kg

### F2_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### Header_2_0mm_1pin

- **Links**: 
- **Total mass**: 0.000 kg

### Header_2_0mm_1pin_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### J1

- **Links**: 
- **Total mass**: 0.000 kg

### J1_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### J2

- **Links**: 
- **Total mass**: 0.000 kg

### J2_54MM_5P

- **Links**: 
- **Total mass**: 0.000 kg

### J2_54MM_5P_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### J2_54MM_6P

- **Links**: 
- **Total mass**: 0.000 kg

### J2_54MM_6P_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### J2_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### J3

- **Links**: 
- **Total mass**: 0.000 kg

### J3_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### L1

- **Links**: 
- **Total mass**: 0.000 kg

### L1_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### Menu1

- **Links**: 
- **Total mass**: 0.000 kg

### Menu1_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### Mid_Body

- **Links**: 
- **Total mass**: 0.000 kg

### Mid_Body_2

- **Links**: 
- **Total mass**: 0.000 kg

### Mid_Body_2_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### Mid_Body_3

- **Links**: 
- **Total mass**: 0.000 kg

### Mid_Body_3_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### Mid_Body_4

- **Links**: 
- **Total mass**: 0.000 kg

### Mid_Body_4_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### Mid_Body_5_1

- **Links**: 
- **Total mass**: 0.000 kg

### Mid_Body_5_1_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### Mid_Body_6_1

- **Links**: 
- **Total mass**: 0.000 kg

### Mid_Body_6_1_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### Mid_Body_7

- **Links**: 
- **Total mass**: 0.000 kg

### Mid_Body_7_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### Mid_Body_8

- **Links**: 
- **Total mass**: 0.000 kg

### Mid_Body_8_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### Mid_Body_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### Next1

- **Links**: 
- **Total mass**: 0.000 kg

### Next1_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### OLED1

- **Links**: 
- **Total mass**: 0.000 kg

### OLED1_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### Q1

- **Links**: 
- **Total mass**: 0.000 kg

### Q1_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### Q2

- **Links**: 
- **Total mass**: 0.000 kg

### Q2_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### Q3

- **Links**: 
- **Total mass**: 0.000 kg

### Q3_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### Q4

- **Links**: 
- **Total mass**: 0.000 kg

### Q4_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### R1

- **Links**: 
- **Total mass**: 0.000 kg

### R10

- **Links**: 
- **Total mass**: 0.000 kg

### R10_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### R11

- **Links**: 
- **Total mass**: 0.000 kg

### R11_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### R13

- **Links**: 
- **Total mass**: 0.000 kg

### R13_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### R14

- **Links**: 
- **Total mass**: 0.000 kg

### R14_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### R16

- **Links**: 
- **Total mass**: 0.000 kg

### R16_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### R17

- **Links**: 
- **Total mass**: 0.000 kg

### R17_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### R18

- **Links**: 
- **Total mass**: 0.000 kg

### R18_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### R19

- **Links**: 
- **Total mass**: 0.000 kg

### R19_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### R1_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### R2

- **Links**: 
- **Total mass**: 0.000 kg

### R20

- **Links**: 
- **Total mass**: 0.000 kg

### R20_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### R21

- **Links**: 
- **Total mass**: 0.000 kg

### R21_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### R22

- **Links**: 
- **Total mass**: 0.000 kg

### R22_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### R23

- **Links**: 
- **Total mass**: 0.000 kg

### R23_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### R24

- **Links**: 
- **Total mass**: 0.000 kg

### R24_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### R25

- **Links**: 
- **Total mass**: 0.000 kg

### R25_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### R26

- **Links**: 
- **Total mass**: 0.000 kg

### R26_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### R27

- **Links**: 
- **Total mass**: 0.000 kg

### R27_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### R28

- **Links**: 
- **Total mass**: 0.000 kg

### R28_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### R29

- **Links**: 
- **Total mass**: 0.000 kg

### R29_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### R2_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### R3

- **Links**: 
- **Total mass**: 0.000 kg

### R30

- **Links**: 
- **Total mass**: 0.000 kg

### R30_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### R3_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### R4

- **Links**: 
- **Total mass**: 0.000 kg

### R4_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### R5

- **Links**: 
- **Total mass**: 0.000 kg

### R5_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### R6

- **Links**: 
- **Total mass**: 0.000 kg

### R6_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### R7

- **Links**: 
- **Total mass**: 0.000 kg

### R7_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### R8

- **Links**: 
- **Total mass**: 0.000 kg

### R8_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### R9

- **Links**: 
- **Total mass**: 0.000 kg

### R9_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### RXX1

- **Links**: 
- **Total mass**: 0.000 kg

### RXX1_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### RXX2

- **Links**: 
- **Total mass**: 0.000 kg

### RXX2_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### R_CAN

- **Links**: 
- **Total mass**: 0.000 kg

### R_CAN_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### SOP4

- **Links**: 
- **Total mass**: 0.000 kg

### SOP4_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### SW1

- **Links**: 
- **Total mass**: 0.000 kg

### SW1_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### Terminal

- **Links**: 
- **Total mass**: 0.000 kg

### Terminal_10

- **Links**: 
- **Total mass**: 0.000 kg

### Terminal_10_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### Terminal_11

- **Links**: 
- **Total mass**: 0.000 kg

### Terminal_11_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### Terminal_12

- **Links**: 
- **Total mass**: 0.000 kg

### Terminal_12_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### Terminal_13

- **Links**: 
- **Total mass**: 0.000 kg

### Terminal_13_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### Terminal_14

- **Links**: 
- **Total mass**: 0.000 kg

### Terminal_14_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### Terminal_15

- **Links**: 
- **Total mass**: 0.000 kg

### Terminal_15_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### Terminal_2

- **Links**: 
- **Total mass**: 0.000 kg

### Terminal_2_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### Terminal_3

- **Links**: 
- **Total mass**: 0.000 kg

### Terminal_3_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### Terminal_4

- **Links**: 
- **Total mass**: 0.000 kg

### Terminal_4_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### Terminal_5

- **Links**: 
- **Total mass**: 0.000 kg

### Terminal_5_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### Terminal_6

- **Links**: 
- **Total mass**: 0.000 kg

### Terminal_6_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### Terminal_7

- **Links**: 
- **Total mass**: 0.000 kg

### Terminal_7_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### Terminal_8

- **Links**: 
- **Total mass**: 0.000 kg

### Terminal_8_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### Terminal_9

- **Links**: 
- **Total mass**: 0.000 kg

### Terminal_9_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### Terminal_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### U1

- **Links**: 
- **Total mass**: 0.000 kg

### U10

- **Links**: 
- **Total mass**: 0.000 kg

### U10_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### U11

- **Links**: 
- **Total mass**: 0.000 kg

### U11_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### U13

- **Links**: 
- **Total mass**: 0.000 kg

### U13_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### U14

- **Links**: 
- **Total mass**: 0.000 kg

### U14_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### U15

- **Links**: 
- **Total mass**: 0.000 kg

### U15_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### U1_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### U2

- **Links**: 
- **Total mass**: 0.000 kg

### U2_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### U3

- **Links**: 
- **Total mass**: 0.000 kg

### U3_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### U4

- **Links**: 
- **Total mass**: 0.000 kg

### U4_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### U5

- **Links**: 
- **Total mass**: 0.000 kg

### U5_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### U6

- **Links**: 
- **Total mass**: 0.000 kg

### U6_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### U7

- **Links**: 
- **Total mass**: 0.000 kg

### U7_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### U8

- **Links**: 
- **Total mass**: 0.000 kg

### U8_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### U9

- **Links**: 
- **Total mass**: 0.000 kg

### U9_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### User_Library_LED_0603_R

- **Links**: 
- **Total mass**: 0.000 kg

### User_Library_LED_0603_R_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### X1

- **Links**: 
- **Total mass**: 0.000 kg

### X1_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### base_link

- **Links**: 
- **Total mass**: 0.000 kg

### c1210

- **Links**: 
- **Total mass**: 0.000 kg

### c1210_Mirror

- **Links**: 
- **Total mass**: 0.000 kg

### left_motor

- **Links**: 
- **Total mass**: 0.000 kg

### lidar_link

- **Links**: 00_LD19_TOF_WAIFA
- **Total mass**: 0.110 kg

### right_motor

- **Links**: 
- **Total mass**: 0.000 kg

### rusty

- **Links**: base_link, left_wheel_link, right_wheel_link, imu_link
- **Total mass**: 2.210 kg

## Quick Start (ROS 2)

```bash
# 1. Copy package to your ROS 2 workspace
cp -r rusty_description ~/ros2_ws/src/

# 2. Build
cd ~/ros2_ws
colcon build --packages-select rusty_description
source install/setup.bash

# 3. Visualize in RViz2
ros2 launch rusty_description display_rusty.launch.xml

# 4. Validate URDF structure
check_urdf install/rusty_description/share/rusty_description/urdf/rusty.urdf

# 5. Print kinematic tree
urdf_to_graphviz install/rusty_description/share/rusty_description/urdf/rusty.urdf
```

**Joint control**: The launch file includes `joint_state_publisher_gui` â€”
use the sliders to move revolute/prismatic joints in RViz2.

**Topic inspection**:
```bash
# See published joint states
ros2 topic echo /joint_states

# See robot description parameter
ros2 param get /robot_state_publisher robot_description
```

## Files

| Path | Description |
|------|-------------|
| `urdf/rusty.urdf.xacro` | Top-level xacro (entry point) |
| `urdf/rusty.urdf` | Flat URDF (for validation) |
| `urdf/materials.urdf` | Shared material definitions |
| `urdf/wheels.urdf` | Parameterized wheel link and joint macros |
| `urdf/assemblies/` | Per-assembly xacro macros |
| `meshes/` | Visual (OBJ) and collision (STL) meshes |
| `launch/display_rusty.launch.xml` | Launch robot_state_publisher, joint_state_publisher_gui, and RViz2 |
| `config/joint_state.yaml` | Joint state publisher config |
| `robot_data.yaml` | Supplementary data (beyond URDF) |
| `docs/transforms.md` | Transformation matrices (KaTeX) |

## Customizing

Assemblies tagged `!dummy_` are designed to be swapped out. To replace one:

1. Create your replacement as a xacro macro with the same interface
2. Place it in `urdf/assemblies/`
3. Update the `<xacro:include>` in `urdf/rusty.urdf.xacro`
4. Update meshes in `meshes/<your_assembly>/`

The xacro prefix system (`${prefix}`) ensures link names stay unique
when multiple instances of the same assembly are used.

---
*Generated by Fusion URDF/XACRO Exporter v3.0.0*