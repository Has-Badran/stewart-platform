
# Stewart Platform — Inverse Kinematics

## 1. Overview

MATLAB implementation of the inverse kinematics of a 6-DOF Stewart Platform, calculating the six actuator lengths from the platform position and orientation.

## 2. Mathematical Formulation

The inverse kinematics equation is:

\[
L_i = \left\| P + R B_i - A_i \right\|
\]

Where:

- \(L_i\): Length of actuator \(i\).
- \(P\): Position vector of the moving platform.
- \(R\): Rotation matrix of the moving platform.
- \(B_i\): Platform attachment point in local coordinates.
- \(A_i\): Base attachment point in global coordinates.

## 3. Platform Geometry

The current illustrative geometry uses:

| Parameter | Value |
|---|---:|
| Base radius (\(R_b\)) | 200 mm |
| Platform radius (\(R_a\)) | 120 mm |
| Number of actuators | 6 |

The base and platform attachment angles are defined in the MATLAB implementation.

## 4. Coordinate System and Rotation

The platform position is defined by:

\[
P = [x\ y\ z]^T
\]

The orientation is defined using three angles:

- \(\phi\): Rotation about Y-axis (pitch).
- \(\theta\): Rotation about X-axis (roll).
- \(\psi\): Rotation about Z-axis (yaw).

The rotation convention is:

\[
R = R_z(\psi)R_y(\phi)R_x(\theta)
\]

Angles are expressed in degrees.

## 5. MATLAB Files

| File | Description |
|---|---|
| `main_inverse_kinematics.m` | Main program |
| `inverseKinematics.m` | Inverse kinematics function |
| `Validation/test_inverse_kinematics.m` | Validation calculations |

## 6. Execution

Run `main_inverse_kinematics.m` in MATLAB to calculate and display the six actuator lengths.

## 7. Validation

The implementation is checked through:

- Matrix dimension verification.
- Independent calculation of actuator lengths.
- Comparison between the function outputs and independent calculations.

The validation script is located in the `Validation` folder.

## 8. Current Scope

This implementation covers inverse kinematics using illustrative platform geometry. Final platform dimensions and physical actuator constraints remain to be established.
