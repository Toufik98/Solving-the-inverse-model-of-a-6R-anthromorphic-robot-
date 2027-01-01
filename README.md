# Inverse kinematics of a Stäubli RX90 arm

[Version française](README.fr.md)

A MATLAB function that computes the joint angles of a six-axis arm from the position and orientation wanted for the tool.
It finds up to eight solutions by geometry, then picks one by comparing them with the current angles.

**Two functions it calls, `RX90data` and `TH`, are missing from this repository.** It cannot run without them.

Robotics lab, Sorbonne Université, November 2020. Individual work: program and report.
The case study lets you move the arm and see the eight poses: [English](https://tferhat.com/me/en/projects/bras-rx90) · [French](https://tferhat.com/me/fr/projets/bras-rx90).

## What the code does

Everything is in `Toufik_Ferhat_IK_RX90.m`.

1. Find the wrist, the point where the last three axes meet.
2. Compute the first three angles, which place the wrist: two options for the shoulder, two for the elbow.
3. Compute the last three angles, which orient the tool: two options for the wrist. That makes eight.
4. Return the solution with the smallest difference from the current angles.

## Running it

You need MATLAB and the two missing functions:

- `[L2, L3, L6, dh] = RX90data`: the arm lengths and the Denavit-Hartenberg table, one row per joint.
- `TH(theta, dh_row)`: the 4×4 transformation matrix of one joint.

Then, with the pose used in the report (in metres):

```matlab
p   = [0.5; 0.4; 0.6];     % tool position, column
R   = diag([-1 -1 1]);     % tool orientation
q_k = zeros(1, 6);         % current angles in radians, row
q   = Toufik_Ferhat_IK_RX90(p, R, q_k)
```

MATLAB was not available when this README was written (January 2027). This example was not run, and the issues below come from reading the code.

## Known issues

- Line 18: the reach check always says yes. MATLAB reads `a < d < b` as `(a < d) < b`.
- Line 18: it also measures the wrong point. The wrist must be within reach, not the tool. With `w = norm(p4)`, the right test is `abs(L2 - L3) <= w && w <= L2 + L3`.
- Line 56: when the wrist is out of reach, the code therefore takes the square root of a negative number.
- Line 128: −180° and 180° are treated as far apart, although they are the same angle. The chosen solution is not always the closest.
- Line 128: `q_k` must be a row, but the function returns a column (line 141). Transpose the result before passing it back in.

Joint limits and obstacles are not taken into account.
