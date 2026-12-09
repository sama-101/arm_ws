# Kinematics of the 4-DOF arm

## Dimensions (Lab 3)
| Symbol | Part | Length (m) |
|---|---|---|
| h | Base | 0.071 |
| L1 | First link | 0.10 |
| L2 | Second link | 0.128 |
| L3 | Third link | 0.07 |
| Le | End effector | 0.11 |

Joint 1 rotates about the vertical axis. Joints 2, 3 and 4 are parallel and bend the arm in one
vertical plane. All angles are zero when the arm points straight up.

## DH parameters
Standard convention, T = Rz(θ) Tz(d) Tx(a) Rx(α).

| i | θ | d | a | α |
|---|---|---|---|---|
| 1 | q1 | h + L1 | 0 | -90° |
| 2 | q2 - 90° | 0 | L2 | 0 |
| 3 | q3 | 0 | L3 | 0 |
| 4 | q4 | 0 | Le | 0 |

The tool length is included in row 4, so the extra tool transform T4E is the identity.

## Forward kinematics
T = T01 T12 T23 T34. Its last column simplifies to:

    r = L2 sin(q2) + L3 sin(q2+q3) + Le sin(q2+q3+q4)
    x = r cos(q1)
    y = r sin(q1)
    z = h + L1 + L2 cos(q2) + L3 cos(q2+q3) + Le cos(q2+q3+q4)

Check: with all angles zero, x = y = 0 and z = h + L1 + L2 + L3 + Le = 0.479 m.

## Inverse kinematics (geometric decomposition)
Given the target (x, y, z):

1. **Base:** q1 = atan2(y, x) and r = sqrt(x² + y²). If |q1| exceeds the joint limit, turn the
   base by 180° and use -r (the arm reaches backwards).
2. **Tool pitch:** 4 joints and 3 position values leave one free choice, φ = q2+q3+q4. The code
   starts with the tool pointing down (φ = ±180°) and moves away in 1° steps until a solution
   satisfies every constraint.
3. **Wrist:** rw = r - Le sin(φ), zw = z - h - L1 - Le cos(φ).
4. **Elbow (law of cosines):** cos(q3) = (rw² + zw² - L2² - L3²) / (2 L2 L3).
   If |cos(q3)| > 1 there is no solution for this pitch.
5. **Shoulder:** q2 = atan2(rw, zw) - atan2(L3 sin(q3), L2 + L3 cos(q3)).
6. **Wrist angle:** q4 = φ - q2 - q3.

## Multiple solutions, limits and singularities
* Both signs of q3 are tried, elbow-up first.
* Every joint must stay within ±90° (servo range).
* The elbow and wrist must stay above the working plane.
* Elbow singularity: solutions with |q3| < 0.05 rad (arm nearly straight) are rejected.
* Base-axis singularity: if x = y = 0 any q1 works, so q1 = 0 is used.
* If no pitch gives a valid solution, the goal is aborted with success = false.
