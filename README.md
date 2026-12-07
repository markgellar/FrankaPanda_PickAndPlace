# Supervised Pick-and-Place with a 7-DOF Franka Panda

Plan-then-execute block stacking on a physical Franka Emika Panda arm: AprilTag perception, Jacobian-based inverse kinematics, and step-by-step verification with safe stops. Built by a team of four for MEAM 5200 (Introduction to Robotics) at the University of Pennsylvania, Fall 2026. Developed in Gazebo, then tested on hardware.

![Demo](media/Static_Blocks_Sim.gif)

*Autonomous static block stacking in Gazebo simulation.*

> **About the code:** this is a course project, so the source code is not public, in line with the course's academic integrity policy. I'm happy to walk through the implementation.

---

## The challenge

- Detect static blocks (and blocks on a rotating turntable) using AprilTags seen by a wrist-mounted camera
- Pick them and stack them as high as possible on a goal platform within a 3-minute match
- Hard constraint: no part of the arm may go below a 0.200 m keep-out plane
- Run safely on shared lab hardware, where an unsafe motion ends the match

## System overview

![Architecture](media/architecture.png)

```
Scan pose → Detect blocks → Transform to base frame → Filter with priors
        → Plan full IK sequence → Operator go/no-go → Execute step
        → Verify (arrival / grasp / placement) → next block, or safe stop
```

## Inverse kinematics

- **Method:** iterative Jacobian pseudo-inverse IK, [with a null-space secondary task that keeps joints near the middle of their range]
- **Planning before motion:** IK is solved for all 6 waypoints (approach, grasp, lift, transfer, place, retreat) before the arm moves. Each waypoint is seeded from the previous solution so consecutive configurations stay close together.
- **Grasp search:** cubes have 4 symmetric top-down grasp yaws, rectangles 2. If the full sequence is infeasible for one yaw, the planner tries the next.
- **Validation:** every solution is rejected if it violates joint limits, ends up more than 5 mm / 0.07 rad from the target (checked with forward kinematics), or falls below the keep-out plane.

Update rule:

```
dq = alpha * J⁺(q) * e  +  (I − J⁺J) * dq_secondary
```

## Perception

- Block poses are chained into the robot base frame: `T_base_block = T_base_ee(q) · T_ee_camera · T_camera_block`
- Hardware detections are noisy, especially in orientation. Detections are filtered with environmental priors: platform bounds, valid stack heights, and horizontal-only block orientations.

## Verification and safety

| Check | How | On failure |
|---|---|---|
| Arrival | Measured joints vs commanded (0.06 rad tolerance) | Stop |
| Grasp | Gripper finger width matches a 50 mm block | Stop before transport |
| Placement | Re-detect the block and compare to expected pose (XY/Z mm thresholds) | Stop |
| Time | Reserve 25 s before the end of the match | No new pick started |

Development was staged (read-only detect → plan → scan → supervised pick → autonomous), with operator confirmation gates and a hardware arming check before any motion on the real robot.


## Tech

Python · ROS · Gazebo · NumPy · AprilTags · Franka Panda
