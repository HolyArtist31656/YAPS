---
description: >-
  Which sensors YAPS simulates, what the origin of a pose is, and which setting
  AdvantageScope needs.
icon: satellite-dish
---

# Simulated sensors and AdvantageScope frames

A pose is only useful if you know where zero is. This page explains the two origins that YAPS can use, and the sensors it simulates.

## Field origins

YAPS calculates everything from the blue corner. For telemetry, you can choose between two origins with `withFieldOrigin(...)`:

<figure><img src="../.gitbook/assets/yaps-field-origins.svg" alt="Top view of the field with the blue wall on the left and the red wall on the right. FieldOrigin.BLUE is the lower left corner, at the blue wall. FieldOrigin.CENTER is the middle of the carpet. Both have plus X to the right and plus Y up. A robot at 12.27, 6.00 from BLUE is at 4.00, 1.90 from CENTER."><figcaption><p>Both origins have the same directions. Only the zero point moves.</p></figcaption></figure>

* **`FieldOrigin.BLUE`**: The corner at the right end of the blue wall, seen from the drivers. This is the default. Topics end in `BlueOrigin`.
* **`FieldOrigin.CENTER`**: The middle of the carpet. Topics have no ending.

In both, X points to the red wall, Y points to the left of a robot that faces the red wall, and Z points up. This order is also called **NWU**, for north, west, up.

## Set AdvantageScope to the blue wall

AdvantageScope picks an origin for each field. Up to the 2026 season, this is the blue wall, and it matches YAPS. From 2027 on, it is **Center/Red**: the middle of the field, with X pointing away from the red wall.

`FieldOrigin.CENTER` is not the same as Center/Red. The zero point is equal, but X and Y point the other way. A robot would appear turned by 180 degrees around the middle of the field.

So keep the default, `FieldOrigin.BLUE`. If a robot appears in the wrong place, open the settings of AdvantageScope and set **Coordinate System** to **Blue Wall**.

## Heights start at the carpet

`getSimPose3d()` and all robot topics report a height of zero for a robot that stands on flat carpet. On a ramp, the height and the tilt change, and the 3D model follows.

## The IMU is simulated for you

An **IMU** measures rotation and acceleration. Teams often call it the gyro. YAPS simulates the one that you choose with `withImu(...)`, `PIGEON_TWO` by default. It adds noise and drift, and it feels gravity when the robot tilts.

Read it from `world.getSnapshot().imuSample()`, or plot the topics that start with `ImuGyro` and `ImuAccel` at `TelemetryVerbosity.HIGH`. The noise comes from the seed, so every run is the same.

## Other sensors run on their own

A `SimWorld` does not run these models. Create one yourself, give it the robot pose in every loop, and use its result:

* **`AprilTagCameraModel`**: What a camera sees, with lens distortion and motion blur.
* **`RaycastTimeOfFlightModel`**: Distance to a box, as from a CANrange or a LiDAR.
* **`VisualInertialOdometryModel`**: Position tracking as from a QuestNav, with drift.

They are described in [Standalone models](../../api-reference/standalone-models.md#sensor-models).

## Moving parts of a custom robot

For a [custom robot](../how-to/load-a-custom-cad-robot.md), YAPS also publishes `RobotComponentPoses`. It holds one pose per moving part, relative to the robot and not to the field. That is why it never ends in `BlueOrigin`.
