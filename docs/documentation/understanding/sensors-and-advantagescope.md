---
description: >-
  Which sensors YAPS simulates, what the origin of a pose is, and which setting
  AdvantageScope needs.
icon: satellite-dish
---

# Simulated sensors and AdvantageScope frames

A pose is only useful if you know where zero is, and which way X points. This page explains the origins that YAPS can use, and the sensors it simulates.

## Field origins

YAPS calculates everything from the blue corner, and field packs are measured from there. Your robot code and the topics use the origin of `withFieldOrigin(...)`, and YAPS converts between the two. These two match a setting of AdvantageScope:

<figure><img src="../.gitbook/assets/yaps-field-origins.svg" alt="Top view of the field with the blue wall on the left and the red wall on the right. FieldOrigin.BLUE is the lower left corner, with plus X to the right toward the red wall and plus Y up. FieldOrigin.CENTER_RED is the middle of the carpet, with plus X to the left toward the blue wall and plus Y down. A robot at 12.3, 6.0 from BLUE is at minus 4.0, minus 2.0 from CENTER_RED."><figcaption><p>The zero point moves, and X and Y point the other way.</p></figcaption></figure>

* **`FieldOrigin.BLUE`**: The corner at the right end of the blue wall, seen from the drivers. X points to the red wall. WPILib used this origin up to 2026. Topics end in `BlueOrigin`.
* **`FieldOrigin.CENTER_RED`**: The middle of the carpet. X points to the blue wall. WPILib 2027 uses this origin, and it is the default. Topics end in `CenterRed`.

There is also a third one, which matches no setting of AdvantageScope:

* **`FieldOrigin.CENTER`**: The middle of the carpet, but X points to the red wall as with `BLUE`. Topics have no ending.

Z always points up. If you look along X, Y points to your left. This order is also called **NWU**, for north, west, up.

## Match the setting in AdvantageScope

AdvantageScope 27 picks an origin for each field. For the 2026 field REBUILT, this is the blue wall, so you have to change it to match the default of YAPS. From the 2027 season on, it is Center/Red.

If a robot appears in the wrong place, open the settings of AdvantageScope and set **Coordinate System**:

* **Blue Wall** for `FieldOrigin.BLUE`.
* **Center/Red** for `FieldOrigin.CENTER_RED`. This is the default of YAPS. On the 2026 field, you always have to choose it yourself.

Do not use `FieldOrigin.CENTER` with Center/Red. A robot would appear turned by 180 degrees around the middle of the field.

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

For a [custom robot](../how-to/load-a-custom-cad-robot.md), YAPS also publishes `RobotComponentPoses`. It holds one pose per moving part, relative to the robot and not to the field. That is why its name never has an ending, and `withFieldOrigin(...)` does not change it.
