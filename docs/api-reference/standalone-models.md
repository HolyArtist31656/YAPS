---
description: Models and checks that you run yourself. SimWorld does not use them.
icon: flask
---

# Standalone models

The classes on this page are for your own experiments. Create one, give it inputs in every loop, and use the result.

{% hint style="warning" %}
**`SimWorld` does not run the models on this page.** Creating one does not change a running simulation. The few exceptions say so.
{% endhint %}

## Sensor models

**Package:** `yaps.core.sensors`

* **`AprilTagCameraModel`**: Projects a tag into a camera image, with lens distortion. It rejects images that are too blurred. Cameras: `LIMELIGHT_FOUR` and `PHOTON_GLOBAL_SHUTTER`.
* **`RaycastTimeOfFlightModel`**: Distance along a ray to a box, as from a CANrange or a LiDAR. Call `castAgainstBox(...)`.
* **`VisualInertialOdometryModel`**: Position tracking as from a QuestNav. It drifts with distance and loses tracking after a hard hit, until you call `relocalize()`.

## Game piece and climber models

**Package:** `yaps.core.gamepiece`

* **`HuntCrossleyContactModel`**: Force between a soft ball and a surface. Call `computeContactForce(...)`.
* **`CompliantIntakeRollerModel`**: How hard a soft roller pulls a game piece in, and the torque that this costs. Call `evaluate(...)`.
* **`UnilateralClimberCableModel`**: A winch cable that can pull but not push. Call `evaluate(...)`.

## Drivetrain and electrical models

**Packages:** `yaps.core.drivetrain`, `yaps.core.electrical` and `yaps.core.bus`

* **`DynamicLugreTireModel`**: Tire friction that builds up over a short distance, instead of at once.
* **`ThermalCircuitBreaker`**: A breaker that heats up and trips. Start with `mainBreaker()` or `branchBreaker(amps)`, and call `step(...)`.
* **`WireGauge`**: Resistance of a copper wire by gauge, length and temperature.
* **`DeterministicCanBus`**: Order and delay of CAN frames. A world has one, from `getCanBus()`, but sends nothing through it.

A world does use `LeadAcidBatteryModel`, `BrushlessMotorThermalModel`, `AnisotropicFrictionCircleTireModel` and `WeightTransferModel`. You can also run them on their own.

## Ball flight models

**Package:** `yaps.core.aerodynamics`

* **`ProjectileAerodynamicsModel`**: Flight with drag, spin and buoyancy. Its lift levels off at high spin, as in measurements. `stepRk4(state, seconds)` returns the next state. A world uses it for `launchProjectile(...)`, but not for game pieces.
* **`ProjectileAerodynamicsPreset`**: `FUEL_SPHERE`, `FOAM_SPHERE` and `LIGHTWEIGHT_HOLLOW_SPHERE`.
* **`MorrisonDragModel`**: Drag coefficient of a sphere at any speed.

```java
ProjectileAerodynamicsModel model =
    new ProjectileAerodynamicsModel(ProjectileAerodynamicsPreset.FUEL_SPHERE);
ProjectileFlightState state =
    new ProjectileFlightState(
        new AerodynamicVector(0.0, 0.0, 1.0), // position in m
        new AerodynamicVector(8.0, 0.0, 6.0), // velocity in m/s
        new AerodynamicVector(0.0, -80.0, 0.0)); // backspin in rad/s
while (state.positionMeters().z() > 0.0) {
  state = model.stepRk4(state, 0.002);
}
double range = state.positionMeters().x();
```

## Checks for logs and CI

**Package:** `yaps.core.verification`

[How do I compare simulation with a robot log and run in CI?](../documentation/how-to/sim-to-real-parity.md) shows how to use them.

### SysIdFeedforwardFitter

* **`fitFeedforward(List<Sample>)`** (`FeedforwardFit`): Finds `kS`, `kV` and `kA` from at least 5 samples in time order.
* **`Sample(timestampSeconds, voltageVolts, velocityUnitsPerSecond)`**: One measurement. The gains use the same unit of velocity.
* **`FeedforwardFit`**: `kSVolts()`, `kVVoltsPerUnitVelocity()`, `kAVoltsPerUnitAcceleration()`, `rmseVolts()`, `rSquared()` and `sampleCount()`.

### TelemetryParityEvaluator

* **`evaluate(double[] simulated, double[] hardware, double maxAllowedRmse, double maxAllowedPeakError)`** (`ParityReport`): Compares two arrays.
* **`ParityReport`**: `rmse()`, `maxAbsError()`, `meanBias()` and `withinTolerance()`.

### ElectricalDeterminismCheck

* **`runDutyCycleProfile(RobotSimConfig, Time)`** (`DutyCycleProfileResult`): Runs a fixed pattern through the battery, motor and IMU of the robot.
* **`DutyCycleProfileResult`**: `stepCount()`, `finalBatteryVoltageVolts()`, `finalMotorTemperatureCelsius()`, and `digest()`, a hash of all values on the way.

## MJCF builders

These write MJCF text for experiments outside of a `SimWorld`. Load it with `NativePhysicsBridge`.

* **`yaps.core.gamepiece.DeformableGamePieceMjcfBuilder`**: A soft ball that deforms. Options: `withMaterialPreset(...)`, `withGeometry(...)` and `withGridResolution(...)`.
* **`yaps.core.scene.ArticulatedMechanismMjcfBuilder`**: A chassis with an elevator, a turret or an arm. Options: `withChassis(...)`, `withTendonElevator(...)`, `withTurret(...)` and `withPivotingArm(...)`. `buildRobotModel()` returns a [`RobotModel`](robot-model.md#from-the-mechanism-builder) for a world, and `buildMjcf()` a complete scene.

Both end with `buildMjcf()`.

## Direct access to MuJoCo

**Package:** `yaps.core.nativebridge`

* **`NativePhysicsBridge`**: Loads MJCF, steps it and reads bodies. `copyBodyState(int, double[])` fills an array of `13` numbers without creating objects: position XYZ, quaternion WXYZ, linear velocity XYZ and angular velocity XYZ.
* **`PhysicsKernelConfig`**: Time step, gravity, memory, threads and seed for `NativePhysicsBridge.open(...)`. Each `with` method returns a changed copy, so use the returned object.
* **`NativeLibraryLoader`**: Looks for the library in `-Dyaps.native.library`, in the environment variable `YAPS_NATIVE_LIBRARY`, and in `java.library.path`.
