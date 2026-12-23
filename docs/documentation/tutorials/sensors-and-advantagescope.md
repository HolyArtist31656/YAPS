# 3D sensors and AdvantageScope

Robot code needs to handle tilted gravity on ramps, camera motion blur, and structured 3D telemetry. `yaps.core.sensors` simulates sensor noise deterministically from fixed seeds, and `yaps.adapters.wpilib.YapsAdvantageScopeTelemetry` publishes native `Pose3d.struct` topics to AdvantageScope v27.

## Available sensor models

`YapsWorld` runs only the IMU model for you. The other three are standalone: create one, pass it the robot pose or a target each loop, and use its result.

* **`BodyFrameImuModel`**: Rotates true 3D gravity into the tilted chassis frame using quaternions, adds seeded white noise and gyro bias walk, and ships presets for `PIGEON_TWO`, `NAVX_MXP`, and `SYSTEMCORE_IMU`.
* **`AprilTagCameraModel`**: Projects 3D tags with Brown-Conrady distortion, rejects frames when shutter blur exceeds the pixel threshold, and scales pose covariance with distance.
* **`RaycastTimeOfFlightModel`**: Casts 3D rays against axis-aligned obstacles for CANrange and LiDAR distance readings.
* **`VisualInertialOdometryModel`**: Models QuestNav-style distance drift and high-shock tracking dropout until `relocalize()` is called.

## AdvantageScope v27 `Pose3d.struct` telemetry

AdvantageScope v27 requires WPILib `Pose3d.struct` and `Pose3d[].struct` topics instead of legacy `double[]` numeric arrays. [`YapsAdvantageScopeTelemetry`](../../api-reference/runtime-and-adapters.md) handles three details automatically:

* **Floor-aligned robot height**: Lowers published robot poses by the height of the robot origin above the carpet (`0.150 m` for the built-in chassis), so CAD models rest flush on the carpet (`z = 0.0`) on flat ground and tilt accurately over 3D Bump ramps.
* **Coordinate-frame matching**: Publishes Blue-origin NWU topics (`RobotPoseBlueOrigin`, `NpcRobotPosesBlueOrigin`, `GamePiecesBlueOrigin`, `FlexingFieldPanelsBlueOrigin`) for Blue-origin season fields, or Center-origin topics for WPILib 2027 Evergreen fields.
* **Compact `.wpilog` striding**: Calling `.withBlueOriginCompact(7)` (or `.withCenterOriginCompact(7)`) omits duplicate coordinate-frame topics and publishes large 504-ball arrays every 7th tick (`140 ms`), keeping a full 160-second match log under `75 MiB`.

## Moving parts of a custom robot

For a [custom robot](../../api-reference/runtime-and-adapters.md#custom-robots), `publish(...)` also sends `RobotComponentPoses`. [`SimWorld`](../../api-reference/sim-world.md#telemetry-topics) sends it too, from `TelemetryVerbosity.MID` up. It holds one pose per mechanism body, relative to the robot. In AdvantageScope's 3D Field tab, drag `RobotComponentPoses` onto the robot and choose **Component**.

* **Order**: Pose `i` moves `model_i.glb`. The poses follow the order of the bodies in the MJCF. If the AdvantageScope model has another order, or no component for some bodies, list the bodies with `RobotModel.withComponentBodies("elevator", "arm")`.
* **Zero position**: AdvantageScope puts the zeroed component at the pose it receives. `zeroedPosition` and `zeroedRotations` in `config.json` therefore have to move each component so that the frame of its MJCF body lines up with the robot frame.

## Complete AdvantageScope publisher example

```java
package first.robot;

import org.wpilib.networktables.NetworkTableInstance;
import yaps.adapters.wpilib.YapsAdvantageScopeTelemetry;
import yaps.core.runtime.YapsWorld;
import yaps.core.runtime.YapsWorldSnapshot;

public final class ArenaTelemetryExample {
  private ArenaTelemetryExample() {}

  public static void publishMatchTick(
      final YapsAdvantageScopeTelemetry telemetry,
      final YapsWorld arenaWorld,
      final YapsWorldSnapshot snapshot) {
    telemetry.publishArena(arenaWorld, snapshot);
  }

  public static YapsAdvantageScopeTelemetry createCompactPublisher() {
    return YapsAdvantageScopeTelemetry.create(NetworkTableInstance.getDefault(), "YAPS")
        .withBlueOriginCompact(7);
  }
}
```

**Check it:** In AdvantageScope v27, dragging `NT:/YAPS/RobotPoseBlueOrigin`, `NT:/YAPS/NpcRobotPosesBlueOrigin`, and `NT:/YAPS/GamePiecesBlueOrigin` onto the 3D Field tab renders all 6 robots and active game pieces in the same coordinate frame.
