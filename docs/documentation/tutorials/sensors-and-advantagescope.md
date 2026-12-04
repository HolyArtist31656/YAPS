# 3D sensors and AdvantageScope

Good robot code handles noisy sensors, motion blur, and alliance coordinate flips. `yaps.core.sensors` simulates these effects deterministically from fixed seeds.

## Available sensor models

* **`BodyFrameImuModel`**: Rotates true 3D gravity into the tilted chassis frame using quaternions, adds deterministic white noise and gyro bias walk, and ships presets for Pigeon 2.0, navX-MXP, and SystemCore IMU.
* **`AprilTagCameraModel`**: Projects 3D tags with Brown-Conrady radial and tangential distortion, rejects tags when shutter blur exceeds the pixel limit, and scales pose uncertainty with range.
* **`RaycastTimeOfFlightModel`**: Casts 3D rays against axis-aligned obstacles for CANrange and LiDAR distance measurements.
* **`VisualInertialOdometryModel`**: Models QuestNav-style distance drift and high-shock tracking dropout until `relocalize()` is called.
* **`AdvantageScopePoseBridge`**: Converts Blue-origin NWU poses into AdvantageScope Center-origin or 180-degree Red-alliance frames.

## Complete AdvantageScope bridge example

```java
package first.robot;

import yaps.core.sensors.AdvantageScopePoseBridge;

public final class TelemetryBridgeExample {
  private TelemetryBridgeExample() {}

  public static double[] toAdvantageScopeCenterArray(final double xMeters, final double yMeters) {
    AdvantageScopePoseBridge bridge = new AdvantageScopePoseBridge(16.54, 8.21);
    AdvantageScopePoseBridge.TelemetryPose bluePose =
        new AdvantageScopePoseBridge.TelemetryPose(xMeters, yMeters, 0.5, 1.0, 0.0, 0.0, 0.0);
    return bridge.toCenterOrigin(bluePose).toDoubleArray();
  }
}
```

**Check it:** Passing field center `(8.27, 4.105)` returns `[0.0, 0.0, 0.5, 1.0, 0.0, 0.0, 0.0]`.
