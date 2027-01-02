// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import java.util.Arrays;
import java.util.List;
import yaps.core.config.RobotSimulationConfig;
import yaps.core.drivetrain.AnisotropicFrictionCircleTireModel;
import yaps.core.drivetrain.TireForceResult;
import yaps.core.drivetrain.WeightTransferModel;
import yaps.core.electrical.BrushlessMotorThermalModel;
import yaps.core.electrical.MotorElectricalState;
import yaps.core.field.ArenaFieldConfig;
import yaps.core.sensors.BodyFrameImuModel;

/**
 * Drive force of one four-wheel swerve robot, computed wheel by wheel at the carpet.
 *
 * <p>Each wheel asks for a force from its velocity error, or from its motor voltage. The force is
 * limited by the friction ellipse at that wheel's share of the robot weight, and along the wheel
 * heading by what the motor can deliver. The four forces act at the contact points, so together
 * they also give the pitch, roll and yaw torque about the point where MuJoCo applies the wrench.
 *
 * <p>With velocity control the modules steer themselves along the target. With voltage control they
 * point where {@link #setModuleAngle} says.
 *
 * <p>Simplifications: modules steer instantly, wheels are held at the edge of grip rather than
 * spinning freely, and the wheelbase equals the track width. Forces stay horizontal on ramps.
 */
@SuppressWarnings("deprecation") // The engine still uses RobotSimulationConfig.
final class SwerveDriveModel implements DriveModel {

  private static final int WHEELS = 4;

  /** Chassis velocity loop gains and passive rolling losses, summed over all four wheels. */
  private static final double VELOCITY_GAIN = 420.0;

  private static final double YAW_RATE_GAIN = 140.0;
  private static final double ROLLING_LOSS = 18.0;
  private static final double YAW_LOSS = 8.0;
  private static final double OPEN_LOOP_YAW_LOSS = 12.0;

  /**
   * Time constant with which a steered wheel stops the robot from sliding sideways, as long as the
   * tire has grip. Long enough for the 1 ms and 2 ms physics steps, short next to a robot period.
   */
  private static final double SIDEWAYS_STOP_SECONDS = 0.02;

  /** A wheel grips fully up to the first clearance and not at all from the second. */
  private static final double FULL_GRIP_CLEARANCE_METERS = 0.005;

  private static final double LIFTED_CLEARANCE_METERS = 0.025;

  /** Below this target speed a module holds its last heading, as robot code does. */
  private static final double MIN_STEERING_SPEED_MPS = 0.01;

  private final WeightTransferModel weightTransfer;
  private final AnisotropicFrictionCircleTireModel tire;
  private final List<ArenaFieldConfig.FieldRamp> ramps;
  private final DriveChassis chassis;
  private final double metersPerRotorRadian;
  private final double forcePerNewtonMeter;
  private final double torqueConstant;
  private final double freeCurrentAmps;
  private final double ambientCelsius;
  private final double yawLeverSquaredSum;
  private final double sidewaysGain;
  private final double[] wheelX = new double[WHEELS];
  private final double[] wheelY = new double[WHEELS];

  /** Empty for a robot without an electrical model. */
  private final BrushlessMotorThermalModel[] motors;

  private final MotorElectricalState motorState = new MotorElectricalState();
  private final TireForceResult tireForce = new TireForceResult();
  private final double[] normalForces = new double[WHEELS];
  private final double[] headingX = new double[WHEELS];
  private final double[] headingY = new double[WHEELS];
  private final double[] rotorPositions = new double[WHEELS];
  private final double[] rotorVelocities = new double[WHEELS];
  private final double[] statorCurrents = new double[WHEELS];
  private final double[] volts = new double[WHEELS];
  private final double[] previewRotorVelocities = new double[WHEELS];
  private final double[] previewCommands = new double[WHEELS];

  // Module directions for voltage control, in the robot frame.
  private final double[] moduleCos = new double[WHEELS];
  private final double[] moduleSin = new double[WHEELS];

  /**
   * Whether any module was ever turned away from straight ahead. Until then voltage control gives
   * exactly the results it gave before modules could steer, without sideways grip.
   */
  private boolean modulesSteered;

  /** Scales the grip of all wheels, 1 for the carpet the wheel presets were measured on. */
  private double gripScale = 1.0;

  private boolean velocityControl;
  private double targetVx;
  private double targetVy;
  private double targetOmega;
  // Force of the previous step in the yaw frame. It sets the load transfer of the next step.
  private double previousForward;
  private double previousLeft;

  private double forceX;
  private double forceY;
  private double torqueX;
  private double torqueY;
  private double torqueZ;
  private double supplyCurrentAmps;
  private double peakWindingCelsius;

  /** Creates the drive of a built-in chassis. */
  SwerveDriveModel(
      final RobotSimulationConfig config,
      final List<ArenaFieldConfig.FieldRamp> ramps,
      final boolean electrical,
      final double ambientTemperatureCelsius) {
    this(config, DriveChassis.builtIn(config, false), ramps, electrical, ambientTemperatureCelsius);
  }

  SwerveDriveModel(
      final RobotSimulationConfig config,
      final DriveChassis chassis,
      final List<ArenaFieldConfig.FieldRamp> ramps,
      final boolean electrical,
      final double ambientTemperatureCelsius) {
    this.ramps = List.copyOf(ramps);
    double half = 0.5 * config.trackWidthMeters();
    double[] forward = {1.0, 1.0, -1.0, -1.0};
    double[] left = {1.0, -1.0, 1.0, -1.0};
    for (int i = 0; i < WHEELS; i++) {
      wheelX[i] = half * forward[i];
      wheelY[i] = half * left[i];
      headingX[i] = 1.0;
      moduleCos[i] = 1.0;
    }
    yawLeverSquaredSum = WHEELS * 2.0 * half * half;
    this.chassis = chassis;
    sidewaysGain = chassis.massKilograms() / (WHEELS * SIDEWAYS_STOP_SECONDS);
    weightTransfer =
        new WeightTransferModel(
            chassis.massKilograms(),
            chassis.centerOfMassHeightMeters(),
            config.trackWidthMeters(),
            config.trackWidthMeters(),
            BodyFrameImuModel.STANDARD_GRAVITY_MPS2);
    tire = new AnisotropicFrictionCircleTireModel(config.wheelPreset());
    metersPerRotorRadian = config.wheelRadiusMeters() / config.driveGearRatio();
    forcePerNewtonMeter = config.driveGearRatio() / config.wheelRadiusMeters();
    torqueConstant = config.driveMotorPreset().torqueConstantNmPerAmp();
    freeCurrentAmps = config.driveMotorPreset().freeCurrentAmps();
    // Robots without motors have no voltage input, so they hold their position until commanded.
    velocityControl = !electrical;
    ambientCelsius = ambientTemperatureCelsius;
    peakWindingCelsius = ambientTemperatureCelsius;
    motors = new BrushlessMotorThermalModel[electrical ? WHEELS : 0];
    Arrays.setAll(
        motors,
        i ->
            new BrushlessMotorThermalModel(
                config.driveMotorPreset(),
                config.driveStatorCurrentLimitAmps(),
                config.driveSupplyCurrentLimitAmps(),
                ambientTemperatureCelsius));
  }

  /** Tracks a world-frame chassis velocity. */
  void setVelocityTarget(final double vx, final double vy, final double omega) {
    velocityControl = true;
    targetVx = vx;
    targetVy = vy;
    targetOmega = omega;
  }

  @Override
  public int inputCount() {
    return WHEELS;
  }

  /** Drives with the voltages of {@link #setVoltage} along the {@link #setModuleAngle} angles. */
  @Override
  public void useOpenLoopVoltage() {
    velocityControl = false;
  }

  @Override
  public void setVoltage(final int wheel, final double voltage) {
    volts[wheel] = voltage;
  }

  /**
   * Points a module for voltage control. Velocity control ignores this angle.
   *
   * @param wheel module index
   * @param radians angle from robot forward, positive toward robot left
   */
  void setModuleAngle(final int wheel, final double radians) {
    moduleCos[wheel] = Math.cos(radians);
    moduleSin[wheel] = Math.sin(radians);
    modulesSteered |= radians != 0.0;
  }

  /** Scales how much force the tires can carry. Contacts inside MuJoCo do not change. */
  @Override
  public void setGripScale(final double scale) {
    gripScale = scale;
  }

  /** Forgets the load transfer after a teleport to rest. */
  @Override
  public void clearMotion() {
    previousForward = 0.0;
    previousLeft = 0.0;
    Arrays.fill(rotorVelocities, 0.0);
    Arrays.fill(statorCurrents, 0.0);
  }

  /**
   * Caches each module's instantaneous rotor velocity and unscaled motor command for the upcoming
   * substep without mutating headings, rotor angles, load transfer, or motor temperatures.
   *
   * @param state robot pose and velocity
   * @param onCarpet true when wheel height checks are skipped
   * @return {@code true} when this drive models motor electrical draw
   */
  @Override
  public boolean prepareElectricalPreview(final ChassisState state, final boolean onCarpet) {
    if (motors.length == 0) {
      return false;
    }
    double r00 = 1.0 - 2.0 * (state.qy * state.qy + state.qz * state.qz);
    double r10 = 2.0 * (state.qx * state.qy + state.qw * state.qz);
    double r20 = 2.0 * (state.qx * state.qz - state.qw * state.qy);
    double r01 = 2.0 * (state.qx * state.qy - state.qw * state.qz);
    double r11 = 1.0 - 2.0 * (state.qx * state.qx + state.qz * state.qz);
    double r21 = 2.0 * (state.qy * state.qz + state.qw * state.qx);
    double r02 = 2.0 * (state.qx * state.qz + state.qw * state.qy);
    double r12 = 2.0 * (state.qy * state.qz - state.qw * state.qx);
    double r22 = state.upZ();
    double yaw = Math.atan2(r10, r00);
    double cosYaw = Math.cos(yaw);
    double sinYaw = Math.sin(yaw);

    double upright = uprightFraction(state);
    weightTransfer.computeNormalForces(
        previousForward / chassis.massKilograms(),
        previousLeft / chassis.massKilograms(),
        normalForces);

    double targetForward = cosYaw * targetVx + sinYaw * targetVy;
    double targetLeft = -sinYaw * targetVx + cosYaw * targetVy;
    double linearGain = VELOCITY_GAIN / WHEELS;
    double spinGain = YAW_RATE_GAIN / yawLeverSquaredSum;
    double linearLoss = ROLLING_LOSS / WHEELS;
    double spinLoss = (velocityControl ? YAW_LOSS : OPEN_LOOP_YAW_LOSS) / yawLeverSquaredSum;
    double bodyZ = -chassis.originHeightMeters();
    double wheelRadius = chassis.wheelRadiusMeters();

    for (int i = 0; i < WHEELS; i++) {
      double armX = r00 * wheelX[i] + r01 * wheelY[i] + r02 * bodyZ;
      double armY = r10 * wheelX[i] + r11 * wheelY[i] + r12 * bodyZ;
      double armZ = r20 * wheelX[i] + r21 * wheelY[i] + r22 * bodyZ;
      double armForward = cosYaw * armX + sinYaw * armY;
      double armLeft = -sinYaw * armX + cosYaw * armY;

      double linearX = state.vx + state.wy * armZ;
      double linearY = state.vy - state.wx * armZ;
      double linearForward = cosYaw * linearX + sinYaw * linearY;
      double linearLeft = -sinYaw * linearX + cosYaw * linearY;
      double spinForward = -state.wz * armLeft;
      double spinLeft = state.wz * armForward;

      double hx;
      double hy;
      if (velocityControl) {
        double steerForward = targetForward - targetOmega * armLeft;
        double steerLeft = targetLeft + targetOmega * armForward;
        double speed = Math.hypot(steerForward, steerLeft);
        if (speed < MIN_STEERING_SPEED_MPS) {
          hx = headingX[i];
          hy = headingY[i];
        } else {
          double sign = steerForward * headingX[i] + steerLeft * headingY[i] < 0.0 ? -1.0 : 1.0;
          hx = sign * steerForward / speed;
          hy = sign * steerLeft / speed;
        }
      } else {
        hx = moduleCos[i];
        hy = moduleSin[i];
      }

      double rollingSpeed = (linearForward + spinForward) * hx + (linearLeft + spinLeft) * hy;
      double rotorVelocity = rollingSpeed / metersPerRotorRadian;
      previewRotorVelocities[i] = rotorVelocity;

      if (velocityControl) {
        double lossForward = -linearLoss * linearForward - spinLoss * spinForward;
        double lossLeft = -linearLoss * linearLeft - spinLoss * spinLeft;
        double lossAlong = lossForward * hx + lossLeft * hy;
        double demandAcross = -lossForward * hy + lossLeft * hx;
        double load =
            gripScale
                * normalForces[i]
                * upright
                * wheelGripFraction(
                    ramps,
                    wheelRadius,
                    state.x + armX + r02 * wheelRadius,
                    state.y + armY + r12 * wheelRadius,
                    state.z + armZ + r22 * wheelRadius,
                    onCarpet);
        double errorSpin = targetOmega - state.wz;
        double wantForward =
            linearGain * (targetForward - linearForward) - spinGain * errorSpin * armLeft;
        double wantLeft =
            linearGain * (targetLeft - linearLeft) + spinGain * errorSpin * armForward;
        demandAcross += -wantForward * hy + wantLeft * hx;
        tire.limitToStaticGrip(
            load, (wantForward * hx + wantLeft * hy) + lossAlong, demandAcross, tireForce);
        double forceNewtons = tireForce.longitudinalForceNewtons() - lossAlong;
        double lossAmps =
            Math.abs(rotorVelocity) > 1.0e-6 ? Math.copySign(freeCurrentAmps, rotorVelocity) : 0.0;
        previewCommands[i] = forceNewtons / forcePerNewtonMeter / torqueConstant + lossAmps;
      } else {
        previewCommands[i] = volts[i];
      }
    }
    return true;
  }

  /**
   * Evaluates summed motor supply current at {@code busVolts} using inputs cached by {@link
   * #prepareElectricalPreview}.
   *
   * @param busVolts candidate ESC input bus voltage in volts
   * @param outputScale brownout throttle in {@code [0, 1]}
   * @return summed signed DC-bus supply current in amps
   */
  @Override
  public double previewPreparedSupplyCurrentAmps(final double busVolts, final double outputScale) {
    if (motors.length == 0) {
      return 0.0;
    }
    double totalSupply = 0.0;
    for (int i = 0; i < WHEELS; i++) {
      if (velocityControl) {
        totalSupply +=
            motors[i].previewSupplyCurrentTorqueCurrentFoc(
                previewCommands[i] * outputScale, busVolts, previewRotorVelocities[i]);
      } else {
        totalSupply +=
            motors[i].previewSupplyCurrentVoltage(
                previewCommands[i] * outputScale, busVolts, previewRotorVelocities[i]);
      }
    }
    return totalSupply;
  }

  /**
   * Computes the wheel forces for the next physics step.
   *
   * @param state robot pose and velocity
   * @param busVolts battery voltage at the motor controllers
   * @param outputScale brownout throttle in [0, 1], applied to motor output only
   * @param onCarpet true to skip the wheel height check, for a world without MuJoCo
   * @param dtSeconds motor model step
   */
  @Override
  public void step(
      final ChassisState state,
      final double busVolts,
      final double outputScale,
      final boolean onCarpet,
      final double dtSeconds) {
    double r00 = 1.0 - 2.0 * (state.qy * state.qy + state.qz * state.qz);
    double r10 = 2.0 * (state.qx * state.qy + state.qw * state.qz);
    double r20 = 2.0 * (state.qx * state.qz - state.qw * state.qy);
    double r01 = 2.0 * (state.qx * state.qy - state.qw * state.qz);
    double r11 = 1.0 - 2.0 * (state.qx * state.qx + state.qz * state.qz);
    double r21 = 2.0 * (state.qy * state.qz + state.qw * state.qx);
    double r02 = 2.0 * (state.qx * state.qz + state.qw * state.qy);
    double r12 = 2.0 * (state.qy * state.qz - state.qw * state.qx);
    double r22 = state.upZ();
    double yaw = Math.atan2(r10, r00);
    double cosYaw = Math.cos(yaw);
    double sinYaw = Math.sin(yaw);

    double upright = uprightFraction(state);
    weightTransfer.computeNormalForces(
        previousForward / chassis.massKilograms(),
        previousLeft / chassis.massKilograms(),
        normalForces);

    double targetForward = cosYaw * targetVx + sinYaw * targetVy;
    double targetLeft = -sinYaw * targetVx + cosYaw * targetVy;
    double linearGain = VELOCITY_GAIN / WHEELS;
    double spinGain = YAW_RATE_GAIN / yawLeverSquaredSum;
    double linearLoss = ROLLING_LOSS / WHEELS;
    double spinLoss = (velocityControl ? YAW_LOSS : OPEN_LOOP_YAW_LOSS) / yawLeverSquaredSum;

    double wrenchX = chassis.wrenchPointX();
    double wrenchY = chassis.wrenchPointY();
    double wrenchZ = chassis.wrenchPointZ();
    double pointX = r00 * wrenchX + r01 * wrenchY + r02 * wrenchZ;
    double pointY = r10 * wrenchX + r11 * wrenchY + r12 * wrenchZ;
    double pointZ = r20 * wrenchX + r21 * wrenchY + r22 * wrenchZ;
    double bodyZ = -chassis.originHeightMeters();
    double wheelRadius = chassis.wheelRadiusMeters();

    double sumForward = 0.0;
    double sumLeft = 0.0;
    double sumTorqueX = 0.0;
    double sumTorqueY = 0.0;
    double sumTorqueZ = 0.0;
    supplyCurrentAmps = 0.0;
    peakWindingCelsius = ambientCelsius;
    for (int i = 0; i < WHEELS; i++) {
      // Contact point relative to the body origin, in world axes.
      double armX = r00 * wheelX[i] + r01 * wheelY[i] + r02 * bodyZ;
      double armY = r10 * wheelX[i] + r11 * wheelY[i] + r12 * bodyZ;
      double armZ = r20 * wheelX[i] + r21 * wheelY[i] + r22 * bodyZ;
      double armForward = cosYaw * armX + sinYaw * armY;
      double armLeft = -sinYaw * armX + cosYaw * armY;

      // Contact point velocity in the yaw frame: chassis motion, then the part due to yaw.
      double linearX = state.vx + state.wy * armZ;
      double linearY = state.vy - state.wx * armZ;
      double linearForward = cosYaw * linearX + sinYaw * linearY;
      double linearLeft = -sinYaw * linearX + cosYaw * linearY;
      double spinForward = -state.wz * armLeft;
      double spinLeft = state.wz * armForward;

      if (velocityControl) {
        steer(i, targetForward - targetOmega * armLeft, targetLeft + targetOmega * armForward);
      } else {
        headingX[i] = moduleCos[i];
        headingY[i] = moduleSin[i];
      }
      double hx = headingX[i];
      double hy = headingY[i];
      double rollingSpeed = (linearForward + spinForward) * hx + (linearLeft + spinLeft) * hy;
      double rotorVelocity = rollingSpeed / metersPerRotorRadian;
      rotorVelocities[i] = rotorVelocity;
      rotorPositions[i] += rotorVelocity * dtSeconds;

      double lossForward = -linearLoss * linearForward - spinLoss * spinForward;
      double lossLeft = -linearLoss * linearLeft - spinLoss * spinLeft;
      double lossAlong = lossForward * hx + lossLeft * hy;
      double demandAcross = -lossForward * hy + lossLeft * hx;
      // The wheel hub sits one wheel radius above the contact point, along the robot's up axis.
      // Grip is friction times load, so scaling the load scales the friction.
      double load =
          gripScale
              * normalForces[i]
              * upright
              * wheelGripFraction(
                  ramps,
                  wheelRadius,
                  state.x + armX + r02 * wheelRadius,
                  state.y + armY + r12 * wheelRadius,
                  state.z + armZ + r22 * wheelRadius,
                  onCarpet);
      double motorForce;
      if (velocityControl) {
        double errorSpin = targetOmega - state.wz;
        double wantForward =
            linearGain * (targetForward - linearForward) - spinGain * errorSpin * armLeft;
        double wantLeft =
            linearGain * (targetLeft - linearLeft) + spinGain * errorSpin * armForward;
        demandAcross += -wantForward * hy + wantLeft * hx;
        // Ask the motor only for what the tire can carry next to the sideways demand.
        tire.limitToStaticGrip(
            load, (wantForward * hx + wantLeft * hy) + lossAlong, demandAcross, tireForce);
        motorForce =
            deliverForce(
                i,
                tireForce.longitudinalForceNewtons() - lossAlong,
                rotorVelocity,
                busVolts,
                outputScale,
                dtSeconds);
      } else {
        if (modulesSteered) {
          double sidewaysSpeed = -(linearForward + spinForward) * hy + (linearLeft + spinLeft) * hx;
          demandAcross -= sidewaysGain * sidewaysSpeed;
        }
        motorForce = applyVoltage(i, rotorVelocity, busVolts, outputScale, dtSeconds);
      }
      tire.limitToStaticGrip(load, motorForce + lossAlong, demandAcross, tireForce);

      double along = tireForce.longitudinalForceNewtons();
      double across = tireForce.lateralForceNewtons();
      double forward = along * hx - across * hy;
      double left = along * hy + across * hx;
      double worldX = cosYaw * forward - sinYaw * left;
      double worldY = sinYaw * forward + cosYaw * left;
      double leverX = armX - pointX;
      double leverY = armY - pointY;
      double leverZ = armZ - pointZ;
      sumForward += forward;
      sumLeft += left;
      sumTorqueX -= leverZ * worldY;
      sumTorqueY += leverZ * worldX;
      sumTorqueZ += leverX * worldY - leverY * worldX;
    }
    previousForward = sumForward;
    previousLeft = sumLeft;
    forceX = cosYaw * sumForward - sinYaw * sumLeft;
    forceY = sinYaw * sumForward + cosYaw * sumLeft;
    torqueX = sumTorqueX;
    torqueY = sumTorqueY;
    torqueZ = sumTorqueZ;
  }

  /** Turns a module along its target velocity, reversing the wheel instead of turning past 90. */
  private void steer(final int wheel, final double forward, final double left) {
    double speed = Math.hypot(forward, left);
    if (speed < MIN_STEERING_SPEED_MPS) {
      return;
    }
    double sign = forward * headingX[wheel] + left * headingY[wheel] < 0.0 ? -1.0 : 1.0;
    headingX[wheel] = sign * forward / speed;
    headingY[wheel] = sign * left / speed;
  }

  private double deliverForce(
      final int wheel,
      final double forceNewtons,
      final double rotorVelocity,
      final double busVolts,
      final double outputScale,
      final double dtSeconds) {
    if (motors.length == 0) {
      return forceNewtons;
    }
    // Add back the free-running loss that the motor model takes off the shaft.
    double lossAmps =
        Math.abs(rotorVelocity) > 1.0e-6 ? Math.copySign(freeCurrentAmps, rotorVelocity) : 0.0;
    double amps = forceNewtons / forcePerNewtonMeter / torqueConstant + lossAmps;
    motors[wheel].stepTorqueCurrentFoc(
        amps * outputScale, busVolts, rotorVelocity, dtSeconds, motorState);
    return recordMotor(wheel);
  }

  private double applyVoltage(
      final int wheel,
      final double rotorVelocity,
      final double busVolts,
      final double outputScale,
      final double dtSeconds) {
    if (motors.length == 0) {
      return 0.0;
    }
    motors[wheel].stepVoltage(
        volts[wheel] * outputScale, busVolts, rotorVelocity, dtSeconds, motorState);
    return recordMotor(wheel);
  }

  /** Adds up the signed supply current and returns the force at the wheel rim. */
  private double recordMotor(final int wheel) {
    statorCurrents[wheel] = motorState.statorCurrentAmps();
    supplyCurrentAmps += motorState.supplyCurrentAmps();
    peakWindingCelsius = Math.max(peakWindingCelsius, motorState.windingTemperatureCelsius());
    return motorState.shaftTorqueNm() * forcePerNewtonMeter;
  }

  /** Fades traction out when the robot tips over. */
  static double uprightFraction(final ChassisState state) {
    return Math.clamp((state.upZ() - 0.65) / 0.25, 0.0, 1.0);
  }

  /**
   * Returns how much of its carpet grip a wheel keeps: 1 on the carpet, the {@link
   * yaps.core.scene.FieldMaterialPreset#wheelGripFactor()} of its material on a ramp, and 0 once it
   * is lifted, for example because the robot rides on a game piece.
   */
  static double wheelGripFraction(
      final List<ArenaFieldConfig.FieldRamp> ramps,
      final double wheelRadius,
      final double hubX,
      final double hubY,
      final double hubZ,
      final boolean onCarpet) {
    if (onCarpet) {
      return 1.0;
    }
    double clearance = hubZ - wheelRadius;
    double surfaceGrip = 1.0;
    for (int i = 0; i < ramps.size(); i++) {
      ArenaFieldConfig.FieldRamp ramp = ramps.get(i);
      double halfLength = 0.5 * ramp.lengthXMeters();
      double distance = Math.abs(hubX - ramp.centerXMeters());
      if (distance < halfLength
          && Math.abs(hubY - ramp.centerYMeters()) < 0.5 * ramp.widthYMeters()) {
        double height = ramp.crestHeightMeters() * (1.0 - distance / halfLength);
        double cosSlope = halfLength / Math.hypot(halfLength, ramp.crestHeightMeters());
        clearance = (hubZ - height) * cosSlope - wheelRadius;
        surfaceGrip = ramp.material().wheelGripFactor();
      }
    }
    return surfaceGrip
        * Math.clamp(
            (LIFTED_CLEARANCE_METERS - clearance)
                / (LIFTED_CLEARANCE_METERS - FULL_GRIP_CLEARANCE_METERS),
            0.0,
            1.0);
  }

  @Override
  public double forceX() {
    return forceX;
  }

  @Override
  public double forceY() {
    return forceY;
  }

  @Override
  public double torqueX() {
    return torqueX;
  }

  @Override
  public double torqueY() {
    return torqueY;
  }

  @Override
  public double torqueZ() {
    return torqueZ;
  }

  /** Returns the summed motor supply current, negative while braking returns energy. */
  @Override
  public double supplyCurrentAmps() {
    return supplyCurrentAmps;
  }

  @Override
  public double peakWindingCelsius() {
    return peakWindingCelsius;
  }

  @Override
  public double rotorPosition(final int wheel) {
    return rotorPositions[wheel];
  }

  @Override
  public double rotorVelocity(final int wheel) {
    return rotorVelocities[wheel];
  }

  @Override
  public double statorCurrentAmps(final int wheel) {
    return statorCurrents[wheel];
  }
}
