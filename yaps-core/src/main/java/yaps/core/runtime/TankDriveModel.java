// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import java.util.Arrays;
import java.util.List;
import yaps.core.config.RobotSimulationConfig;
import yaps.core.drivetrain.AnisotropicFrictionCircleTireModel;
import yaps.core.drivetrain.SwerveWheelPreset;
import yaps.core.drivetrain.TankDriveLayout;
import yaps.core.drivetrain.TireForceResult;
import yaps.core.electrical.BrushlessMotorThermalModel;
import yaps.core.electrical.MotorElectricalState;
import yaps.core.field.ArenaFieldConfig;
import yaps.core.sensors.BodyFrameImuModel;

/**
 * Drive force of a tank drive with three wheels per side and a lower middle pair.
 *
 * <p>The motors and the three wheels of a side are connected, so they all turn at one speed. The
 * weight on a side is shared by its wheels as by three equal springs. The middle one is squashed
 * first, so it carries more. To turn, the front and rear wheels have to slide sideways. The less
 * weight they carry, the easier that is.
 *
 * <p>Each wheel is limited by the friction ellipse at its own load. Drive force that a wheel cannot
 * put down goes to the other wheels of its side, because they turn together.
 *
 * <p>On a ramp the ground decides which wheels carry the robot. At the crest that is mostly the
 * middle pair, and at the foot the front and rear ones. See {@link RampContact}.
 *
 * <p>Simplifications: wheels are held at the edge of grip rather than spinning freely, the chassis
 * does not rock between its wheels on flat carpet, and the wheels push level on a slope, as those
 * of the swerve drive do.
 */
@SuppressWarnings("deprecation") // The engine still uses RobotSimulationConfig.
final class TankDriveModel implements DriveModel {

  static final int LEFT = 0;
  static final int RIGHT = 1;

  private static final int SIDES = 2;
  private static final int AXLES = 3;

  /** Passive rolling loss of both sides, in newtons per m/s. The swerve drive has the same. */
  private static final double ROLLING_LOSS = 18.0;

  /** Time constant with which a wheel stops sliding sideways, as in the swerve drive. */
  private static final double SIDEWAYS_STOP_SECONDS = 0.02;

  /** Smooths the acceleration that moves load between the wheels. */
  private static final double LOAD_TRANSFER_SECONDS = 0.01;

  private final TankDriveLayout layout;
  private final SwerveWheelPreset wheel;
  private final AnisotropicFrictionCircleTireModel tire;
  private final DriveChassis chassis;
  private final List<ArenaFieldConfig.FieldRamp> ramps;
  private final RampContact rampContact;
  private final double halfTrack;
  private final double metersPerRotorRadian;
  private final double ambientCelsius;

  /** One motor stands for all motors of its side, which share the load equally. */
  private final BrushlessMotorThermalModel[] motors = new BrushlessMotorThermalModel[SIDES];

  private final MotorElectricalState motorState = new MotorElectricalState();
  private final TireForceResult tireForce = new TireForceResult();
  private final double[] volts = new double[SIDES];
  private final double[] rotorPositions = new double[SIDES];
  private final double[] rotorVelocities = new double[SIDES];
  private final double[] statorCurrents = new double[SIDES];
  private final double[] previewRotorVelocities = new double[SIDES];

  // Front, middle and rear wheel of the left side, then of the right side.
  private final double[] loads = new double[SIDES * AXLES];
  private final double[] gaps = new double[SIDES * AXLES];

  // The wheels of the side that is being computed.
  private final double[] armX = new double[AXLES];
  private final double[] armY = new double[AXLES];
  private final double[] armZ = new double[AXLES];
  private final double[] grip = new double[AXLES];
  private final double[] along = new double[AXLES];
  private final double[] across = new double[AXLES];
  private final double[] spare = new double[AXLES];

  private double gripScale = 1.0;
  private double accelerationForward;
  private double accelerationLeft;
  private double forceX;
  private double forceY;
  private double torqueX;
  private double torqueY;
  private double torqueZ;
  private double supplyCurrentAmps;
  private double peakWindingCelsius;

  TankDriveModel(
      final RobotSimulationConfig config,
      final TankDriveLayout layout,
      final DriveChassis chassis,
      final List<ArenaFieldConfig.FieldRamp> ramps,
      final double ambientTemperatureCelsius) {
    this.layout = layout;
    this.chassis = chassis;
    this.ramps = List.copyOf(ramps);
    wheel = config.wheelPreset();
    tire = new AnisotropicFrictionCircleTireModel(wheel);
    halfTrack = 0.5 * config.trackWidthMeters();
    rampContact =
        new RampContact(
            layout.axleSpacingMeters(), halfTrack, layout.treadStiffnessNewtonsPerMeter());
    metersPerRotorRadian = config.wheelRadiusMeters() / config.driveGearRatio();
    ambientCelsius = ambientTemperatureCelsius;
    peakWindingCelsius = ambientTemperatureCelsius;
    Arrays.setAll(
        motors,
        side ->
            new BrushlessMotorThermalModel(
                config.driveMotorPreset(),
                config.driveStatorCurrentLimitAmps(),
                config.driveSupplyCurrentLimitAmps(),
                ambientTemperatureCelsius));
  }

  @Override
  public int inputCount() {
    return SIDES;
  }

  @Override
  public void useOpenLoopVoltage() {
    // This drive has no other mode.
  }

  @Override
  public void setVoltage(final int side, final double voltage) {
    volts[side] = voltage;
  }

  @Override
  public void setGripScale(final double scale) {
    gripScale = scale;
  }

  @Override
  public void clearMotion() {
    accelerationForward = 0.0;
    accelerationLeft = 0.0;
    Arrays.fill(rotorVelocities, 0.0);
    Arrays.fill(statorCurrents, 0.0);
  }

  @Override
  public boolean prepareElectricalPreview(final ChassisState state, final boolean onCarpet) {
    for (int side = 0; side < SIDES; side++) {
      previewRotorVelocities[side] = rollingSpeed(state, side) / metersPerRotorRadian;
    }
    return true;
  }

  @Override
  public double previewPreparedSupplyCurrentAmps(final double busVolts, final double outputScale) {
    double total = 0.0;
    for (int side = 0; side < SIDES; side++) {
      total +=
          layout.motorsPerSide()
              * motors[side].previewSupplyCurrentVoltage(
                  volts[side] * outputScale, busVolts, previewRotorVelocities[side]);
    }
    return total;
  }

  /** Returns how fast the middle wheel of a side rolls over the carpet. */
  private double rollingSpeed(final ChassisState state, final int side) {
    double r00 = 1.0 - 2.0 * (state.qy * state.qy + state.qz * state.qz);
    double r10 = 2.0 * (state.qx * state.qy + state.qw * state.qz);
    double r01 = 2.0 * (state.qx * state.qy - state.qw * state.qz);
    double r11 = 1.0 - 2.0 * (state.qx * state.qx + state.qz * state.qz);
    double r21 = 2.0 * (state.qy * state.qz + state.qw * state.qx);
    double r02 = 2.0 * (state.qx * state.qz + state.qw * state.qy);
    double r12 = 2.0 * (state.qy * state.qz - state.qw * state.qx);
    double level = Math.hypot(r00, r10);
    double cosYaw = r00 / level;
    double sinYaw = r10 / level;
    double y = side == LEFT ? halfTrack : -halfTrack;
    double z = -chassis.originHeightMeters();
    double contactX = r01 * y + r02 * z;
    double contactY = r11 * y + r12 * z;
    double contactZ = r21 * y + state.upZ() * z;
    double linearX = state.vx + state.wy * contactZ;
    double linearY = state.vy - state.wx * contactZ;
    double armLeft = -sinYaw * contactX + cosYaw * contactY;
    return cosYaw * linearX + sinYaw * linearY - state.wz * armLeft;
  }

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
    double level = Math.hypot(r00, r10);
    double cosYaw = r00 / level;
    double sinYaw = r10 / level;

    double wrenchX = chassis.wrenchPointX();
    double wrenchY = chassis.wrenchPointY();
    double wrenchZ = chassis.wrenchPointZ();
    double pointX = r00 * wrenchX + r01 * wrenchY + r02 * wrenchZ;
    double pointY = r10 * wrenchX + r11 * wrenchY + r12 * wrenchZ;
    double pointZ = r20 * wrenchX + r21 * wrenchY + r22 * wrenchZ;
    double bodyZ = -chassis.originHeightMeters();
    double wheelRadius = chassis.wheelRadiusMeters();
    double upright = SwerveDriveModel.uprightFraction(state);
    if (!onCarpet && measureGaps(state)) {
      computeRampLoads(accelerationForward, accelerationLeft);
    } else {
      computeLoads(accelerationForward, accelerationLeft);
    }

    double sumForward = 0.0;
    double sumLeft = 0.0;
    double sumTorqueX = 0.0;
    double sumTorqueY = 0.0;
    double sumTorqueZ = 0.0;
    supplyCurrentAmps = 0.0;
    peakWindingCelsius = ambientCelsius;
    for (int side = 0; side < SIDES; side++) {
      double bodyY = side == LEFT ? halfTrack : -halfTrack;
      double sideGrip = 0.0;
      for (int axle = 0; axle < AXLES; axle++) {
        double bodyX = (1 - axle) * layout.axleSpacingMeters();
        double hubHeight = wheelRadius - dropOf(axle);
        armX[axle] = r00 * bodyX + r01 * bodyY + r02 * bodyZ;
        armY[axle] = r10 * bodyX + r11 * bodyY + r12 * bodyZ;
        armZ[axle] = r20 * bodyX + r21 * bodyY + r22 * bodyZ;
        // A wheel that is lifted, for example by a game piece, has no grip.
        grip[axle] =
            gripScale
                * upright
                * loads[side * AXLES + axle]
                * SwerveDriveModel.wheelGripFraction(
                    ramps,
                    wheelRadius,
                    state.x + armX[axle] + r02 * hubHeight,
                    state.y + armY[axle] + r12 * hubHeight,
                    state.z + armZ[axle] + r22 * hubHeight,
                    onCarpet);
        sideGrip += grip[axle];
      }

      double rolling = rollingSpeed(state, side);
      double drive = driveForce(side, rolling, busVolts, outputScale, dtSeconds);
      double sidewaysGain = chassis.massKilograms() / (SIDES * SIDEWAYS_STOP_SECONDS);
      for (int axle = 0; axle < AXLES; axle++) {
        double armForward = cosYaw * armX[axle] + sinYaw * armY[axle];
        double linearX = state.vx + state.wy * armZ[axle];
        double linearY = state.vy - state.wx * armZ[axle];
        double sliding = -sinYaw * linearX + cosYaw * linearY + state.wz * armForward;
        double share = sideGrip > 0.0 ? grip[axle] / sideGrip : 0.0;
        tire.limitToStaticGrip(
            grip[axle], drive * share, -sidewaysGain * share * sliding, tireForce);
        along[axle] = tireForce.longitudinalForceNewtons();
        across[axle] = tireForce.lateralForceNewtons();
      }
      passOnDriveForce(drive);

      for (int axle = 0; axle < AXLES; axle++) {
        double worldX = cosYaw * along[axle] - sinYaw * across[axle];
        double worldY = sinYaw * along[axle] + cosYaw * across[axle];
        double leverX = armX[axle] - pointX;
        double leverY = armY[axle] - pointY;
        double leverZ = armZ[axle] - pointZ;
        sumForward += along[axle];
        sumLeft += across[axle];
        sumTorqueX -= leverZ * worldY;
        sumTorqueY += leverZ * worldX;
        sumTorqueZ += leverX * worldY - leverY * worldX;
      }
    }
    double blend = Math.min(1.0, dtSeconds / LOAD_TRANSFER_SECONDS);
    accelerationForward += blend * (sumForward / chassis.massKilograms() - accelerationForward);
    accelerationLeft += blend * (sumLeft / chassis.massKilograms() - accelerationLeft);
    forceX = cosYaw * sumForward - sinYaw * sumLeft;
    forceY = sinYaw * sumForward + cosYaw * sumLeft;
    torqueX = sumTorqueX;
    torqueY = sumTorqueY;
    torqueZ = sumTorqueZ;
  }

  /**
   * Shares the weight of the robot between its wheels.
   *
   * @param forward forward acceleration in m/s^2, which moves load to the rear wheels
   * @param left acceleration to the left, which moves load to the right wheels
   */
  void computeLoads(final double forward, final double left) {
    double gravity = BodyFrameImuModel.STANDARD_GRAVITY_MPS2;
    double height = chassis.centerOfMassHeightMeters();
    double weight = chassis.massKilograms() * gravity;
    // Where the weight presses on the carpet, seen from the middle of the wheels.
    double pressX = chassis.centerOfMassX() - height * forward / gravity;
    double pressY = chassis.centerOfMassY() - height * left / gravity;
    double leftLoad = Math.clamp(0.5 * weight * (1.0 + pressY / halfTrack), 0.0, weight);
    shareLoad(LEFT, leftLoad, pressX);
    shareLoad(RIGHT, weight - leftLoad, pressX);
  }

  /**
   * Measures how far each wheel is from the ground.
   *
   * @return whether a wheel is on a ramp. Flat carpet does not need the gaps
   */
  boolean measureGaps(final ChassisState state) {
    if (ramps.isEmpty()) {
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
    double radius = chassis.wheelRadiusMeters();
    boolean onRamp = false;
    for (int wheelIndex = 0; wheelIndex < gaps.length; wheelIndex++) {
      int axle = wheelIndex % AXLES;
      double bodyX = (1 - axle) * layout.axleSpacingMeters();
      double bodyY = wheelIndex < AXLES ? halfTrack : -halfTrack;
      double bodyZ = radius - dropOf(axle) - chassis.originHeightMeters();
      double hubZ = state.z + r20 * bodyX + r21 * bodyY + r22 * bodyZ;
      double carpet = hubZ - radius;
      double ramp =
          RampContact.rampClearance(
              ramps,
              radius,
              state.x + r00 * bodyX + r01 * bodyY + r02 * bodyZ,
              state.y + r10 * bodyX + r11 * bodyY + r12 * bodyZ,
              hubZ);
      onRamp |= ramp < carpet;
      gaps[wheelIndex] = Math.min(carpet, ramp);
    }
    return onRamp;
  }

  /** Returns how much lower the wheels of an axle are. */
  private double dropOf(final int axle) {
    return axle == 1 ? layout.centerDropMeters() : 0.0;
  }

  /** Does what {@link #computeLoads} does, for the ground of the last {@link #measureGaps}. */
  void computeRampLoads(final double forward, final double left) {
    double gravity = BodyFrameImuModel.STANDARD_GRAVITY_MPS2;
    double height = chassis.centerOfMassHeightMeters();
    rampContact.share(
        chassis.massKilograms() * gravity,
        chassis.centerOfMassX() - height * forward / gravity,
        chassis.centerOfMassY() - height * left / gravity,
        gaps,
        loads);
  }

  private void shareLoad(final int side, final double sideLoad, final double pressX) {
    double spacing = layout.axleSpacingMeters();
    double dropForce = layout.treadStiffnessNewtonsPerMeter() * layout.centerDropMeters();
    double tilt = sideLoad * pressX / spacing;
    double front = (sideLoad - dropForce) / AXLES + 0.5 * tilt;
    double rear = (sideLoad - dropForce) / AXLES - 0.5 * tilt;
    if (front < 0.0 || rear < 0.0) {
      // The robot rocks onto the middle wheel and one other.
      front = Math.clamp(tilt, 0.0, sideLoad);
      rear = Math.clamp(-tilt, 0.0, sideLoad);
    }
    loads[side * AXLES] = front;
    loads[side * AXLES + 1] = sideLoad - front - rear;
    loads[side * AXLES + 2] = rear;
  }

  /** Runs the motors of a side and returns their force at the rim of the wheels. */
  private double driveForce(
      final int side,
      final double rolling,
      final double busVolts,
      final double outputScale,
      final double dtSeconds) {
    double rotorVelocity = rolling / metersPerRotorRadian;
    rotorVelocities[side] = rotorVelocity;
    rotorPositions[side] += rotorVelocity * dtSeconds;
    motors[side].stepVoltage(
        volts[side] * outputScale, busVolts, rotorVelocity, dtSeconds, motorState);
    statorCurrents[side] = motorState.statorCurrentAmps();
    supplyCurrentAmps += layout.motorsPerSide() * motorState.supplyCurrentAmps();
    peakWindingCelsius = Math.max(peakWindingCelsius, motorState.windingTemperatureCelsius());
    return layout.motorsPerSide() * motorState.shaftTorqueNm() / metersPerRotorRadian
        - ROLLING_LOSS / SIDES * rolling;
  }

  /** Gives the force that some wheels of a side could not put down to those with grip left. */
  private void passOnDriveForce(final double drive) {
    double missing = Math.abs(drive);
    double sideSpare = 0.0;
    for (int axle = 0; axle < AXLES; axle++) {
      missing -= Math.abs(along[axle]);
      double sideways = across[axle] / (wheel.staticFrictionLateral() * grip[axle]);
      double most =
          grip[axle] > 0.0
              ? wheel.staticFrictionLongitudinal()
                  * grip[axle]
                  * Math.sqrt(Math.max(0.0, 1.0 - sideways * sideways))
              : 0.0;
      spare[axle] = Math.max(0.0, most - Math.abs(along[axle]));
      sideSpare += spare[axle];
    }
    if (missing <= 0.0 || sideSpare <= 0.0) {
      return;
    }
    double used = Math.copySign(Math.min(1.0, missing / sideSpare), drive);
    for (int axle = 0; axle < AXLES; axle++) {
      along[axle] += used * spare[axle];
    }
  }

  /**
   * Returns the weight on a wheel.
   *
   * @param side {@link #LEFT} or {@link #RIGHT}
   * @param axle 0 front, 1 middle, 2 rear
   */
  double loadNewtons(final int side, final int axle) {
    return loads[side * AXLES + axle];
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

  @Override
  public double supplyCurrentAmps() {
    return supplyCurrentAmps;
  }

  @Override
  public double peakWindingCelsius() {
    return peakWindingCelsius;
  }

  @Override
  public double rotorPosition(final int side) {
    return rotorPositions[side];
  }

  @Override
  public double rotorVelocity(final int side) {
    return rotorVelocities[side];
  }

  @Override
  public double statorCurrentAmps(final int side) {
    return statorCurrents[side];
  }
}
