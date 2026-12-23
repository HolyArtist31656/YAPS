# API Reference overview

Phone-friendly reference for every public YAPS package through `v0.9.6`.

* [SimWorld, SimRobot and telemetry](sim-world.md): `RobotSimConfig`, `SimWorldConfig`, `SimWorld`, `SimRobot`, `SimGamePieces`, and `yaps.wpilib`. Start here.
* [Runtime and WPILib adapters](runtime-and-adapters.md): `yaps.core.runtime`, `yaps.core.nativebridge`, and `yaps.adapters.wpilib`.
* [Scene, mechanisms, and compliant arena](scene-and-compliant-arena.md): `yaps.core.field.ArenaFieldConfig`, `yaps.fieldpack.rebuilt`, and `yaps.core.scene` (`FieldMaterialPreset`, `ArticulatedMechanismMjcfBuilder`).
* [Config and verification](config-and-verification.md): `yaps.core.config` and `yaps.core.verification` (`SysIdFeedforwardFitter`, `ElectricalDeterminismCheck`, `TelemetryParityEvaluator`).
* [Drivetrain and electrical](drivetrain-and-electrical.md): `yaps.core.drivetrain`, `yaps.core.electrical`, and `yaps.core.bus`.
* [Game pieces and aerodynamics](gamepiece-and-aerodynamics.md): `yaps.core.gamepiece` (`DeformableGamePieceMjcfBuilder`, `HuntCrossleyContactModel`) and `yaps.core.aerodynamics`.
* [Sensors and field SPI](sensors-and-field-spi.md): `yaps.core.sensors`, and season field packs with `yaps.spi` and `yaps.core.field`.
