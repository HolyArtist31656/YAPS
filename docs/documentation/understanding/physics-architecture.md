---
description: >-
  What happens between simIterate() and MuJoCo, how fast each part runs, and how
  YAPS is tested.
icon: gears
---

# How the physics engine fits together

YAPS combines two kinds of physics. MuJoCo handles everything that touches. Java models handle what is special about an FRC robot: motors, battery and tires.

You do not need this page to use YAPS. It helps if you want to trust the results, or work on YAPS itself.

## Who calculates what

* **[MuJoCo 4.1.0](https://mujoco.readthedocs.io)**: Motion, collisions and stacking of robots, balls, walls and mechanisms. It also applies air drag and spin to the balls.
* **`yaps-core`**, in Java: Motors, current limits, battery, tires, weight transfer and IMU. It tells MuJoCo which force each wheel applies.
* **`yaps-adapters`**, in Java: The connection to WPILib, with NetworkTables and simulated motor controllers.
* **`yaps-native`**, in C++: A thin layer between Java and MuJoCo. Java 25 calls it directly, without generated code.
* **`yaps-spi`**, in Java: The interfaces for field packs and motor adapters.

Robots slide over the carpet without friction in MuJoCo. YAPS calculates the tire force itself, because a swerve wheel grips differently along and across its tread. See [Tires, traction and weight transfer](tires-traction-and-weight-transfer.md).

## How fast each part runs

One call of `simIterate()` advances 20 ms, in many small steps:

* **Motors, battery, tires, IMU**: 1000 times per second.
* **MuJoCo**: 1000 times per second. In worlds with game pieces and the built-in chassis, 500 times.
* **Motor adapters in `withDriveAdapters(...)`**: Voltages are read 1000 times per second, and encoders written 250 times.
* **Your robot code**: 50 times per second.

## Why the same run gives the same result

All random numbers come from one seed. The native code also sets the rounding mode of the processor. On the same computer, two runs with the same code give the same numbers.

Different processors or operating systems can differ in the last digits. After a few collisions, such small differences grow. So compare whole positions across computers with a tolerance.

## Solver settings

MuJoCo has options that sound more accurate. We timed them with 6 robots and 504 FUEL. All passed the physics tests, but none was worth its cost:

* **Elliptic friction cone with `impratio="10"`**: A tick took about 1.7 to 13 times longer.
* **`implicitfast` integrator**: A tick took about 25% to 60% longer.
* **Geometric friction mixing**: No change, because YAPS sets the friction of each pair of materials itself.

YAPS uses the `Euler` integrator and the Newton solver with 24 iterations. Worlds with many bodies use several CPU cores.

## How YAPS is tested

Every pull request passes five levels of tests. Each level covers more of the engine than the one before:

1. **Formulas**: Simple motion matches the exact solution.
2. **Energy**: Nothing gains energy out of nowhere.
3. **Step size**: Smaller steps lead to the same result.
4. **Repeatability**: The same seed gives the same hash.
5. **Real data**: Simulated curves stay close to measured ones, within fixed limits.

CI also builds the native code on Windows, macOS and Linux, compiles and runs the [example robot](https://github.com/HolyArtist31656/YAPS/tree/main/examples/swerve-sim), and checks these docs for broken links.

## Version numbers

Development milestones have numbers like `v0.9.6`. You find them in the [changelog](../../changelog/README.md). The download always has the version `0.1.0-SNAPSHOT` until the first release.
