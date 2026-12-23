---
description: Drive your robot on a simulated field before it is built.
icon: house
---

# YAPS

**Yet Another Physics Simulator.** Drive your robot on a simulated field before it is built.

YAPS is an open-source simulator for FRC teams that program in Java with WPILib 2027. It runs on your computer, next to your robot code, and shows the robot in AdvantageScope.

<figure><img src=".gitbook/assets/yaps-three-layers.svg" alt="Three boxes from top to bottom. One, RobotSimConfig: your robot, with mass, wheels, motors and battery. Two, SimWorld: the field, contact, traction and game pieces. Three, the robot loop: simIterate and updateTelemetry every 20 ms."><figcaption><p>The three parts of every YAPS simulation.</p></figcaption></figure>

## Why YAPS?

* **Real contact**: Robots, walls, ramps and balls push each other.
* **Real traction**: Every wheel slips when it asks for more grip than its tread has.
* **Real batteries**: The voltage falls when you drive hard, and the robot browns out if you overdo it.
* **Real game pieces**: Shoot up to 504 balls with drag and spin, and count the ones that score.
* **Repeatable tests**: The same code gives the same result on every run.

## Start here

* [Add YAPS to a robot project](../documentation/tutorials/getting-started.md): See a robot drive in AdvantageScope. This is the first tutorial.
* [Documentation](../documentation/README.md): Tutorials, how-to guides and explanations.
* [API Reference](../api-reference/README.md): Every class with its options and defaults.
* [Changelog](../changelog/README.md): What is new.

{% hint style="warning" %}
YAPS is a pre-release. The only version is `0.1.0-SNAPSHOT`, and it can change on any day. Do not use it at an event.
{% endhint %}

## Get help or take part

Ask questions and report bugs on [GitHub](https://github.com/HolyArtist31656/YAPS/issues). To change YAPS itself, [build it from source](../documentation/contributing/build-from-source.md).

YAPS belongs to [Yet Another Software Suite](https://github.com/Yet-Another-Software-Suite), like the mechanism library YAMS. Its license is LGPL-3.0-or-later.
