---
description: Launches, places, parks and scores the game pieces of a world.
icon: basketball
---

# SimGamePieces

The game pieces of a [`SimWorld`](sim-world.md), from `world.getGamePieces()`.

**Package:** `yaps.core.runtime`

A world has a fixed number of game pieces, numbered from `0`. Each one is in play or **parked**, which means far outside the field. All start parked. Set the number with `SimWorldConfig.withGamePieceCount(...)`.

## Put them in play

Positions, velocities and spins use the origin of [`withFieldOrigin(...)`](field-origin.md). By default, X points to the blue wall.

* **`launch(Translation3d position, Translation3d velocityMps)`** (`int`): Launches the first parked piece and returns its number. It returns `-1` if all pieces are in play.
* **`launch(int, Translation3d position, Translation3d velocityMps, Translation3d angularVelocityRadPerSec)`**: Launches one piece with spin. For a shot toward `+X`, backspin is a negative Y value.
* **`place(int, Translation3d)`**: Puts one piece on the field, at rest.
* **`park(int)`**: Takes one piece off the field, for example when your intake has it.

## Score them

* **`pollScored()`** (`List<ScoredGamePiece>`): Pieces that fell into a funnel since the last call, each with its `index()` and `alliance()`. They are parked again. Call it in every loop, or a fast piece can fall through unnoticed.
* **`pollOutOfBounds()`** (`List<Integer>`): Parks the pieces that are more than `0.25 m` outside the field, and returns their numbers.

## Look at them

* **`getCount()`** and **`isActive(int)`**: How many there are, and whether one is in play.
* **`getPoses(FieldOrigin)`** (`List<Pose3d>`): Poses of all pieces in play, without their rolling.
* **`getOrientedPoses(FieldOrigin)`** (`List<Pose3d>`): The same positions, with the rotation of each piece. Use it to see balls spin and roll in AdvantageScope. A piece has no rotation when it is placed or launched.

## Example

```java
SimGamePieces fuel = world.getGamePieces();
fuel.launch(new Translation3d(6.27, 0.0, 0.7), new Translation3d(-2.8, 0.0, 6.0));

// In every loop, after world.simIterate():
for (ScoredGamePiece piece : fuel.pollScored()) {
  if (piece.alliance() == AllianceColor.BLUE) {
    blueScore++;
  }
}
```
