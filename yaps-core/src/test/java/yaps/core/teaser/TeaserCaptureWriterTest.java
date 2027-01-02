// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.teaser;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;

import java.io.IOException;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/** Checks the file format byte by byte. Needs no MuJoCo. */
final class TeaserCaptureWriterTest {

  @TempDir private Path folder;

  private TeaserCaptureWriter open() throws IOException {
    return new TeaserCaptureWriter(folder.resolve("scene"), "<mujoco/>", 2, 1, 60.0);
  }

  private ByteBuffer states() throws IOException {
    return ByteBuffer.wrap(Files.readAllBytes(folder.resolve("scene/states.bin")))
        .order(ByteOrder.LITTLE_ENDIAN);
  }

  @Test
  void writesEveryFieldAtItsPlace() throws IOException {
    Map<String, Double> metrics = new LinkedHashMap<>();
    metrics.put("speed", 1.5);
    metrics.put("tiny", 1.0e-9);
    try (TeaserCaptureWriter writer = open()) {
      writer.writeFrame(0.0, new double[] {1.0, -2.0}, null, metrics);
      assertEquals(0, states().limit() > 16 ? states().getInt(16) : 0, "not patched yet");
      writer.writeFrame(0.5, new double[] {3.0, 4.0}, "a \"b\"\n", Map.of());
      assertEquals(2, writer.frameCount());
    }
    ByteBuffer states = states();
    assertEquals(32 + 2 * (8 + 8 * 2), states.limit());
    byte[] magic = new byte[4];
    states.get(magic);
    assertArrayEquals(new byte[] {'Y', 'A', 'P', 'S'}, magic);
    assertEquals(1, states.getInt(), "version");
    assertEquals(2, states.getInt(), "nq");
    assertEquals(1, states.getInt(), "nv");
    assertEquals(2, states.getInt(), "frame count");
    assertEquals(60.0, states.getDouble(), "sample rate");
    assertEquals(0, states.getInt(), "reserved");
    for (double expected : new double[] {0.0, 1.0, -2.0, 0.5, 3.0, 4.0}) {
      assertEquals(expected, states.getDouble());
    }
    assertEquals("<mujoco/>", Files.readString(folder.resolve("scene/scene.xml")));
    assertEquals(
        List.of(
            "{\"frame\":0,\"t\":0.0,\"event\":null,\"metrics\":{\"speed\":1.5,\"tiny\":1.0E-9}}",
            "{\"frame\":1,\"t\":0.5,\"event\":\"a \\\"b\\\"\\u000a\",\"metrics\":{}}"),
        Files.readAllLines(folder.resolve("scene/telemetry.jsonl")));
  }

  @Test
  void replacesALongerCaptureInTheSameFolder() throws IOException {
    try (TeaserCaptureWriter writer = open()) {
      for (int i = 0; i < 10; i++) {
        writer.writeFrame(i, new double[2], null, Map.of());
      }
    }
    open().close();
    assertEquals(32, states().limit());
    assertEquals(0, Files.size(folder.resolve("scene/telemetry.jsonl")));
  }

  @Test
  void aRejectedFrameLeavesNoTrace() throws IOException {
    try (TeaserCaptureWriter writer = open()) {
      writer.writeFrame(1.0, new double[2], null, Map.of());
      assertThrows(
          IllegalArgumentException.class,
          () -> writer.writeFrame(1.0, new double[2], null, Map.of()),
          "time stands still");
      assertThrows(
          IllegalArgumentException.class,
          () -> writer.writeFrame(2.0, new double[3], null, Map.of()),
          "wrong nq");
      assertThrows(
          IllegalArgumentException.class,
          () -> writer.writeFrame(2.0, new double[] {0.0, Double.NaN}, null, Map.of()));
      assertThrows(
          IllegalArgumentException.class,
          () ->
              writer.writeFrame(2.0, new double[2], null, Map.of("bad", Double.POSITIVE_INFINITY)));
    }
    assertEquals(32 + 24, states().limit());
    assertEquals(1, states().getInt(16));
    assertEquals(1, Files.readAllLines(folder.resolve("scene/telemetry.jsonl")).size());
  }

  @Test
  void rejectsAnEmptySceneAndFramesAfterClose() throws IOException {
    assertThrows(
        IllegalArgumentException.class, () -> new TeaserCaptureWriter(folder, " ", 1, 1, 60.0));
    TeaserCaptureWriter writer = open();
    writer.close();
    writer.close();
    assertThrows(
        IllegalStateException.class, () -> writer.writeFrame(0.0, new double[2], null, Map.of()));
  }
}
