// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.teaser;

import java.io.BufferedOutputStream;
import java.io.BufferedWriter;
import java.io.IOException;
import java.io.OutputStream;
import java.io.RandomAccessFile;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.HexFormat;
import java.util.Map;
import java.util.Objects;
import org.jspecify.annotations.Nullable;

/**
 * Writes one simulation run as a folder that an offline renderer can replay.
 *
 * <ul>
 *   <li>{@code scene.xml}: the MJCF document the simulation loaded, unchanged.
 *   <li>{@code states.bin}: little-endian. A header of {@value #HEADER_BYTES} bytes holds the ASCII
 *       magic {@code YAPS}, then uint32 version, nq, nv and frame count, float64 sample rate in Hz,
 *       and a reserved uint32 of 0, without padding. One record per frame follows: float64 time in
 *       seconds and {@code nq} float64 values of MuJoCo {@code qpos}.
 *   <li>{@code telemetry.jsonl}: one JSON object per frame with {@code frame}, {@code t}, {@code
 *       event} (a string or null) and {@code metrics} (an object of numbers).
 * </ul>
 *
 * <p>The frame count in the header is 0 until {@link #close()} writes the real one.
 */
public final class TeaserCaptureWriter implements AutoCloseable {

  /** Name of the MJCF file in the scene folder. */
  public static final String SCENE_FILE = "scene.xml";

  /** Name of the binary state file in the scene folder. */
  public static final String STATES_FILE = "states.bin";

  /** Name of the JSON Lines file in the scene folder. */
  public static final String TELEMETRY_FILE = "telemetry.jsonl";

  /** Size of the header of {@link #STATES_FILE} in bytes. */
  public static final int HEADER_BYTES = 32;

  /** Version of the format, as written to the header. */
  public static final int FORMAT_VERSION = 1;

  private static final byte[] MAGIC = "YAPS".getBytes(StandardCharsets.US_ASCII);
  private static final long FRAME_COUNT_OFFSET = 16L;

  private final Path statesFile;
  private final OutputStream states;
  private final BufferedWriter telemetry;
  private final ByteBuffer record;
  private final int nq;
  private int frameCount;
  private double lastTimestampSeconds = Double.NEGATIVE_INFINITY;
  private boolean closed;

  /**
   * Creates the folder and its files. Files of an earlier capture in the same folder are replaced.
   *
   * @param sceneDirectory folder of this scene, created if it is missing
   * @param mjcfXml the MJCF string that the simulation loaded
   * @param nq number of position coordinates of the model
   * @param nv number of velocity coordinates of the model
   * @param sampleHz frames per simulated second
   * @throws IOException if a file cannot be written
   */
  public TeaserCaptureWriter(
      final Path sceneDirectory,
      final String mjcfXml,
      final int nq,
      final int nv,
      final double sampleHz)
      throws IOException {
    Objects.requireNonNull(sceneDirectory, "sceneDirectory");
    if (mjcfXml.isBlank()) {
      throw new IllegalArgumentException("mjcfXml must not be blank");
    }
    if (nq <= 0 || nv <= 0) {
      throw new IllegalArgumentException("nq and nv must be positive, but are " + nq + ", " + nv);
    }
    if (!Double.isFinite(sampleHz) || sampleHz <= 0.0) {
      throw new IllegalArgumentException("sampleHz must be positive, but is " + sampleHz);
    }
    this.nq = nq;
    this.record =
        ByteBuffer.allocate(Math.multiplyExact(Double.BYTES, Math.addExact(1, nq)))
            .order(ByteOrder.LITTLE_ENDIAN);
    Files.createDirectories(sceneDirectory);
    Files.writeString(sceneDirectory.resolve(SCENE_FILE), mjcfXml);
    this.statesFile = sceneDirectory.resolve(STATES_FILE);
    this.states = new BufferedOutputStream(Files.newOutputStream(statesFile));
    try {
      states.write(
          ByteBuffer.allocate(HEADER_BYTES)
              .order(ByteOrder.LITTLE_ENDIAN)
              .put(MAGIC)
              .putInt(FORMAT_VERSION)
              .putInt(nq)
              .putInt(nv)
              .putInt(0)
              .putDouble(sampleHz)
              .putInt(0)
              .array());
      this.telemetry = Files.newBufferedWriter(sceneDirectory.resolve(TELEMETRY_FILE));
    } catch (IOException ex) {
      states.close();
      throw ex;
    }
  }

  /**
   * Appends one frame.
   *
   * @param timestampSeconds simulated time, later than that of the frame before
   * @param qpos the {@code nq} position coordinates
   * @param event what happened in this frame, or null
   * @param metrics finite telemetry values by name, written in iteration order
   * @throws IOException if a file cannot be written
   */
  public void writeFrame(
      final double timestampSeconds,
      final double[] qpos,
      final @Nullable String event,
      final Map<String, Double> metrics)
      throws IOException {
    if (closed) {
      throw new IllegalStateException("This capture is closed");
    }
    if (!Double.isFinite(timestampSeconds) || timestampSeconds <= lastTimestampSeconds) {
      throw new IllegalArgumentException(
          "Time has to grow, but " + timestampSeconds + " follows " + lastTimestampSeconds);
    }
    if (qpos.length != nq) {
      throw new IllegalArgumentException("Expected " + nq + " qpos values, got " + qpos.length);
    }
    record.clear();
    record.putDouble(timestampSeconds);
    for (double value : qpos) {
      record.putDouble(requireFinite("qpos", value));
    }
    String line = jsonLine(timestampSeconds, event, metrics);
    states.write(record.array());
    telemetry.write(line);
    lastTimestampSeconds = timestampSeconds;
    frameCount++;
  }

  /**
   * Returns the number of frames written so far.
   *
   * @return frame count
   */
  public int frameCount() {
    return frameCount;
  }

  /**
   * Flushes the files and writes the frame count to the header.
   *
   * @throws IOException if a file cannot be written
   */
  @Override
  public void close() throws IOException {
    if (closed) {
      return;
    }
    closed = true;
    try (telemetry) {
      states.close();
    }
    try (RandomAccessFile file = new RandomAccessFile(statesFile.toFile(), "rw")) {
      file.seek(FRAME_COUNT_OFFSET);
      file.writeInt(Integer.reverseBytes(frameCount));
    }
  }

  private String jsonLine(
      final double timestampSeconds,
      final @Nullable String event,
      final Map<String, Double> metrics) {
    StringBuilder json = new StringBuilder(256);
    json.append("{\"frame\":").append(frameCount).append(",\"t\":").append(timestampSeconds);
    json.append(",\"event\":");
    if (event == null) {
      json.append("null");
    } else {
      appendString(json, event);
    }
    json.append(",\"metrics\":{");
    String separator = "";
    for (Map.Entry<String, Double> metric : metrics.entrySet()) {
      json.append(separator);
      appendString(json, metric.getKey());
      json.append(':').append(requireFinite(metric.getKey(), metric.getValue()));
      separator = ",";
    }
    return json.append("}}\n").toString();
  }

  private static double requireFinite(final String name, final double value) {
    if (!Double.isFinite(value)) {
      throw new IllegalArgumentException(name + " must be finite, but is " + value);
    }
    return value;
  }

  private static void appendString(final StringBuilder json, final String text) {
    json.append('"');
    for (int i = 0; i < text.length(); i++) {
      char symbol = text.charAt(i);
      if (symbol == '"' || symbol == '\\') {
        json.append('\\').append(symbol);
      } else if (symbol < ' ' || symbol > '~') {
        json.append("\\u").append(HexFormat.of().toHexDigits(symbol));
      } else {
        json.append(symbol);
      }
    }
    json.append('"');
  }
}
