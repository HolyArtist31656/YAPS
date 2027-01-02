// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.nativebridge;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.IOException;
import java.io.UncheckedIOException;
import java.lang.foreign.MemoryLayout;
import java.lang.foreign.PaddingLayout;
import java.lang.foreign.StructLayout;
import java.lang.reflect.Field;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Objects;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import org.junit.jupiter.api.Named;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.MethodSource;

/**
 * Compares three descriptions of every struct that crosses the native boundary: the numbers written
 * out here, {@code yaps_physics_abi.h}, and the layouts in {@link NativePhysicsBridge}.
 *
 * <p>None of this needs the native library. If a struct is changed on purpose, change {@link
 * #PINNED} too: an old library would read the new struct wrongly.
 */
final class YapsNativeAbiContractTest {

  private static final Path HEADER = Path.of("../yaps-native/include/yaps/yaps_physics_abi.h");

  private static final Pattern COMMENT = Pattern.compile("/\\*.*?\\*/|//[^\\n]*", Pattern.DOTALL);
  private static final Pattern STRUCT =
      Pattern.compile("typedef\\s+struct\\s+(\\w+)\\s*\\{([^}]*)\\}\\s*(\\w+)\\s*;");
  private static final Pattern FIELD =
      Pattern.compile("(?:const\\s+)?(\\w+)\\s*(\\*?)\\s*(\\w+)\\s*(?:\\[(\\d+)\\])?");

  /** One struct member. An array is one member with the alignment of its elements. */
  private record Member(String name, long offset, long size, long alignment) {}

  private record Struct(String name, long size, long alignment, List<Member> members) {}

  private static final List<Struct> PINNED =
      List.of(
          struct(
              "YapsWorldConfig",
              40,
              8,
              number("gravity_z_meters_per_sec_sq", 0, 8),
              number("substep_seconds", 8, 8),
              number("deterministic_seed", 16, 8),
              number("max_bodies", 24, 4),
              number("max_actuators", 28, 4),
              number("worker_threads", 32, 4),
              number("reserved", 36, 4)),
          struct(
              "YapsActuatorCommand",
              24,
              8,
              number("actuator_id", 0, 4),
              number("control_mode", 4, 4),
              number("command_value", 8, 8),
              number("bus_voltage_volts", 16, 8)),
          struct(
              "YapsBodyState",
              112,
              8,
              number("body_id", 0, 4),
              number("contact_flags", 4, 4),
              number("position_x_meters", 8, 8),
              number("position_y_meters", 16, 8),
              number("position_z_meters", 24, 8),
              number("quaternion_w", 32, 8),
              number("quaternion_x", 40, 8),
              number("quaternion_y", 48, 8),
              number("quaternion_z", 56, 8),
              number("linear_velocity_x_mps", 64, 8),
              number("linear_velocity_y_mps", 72, 8),
              number("linear_velocity_z_mps", 80, 8),
              number("angular_velocity_x_rps", 88, 8),
              number("angular_velocity_y_rps", 96, 8),
              number("angular_velocity_z_rps", 104, 8)),
          struct(
              "YapsStepStats",
              32,
              8,
              number("total_substeps_executed", 0, 8),
              number("simulated_time_seconds", 8, 8),
              number("active_contact_count", 16, 4),
              number("solver_iterations_used", 20, 4),
              number("contact_buffer_full_warnings", 24, 4),
              number("constraint_buffer_full_warnings", 28, 4)),
          struct(
              "YapsJointState",
              24,
              8,
              number("joint_id", 0, 4),
              number("reserved", 4, 4),
              number("position", 8, 8),
              number("velocity", 16, 8)),
          struct(
              "YapsModelInfo",
              16,
              4,
              number("body_count", 0, 4),
              number("joint_count", 4, 4),
              number("scalar_joint_count", 8, 4),
              number("actuator_count", 12, 4)),
          struct(
              "YapsOverlap",
              16,
              8,
              number("geom_id", 0, 4),
              number("body_index", 4, 4),
              number("depth_m", 8, 8)),
          struct(
              "YapsMassProperties",
              56,
              8,
              number("total_mass_kg", 0, 8),
              new Member("total_center_m", 8, 24, 8),
              new Member("own_center_m", 32, 24, 8)),
          struct(
              "YapsRobotPlacement",
              96,
              8,
              number("mjcf_xml", 0, 8),
              number("asset_directory", 8, 8),
              number("root_body", 16, 8),
              number("name_prefix", 24, 8),
              number("origin_x_m", 32, 8),
              number("origin_y_m", 40, 8),
              number("origin_z_m", 48, 8),
              number("wheel_offset_x_m", 56, 8),
              number("wheel_offset_y_m", 64, 8),
              number("wheel_center_z_m", 72, 8),
              number("wheel_radius_m", 80, 8),
              number("middle_wheel_drop_m", 88, 8)));

  /** Structs that the bridge reads at fixed offsets, without a {@link StructLayout} to compare. */
  private static final List<String> WITHOUT_JAVA_LAYOUT =
      List.of("YapsOverlap", "YapsMassProperties");

  private static Struct struct(
      final String name, final long size, final long alignment, final Member... members) {
    return new Struct(name, size, alignment, List.of(members));
  }

  /** A number or pointer, which is aligned to its own size. */
  private static Member number(final String name, final long offset, final long size) {
    return new Member(name, offset, size, size);
  }

  private static List<Named<Struct>> pinned() {
    return PINNED.stream().map(s -> Named.of(s.name(), s)).toList();
  }

  private static List<Named<Struct>> pinnedWithJavaLayout() {
    return pinned().stream().filter(s -> !WITHOUT_JAVA_LAYOUT.contains(s.getName())).toList();
  }

  private static long sizeOf(final String type) {
    return switch (type) {
      case "double", "uint64_t", "int64_t" -> 8L;
      case "uint32_t", "int32_t" -> 4L;
      default -> throw new AssertionError("Unknown field type in the C header: " + type);
    };
  }

  private static long alignUp(final long offset, final long alignment) {
    return Math.ceilDiv(offset, alignment) * alignment;
  }

  /** Lays out the structs of the header by the C rules of every supported 64-bit platform. */
  private static Map<String, Struct> headerStructs() {
    final String source;
    try {
      source = COMMENT.matcher(Files.readString(HEADER)).replaceAll(" ");
    } catch (IOException e) {
      throw new UncheckedIOException(e);
    }
    assertFalse(source.contains("#pragma pack"), "packing would change the layout rules");
    Map<String, Struct> structs = new LinkedHashMap<>();
    Matcher struct = STRUCT.matcher(source);
    while (struct.find()) {
      String name = struct.group(3);
      assertEquals(struct.group(1), name, "struct tag and typedef");
      List<Member> members = new ArrayList<>();
      long end = 0L;
      long alignment = 1L;
      String body = struct.group(2).strip();
      assertTrue(body.endsWith(";"), name);
      for (String declaration : body.substring(0, body.length() - 1).split(";", -1)) {
        Matcher field = FIELD.matcher(declaration.strip());
        assertTrue(field.matches(), () -> name + " has an unreadable field: " + declaration);
        long element = field.group(2).isEmpty() ? sizeOf(field.group(1)) : 8L;
        long count = field.group(4) == null ? 1L : Long.parseLong(field.group(4));
        long offset = alignUp(end, element);
        members.add(new Member(field.group(3), offset, element * count, element));
        end = offset + element * count;
        alignment = Math.max(alignment, element);
      }
      structs.put(name, new Struct(name, alignUp(end, alignment), alignment, members));
    }
    return structs;
  }

  /** Returns every struct layout of the bridge under its C name. */
  private static Map<String, StructLayout> bridgeLayouts() {
    Map<String, StructLayout> layouts = new LinkedHashMap<>();
    for (Field field : NativePhysicsBridge.class.getDeclaredFields()) {
      if (field.getType() == StructLayout.class) {
        field.setAccessible(true);
        try {
          layouts.put(cName(field.getName()), (StructLayout) field.get(null));
        } catch (IllegalAccessException e) {
          throw new AssertionError(e);
        }
      }
    }
    return layouts;
  }

  /** Turns {@code ROBOT_PLACEMENT_LAYOUT} into {@code YapsRobotPlacement}. */
  private static String cName(final String constant) {
    StringBuilder name = new StringBuilder("Yaps");
    for (String word : constant.replaceFirst("_LAYOUT$", "").split("_", -1)) {
      name.append(word.charAt(0)).append(word.substring(1).toLowerCase(Locale.ROOT));
    }
    return name.toString();
  }

  /** Reads offsets by name, as an accessor would, and keeps padding visible as a member. */
  private static Struct describe(final String name, final StructLayout layout) {
    List<Member> members = new ArrayList<>();
    for (MemoryLayout member : layout.memberLayouts()) {
      String field = member.name().orElse("(unnamed)");
      long offset =
          member.name().isPresent()
              ? layout.byteOffset(MemoryLayout.PathElement.groupElement(field))
              : -1L;
      members.add(new Member(field, offset, member.byteSize(), member.byteAlignment()));
    }
    return new Struct(name, layout.byteSize(), layout.byteAlignment(), members);
  }

  private static void assertNoPadding(final Struct struct) {
    long end = 0L;
    for (Member member : struct.members()) {
      assertEquals(end, member.offset(), () -> struct.name() + " has a gap at " + member.name());
      end += member.size();
    }
    assertEquals(end, struct.size(), () -> struct.name() + " has padding at its end");
  }

  @ParameterizedTest
  @MethodSource("pinned")
  void headerHasThePinnedLayout(final Struct expected) {
    assertEquals(expected, headerStructs().get(expected.name()));
  }

  @ParameterizedTest
  @MethodSource("pinnedWithJavaLayout")
  void bridgeHasThePinnedLayout(final Struct expected) {
    StructLayout layout = Objects.requireNonNull(bridgeLayouts().get(expected.name()));
    assertEquals(expected.size(), layout.byteSize(), "byteSize");
    assertEquals(expected.alignment(), layout.byteAlignment(), "byteAlignment");
    for (Member member : expected.members()) {
      assertEquals(
          member.offset(),
          layout.byteOffset(MemoryLayout.PathElement.groupElement(member.name())),
          () -> "byteOffset of " + member.name());
    }
    // Also compares the order, size and alignment of the fields, and finds extra ones.
    assertEquals(expected, describe(expected.name(), layout));
  }

  /** Covers structs that are added later, before anyone pins them. */
  @Test
  void everyBridgeLayoutMatchesTheHeader() {
    Map<String, Struct> header = headerStructs();
    Map<String, StructLayout> layouts = bridgeLayouts();
    assertTrue(layouts.size() >= pinnedWithJavaLayout().size(), "layouts found by reflection");
    layouts.forEach((name, layout) -> assertEquals(header.get(name), describe(name, layout), name));
  }

  @Test
  void noStructHasPadding() {
    Map<String, Struct> header = headerStructs();
    assertTrue(header.size() >= PINNED.size(), "structs found in the header");
    header.values().forEach(YapsNativeAbiContractTest::assertNoPadding);
    bridgeLayouts()
        .forEach(
            (name, layout) -> {
              assertTrue(
                  layout.memberLayouts().stream().noneMatch(PaddingLayout.class::isInstance), name);
              assertNoPadding(describe(name, layout));
            });
  }
}
