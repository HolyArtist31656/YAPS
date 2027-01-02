// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.teaser;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Deque;
import java.util.List;
import java.util.Set;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import yaps.core.nativebridge.NativePhysicsBridge;

/**
 * Order of the MuJoCo {@code qpos} vector of a loaded scene.
 *
 * <p>The native interface reports body poses and joint positions, but not {@code qpos} itself. For
 * a model with only free, slide and hinge joints they hold the same numbers: the pose of a body
 * with a free joint is its seven coordinates, and the others have one each. This class finds their
 * order in the MJCF, where MuJoCo numbers bodies and joints depth first. It rejects scenes for
 * which that would not hold, and it compares all names with the compiled model.
 */
final class PositionLayout {

  private static final int FREE_POSITIONS = 7;
  private static final int FREE_VELOCITIES = 6;

  /** Parts of a document that could add coordinates or change the type of a joint. */
  private static final Set<String> UNSUPPORTED_SECTIONS =
      Set.of("include", "default", "deformable");

  private static final Pattern COMMENT = Pattern.compile("<!--.*?-->", Pattern.DOTALL);
  private static final Pattern TAG =
      Pattern.compile("<(/?)(\\w+)((?:[^>\"']|\"[^\"]*\"|'[^']*')*?)(/?)>");

  /** Children that neither add bodies nor coordinates. */
  private static final Set<String> PLAIN_ELEMENTS =
      Set.of("geom", "site", "camera", "light", "inertial");

  /** One joint: a body index for a free joint, otherwise an index in the scalar joint list. */
  private record Coordinate(boolean free, int index) {}

  private final List<Coordinate> coordinates = new ArrayList<>();
  private final List<String> bodyNames = new ArrayList<>();
  private final List<String> jointNames = new ArrayList<>();
  private final double[] bodyState = new double[NativePhysicsBridge.BODY_STATE_VALUES];
  private final int nq;
  private final int nv;

  PositionLayout(final String mjcfXml, final NativePhysicsBridge bridge) {
    readTags(COMMENT.matcher(mjcfXml).replaceAll(""));
    if (!bodyNames.equals(bridge.bodyNames()) || !jointNames.equals(bridge.jointNames())) {
      throw new IllegalStateException(
          "The compiled model has other bodies or joints than its MJCF: "
              + bridge.bodyNames()
              + bridge.jointNames()
              + " instead of "
              + bodyNames
              + jointNames);
    }
    int freeJoints = coordinates.size() - jointNames.size();
    this.nq = FREE_POSITIONS * freeJoints + jointNames.size();
    this.nv = FREE_VELOCITIES * freeJoints + jointNames.size();
  }

  int nq() {
    return nq;
  }

  int nv() {
    return nv;
  }

  /** Reads the current {@code qpos} from the simulation. */
  double[] read(final NativePhysicsBridge bridge) {
    double[] qpos = new double[nq];
    int next = 0;
    for (Coordinate coordinate : coordinates) {
      if (coordinate.free()) {
        bridge.copyBodyState(coordinate.index(), bodyState);
        System.arraycopy(bodyState, 0, qpos, next, FREE_POSITIONS);
        next += FREE_POSITIONS;
      } else {
        qpos[next++] = bridge.jointPosition(coordinate.index());
      }
    }
    return qpos;
  }

  private void readTags(final String mjcfXml) {
    // Open elements, innermost first. Bodies are their index, all others -1.
    Deque<Integer> open = new ArrayDeque<>();
    boolean inWorld = false;
    Matcher tag = TAG.matcher(mjcfXml);
    while (tag.find()) {
      String name = tag.group(2);
      if (!tag.group(1).isEmpty()) {
        inWorld &= !name.equals("worldbody");
        open.pop();
        continue;
      }
      String attributes = tag.group(3);
      int index = -1;
      if (name.equals("worldbody")) {
        inWorld = true;
      } else if (!inWorld) {
        if (UNSUPPORTED_SECTIONS.contains(name)) {
          throw unsupported(name, attributes);
        }
      } else if (name.equals("body")) {
        index = bodyNames.size();
        bodyNames.add(requireName(name, attributes));
      } else if (name.equals("freejoint") || name.equals("joint")) {
        addJoint(name, attributes, open.element());
      } else if (!PLAIN_ELEMENTS.contains(name)) {
        throw unsupported(name, attributes);
      }
      if (tag.group(4).isEmpty()) {
        open.push(index);
      }
    }
  }

  private void addJoint(final String tag, final String attributes, final int body) {
    // MuJoCo numbers the joints of a body before those of its children, wherever they stand.
    if (body != bodyNames.size() - 1) {
      throw new IllegalArgumentException("Joints have to stand before the bodies inside a body");
    }
    switch (tag.equals("freejoint") ? "free" : attribute(attributes, "type")) {
      case "free" -> coordinates.add(new Coordinate(true, body));
      case "slide", "hinge" -> {
        coordinates.add(new Coordinate(false, jointNames.size()));
        jointNames.add(requireName(tag, attributes));
      }
      default -> throw unsupported(tag, attributes);
    }
  }

  private static String requireName(final String tag, final String attributes) {
    String name = attribute(attributes, "name");
    if (name.isEmpty()) {
      throw new IllegalArgumentException("A captured " + tag + " needs a name");
    }
    return name;
  }

  /** Returns the value of an attribute, or an empty string without it. */
  private static String attribute(final String attributes, final String name) {
    Matcher value =
        Pattern.compile("\\s" + name + "\\s*=\\s*(?:\"([^\"]*)\"|'([^']*)')").matcher(attributes);
    if (!value.find()) {
      return "";
    }
    return value.group(1) != null ? value.group(1) : value.group(2);
  }

  private static IllegalArgumentException unsupported(final String tag, final String attributes) {
    return new IllegalArgumentException(
        "A captured scene cannot use <"
            + tag
            + attributes
            + ">, because the order of its coordinates is not known");
  }
}
