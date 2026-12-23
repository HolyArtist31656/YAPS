// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.exceptions;

import java.util.Objects;

/**
 * Thrown when a simulation config gets a value that cannot be simulated.
 *
 * <p>The message starts with the config method that rejected the value, so that is the line to fix
 * in your robot code.
 */
public final class RobotSimConfigurationException extends IllegalArgumentException {

  private static final long serialVersionUID = 1L;

  /**
   * Creates an exception for one config method.
   *
   * @param configMethod the method to fix, such as {@code "RobotSimConfig.withMass(Mass)"}
   * @param problem what is wrong with the value and what is allowed
   */
  public RobotSimConfigurationException(final String configMethod, final String problem) {
    super(
        Objects.requireNonNull(configMethod, "configMethod")
            + ": "
            + Objects.requireNonNull(problem, "problem"));
  }
}
