// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.teaser;

import java.util.List;

/** A scripted run that always gives the same frames. */
interface TeaserScenario {

  /** Returns the name of the scene and of its folder. */
  String sceneId();

  /** Returns the frames per simulated second. */
  double sampleHz();

  /** Returns the complete scene. */
  String mjcf();

  /** Runs the scene from its start and returns its frames. */
  List<TeaserFrame> simulate(TeaserSimulation simulation);
}
