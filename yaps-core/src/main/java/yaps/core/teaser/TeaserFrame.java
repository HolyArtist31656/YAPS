// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.teaser;

import java.util.Map;
import org.jspecify.annotations.Nullable;

/** One sampled moment of a run. */
@SuppressWarnings("ArrayRecordComponent") // Never compared, and written out once.
record TeaserFrame(
    double timestampSeconds, double[] qpos, @Nullable String event, Map<String, Double> metrics) {}
