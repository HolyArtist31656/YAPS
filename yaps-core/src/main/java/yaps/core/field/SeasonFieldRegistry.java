// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.field;

import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.Map;
import java.util.Objects;
import java.util.Optional;
import java.util.ServiceLoader;
import java.util.Set;
import yaps.spi.SeasonFieldProvider;

/** Immutable registry of {@link SeasonFieldProvider} packs discovered via {@link ServiceLoader}. */
public final class SeasonFieldRegistry {

  private final Map<String, SeasonFieldProvider> providersById;

  private SeasonFieldRegistry(final Map<String, SeasonFieldProvider> providersById) {
    this.providersById = Collections.unmodifiableMap(new LinkedHashMap<>(providersById));
  }

  /**
   * Discovers all {@link SeasonFieldProvider} implementations on the current class loader.
   *
   * @return populated season field registry
   */
  public static SeasonFieldRegistry discover() {
    Map<String, SeasonFieldProvider> found = new LinkedHashMap<>();
    ServiceLoader<SeasonFieldProvider> loader = ServiceLoader.load(SeasonFieldProvider.class);
    for (SeasonFieldProvider provider : loader) {
      String id = Objects.requireNonNull(provider.seasonIdentifier(), "seasonIdentifier");
      if (found.containsKey(id)) {
        throw new IllegalStateException("Duplicate SeasonFieldProvider identifier: " + id);
      }
      found.put(id, provider);
    }
    return new SeasonFieldRegistry(found);
  }

  /**
   * Looks up a discovered season field provider by its permanent identifier.
   *
   * @param seasonIdentifier lowercase field package identifier
   * @return matching provider if present
   */
  public Optional<SeasonFieldProvider> findByIdentifier(final String seasonIdentifier) {
    Objects.requireNonNull(seasonIdentifier, "seasonIdentifier must not be null");
    return Optional.ofNullable(providersById.get(seasonIdentifier));
  }

  /**
   * Returns an unmodifiable set of all discovered season field identifiers.
   *
   * @return discovered field identifiers
   */
  public Set<String> availableIdentifiers() {
    return providersById.keySet();
  }
}
