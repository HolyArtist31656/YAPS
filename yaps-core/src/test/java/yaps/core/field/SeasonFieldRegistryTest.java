// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.field;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.StringReader;
import javax.xml.parsers.DocumentBuilderFactory;
import org.junit.jupiter.api.Test;
import org.xml.sax.InputSource;
import yaps.spi.SeasonFieldManifest;
import yaps.spi.SeasonFieldProvider;

/** Verification tests for ServiceLoader season field discovery and MJCF fragment validity. */
final class SeasonFieldRegistryTest {

  @Test
  void serviceLoaderDiscoversStandardArenaFieldProvider() throws Exception {
    SeasonFieldRegistry registry = SeasonFieldRegistry.discover();
    assertTrue(registry.availableIdentifiers().contains(StandardArenaFieldProvider.SEASON_ID));

    SeasonFieldProvider provider =
        registry.findByIdentifier(StandardArenaFieldProvider.SEASON_ID).orElseThrow();
    SeasonFieldManifest manifest = provider.manifest();
    assertEquals(16.54, manifest.fieldLengthMeters(), 1.0e-9);
    assertEquals(8.21, manifest.fieldWidthMeters(), 1.0e-9);
    assertEquals(2, manifest.obstacles().size());
    assertEquals(64, manifest.collisionAssetDigest().length());

    String mjcf = provider.mjcfFieldFragment();
    assertTrue(mjcf.contains("blue_midfield_pillar"));
    assertTrue(mjcf.contains("red_midfield_pillar"));
    DocumentBuilderFactory.newInstance()
        .newDocumentBuilder()
        .parse(new InputSource(new StringReader(mjcf)));
  }
}
