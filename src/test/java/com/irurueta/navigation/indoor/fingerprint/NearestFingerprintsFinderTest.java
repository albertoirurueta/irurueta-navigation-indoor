/*
 * Copyright (C) 2018 Alberto Irurueta Carro (alberto@irurueta.com)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *         http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */
package com.irurueta.navigation.indoor.fingerprint;

import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.Point2D;
import com.irurueta.navigation.indoor.RadioSource;
import com.irurueta.navigation.indoor.RssiFingerprint;
import com.irurueta.navigation.indoor.RssiFingerprintLocated;
import com.irurueta.navigation.indoor.RssiFingerprintLocated2D;
import com.irurueta.navigation.indoor.RssiReading;
import com.irurueta.navigation.indoor.WifiAccessPoint;
import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;

/**
 * Tests for {@link NearestFingerprintsFinder}.
 */
class NearestFingerprintsFinderTest {

    /**
     * Carrier frequency of the access points, expressed in Hz.
     */
    private static final double FREQUENCY = 2.4e9;

    /**
     * First access point.
     */
    private static final WifiAccessPoint FIRST_SOURCE = new WifiAccessPoint("first", FREQUENCY);

    /**
     * Second access point.
     */
    private static final WifiAccessPoint SECOND_SOURCE = new WifiAccessPoint("second", FREQUENCY);

    /**
     * Located fingerprint whose readings have the closest values to the searched ones.
     */
    private static final RssiFingerprintLocated<RadioSource, RssiReading<RadioSource>, Point2D> CLOSEST_VALUES =
            located(-52.0, -58.0);

    /**
     * Located fingerprint whose readings have the same shape as the searched ones, but a large bias.
     */
    private static final RssiFingerprintLocated<RadioSource, RssiReading<RadioSource>, Point2D> CLOSEST_SHAPE =
            located(-80.0, -90.0);

    /**
     * Fingerprint being searched.
     */
    private static final RssiFingerprint<RadioSource, RssiReading<RadioSource>> TARGET =
            new RssiFingerprint<>(readings(-50.0, -60.0));

    /**
     * A null collection of located fingerprints is rejected.
     */
    @Test
    void constructor_whenLocatedFingerprintsIsNull_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException.class, () -> new NearestFingerprintsFinder<Point2D>(null, true));
        assertThrows(IllegalArgumentException.class, () -> new NearestFingerprintsFinder<Point2D>(null, false));
    }

    /**
     * When means are removed, the fingerprint having readings with the same shape is the nearest one.
     */
    @Test
    void findKNearestTo_whenMeansAreRemoved_ignoresBias() {
        final var finder = new NearestFingerprintsFinder<>(List.of(CLOSEST_VALUES, CLOSEST_SHAPE), true);

        final var result = finder.findKNearestTo(TARGET, 1);

        assertEquals(1, result.size());
        assertSame(CLOSEST_SHAPE, result.getFirst());
    }

    /**
     * When readings are directly used, the fingerprint having readings with the closest values is the
     * nearest one.
     */
    @Test
    void findKNearestTo_whenReadingsAreDirectlyUsed_usesValues() {
        final var finder = new NearestFingerprintsFinder<>(List.of(CLOSEST_SHAPE, CLOSEST_VALUES), false);

        final var result = finder.findKNearestTo(TARGET, 1);

        assertEquals(1, result.size());
        assertSame(CLOSEST_VALUES, result.getFirst());
    }

    /**
     * Creates a located fingerprint.
     *
     * @param firstRssi  RSSI of the first access point.
     * @param secondRssi RSSI of the second access point.
     * @return located fingerprint.
     */
    private static RssiFingerprintLocated<RadioSource, RssiReading<RadioSource>, Point2D> located(
            final double firstRssi, final double secondRssi) {
        return new RssiFingerprintLocated2D<>(readings(firstRssi, secondRssi), new InhomogeneousPoint2D());
    }

    /**
     * Creates readings of both access points.
     *
     * @param firstRssi  RSSI of the first access point.
     * @param secondRssi RSSI of the second access point.
     * @return readings.
     */
    private static List<RssiReading<RadioSource>> readings(final double firstRssi, final double secondRssi) {
        return List.of(new RssiReading<>(FIRST_SOURCE, firstRssi), new RssiReading<>(SECOND_SOURCE, secondRssi));
    }
}
