/*
 * Copyright (C) 2026 Alberto Irurueta Carro (alberto@irurueta.com)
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
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.Point;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Point3D;
import com.irurueta.navigation.indoor.RadioSource;
import com.irurueta.navigation.indoor.RadioSourceLocated;
import com.irurueta.navigation.indoor.RssiFingerprint;
import com.irurueta.navigation.indoor.RssiFingerprintLocated;
import com.irurueta.navigation.indoor.RssiFingerprintLocated2D;
import com.irurueta.navigation.indoor.RssiFingerprintLocated3D;
import com.irurueta.navigation.indoor.RssiReading;
import com.irurueta.navigation.indoor.WifiAccessPoint;
import com.irurueta.navigation.indoor.WifiAccessPointLocated2D;
import com.irurueta.navigation.indoor.WifiAccessPointLocated3D;

import java.util.ArrayList;
import java.util.List;

/**
 * Data used by the tests of the builders of fingerprint estimators. All data is noiseless and deterministic.
 */
final class BuilderTestData {

    /**
     * Frequency of the radio sources expressed in Hz.
     */
    private static final double FREQUENCY = 2.4e9;

    /**
     * Speed of light expressed in meters per second.
     */
    private static final double SPEED_OF_LIGHT = 299792458.0;

    /**
     * Transmitted power of the radio sources expressed in dBm.
     */
    private static final double TRANSMITTED_POWER_DBM = -30.0;

    /**
     * Path-loss exponent used to generate readings.
     */
    private static final double PATH_LOSS_EXPONENT = 2.0;

    /**
     * Number of fingerprints along each axis.
     */
    private static final int GRID_SIZE = 6;

    /**
     * Distance between consecutive fingerprints of the grid expressed in meters.
     */
    private static final double GRID_STEP = 1.0;

    /**
     * Height difference between the two layers of 3D fingerprints.
     */
    private static final double LAYER_HEIGHT = 1.5;

    /**
     * Coordinates of the radio sources in 2D.
     */
    private static final double[][] SOURCES_2D = {{-4.0, -3.0}, {9.0, -2.0}, {8.0, 9.0}, {-3.0, 8.0}};

    /**
     * Coordinates of the radio sources in 3D.
     */
    private static final double[][] SOURCES_3D = {
            {-4.0, -3.0, -2.0}, {9.0, -2.0, 3.0}, {8.0, 9.0, -3.0}, {-3.0, 8.0, 4.0}, {2.0, 3.0, 7.0}};

    /**
     * Constructor.
     */
    private BuilderTestData() {
    }

    /**
     * Gets position at which the non-located fingerprint is measured in 2D.
     *
     * @return position.
     */
    static Point2D position2D() {
        return new InhomogeneousPoint2D(2.2, 2.7);
    }

    /**
     * Gets position at which the non-located fingerprint is measured in 3D.
     *
     * @return position.
     */
    static Point3D position3D() {
        return new InhomogeneousPoint3D(2.2, 2.7, 0.6);
    }

    /**
     * Creates located radio sources in 2D.
     *
     * @return radio sources.
     */
    static List<RadioSourceLocated<Point2D>> sources2D() {
        final var result = new ArrayList<RadioSourceLocated<Point2D>>();
        for (var i = 0; i < SOURCES_2D.length; i++) {
            result.add(new WifiAccessPointLocated2D("bssid" + i, FREQUENCY,
                    new InhomogeneousPoint2D(SOURCES_2D[i][0], SOURCES_2D[i][1])));
        }
        return result;
    }

    /**
     * Creates located radio sources in 3D.
     *
     * @return radio sources.
     */
    static List<RadioSourceLocated<Point3D>> sources3D() {
        final var result = new ArrayList<RadioSourceLocated<Point3D>>();
        for (var i = 0; i < SOURCES_3D.length; i++) {
            result.add(new WifiAccessPointLocated3D("bssid" + i, FREQUENCY,
                    new InhomogeneousPoint3D(SOURCES_3D[i][0], SOURCES_3D[i][1], SOURCES_3D[i][2])));
        }
        return result;
    }

    /**
     * Creates located fingerprints in 2D.
     *
     * @return located fingerprints.
     */
    static List<RssiFingerprintLocated<RadioSource, RssiReading<RadioSource>, Point2D>> locatedFingerprints2D() {
        final var sources = sources2D();
        final var result = new ArrayList<RssiFingerprintLocated<RadioSource, RssiReading<RadioSource>, Point2D>>();
        for (var i = 0; i < GRID_SIZE; i++) {
            for (var j = 0; j < GRID_SIZE; j++) {
                final var position = new InhomogeneousPoint2D(i * GRID_STEP, j * GRID_STEP);
                result.add(new RssiFingerprintLocated2D<>(readings(sources, position), position));
            }
        }
        return result;
    }

    /**
     * Creates located fingerprints in 3D.
     *
     * @return located fingerprints.
     */
    static List<RssiFingerprintLocated<RadioSource, RssiReading<RadioSource>, Point3D>> locatedFingerprints3D() {
        final var sources = sources3D();
        final var result = new ArrayList<RssiFingerprintLocated<RadioSource, RssiReading<RadioSource>, Point3D>>();
        for (var i = 0; i < GRID_SIZE; i++) {
            for (var j = 0; j < GRID_SIZE; j++) {
                for (var k = 0; k < 2; k++) {
                    final var position = new InhomogeneousPoint3D(i * GRID_STEP, j * GRID_STEP, k * LAYER_HEIGHT);
                    result.add(new RssiFingerprintLocated3D<>(readings(sources, position), position));
                }
            }
        }
        return result;
    }

    /**
     * Creates the fingerprint measured at {@link #position2D()}.
     *
     * @return fingerprint.
     */
    static RssiFingerprint<RadioSource, RssiReading<RadioSource>> fingerprint2D() {
        return new RssiFingerprint<>(readings(sources2D(), position2D()));
    }

    /**
     * Creates the fingerprint measured at {@link #position3D()}.
     *
     * @return fingerprint.
     */
    static RssiFingerprint<RadioSource, RssiReading<RadioSource>> fingerprint3D() {
        return new RssiFingerprint<>(readings(sources3D(), position3D()));
    }

    /**
     * Creates the readings received at a position from all the sources.
     *
     * @param sources located radio sources.
     * @param position position where readings are measured.
     * @param <P> type of point.
     * @return readings.
     */
    private static <P extends Point<P>> List<RssiReading<RadioSource>> readings(
            final List<RadioSourceLocated<P>> sources, final P position) {
        final var k = SPEED_OF_LIGHT / (4.0 * Math.PI * FREQUENCY);
        final var result = new ArrayList<RssiReading<RadioSource>>();
        for (final var source : sources) {
            final var distance = source.getPosition().distanceTo(position);
            final var rssi = TRANSMITTED_POWER_DBM + 10.0 * PATH_LOSS_EXPONENT * Math.log10(k / distance);
            result.add(new RssiReading<>(
                    new WifiAccessPoint(((WifiAccessPoint) source).getBssid(), FREQUENCY), rssi));
        }
        return result;
    }
}
