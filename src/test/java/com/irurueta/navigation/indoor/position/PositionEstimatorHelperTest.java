/*
 * Copyright (C) 2019 Alberto Irurueta Carro (alberto@irurueta.com)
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
package com.irurueta.navigation.indoor.position;

import com.irurueta.algebra.Matrix;
import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.Point2D;
import com.irurueta.navigation.LockedException;
import com.irurueta.navigation.lateration.LaterationSolver;
import com.irurueta.navigation.lateration.LaterationSolverListener;
import com.irurueta.navigation.lateration.NonLinearLeastSquaresLaterationSolver;
import com.irurueta.navigation.indoor.Fingerprint;
import com.irurueta.navigation.indoor.RangingAndRssiFingerprint;
import com.irurueta.navigation.indoor.RangingAndRssiReading;
import com.irurueta.navigation.indoor.RangingFingerprint;
import com.irurueta.navigation.indoor.RangingReading;
import com.irurueta.navigation.indoor.Reading;
import com.irurueta.navigation.indoor.RssiFingerprint;
import com.irurueta.navigation.indoor.RssiReading;
import com.irurueta.navigation.indoor.Utils;
import com.irurueta.navigation.indoor.WifiAccessPoint;
import com.irurueta.navigation.indoor.WifiAccessPointLocated2D;
import com.irurueta.navigation.indoor.WifiAccessPointWithPowerAndLocated2D;
import com.irurueta.statistics.UniformRandomizer;
import java.util.ArrayList;
import java.util.Arrays;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.ArgumentMatchers.any;
import static org.mockito.Mockito.doThrow;
import static org.mockito.Mockito.mock;

class PositionEstimatorHelperTest {

    private static final double FREQUENCY = 2.4e9; // (Hz)

    private static final int MIN_SOURCES = 3;
    private static final int MAX_SOURCES = 10;

    private static final double MIN_POS = -50.0;
    private static final double MAX_POS = 50.0;

    private static final double MIN_RSSI = -100;
    private static final double MAX_RSSI = -50;

    private static final double MIN_PATH_LOSS_EXPONENT = 1.6;
    private static final double MAX_PATH_LOSS_EXPONENT = 2.0;

    private static final double SPEED_OF_LIGHT = 299792458.0;

    private static final int TIMES = 5;

    private static final double ABSOLUTE_ERROR = 1e-6;

    private static final double FALLBACK_DISTANCE_STANDARD_DEVIATION = 1e-3;

    private static final double TX_POWER_VARIANCE = 0.1;
    private static final double RX_POWER_VARIANCE = 0.5;
    private static final double PATH_LOSS_EXPONENT_VARIANCE = 0.001;

    private static final double POSITION_VARIANCE = 0.01;

    @Test
    void hasEnoughData_whenDataIsMissingOrInsufficient_returnsFalse() {
        final var sources = Arrays.asList("a", "b");
        final var fingerprint = new RssiFingerprint<WifiAccessPoint, RssiReading<WifiAccessPoint>>(Arrays.asList(
                new RssiReading<>(new WifiAccessPoint("1", FREQUENCY), MIN_RSSI),
                new RssiReading<>(new WifiAccessPoint("2", FREQUENCY), MAX_RSSI)));

        assertTrue(PositionEstimatorHelper.hasEnoughData(sources, fingerprint, 2));
        assertFalse(PositionEstimatorHelper.hasEnoughData(null, fingerprint, 2));
        assertFalse(PositionEstimatorHelper.hasEnoughData(sources, null, 2));
        assertFalse(PositionEstimatorHelper.hasEnoughData(sources, fingerprint, 3));
        assertFalse(PositionEstimatorHelper.hasEnoughData(sources, new RssiFingerprint<>(), 1));
    }

    @Test
    void checkSources_whenNullOrTooFew_throwsIllegalArgumentException() {
        final var sources = Arrays.asList("a", "b");

        assertDoesNotThrow(() -> PositionEstimatorHelper.checkSources(sources, 2));
        assertThrows(IllegalArgumentException.class, () -> PositionEstimatorHelper.checkSources(null, 2));
        assertThrows(IllegalArgumentException.class, () -> PositionEstimatorHelper.checkSources(sources, 3));
    }

    @Test
    void checkQualityScores_whenNullOrTooFew_throwsIllegalArgumentException() {
        final var scores = new double[]{1.0, 2.0};

        assertDoesNotThrow(() -> PositionEstimatorHelper.checkQualityScores(scores, 2));
        assertThrows(IllegalArgumentException.class, () -> PositionEstimatorHelper.checkQualityScores(null, 2));
        assertThrows(IllegalArgumentException.class, () -> PositionEstimatorHelper.checkQualityScores(scores, 3));
    }

    @Test
    void toDoubleArray_whenValuesProvided_returnsSameValues() {
        assertArrayEquals(new double[]{1.0, 2.0}, PositionEstimatorHelper.toDoubleArray(Arrays.asList(1.0, 2.0)));
    }

    @Test
    void buildPositionsAndDistances_whenRssiReadings_buildsPositionsAndDistances() {
        final var randomizer = new UniformRandomizer();

        for (var t = 0; t < TIMES; t++) {
            final var numSources = randomizer.nextInt(MIN_SOURCES, MAX_SOURCES);

            final var position = new InhomogeneousPoint2D(
                    randomizer.nextDouble(MIN_POS, MAX_POS), randomizer.nextDouble(MIN_POS, MAX_POS));
            final var pathLossExponent = randomizer.nextDouble(MIN_PATH_LOSS_EXPONENT, MAX_PATH_LOSS_EXPONENT);

            final var sources = new ArrayList<WifiAccessPointWithPowerAndLocated2D>();
            final var readings = new ArrayList<RssiReading<WifiAccessPoint>>();
            for (var i = 0; i < numSources; i++) {
                final var accessPointPosition = new InhomogeneousPoint2D(
                        randomizer.nextDouble(MIN_POS, MAX_POS), randomizer.nextDouble(MIN_POS, MAX_POS));

                final var transmittedPowerdBm = randomizer.nextDouble(MIN_RSSI, MAX_RSSI);
                final var transmittedPower = Utils.dBmToPower(transmittedPowerdBm);
                final var bssid = String.valueOf(i);

                final var locatedAccessPoint = WifiAccessPointWithPowerAndLocated2D.builder(bssid, FREQUENCY,
                                transmittedPowerdBm, accessPointPosition)
                        .pathLossExponent(pathLossExponent)
                        .build();
                sources.add(locatedAccessPoint);

                final var accessPoint = new WifiAccessPoint(bssid, FREQUENCY);

                final var distance = position.distanceTo(accessPointPosition);

                final var rssi = Utils.powerTodBm(receivedPower(transmittedPower, distance, pathLossExponent));

                readings.add(new RssiReading<>(accessPoint, rssi));
            }

            final var fingerprint = new RssiFingerprint<>(readings);

            final var positions = new ArrayList<Point2D>();
            final var distances = new ArrayList<Double>();
            PositionEstimatorHelper.buildPositionsAndDistances(sources, fingerprint, positions, distances);

            // check that positions and distances are not modified if no sources or
            // fingerprint are provided
            PositionEstimatorHelper.buildPositionsAndDistances(null, null, positions, distances);

            // check
            assertEquals(numSources, positions.size());
            assertEquals(numSources, distances.size());

            for (var i = 0; i < numSources; i++) {
                assertEquals(sources.get(i).getPosition(), positions.get(i));
                assertTrue(distances.get(i) > 0.0);
            }
        }
    }

    @Test
    void buildPositionsAndDistances_whenRangingReadings_buildsPositionsAndDistances() {
        final var randomizer = new UniformRandomizer();

        for (var t = 0; t < TIMES; t++) {
            final var numSources = randomizer.nextInt(MIN_SOURCES, MAX_SOURCES);

            final var position = new InhomogeneousPoint2D(
                    randomizer.nextDouble(MIN_POS, MAX_POS), randomizer.nextDouble(MIN_POS, MAX_POS));
            final var pathLossExponent = randomizer.nextDouble(MIN_PATH_LOSS_EXPONENT, MAX_PATH_LOSS_EXPONENT);

            final var sources = new ArrayList<WifiAccessPointWithPowerAndLocated2D>();
            final var readings = new ArrayList<RangingReading<WifiAccessPoint>>();
            for (var i = 0; i < numSources; i++) {
                final var accessPointPosition = new InhomogeneousPoint2D(
                        randomizer.nextDouble(MIN_POS, MAX_POS), randomizer.nextDouble(MIN_POS, MAX_POS));

                final var transmittedPowerdBm = randomizer.nextDouble(MIN_RSSI, MAX_RSSI);
                final var bssid = String.valueOf(i);

                final var locatedAccessPoint = WifiAccessPointWithPowerAndLocated2D.builder(bssid, FREQUENCY,
                                transmittedPowerdBm, accessPointPosition)
                        .pathLossExponent(pathLossExponent)
                        .build();
                sources.add(locatedAccessPoint);

                final var accessPoint = new WifiAccessPoint(bssid, FREQUENCY);

                final var distance = position.distanceTo(accessPointPosition);

                readings.add(new RangingReading<>(accessPoint, distance));
            }

            final var fingerprint = new RangingFingerprint<>(readings);

            final var positions = new ArrayList<Point2D>();
            final var distances = new ArrayList<Double>();
            PositionEstimatorHelper.buildPositionsAndDistances(sources, fingerprint, positions, distances);

            // check that positions and distances are not modified if no sources or
            // fingerprint are provided
            PositionEstimatorHelper.buildPositionsAndDistances(null, null, positions, distances);

            // check
            assertEquals(numSources, positions.size());
            assertEquals(numSources, distances.size());

            for (var i = 0; i < numSources; i++) {
                assertEquals(sources.get(i).getPosition(), positions.get(i));
                assertEquals(distances.get(i), readings.get(i).getDistance(), 0.0);
            }
        }
    }

    @Test
    void buildPositionsAndDistances_whenRangingAndRssiReadings_buildsTwoEntriesPerReading() {
        final var randomizer = new UniformRandomizer();

        for (var t = 0; t < TIMES; t++) {
            final var numSources = randomizer.nextInt(MIN_SOURCES, MAX_SOURCES);

            final var position = new InhomogeneousPoint2D(
                    randomizer.nextDouble(MIN_POS, MAX_POS), randomizer.nextDouble(MIN_POS, MAX_POS));
            final var pathLossExponent = randomizer.nextDouble(MIN_PATH_LOSS_EXPONENT, MAX_PATH_LOSS_EXPONENT);

            final var sources = new ArrayList<WifiAccessPointWithPowerAndLocated2D>();
            final var readings = new ArrayList<RangingAndRssiReading<WifiAccessPoint>>();
            for (var i = 0; i < numSources; i++) {
                final var accessPointPosition = new InhomogeneousPoint2D(
                        randomizer.nextDouble(MIN_POS, MAX_POS), randomizer.nextDouble(MIN_POS, MAX_POS));

                final var transmittedPowerdBm = randomizer.nextDouble(MIN_RSSI, MAX_RSSI);
                final var transmittedPower = Utils.dBmToPower(transmittedPowerdBm);
                final var bssid = String.valueOf(i);

                final var locatedAccessPoint = WifiAccessPointWithPowerAndLocated2D.builder(bssid, FREQUENCY,
                                transmittedPowerdBm, accessPointPosition)
                        .pathLossExponent(pathLossExponent)
                        .build();
                sources.add(locatedAccessPoint);

                final var accessPoint = new WifiAccessPoint(bssid, FREQUENCY);

                final var distance = position.distanceTo(accessPointPosition);

                final var rssi = Utils.powerTodBm(receivedPower(transmittedPower, distance, pathLossExponent));

                readings.add(new RangingAndRssiReading<>(accessPoint, distance, rssi));
            }

            final var fingerprint = new RangingAndRssiFingerprint<>(readings);

            final var positions = new ArrayList<Point2D>();
            final var distances = new ArrayList<Double>();
            PositionEstimatorHelper.buildPositionsAndDistances(sources, fingerprint, positions, distances);

            // check that positions and distances are not modified if no sources or
            // fingerprint are provided
            PositionEstimatorHelper.buildPositionsAndDistances(null, null, positions, distances);

            // check
            assertEquals(2 * numSources, positions.size());
            assertEquals(2 * numSources, distances.size());

            for (int i = 0, j = 0; i < numSources; i++, j += 2) {
                assertEquals(sources.get(i).getPosition(), positions.get(j));
                assertEquals(sources.get(i).getPosition(), positions.get(j + 1));
                assertEquals(distances.get(j), distances.get(j + 1), ABSOLUTE_ERROR);
                assertEquals(distances.get(j), readings.get(i).getDistance(), 0.0);
                assertEquals(distances.get(j + 1), readings.get(i).getDistance(), ABSOLUTE_ERROR);
            }
        }
    }

    @Test
    void buildPositionsAndDistances_whenSourcesWithoutPower_buildsNothing() {
        final var randomizer = new UniformRandomizer();

        for (var t = 0; t < TIMES; t++) {
            final var numSources = randomizer.nextInt(MIN_SOURCES, MAX_SOURCES);

            final var position = new InhomogeneousPoint2D(
                    randomizer.nextDouble(MIN_POS, MAX_POS), randomizer.nextDouble(MIN_POS, MAX_POS));
            final var pathLossExponent = randomizer.nextDouble(MIN_PATH_LOSS_EXPONENT, MAX_PATH_LOSS_EXPONENT);

            final var sources = new ArrayList<WifiAccessPointLocated2D>();
            final var readings = new ArrayList<RssiReading<WifiAccessPoint>>();
            for (var i = 0; i < numSources; i++) {
                final var accessPointPosition = new InhomogeneousPoint2D(
                        randomizer.nextDouble(MIN_POS, MAX_POS), randomizer.nextDouble(MIN_POS, MAX_POS));

                final var transmittedPowerdBm = randomizer.nextDouble(MIN_RSSI, MAX_RSSI);
                final var transmittedPower = Utils.dBmToPower(transmittedPowerdBm);
                final var bssid = String.valueOf(i);

                final var locatedAccessPoint = new WifiAccessPointLocated2D(bssid, FREQUENCY, accessPointPosition);
                sources.add(locatedAccessPoint);

                final var accessPoint = new WifiAccessPoint(bssid, FREQUENCY);

                final var distance = position.distanceTo(accessPointPosition);

                final var rssi = Utils.powerTodBm(receivedPower(transmittedPower, distance, pathLossExponent));

                readings.add(new RssiReading<>(accessPoint, rssi));
            }

            final var fingerprint = new RssiFingerprint<>(readings);

            final var positions = new ArrayList<Point2D>();
            final var distances = new ArrayList<Double>();
            PositionEstimatorHelper.buildPositionsAndDistances(sources, fingerprint, positions, distances);

            // check
            assertTrue(positions.isEmpty());
            assertTrue(distances.isEmpty());
        }
    }

    @Test
    void buildPositionsDistancesAndDistanceStandardDeviations_whenRssiReadings_buildsStandardDeviations() {
        final var randomizer = new UniformRandomizer();

        for (var t = 0; t < TIMES; t++) {
            final var numSources = randomizer.nextInt(MIN_SOURCES, MAX_SOURCES);

            final var position = new InhomogeneousPoint2D(
                    randomizer.nextDouble(MIN_POS, MAX_POS), randomizer.nextDouble(MIN_POS, MAX_POS));
            final var pathLossExponent = randomizer.nextDouble(MIN_PATH_LOSS_EXPONENT, MAX_PATH_LOSS_EXPONENT);

            final var sources = new ArrayList<WifiAccessPointWithPowerAndLocated2D>();
            final var readings = new ArrayList<RssiReading<WifiAccessPoint>>();
            for (var i = 0; i < numSources; i++) {
                final var accessPointPosition = new InhomogeneousPoint2D(
                        randomizer.nextDouble(MIN_POS, MAX_POS), randomizer.nextDouble(MIN_POS, MAX_POS));

                final var transmittedPowerdBm = randomizer.nextDouble(MIN_RSSI, MAX_RSSI);
                final var transmittedPower = Utils.dBmToPower(transmittedPowerdBm);
                final var bssid = String.valueOf(i);

                final var locatedAccessPoint = WifiAccessPointWithPowerAndLocated2D.builder(bssid, FREQUENCY,
                                transmittedPowerdBm, accessPointPosition)
                        .transmittedPowerStandardDeviation(Math.sqrt(TX_POWER_VARIANCE))
                        .pathLossExponent(pathLossExponent)
                        .pathLossExponentStandardDeviation(Math.sqrt(PATH_LOSS_EXPONENT_VARIANCE))
                        .build();
                sources.add(locatedAccessPoint);

                final var accessPoint = new WifiAccessPoint(bssid, FREQUENCY);

                final var distance = position.distanceTo(accessPointPosition);

                final var rssi = Utils.powerTodBm(receivedPower(transmittedPower, distance, pathLossExponent));

                readings.add(new RssiReading<>(accessPoint, rssi, Math.sqrt(RX_POWER_VARIANCE)));
            }

            final var fingerprint = new RssiFingerprint<>(readings);

            final var positions = new ArrayList<Point2D>();
            final var distances = new ArrayList<Double>();
            final var distanceStandardDeviations = new ArrayList<Double>();
            PositionEstimatorHelper.buildPositionsDistancesAndDistanceStandardDeviations(sources, fingerprint,
                    true, FALLBACK_DISTANCE_STANDARD_DEVIATION, positions, distances,
                    distanceStandardDeviations);

            // check that positions, distances and distance standard deviations are not
            // modified if no sources or fingerprint are provided
            PositionEstimatorHelper.buildPositionsDistancesAndDistanceStandardDeviations(null, null,
                    true, FALLBACK_DISTANCE_STANDARD_DEVIATION, positions, distances,
                    distanceStandardDeviations);

            // check
            assertEquals(numSources, positions.size());
            assertEquals(numSources, distances.size());
            assertEquals(numSources, distanceStandardDeviations.size());

            for (var i = 0; i < numSources; i++) {
                assertEquals(sources.get(i).getPosition(), positions.get(i));
                assertTrue(distances.get(i) > 0.0);
                assertTrue(distanceStandardDeviations.get(i) > 0.0);
            }
        }
    }

    @Test
    void buildPositionsDistancesAndDistanceStandardDeviations_whenRangingReadings_buildsStandardDeviations() {
        final var randomizer = new UniformRandomizer();

        for (var t = 0; t < TIMES; t++) {
            final var numSources = randomizer.nextInt(MIN_SOURCES, MAX_SOURCES);

            final var position = new InhomogeneousPoint2D(
                    randomizer.nextDouble(MIN_POS, MAX_POS), randomizer.nextDouble(MIN_POS, MAX_POS));
            final var pathLossExponent = randomizer.nextDouble(MIN_PATH_LOSS_EXPONENT, MAX_PATH_LOSS_EXPONENT);

            final var sources = new ArrayList<WifiAccessPointWithPowerAndLocated2D>();
            final var readings = new ArrayList<RangingReading<WifiAccessPoint>>();
            for (var i = 0; i < numSources; i++) {
                final var accessPointPosition = new InhomogeneousPoint2D(
                        randomizer.nextDouble(MIN_POS, MAX_POS), randomizer.nextDouble(MIN_POS, MAX_POS));

                final var transmittedPowerdBm = randomizer.nextDouble(MIN_RSSI, MAX_RSSI);
                final var bssid = String.valueOf(i);

                final var locatedAccessPoint = WifiAccessPointWithPowerAndLocated2D.builder(bssid, FREQUENCY,
                                transmittedPowerdBm, accessPointPosition)
                        .transmittedPowerStandardDeviation(Math.sqrt(TX_POWER_VARIANCE))
                        .pathLossExponent(pathLossExponent)
                        .pathLossExponentStandardDeviation(Math.sqrt(PATH_LOSS_EXPONENT_VARIANCE))
                        .build();
                sources.add(locatedAccessPoint);

                final var accessPoint = new WifiAccessPoint(bssid, FREQUENCY);

                final var distance = position.distanceTo(accessPointPosition);

                readings.add(new RangingReading<>(accessPoint, distance, FALLBACK_DISTANCE_STANDARD_DEVIATION));
            }

            final var fingerprint = new RangingFingerprint<>(readings);

            final var positions = new ArrayList<Point2D>();
            final var distances = new ArrayList<Double>();
            final var distanceStandardDeviations = new ArrayList<Double>();
            PositionEstimatorHelper.buildPositionsDistancesAndDistanceStandardDeviations(sources, fingerprint,
                    true, FALLBACK_DISTANCE_STANDARD_DEVIATION, positions, distances,
                    distanceStandardDeviations);

            // check that positions, distances and distance standard deviations are not
            // modified if no sources or fingerprint are provided
            PositionEstimatorHelper.buildPositionsDistancesAndDistanceStandardDeviations(null, null,
                    true, FALLBACK_DISTANCE_STANDARD_DEVIATION, positions, distances,
                    distanceStandardDeviations);

            // check
            assertEquals(numSources, positions.size());
            assertEquals(numSources, distances.size());
            assertEquals(numSources, distanceStandardDeviations.size());

            for (var i = 0; i < numSources; i++) {
                assertEquals(sources.get(i).getPosition(), positions.get(i));
                assertEquals(distances.get(i), readings.get(i).getDistance(), 0.0);
                assertTrue(distanceStandardDeviations.get(i) > 0.0);
            }
        }
    }

    @Test
    void buildPositionsDistancesAndDistanceStandardDeviations_whenRangingAndRssiReadings_buildsTwoEntriesPerReading() {
        final var randomizer = new UniformRandomizer();

        for (var t = 0; t < TIMES; t++) {
            final var numSources = randomizer.nextInt(MIN_SOURCES, MAX_SOURCES);

            final var position = new InhomogeneousPoint2D(
                    randomizer.nextDouble(MIN_POS, MAX_POS), randomizer.nextDouble(MIN_POS, MAX_POS));
            final var pathLossExponent = randomizer.nextDouble(MIN_PATH_LOSS_EXPONENT, MAX_PATH_LOSS_EXPONENT);

            final var sources = new ArrayList<WifiAccessPointWithPowerAndLocated2D>();
            final var readings = new ArrayList<RangingAndRssiReading<WifiAccessPoint>>();
            for (var i = 0; i < numSources; i++) {
                final var accessPointPosition = new InhomogeneousPoint2D(
                        randomizer.nextDouble(MIN_POS, MAX_POS), randomizer.nextDouble(MIN_POS, MAX_POS));

                final var transmittedPowerdBm = randomizer.nextDouble(MIN_RSSI, MAX_RSSI);
                final var transmittedPower = Utils.dBmToPower(transmittedPowerdBm);
                final var bssid = String.valueOf(i);

                final var locatedAccessPoint = WifiAccessPointWithPowerAndLocated2D.builder(bssid, FREQUENCY,
                                transmittedPowerdBm, accessPointPosition)
                        .transmittedPowerStandardDeviation(Math.sqrt(TX_POWER_VARIANCE))
                        .pathLossExponent(pathLossExponent)
                        .pathLossExponentStandardDeviation(Math.sqrt(PATH_LOSS_EXPONENT_VARIANCE))
                        .build();
                sources.add(locatedAccessPoint);

                final var accessPoint = new WifiAccessPoint(bssid, FREQUENCY);

                final var distance = position.distanceTo(accessPointPosition);

                final var rssi = Utils.powerTodBm(receivedPower(transmittedPower, distance, pathLossExponent));

                readings.add(new RangingAndRssiReading<>(accessPoint, distance, rssi,
                        FALLBACK_DISTANCE_STANDARD_DEVIATION, Math.sqrt(RX_POWER_VARIANCE)));
            }

            final var fingerprint = new RangingAndRssiFingerprint<>(readings);

            final var positions = new ArrayList<Point2D>();
            final var distances = new ArrayList<Double>();
            final var distanceStandardDeviations = new ArrayList<Double>();
            PositionEstimatorHelper.buildPositionsDistancesAndDistanceStandardDeviations(sources, fingerprint,
                    true, FALLBACK_DISTANCE_STANDARD_DEVIATION, positions, distances,
                    distanceStandardDeviations);

            // check that positions, distances and distance standard deviations are not
            // modified if no sources or fingerprint are provided
            PositionEstimatorHelper.buildPositionsDistancesAndDistanceStandardDeviations(null, null,
                    true, FALLBACK_DISTANCE_STANDARD_DEVIATION, positions, distances,
                    distanceStandardDeviations);

            // check
            assertEquals(2 * numSources, positions.size());
            assertEquals(2 * numSources, distances.size());
            assertEquals(2 * numSources, distanceStandardDeviations.size());

            for (int i = 0, j = 0; i < numSources; i++, j += 2) {
                assertEquals(sources.get(i).getPosition(), positions.get(j));
                assertEquals(sources.get(i).getPosition(), positions.get(j + 1));

                assertEquals(distances.get(j), distances.get(j + 1), ABSOLUTE_ERROR);
                assertEquals(distances.get(j), readings.get(i).getDistance(), 0.0);
                assertEquals(distances.get(j + 1), readings.get(i).getDistance(), ABSOLUTE_ERROR);

                assertTrue(distanceStandardDeviations.get(i) > 0.0);
            }
        }
    }

    @Test
    void buildPositionsDistancesAndDistanceStandardDeviations_whenSourcesWithoutPower_buildsNothing() {
        final var randomizer = new UniformRandomizer();

        for (var t = 0; t < TIMES; t++) {
            final var numSources = randomizer.nextInt(MIN_SOURCES, MAX_SOURCES);

            final var position = new InhomogeneousPoint2D(
                    randomizer.nextDouble(MIN_POS, MAX_POS), randomizer.nextDouble(MIN_POS, MAX_POS));
            final var pathLossExponent = randomizer.nextDouble(MIN_PATH_LOSS_EXPONENT, MAX_PATH_LOSS_EXPONENT);

            final var sources = new ArrayList<WifiAccessPointLocated2D>();
            final var readings = new ArrayList<RssiReading<WifiAccessPoint>>();
            for (var i = 0; i < numSources; i++) {
                final var accessPointPosition = new InhomogeneousPoint2D(
                        randomizer.nextDouble(MIN_POS, MAX_POS), randomizer.nextDouble(MIN_POS, MAX_POS));

                final var transmittedPowerdBm = randomizer.nextDouble(MIN_RSSI, MAX_RSSI);
                final var transmittedPower = Utils.dBmToPower(transmittedPowerdBm);
                final var bssid = String.valueOf(i);

                final var locatedAccessPoint = new WifiAccessPointLocated2D(bssid, FREQUENCY, accessPointPosition);
                sources.add(locatedAccessPoint);

                final var accessPoint = new WifiAccessPoint(bssid, FREQUENCY);

                final var distance = position.distanceTo(accessPointPosition);

                final var rssi = Utils.powerTodBm(receivedPower(transmittedPower, distance, pathLossExponent));

                readings.add(new RssiReading<>(accessPoint, rssi, Math.sqrt(RX_POWER_VARIANCE)));
            }

            final var fingerprint = new RssiFingerprint<>(readings);

            final var positions = new ArrayList<Point2D>();
            final var distances = new ArrayList<Double>();
            final var distanceStandardDeviations = new ArrayList<Double>();
            PositionEstimatorHelper.buildPositionsDistancesAndDistanceStandardDeviations(sources, fingerprint,
                    true, FALLBACK_DISTANCE_STANDARD_DEVIATION, positions, distances,
                    distanceStandardDeviations);

            // check
            assertTrue(positions.isEmpty());
            assertTrue(distances.isEmpty());
            assertTrue(distanceStandardDeviations.isEmpty());
        }
    }

    @Test
    void buildPositionsDistancesAndDistanceStandardDeviations_whenNegativeFallbackDeviation_throwsException() {
        final var randomizer = new UniformRandomizer();

        final var numSources = randomizer.nextInt(MIN_SOURCES, MAX_SOURCES);

        final var position = new InhomogeneousPoint2D(
                randomizer.nextDouble(MIN_POS, MAX_POS), randomizer.nextDouble(MIN_POS, MAX_POS));
        final var pathLossExponent = randomizer.nextDouble(MIN_PATH_LOSS_EXPONENT, MAX_PATH_LOSS_EXPONENT);

        final var sources = new ArrayList<WifiAccessPointWithPowerAndLocated2D>();
        final var readings = new ArrayList<RssiReading<WifiAccessPoint>>();
        for (var i = 0; i < numSources; i++) {
            final var accessPointPosition = new InhomogeneousPoint2D(
                    randomizer.nextDouble(MIN_POS, MAX_POS), randomizer.nextDouble(MIN_POS, MAX_POS));

            final var transmittedPowerdBm = randomizer.nextDouble(MIN_RSSI, MAX_RSSI);
            final var transmittedPower = Utils.dBmToPower(transmittedPowerdBm);
            final var bssid = String.valueOf(i);

            final var locatedAccessPoint = WifiAccessPointWithPowerAndLocated2D.builder(bssid, FREQUENCY,
                            transmittedPowerdBm, accessPointPosition)
                    .transmittedPowerStandardDeviation(Math.sqrt(TX_POWER_VARIANCE))
                    .pathLossExponent(pathLossExponent)
                    .pathLossExponentStandardDeviation(Math.sqrt(PATH_LOSS_EXPONENT_VARIANCE))
                    .build();
            sources.add(locatedAccessPoint);

            final var accessPoint = new WifiAccessPoint(bssid, FREQUENCY);

            final var distance = position.distanceTo(accessPointPosition);

            final var rssi = Utils.powerTodBm(receivedPower(transmittedPower, distance, pathLossExponent));

            readings.add(new RssiReading<>(accessPoint, rssi, Math.sqrt(RX_POWER_VARIANCE)));
        }

        final var fingerprint = new RssiFingerprint<>(readings);

        final var positions = new ArrayList<Point2D>();
        final var distances = new ArrayList<Double>();
        final var distanceStandardDeviations = new ArrayList<Double>();
        assertThrows(IllegalArgumentException.class,
                () -> PositionEstimatorHelper.buildPositionsDistancesAndDistanceStandardDeviations(sources, fingerprint,
                        true, -FALLBACK_DISTANCE_STANDARD_DEVIATION, positions, distances,
                        distanceStandardDeviations));
    }

    @Test
    void buildPositionsDistancesAndDistanceStandardDeviations_whenRssiWithPositionCovariance_buildsDeviations() {
        final var randomizer = new UniformRandomizer();

        for (var t = 0; t < TIMES; t++) {
            final var numSources = randomizer.nextInt(MIN_SOURCES, MAX_SOURCES);

            final var position = new InhomogeneousPoint2D(
                    randomizer.nextDouble(MIN_POS, MAX_POS), randomizer.nextDouble(MIN_POS, MAX_POS));
            final var pathLossExponent = randomizer.nextDouble(MIN_PATH_LOSS_EXPONENT, MAX_PATH_LOSS_EXPONENT);

            final var sources = new ArrayList<WifiAccessPointWithPowerAndLocated2D>();
            final var readings = new ArrayList<RssiReading<WifiAccessPoint>>();
            for (var i = 0; i < numSources; i++) {
                final var accessPointPosition = new InhomogeneousPoint2D(
                        randomizer.nextDouble(MIN_POS, MAX_POS), randomizer.nextDouble(MIN_POS, MAX_POS));
                final var positionCovariance = Matrix.diagonal(new double[]{POSITION_VARIANCE, POSITION_VARIANCE});

                final var transmittedPowerdBm = randomizer.nextDouble(MIN_RSSI, MAX_RSSI);
                final var transmittedPower = Utils.dBmToPower(transmittedPowerdBm);
                final var bssid = String.valueOf(i);

                final var locatedAccessPoint = WifiAccessPointWithPowerAndLocated2D.builder(bssid, FREQUENCY,
                                transmittedPowerdBm, accessPointPosition)
                        .transmittedPowerStandardDeviation(Math.sqrt(TX_POWER_VARIANCE))
                        .pathLossExponent(pathLossExponent)
                        .pathLossExponentStandardDeviation(Math.sqrt(PATH_LOSS_EXPONENT_VARIANCE))
                        .positionCovariance(positionCovariance)
                        .build();
                sources.add(locatedAccessPoint);

                final var accessPoint = new WifiAccessPoint(bssid, FREQUENCY);

                final var distance = position.distanceTo(accessPointPosition);

                final var rssi = Utils.powerTodBm(receivedPower(transmittedPower, distance, pathLossExponent));

                readings.add(new RssiReading<>(accessPoint, rssi, Math.sqrt(RX_POWER_VARIANCE)));
            }

            final var fingerprint = new RssiFingerprint<>(readings);

            final var positions = new ArrayList<Point2D>();
            final var distances = new ArrayList<Double>();
            final var distanceStandardDeviations = new ArrayList<Double>();
            PositionEstimatorHelper.buildPositionsDistancesAndDistanceStandardDeviations(sources, fingerprint,
                    true, FALLBACK_DISTANCE_STANDARD_DEVIATION, positions, distances,
                    distanceStandardDeviations);

            // check that positions, distances and distance standard deviations are not
            // modified if no sources or fingerprint are provided
            PositionEstimatorHelper.buildPositionsDistancesAndDistanceStandardDeviations(null, null,
                    true, FALLBACK_DISTANCE_STANDARD_DEVIATION, positions, distances,
                    distanceStandardDeviations);

            // check
            assertEquals(numSources, positions.size());
            assertEquals(numSources, distances.size());
            assertEquals(numSources, distanceStandardDeviations.size());

            for (var i = 0; i < numSources; i++) {
                assertEquals(sources.get(i).getPosition(), positions.get(i));
                assertTrue(distances.get(i) > 0.0);
                assertTrue(distanceStandardDeviations.get(i) > 0.0);
            }
        }
    }

    @Test
    void buildPositionsDistancesAndDistanceStandardDeviations_whenRangingWithPositionCovariance_buildsDeviations() {
        final var randomizer = new UniformRandomizer();

        for (var t = 0; t < TIMES; t++) {
            final var numSources = randomizer.nextInt(MIN_SOURCES, MAX_SOURCES);

            final var position = new InhomogeneousPoint2D(
                    randomizer.nextDouble(MIN_POS, MAX_POS), randomizer.nextDouble(MIN_POS, MAX_POS));
            final var pathLossExponent = randomizer.nextDouble(MIN_PATH_LOSS_EXPONENT, MAX_PATH_LOSS_EXPONENT);

            final var sources = new ArrayList<WifiAccessPointWithPowerAndLocated2D>();
            final var readings = new ArrayList<RangingReading<WifiAccessPoint>>();
            for (var i = 0; i < numSources; i++) {
                final var accessPointPosition = new InhomogeneousPoint2D(
                        randomizer.nextDouble(MIN_POS, MAX_POS), randomizer.nextDouble(MIN_POS, MAX_POS));
                final var positionCovariance = Matrix.diagonal(new double[]{POSITION_VARIANCE, POSITION_VARIANCE});

                final var transmittedPowerdBm = randomizer.nextDouble(MIN_RSSI, MAX_RSSI);
                final var bssid = String.valueOf(i);

                final var locatedAccessPoint = WifiAccessPointWithPowerAndLocated2D.builder(bssid, FREQUENCY,
                                transmittedPowerdBm, accessPointPosition)
                        .transmittedPowerStandardDeviation(Math.sqrt(TX_POWER_VARIANCE))
                        .pathLossExponent(pathLossExponent)
                        .pathLossExponentStandardDeviation(Math.sqrt(PATH_LOSS_EXPONENT_VARIANCE))
                        .positionCovariance(positionCovariance)
                        .build();
                sources.add(locatedAccessPoint);

                final var accessPoint = new WifiAccessPoint(bssid, FREQUENCY);

                final var distance = position.distanceTo(accessPointPosition);

                readings.add(new RangingReading<>(accessPoint, distance, FALLBACK_DISTANCE_STANDARD_DEVIATION));
            }

            final var fingerprint = new RangingFingerprint<>(readings);

            final var positions = new ArrayList<Point2D>();
            final var distances = new ArrayList<Double>();
            final var distanceStandardDeviations = new ArrayList<Double>();
            PositionEstimatorHelper.buildPositionsDistancesAndDistanceStandardDeviations(sources, fingerprint,
                    true, FALLBACK_DISTANCE_STANDARD_DEVIATION, positions, distances,
                    distanceStandardDeviations);

            // check that positions, distances and distance standard deviations are not
            // modified if no sources or fingerprint are provided
            PositionEstimatorHelper.buildPositionsDistancesAndDistanceStandardDeviations(null, null,
                    true, FALLBACK_DISTANCE_STANDARD_DEVIATION, positions, distances,
                    distanceStandardDeviations);

            // check
            assertEquals(numSources, positions.size());
            assertEquals(numSources, distances.size());
            assertEquals(numSources, distanceStandardDeviations.size());

            for (var i = 0; i < numSources; i++) {
                assertEquals(sources.get(i).getPosition(), positions.get(i));
                assertEquals(distances.get(i), readings.get(i).getDistance(), 0.0);
                assertTrue(distanceStandardDeviations.get(i) > 0.0);
            }
        }
    }

    @Test
    void buildPositionsDistancesAndDistanceStandardDeviations_whenRssiReadingsWithoutVariances_usesFallback() {
        final var randomizer = new UniformRandomizer();

        for (var t = 0; t < TIMES; t++) {
            final var numSources = randomizer.nextInt(MIN_SOURCES, MAX_SOURCES);

            final var position = new InhomogeneousPoint2D(
                    randomizer.nextDouble(MIN_POS, MAX_POS), randomizer.nextDouble(MIN_POS, MAX_POS));
            final var pathLossExponent = randomizer.nextDouble(MIN_PATH_LOSS_EXPONENT, MAX_PATH_LOSS_EXPONENT);

            final var sources = new ArrayList<WifiAccessPointWithPowerAndLocated2D>();
            final var readings = new ArrayList<RssiReading<WifiAccessPoint>>();
            for (var i = 0; i < numSources; i++) {
                final var accessPointPosition = new InhomogeneousPoint2D(
                        randomizer.nextDouble(MIN_POS, MAX_POS), randomizer.nextDouble(MIN_POS, MAX_POS));

                final var transmittedPowerdBm = randomizer.nextDouble(MIN_RSSI, MAX_RSSI);
                final var transmittedPower = Utils.dBmToPower(transmittedPowerdBm);
                final var bssid = String.valueOf(i);

                final var locatedAccessPoint = WifiAccessPointWithPowerAndLocated2D.builder(bssid, FREQUENCY,
                                transmittedPowerdBm, accessPointPosition)
                        .pathLossExponent(pathLossExponent)
                        .build();
                sources.add(locatedAccessPoint);

                final var accessPoint = new WifiAccessPoint(bssid, FREQUENCY);

                final var distance = position.distanceTo(accessPointPosition);

                final var rssi = Utils.powerTodBm(receivedPower(transmittedPower, distance, pathLossExponent));

                readings.add(new RssiReading<>(accessPoint, rssi));
            }

            final var fingerprint = new RssiFingerprint<>(readings);

            final var positions = new ArrayList<Point2D>();
            final var distances = new ArrayList<Double>();
            final var distanceStandardDeviations = new ArrayList<Double>();
            PositionEstimatorHelper.buildPositionsDistancesAndDistanceStandardDeviations(sources, fingerprint,
                    true, FALLBACK_DISTANCE_STANDARD_DEVIATION, positions, distances,
                    distanceStandardDeviations);

            // check that positions, distances and distance standard deviations are not
            // modified if no sources or fingerprint are provided
            PositionEstimatorHelper.buildPositionsDistancesAndDistanceStandardDeviations(
                    null, null, true,
                    FALLBACK_DISTANCE_STANDARD_DEVIATION, positions, distances, distanceStandardDeviations);

            // check
            assertEquals(numSources, positions.size());
            assertEquals(numSources, distances.size());
            assertEquals(numSources, distanceStandardDeviations.size());

            for (var i = 0; i < numSources; i++) {
                assertEquals(sources.get(i).getPosition(), positions.get(i));
                assertTrue(distances.get(i) > 0.0);
                assertEquals(FALLBACK_DISTANCE_STANDARD_DEVIATION, distanceStandardDeviations.get(i), 0.0);
            }
        }
    }

    @Test
    void buildPositionsDistancesAndDistanceStandardDeviations_whenRangingReadingsWithoutVariances_usesFallback() {
        final var randomizer = new UniformRandomizer();

        for (var t = 0; t < TIMES; t++) {
            final var numSources = randomizer.nextInt(MIN_SOURCES, MAX_SOURCES);

            final var position = new InhomogeneousPoint2D(
                    randomizer.nextDouble(MIN_POS, MAX_POS), randomizer.nextDouble(MIN_POS, MAX_POS));
            final var pathLossExponent = randomizer.nextDouble(MIN_PATH_LOSS_EXPONENT, MAX_PATH_LOSS_EXPONENT);

            final var sources = new ArrayList<WifiAccessPointWithPowerAndLocated2D>();
            final var readings = new ArrayList<RangingReading<WifiAccessPoint>>();
            for (var i = 0; i < numSources; i++) {
                final var accessPointPosition = new InhomogeneousPoint2D(
                        randomizer.nextDouble(MIN_POS, MAX_POS), randomizer.nextDouble(MIN_POS, MAX_POS));

                final var transmittedPowerdBm = randomizer.nextDouble(MIN_RSSI, MAX_RSSI);
                final var bssid = String.valueOf(i);

                final var locatedAccessPoint = WifiAccessPointWithPowerAndLocated2D.builder(bssid, FREQUENCY,
                                transmittedPowerdBm, accessPointPosition)
                        .pathLossExponent(pathLossExponent)
                        .build();
                sources.add(locatedAccessPoint);

                final var accessPoint = new WifiAccessPoint(bssid, FREQUENCY);

                final var distance = position.distanceTo(accessPointPosition);

                readings.add(new RangingReading<>(accessPoint, distance));
            }

            final var fingerprint = new RangingFingerprint<>(readings);

            final var positions = new ArrayList<Point2D>();
            final var distances = new ArrayList<Double>();
            final var distanceStandardDeviations = new ArrayList<Double>();
            PositionEstimatorHelper.buildPositionsDistancesAndDistanceStandardDeviations(sources, fingerprint,
                    true, FALLBACK_DISTANCE_STANDARD_DEVIATION, positions, distances,
                    distanceStandardDeviations);

            // check that positions, distances and distance standard deviations are not
            // modified if no sources or fingerprint are provided
            PositionEstimatorHelper.buildPositionsDistancesAndDistanceStandardDeviations(null, null,
                    true, FALLBACK_DISTANCE_STANDARD_DEVIATION, positions, distances,
                    distanceStandardDeviations);

            // check
            assertEquals(numSources, positions.size());
            assertEquals(numSources, distances.size());
            assertEquals(numSources, distanceStandardDeviations.size());

            for (var i = 0; i < numSources; i++) {
                assertEquals(sources.get(i).getPosition(), positions.get(i));
                assertEquals(distances.get(i), readings.get(i).getDistance(), 0.0);
                assertEquals(FALLBACK_DISTANCE_STANDARD_DEVIATION, distanceStandardDeviations.get(i), 0.0);
            }
        }
    }

    @Test
    void buildPositionsDistancesAndDistanceStandardDeviations_whenInvalidPositionCovariance_buildsStandardDeviations() {
        final var randomizer = new UniformRandomizer();

        for (var t = 0; t < TIMES; t++) {
            final var numSources = randomizer.nextInt(MIN_SOURCES, MAX_SOURCES);

            final var position = new InhomogeneousPoint2D(
                    randomizer.nextDouble(MIN_POS, MAX_POS), randomizer.nextDouble(MIN_POS, MAX_POS));
            final var pathLossExponent = randomizer.nextDouble(MIN_PATH_LOSS_EXPONENT, MAX_PATH_LOSS_EXPONENT);

            final var sources = new ArrayList<WifiAccessPointWithPowerAndLocated2D>();
            final var readings = new ArrayList<RssiReading<WifiAccessPoint>>();
            for (var i = 0; i < numSources; i++) {
                final var accessPointPosition = new InhomogeneousPoint2D(
                        randomizer.nextDouble(MIN_POS, MAX_POS), randomizer.nextDouble(MIN_POS, MAX_POS));
                final var positionCovariance = Matrix.diagonal(new double[]{Double.NaN, Double.NaN});

                final var transmittedPowerdBm = randomizer.nextDouble(MIN_RSSI, MAX_RSSI);
                final var transmittedPower = Utils.dBmToPower(transmittedPowerdBm);
                final var bssid = String.valueOf(i);

                final var locatedAccessPoint = WifiAccessPointWithPowerAndLocated2D.builder(bssid, FREQUENCY,
                                transmittedPowerdBm, accessPointPosition)
                        .transmittedPowerStandardDeviation(Math.sqrt(TX_POWER_VARIANCE))
                        .pathLossExponent(pathLossExponent)
                        .pathLossExponentStandardDeviation(Math.sqrt(PATH_LOSS_EXPONENT_VARIANCE))
                        .positionCovariance(positionCovariance)
                        .build();
                sources.add(locatedAccessPoint);

                final var accessPoint = new WifiAccessPoint(bssid, FREQUENCY);

                final var distance = position.distanceTo(accessPointPosition);

                final var rssi = Utils.powerTodBm(receivedPower(transmittedPower, distance, pathLossExponent));

                readings.add(new RssiReading<>(accessPoint, rssi, Math.sqrt(RX_POWER_VARIANCE)));
            }

            final var fingerprint = new RssiFingerprint<>(readings);

            final var positions = new ArrayList<Point2D>();
            final var distances = new ArrayList<Double>();
            final var distanceStandardDeviations = new ArrayList<Double>();
            PositionEstimatorHelper.buildPositionsDistancesAndDistanceStandardDeviations(sources, fingerprint,
                    true, FALLBACK_DISTANCE_STANDARD_DEVIATION, positions, distances,
                    distanceStandardDeviations);

            // check that positions, distances and distance standard deviations are not
            // modified if no sources or fingerprint are provided
            PositionEstimatorHelper.buildPositionsDistancesAndDistanceStandardDeviations(null, null,
                    true, FALLBACK_DISTANCE_STANDARD_DEVIATION, positions, distances,
                    distanceStandardDeviations);

            // check
            assertEquals(numSources, positions.size());
            assertEquals(numSources, distances.size());
            assertEquals(numSources, distanceStandardDeviations.size());

            for (var i = 0; i < numSources; i++) {
                assertEquals(sources.get(i).getPosition(), positions.get(i));
                assertTrue(distances.get(i) > 0.0);
                assertTrue(distanceStandardDeviations.get(i) > 0.0);
            }
        }
    }

    @Test
    void buildPositionsDistancesDistanceStandardDeviationsAndQualityScores_whenSourceScores_usesThem() {
        final var randomizer = new UniformRandomizer();

        for (var t = 0; t < TIMES; t++) {
            final var numSources = randomizer.nextInt(MIN_SOURCES, MAX_SOURCES);

            final var position = new InhomogeneousPoint2D(
                    randomizer.nextDouble(MIN_POS, MAX_POS), randomizer.nextDouble(MIN_POS, MAX_POS));
            final var pathLossExponent = randomizer.nextDouble(MIN_PATH_LOSS_EXPONENT, MAX_PATH_LOSS_EXPONENT);

            final var sources = new ArrayList<WifiAccessPointWithPowerAndLocated2D>();
            final var readings = new ArrayList<Reading<WifiAccessPoint>>();
            final var sourcesQualityScores = new double[numSources];
            for (var i = 0; i < numSources; i++) {
                final var accessPointPosition = new InhomogeneousPoint2D(
                        randomizer.nextDouble(MIN_POS, MAX_POS), randomizer.nextDouble(MIN_POS, MAX_POS));

                final var transmittedPowerdBm = randomizer.nextDouble(MIN_RSSI, MAX_RSSI);
                final var transmittedPower = Utils.dBmToPower(transmittedPowerdBm);
                final var bssid = String.valueOf(i);

                final var locatedAccessPoint = WifiAccessPointWithPowerAndLocated2D.builder(bssid, FREQUENCY,
                                transmittedPowerdBm, accessPointPosition)
                        .transmittedPowerStandardDeviation(Math.sqrt(TX_POWER_VARIANCE))
                        .pathLossExponent(pathLossExponent)
                        .pathLossExponentStandardDeviation(Math.sqrt(PATH_LOSS_EXPONENT_VARIANCE))
                        .build();
                sources.add(locatedAccessPoint);
                sourcesQualityScores[i] = randomizer.nextDouble();

                final var accessPoint = new WifiAccessPoint(bssid, FREQUENCY);

                final var distance = position.distanceTo(accessPointPosition);

                final var rssi = Utils.powerTodBm(receivedPower(transmittedPower, distance, pathLossExponent));

                readings.add(new RssiReading<>(accessPoint, rssi, Math.sqrt(RX_POWER_VARIANCE)));
                readings.add(new RangingReading<>(accessPoint, distance, FALLBACK_DISTANCE_STANDARD_DEVIATION));
                readings.add(new RangingAndRssiReading<>(accessPoint, distance, rssi,
                        FALLBACK_DISTANCE_STANDARD_DEVIATION, Math.sqrt(RX_POWER_VARIANCE)));
            }

            final var fingerprint = new Fingerprint<>(readings);

            final var positions = new ArrayList<Point2D>();
            final var distances = new ArrayList<Double>();
            final var distanceStandardDeviations = new ArrayList<Double>();
            final var distanceQualityScores = new ArrayList<Double>();
            PositionEstimatorHelper.buildPositionsDistancesDistanceStandardDeviationsAndQualityScores(sources,
                    fingerprint, sourcesQualityScores, null,
                    true, FALLBACK_DISTANCE_STANDARD_DEVIATION, positions, distances,
                    distanceStandardDeviations, distanceQualityScores);

            // check that positions, distances and distance standard deviations are not
            // modified if no sources or fingerprint are provided
            PositionEstimatorHelper.buildPositionsDistancesDistanceStandardDeviationsAndQualityScores(null,
                    null, sourcesQualityScores, null,
                    true, FALLBACK_DISTANCE_STANDARD_DEVIATION, positions, distances,
                    distanceStandardDeviations, distanceQualityScores);

            // check
            assertEquals(4 * numSources, positions.size());
            assertEquals(4 * numSources, distances.size());
            assertEquals(4 * numSources, distanceStandardDeviations.size());
            assertEquals(4 * numSources, distanceQualityScores.size());

            for (int i = 0, j = 0; i < numSources; i++, j += 4) {
                assertEquals(sources.get(i).getPosition(), positions.get(j));
                assertEquals(sources.get(i).getPosition(), positions.get(j + 1));
                assertEquals(sources.get(i).getPosition(), positions.get(j + 2));
                assertEquals(sources.get(i).getPosition(), positions.get(j + 3));

                assertTrue(distances.get(j) > 0.0);
                assertTrue(distances.get(j + 1) > 0.0);
                assertTrue(distances.get(j + 2) > 0.0);
                assertTrue(distances.get(j + 3) > 0.0);
                assertEquals(distances.get(j), distances.get(j + 1), ABSOLUTE_ERROR);
                assertEquals(distances.get(j + 1),
                        ((RangingReading<WifiAccessPoint>) readings.get(3 * i + 1)).getDistance(), 0.0);
                assertEquals(distances.get(j + 2),
                        ((RangingAndRssiReading<WifiAccessPoint>) readings.get(3 * i + 2)).getDistance(), 0.0);
                assertEquals(distances.get(j), distances.get(j + 3), ABSOLUTE_ERROR);

                assertTrue(distanceStandardDeviations.get(j) > 0.0);
                assertTrue(distanceStandardDeviations.get(j + 1) > 0.0);
                assertTrue(distanceStandardDeviations.get(j + 1) > 0.0);
                assertTrue(distanceStandardDeviations.get(j + 1) > 0.0);

                assertEquals(sourcesQualityScores[i], distanceQualityScores.get(j), 0.0);
                assertEquals(sourcesQualityScores[i], distanceQualityScores.get(j + 1), 0.0);
                assertEquals(sourcesQualityScores[i], distanceQualityScores.get(j + 2), 0.0);
                assertEquals(sourcesQualityScores[i], distanceQualityScores.get(j + 3), 0.0);
            }
        }
    }

    @Test
    void buildPositionsDistancesDistanceStandardDeviationsAndQualityScores_whenReadingScores_usesThem() {
        final var randomizer = new UniformRandomizer();

        for (var t = 0; t < TIMES; t++) {
            final var numSources = randomizer.nextInt(MIN_SOURCES, MAX_SOURCES);

            final var position = new InhomogeneousPoint2D(
                    randomizer.nextDouble(MIN_POS, MAX_POS), randomizer.nextDouble(MIN_POS, MAX_POS));
            final var pathLossExponent = randomizer.nextDouble(MIN_PATH_LOSS_EXPONENT, MAX_PATH_LOSS_EXPONENT);

            final var sources = new ArrayList<WifiAccessPointWithPowerAndLocated2D>();
            final var readings = new ArrayList<Reading<WifiAccessPoint>>();
            final var readingsQualityScores = new double[3 * numSources];
            for (int i = 0, j = 0; i < numSources; i++, j += 3) {
                final var accessPointPosition = new InhomogeneousPoint2D(
                        randomizer.nextDouble(MIN_POS, MAX_POS), randomizer.nextDouble(MIN_POS, MAX_POS));

                final var transmittedPowerdBm = randomizer.nextDouble(MIN_RSSI, MAX_RSSI);
                final var transmittedPower = Utils.dBmToPower(transmittedPowerdBm);
                final var bssid = String.valueOf(i);

                final var locatedAccessPoint = WifiAccessPointWithPowerAndLocated2D.builder(bssid, FREQUENCY,
                                transmittedPowerdBm, accessPointPosition)
                        .transmittedPowerStandardDeviation(Math.sqrt(TX_POWER_VARIANCE))
                        .pathLossExponent(pathLossExponent)
                        .pathLossExponentStandardDeviation(Math.sqrt(PATH_LOSS_EXPONENT_VARIANCE))
                        .build();
                sources.add(locatedAccessPoint);

                final var accessPoint = new WifiAccessPoint(bssid, FREQUENCY);

                final var distance = position.distanceTo(accessPointPosition);

                final var rssi = Utils.powerTodBm(receivedPower(transmittedPower, distance, pathLossExponent));

                readings.add(new RssiReading<>(accessPoint, rssi, Math.sqrt(RX_POWER_VARIANCE)));
                readingsQualityScores[j] = randomizer.nextDouble();
                readings.add(new RangingReading<>(accessPoint, distance, FALLBACK_DISTANCE_STANDARD_DEVIATION));
                readingsQualityScores[j + 1] = randomizer.nextDouble();
                readings.add(new RangingAndRssiReading<>(accessPoint, distance, rssi,
                        FALLBACK_DISTANCE_STANDARD_DEVIATION, Math.sqrt(RX_POWER_VARIANCE)));
                readingsQualityScores[j + 2] = randomizer.nextDouble();
            }

            final var fingerprint = new Fingerprint<>(readings);

            final var positions = new ArrayList<Point2D>();
            final var distances = new ArrayList<Double>();
            final var distanceStandardDeviations = new ArrayList<Double>();
            final var distanceQualityScores = new ArrayList<Double>();
            PositionEstimatorHelper.buildPositionsDistancesDistanceStandardDeviationsAndQualityScores(sources,
                    fingerprint, null, readingsQualityScores, true,
                    FALLBACK_DISTANCE_STANDARD_DEVIATION, positions, distances, distanceStandardDeviations,
                    distanceQualityScores);

            // check that positions, distances and distance standard deviations are not
            // modified if no sources or fingerprint are provided
            PositionEstimatorHelper.buildPositionsDistancesDistanceStandardDeviationsAndQualityScores(null,
                    null, null, readingsQualityScores, true,
                    FALLBACK_DISTANCE_STANDARD_DEVIATION, positions, distances, distanceStandardDeviations,
                    distanceQualityScores);

            // check
            assertEquals(4 * numSources, positions.size());
            assertEquals(4 * numSources, distances.size());
            assertEquals(4 * numSources, distanceStandardDeviations.size());
            assertEquals(4 * numSources, distanceQualityScores.size());

            for (int i = 0, j = 0, k = 0; i < numSources; i++, j += 4, k += 3) {
                assertEquals(sources.get(i).getPosition(), positions.get(j));
                assertEquals(sources.get(i).getPosition(), positions.get(j + 1));
                assertEquals(sources.get(i).getPosition(), positions.get(j + 2));
                assertEquals(sources.get(i).getPosition(), positions.get(j + 3));

                assertTrue(distances.get(j) > 0.0);
                assertTrue(distances.get(j + 1) > 0.0);
                assertTrue(distances.get(j + 2) > 0.0);
                assertTrue(distances.get(j + 3) > 0.0);
                assertEquals(distances.get(j), distances.get(j + 1), ABSOLUTE_ERROR);
                assertEquals(distances.get(j + 1),
                        ((RangingReading<WifiAccessPoint>) readings.get(3 * i + 1)).getDistance(), 0.0);
                assertEquals(distances.get(j + 2),
                        ((RangingAndRssiReading<WifiAccessPoint>) readings.get(3 * i + 2)).getDistance(), 0.0);
                assertEquals(distances.get(j), distances.get(j + 3), ABSOLUTE_ERROR);

                assertTrue(distanceStandardDeviations.get(j) > 0.0);
                assertTrue(distanceStandardDeviations.get(j + 1) > 0.0);
                assertTrue(distanceStandardDeviations.get(j + 1) > 0.0);
                assertTrue(distanceStandardDeviations.get(j + 1) > 0.0);

                assertEquals(readingsQualityScores[k], distanceQualityScores.get(j), 0.0);
                assertEquals(readingsQualityScores[k + 1], distanceQualityScores.get(j + 1), 0.0);
                assertEquals(readingsQualityScores[k + 2], distanceQualityScores.get(j + 2), 0.0);
                assertEquals(readingsQualityScores[k + 2], distanceQualityScores.get(j + 3), 0.0);
            }
        }
    }

    @Test
    void buildPositionsDistancesDistanceStandardDeviationsAndQualityScores_whenBothScores_addsThem() {
        final var randomizer = new UniformRandomizer();

        for (var t = 0; t < TIMES; t++) {
            final var numSources = randomizer.nextInt(MIN_SOURCES, MAX_SOURCES);

            final var position = new InhomogeneousPoint2D(
                    randomizer.nextDouble(MIN_POS, MAX_POS), randomizer.nextDouble(MIN_POS, MAX_POS));
            final var pathLossExponent = randomizer.nextDouble(MIN_PATH_LOSS_EXPONENT, MAX_PATH_LOSS_EXPONENT);

            final var sources = new ArrayList<WifiAccessPointWithPowerAndLocated2D>();
            final var readings = new ArrayList<Reading<WifiAccessPoint>>();
            final var sourcesQualityScores = new double[numSources];
            final var readingsQualityScores = new double[3 * numSources];
            for (int i = 0, j = 0; i < numSources; i++, j += 3) {
                final var accessPointPosition = new InhomogeneousPoint2D(
                        randomizer.nextDouble(MIN_POS, MAX_POS), randomizer.nextDouble(MIN_POS, MAX_POS));

                final var transmittedPowerdBm = randomizer.nextDouble(MIN_RSSI, MAX_RSSI);
                final var transmittedPower = Utils.dBmToPower(transmittedPowerdBm);
                final var bssid = String.valueOf(i);

                final var locatedAccessPoint = WifiAccessPointWithPowerAndLocated2D.builder(bssid, FREQUENCY,
                                transmittedPowerdBm, accessPointPosition)
                        .transmittedPowerStandardDeviation(Math.sqrt(TX_POWER_VARIANCE))
                        .pathLossExponent(pathLossExponent)
                        .pathLossExponentStandardDeviation(Math.sqrt(PATH_LOSS_EXPONENT_VARIANCE))
                        .build();
                sources.add(locatedAccessPoint);
                sourcesQualityScores[i] = randomizer.nextDouble();

                final var accessPoint = new WifiAccessPoint(bssid, FREQUENCY);

                final var distance = position.distanceTo(accessPointPosition);

                final var rssi = Utils.powerTodBm(receivedPower(transmittedPower, distance, pathLossExponent));

                readings.add(new RssiReading<>(accessPoint, rssi, Math.sqrt(RX_POWER_VARIANCE)));
                readingsQualityScores[j] = randomizer.nextDouble();
                readings.add(new RangingReading<>(accessPoint, distance, FALLBACK_DISTANCE_STANDARD_DEVIATION));
                readingsQualityScores[j + 1] = randomizer.nextDouble();
                readings.add(new RangingAndRssiReading<>(accessPoint, distance, rssi,
                        FALLBACK_DISTANCE_STANDARD_DEVIATION, Math.sqrt(RX_POWER_VARIANCE)));
                readingsQualityScores[j + 2] = randomizer.nextDouble();
            }

            final var fingerprint = new Fingerprint<>(readings);

            final var positions = new ArrayList<Point2D>();
            final var distances = new ArrayList<Double>();
            final var distanceStandardDeviations = new ArrayList<Double>();
            final var distanceQualityScores = new ArrayList<Double>();
            PositionEstimatorHelper.buildPositionsDistancesDistanceStandardDeviationsAndQualityScores(sources,
                    fingerprint, sourcesQualityScores, readingsQualityScores, true,
                    FALLBACK_DISTANCE_STANDARD_DEVIATION, positions, distances, distanceStandardDeviations,
                    distanceQualityScores);

            // check that positions, distances and distance standard deviations are not
            // modified if no sources or fingerprint are provided
            PositionEstimatorHelper.buildPositionsDistancesDistanceStandardDeviationsAndQualityScores(null,
                    null, sourcesQualityScores, readingsQualityScores, true,
                    FALLBACK_DISTANCE_STANDARD_DEVIATION, positions, distances, distanceStandardDeviations,
                    distanceQualityScores);

            // check
            assertEquals(4 * numSources, positions.size());
            assertEquals(4 * numSources, distances.size());
            assertEquals(4 * numSources, distanceStandardDeviations.size());
            assertEquals(4 * numSources, distanceQualityScores.size());

            for (int i = 0, j = 0, k = 0; i < numSources; i++, j += 4, k += 3) {
                assertEquals(sources.get(i).getPosition(), positions.get(j));
                assertEquals(sources.get(i).getPosition(), positions.get(j + 1));
                assertEquals(sources.get(i).getPosition(), positions.get(j + 2));
                assertEquals(sources.get(i).getPosition(), positions.get(j + 3));

                assertTrue(distances.get(j) > 0.0);
                assertTrue(distances.get(j + 1) > 0.0);
                assertTrue(distances.get(j + 2) > 0.0);
                assertTrue(distances.get(j + 3) > 0.0);
                assertEquals(distances.get(j), distances.get(j + 1), ABSOLUTE_ERROR);
                assertEquals(distances.get(j + 1),
                        ((RangingReading<WifiAccessPoint>) readings.get(3 * i + 1)).getDistance(), 0.0);
                assertEquals(distances.get(j + 2),
                        ((RangingAndRssiReading<WifiAccessPoint>) readings.get(3 * i + 2)).getDistance(), 0.0);
                assertEquals(distances.get(j), distances.get(j + 3), ABSOLUTE_ERROR);

                assertTrue(distanceStandardDeviations.get(j) > 0.0);
                assertTrue(distanceStandardDeviations.get(j + 1) > 0.0);
                assertTrue(distanceStandardDeviations.get(j + 1) > 0.0);
                assertTrue(distanceStandardDeviations.get(j + 1) > 0.0);

                assertEquals(sourcesQualityScores[i] + readingsQualityScores[k], distanceQualityScores.get(j),
                        0.0);
                assertEquals(sourcesQualityScores[i] + readingsQualityScores[k + 1],
                        distanceQualityScores.get(j + 1), 0.0);
                assertEquals(sourcesQualityScores[i] + readingsQualityScores[k + 2],
                        distanceQualityScores.get(j + 2), 0.0);
                assertEquals(sourcesQualityScores[i] + readingsQualityScores[k + 2],
                        distanceQualityScores.get(j + 3), 0.0);
            }
        }
    }

    @Test
    void forwardingSolverListener_whenNoListener_notifiesNothing() {
        final var estimator = new LinearRangingPositionEstimator2D();
        final LaterationSolverListener<Point2D> solverListener =
                PositionEstimatorHelper.forwardingSolverListener(() -> null, estimator);

        assertDoesNotThrow(() -> {
            solverListener.onSolveStart(null);
            solverListener.onSolveEnd(null);
        });
        assertFalse(estimator.isLocked());
    }

    @Test
    void collectPositionsAndDistances_whenNotEnoughData_doesNotCallConsumer() {
        final var calls = new ArrayList<Integer>();

        PositionEstimatorHelper.<Point2D>collectPositionsAndDistances(null, null, MIN_SOURCES,
                (positions, distances) -> calls.add(positions.size()));

        assertTrue(calls.isEmpty());
    }

    @Test
    void collectPositionsDistancesAndStandardDeviations_whenNotEnoughData_doesNotCallConsumer() {
        final var calls = new ArrayList<Integer>();

        PositionEstimatorHelper.<Point2D>collectPositionsDistancesAndStandardDeviations(null, null, MIN_SOURCES,
                true, 1.0, (positions, distances, standardDeviations) -> calls.add(positions.size()));

        assertTrue(calls.isEmpty());
    }

    @Test
    void setPositionsAndDistances_whenSolverIsLocked_throwsIllegalArgumentException() throws LockedException {
        @SuppressWarnings("unchecked")
        final LaterationSolver<Point2D> solver = mock(LaterationSolver.class);
        doThrow(LockedException.class).when(solver).setPositionsAndDistances(any(), any());
        final var positions = new Point2D[0];
        final var distances = new ArrayList<Double>();

        assertThrows(IllegalArgumentException.class, () -> PositionEstimatorHelper.setPositionsAndDistances(
                solver, solver, positions, distances));
    }

    @Test
    void setPositionsDistancesAndStandardDeviations_whenSolverIsLocked_throwsIllegalArgumentException()
            throws LockedException {
        @SuppressWarnings("unchecked")
        final NonLinearLeastSquaresLaterationSolver<Point2D> solver =
                mock(NonLinearLeastSquaresLaterationSolver.class);
        doThrow(LockedException.class).when(solver).setPositionsDistancesAndStandardDeviations(any(), any(), any());
        final var positions = new Point2D[0];
        final var distances = new ArrayList<Double>();

        assertThrows(IllegalArgumentException.class, () ->
                PositionEstimatorHelper.setPositionsDistancesAndStandardDeviations(
                        solver, positions, distances, distances));
    }

    private static double receivedPower(final double equivalentTransmittedPower, final double distance,
                                        final double pathLossExponent) {
        // Pr = Pt*Gt*Gr*lambda^2/(4*pi*d)^2,    where Pr is the received power
        // lambda = c/f, where lambda is wavelength,
        // Pte = Pt*Gt*Gr, is the equivalent transmitted power, Gt is the transmitted Gain and Gr is the received Gain
        // Pr = Pte*c^2/((4*pi*f)^2 * d^2)
        final var k = Math.pow(SPEED_OF_LIGHT / (4.0 * Math.PI * FREQUENCY), pathLossExponent);
        return equivalentTransmittedPower * k / Math.pow(distance, pathLossExponent);
    }
}
