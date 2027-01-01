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
package com.irurueta.navigation.indoor;

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.Matrix;
import com.irurueta.geometry.InhomogeneousPoint2D;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Tests for the builder of {@link RangingAndRssiReadingLocated2D}.
 */
class RangingAndRssiReadingLocated2DBuilderTest {

    /**
     * Value of frequency used by tests.
     */
    private static final double FREQUENCY = 2.4e9;

    /**
     * Value of distance used by tests.
     */
    private static final double DISTANCE = 1.2;

    /**
     * Value of rssi used by tests.
     */
    private static final double RSSI = -50.0;

    /**
     * Value of distance std used by tests.
     */
    private static final double DISTANCE_STD = 0.5;

    /**
     * Value of rssi std used by tests.
     */
    private static final double RSSI_STD = 2.0;

    /**
     * Value of num attempted used by tests.
     */
    private static final int NUM_ATTEMPTED = 8;

    /**
     * Value of num successful used by tests.
     */
    private static final int NUM_SUCCESSFUL = 7;

    /**
     * Builds with required values only, which equals using the shortest constructor.
     */
    @Test
    void build_whenOnlyMandatoryParameters_usesDefaultValues() {
        final var ap = new WifiAccessPoint("bssid", FREQUENCY);
        final var position = new InhomogeneousPoint2D();

        final var expected = new RangingAndRssiReadingLocated2D<>(ap, DISTANCE, RSSI, position);
        final var reading = RangingAndRssiReadingLocated2D.builder(ap, DISTANCE, RSSI, position).build();

        assertEquals(expected.getSource(), reading.getSource());
        assertEquals(expected.getType(), reading.getType());
        assertEquals(expected.getDistance(), reading.getDistance());
        assertEquals(expected.getDistanceStandardDeviation(), reading.getDistanceStandardDeviation());
        assertEquals(expected.getNumAttemptedMeasurements(), reading.getNumAttemptedMeasurements());
        assertEquals(expected.getNumSuccessfulMeasurements(), reading.getNumSuccessfulMeasurements());
        assertEquals(expected.getRssi(), reading.getRssi());
        assertEquals(expected.getRssiStandardDeviation(), reading.getRssiStandardDeviation());
        assertEquals(expected.getPosition(), reading.getPosition());
        assertEquals(expected.getPositionCovariance(), reading.getPositionCovariance());
    }

    /**
     * Every value given to the builder reaches its getter.
     *
     * @throws AlgebraException never expected.
     */
    @Test
    void build_whenAllParametersSet_objectHasThoseValues() throws AlgebraException {
        final var ap = new WifiAccessPoint("bssid", FREQUENCY);
        final var position = new InhomogeneousPoint2D();
        final var covariance = Matrix.identity(2, 2);

        final var reading = RangingAndRssiReadingLocated2D.builder(ap, DISTANCE, RSSI, position)
                .distanceStandardDeviation(DISTANCE_STD)
                .rssiStandardDeviation(RSSI_STD)
                .numAttemptedMeasurements(NUM_ATTEMPTED)
                .numSuccessfulMeasurements(NUM_SUCCESSFUL)
                .positionCovariance(covariance)
                .build();

        assertSame(ap, reading.getSource());
        assertEquals(DISTANCE, reading.getDistance(), 0.0);
        assertEquals(RSSI, reading.getRssi(), 0.0);
        assertSame(position, reading.getPosition());
        assertEquals(DISTANCE_STD, reading.getDistanceStandardDeviation());
        assertEquals(RSSI_STD, reading.getRssiStandardDeviation());
        assertEquals(NUM_ATTEMPTED, reading.getNumAttemptedMeasurements());
        assertEquals(NUM_SUCCESSFUL, reading.getNumSuccessfulMeasurements());
        assertSame(covariance, reading.getPositionCovariance());
    }

    /**
     * The order in which methods are called does not change the result.
     *
     * @throws AlgebraException never expected.
     */
    @Test
    void builder_whenSettersCalledInReverseOrder_buildsExpectedValues() throws AlgebraException {
        final var ap = new WifiAccessPoint("bssid", FREQUENCY);
        final var position = new InhomogeneousPoint2D();
        final var covariance = Matrix.identity(2, 2);

        final var builder = RangingAndRssiReadingLocated2D.builder(ap, DISTANCE, RSSI, position);
        builder.positionCovariance(covariance);
        builder.numSuccessfulMeasurements(NUM_SUCCESSFUL);
        builder.numAttemptedMeasurements(NUM_ATTEMPTED);
        builder.rssiStandardDeviation(RSSI_STD);
        builder.distanceStandardDeviation(DISTANCE_STD);
        final var reading = builder.build();

        assertSame(ap, reading.getSource());
        assertEquals(DISTANCE, reading.getDistance(), 0.0);
        assertEquals(RSSI, reading.getRssi(), 0.0);
        assertSame(position, reading.getPosition());
        assertEquals(DISTANCE_STD, reading.getDistanceStandardDeviation());
        assertEquals(RSSI_STD, reading.getRssiStandardDeviation());
        assertEquals(NUM_ATTEMPTED, reading.getNumAttemptedMeasurements());
        assertEquals(NUM_SUCCESSFUL, reading.getNumSuccessfulMeasurements());
        assertSame(covariance, reading.getPositionCovariance());
    }

    /**
     * Each call to build returns a new instance.
     */
    @Test
    void build_whenCalledTwice_returnsDifferentInstances() {
        final var ap = new WifiAccessPoint("bssid", FREQUENCY);
        final var position = new InhomogeneousPoint2D();

        final var builder = RangingAndRssiReadingLocated2D.builder(ap, DISTANCE, RSSI, position);
        final var reading1 = builder.build();
        final var reading2 = builder.build();

        assertNotSame(reading1, reading2);
    }

    /**
     * Build returns an instance of the exact class.
     */
    @Test
    void build_whenRequiredValuesProvided_returnsExactClass() {
        final var ap = new WifiAccessPoint("bssid", FREQUENCY);
        final var position = new InhomogeneousPoint2D();

        final var reading = RangingAndRssiReadingLocated2D.builder(ap, DISTANCE, RSSI, position).build();

        assertEquals(RangingAndRssiReadingLocated2D.class, reading.getClass());
    }

    /**
     * Invalid required values are rejected when building.
     */
    @Test
    void build_whenInvalidMandatoryValues_throwsException() {
        final var ap = new WifiAccessPoint("bssid", FREQUENCY);
        final var position = new InhomogeneousPoint2D();

        assertThrows(IllegalArgumentException.class,
                () -> RangingAndRssiReadingLocated2D.builder((WifiAccessPoint) null, DISTANCE, RSSI, position).build());
        assertThrows(IllegalArgumentException.class,
                () -> RangingAndRssiReadingLocated2D.builder(ap, -1.0, RSSI, position).build());
        assertThrows(IllegalArgumentException.class,
                () -> RangingAndRssiReadingLocated2D.builder(ap, DISTANCE, RSSI, null).build());
    }

    /**
     * Invalid optional values are rejected when building.
     *
     * @throws AlgebraException never expected.
     */
    @Test
    void build_whenInvalidOptionalValues_throwsException() throws AlgebraException {
        final var ap = new WifiAccessPoint("bssid", FREQUENCY);
        final var position = new InhomogeneousPoint2D();
        final var wrongRows = new Matrix(3, 2);
        final var wrongColumns = new Matrix(2, 3);

        assertThrows(IllegalArgumentException.class,
                () -> RangingAndRssiReadingLocated2D.builder(ap, DISTANCE, RSSI, position)
                        .distanceStandardDeviation(0.0).build());
        assertThrows(IllegalArgumentException.class,
                () -> RangingAndRssiReadingLocated2D.builder(ap, DISTANCE, RSSI, position)
                        .distanceStandardDeviation(-1.0).build());
        assertThrows(IllegalArgumentException.class,
                () -> RangingAndRssiReadingLocated2D.builder(ap, DISTANCE, RSSI, position)
                        .rssiStandardDeviation(0.0).build());
        assertThrows(IllegalArgumentException.class,
                () -> RangingAndRssiReadingLocated2D.builder(ap, DISTANCE, RSSI, position)
                        .rssiStandardDeviation(-1.0).build());
        assertThrows(IllegalArgumentException.class,
                () -> RangingAndRssiReadingLocated2D.builder(ap, DISTANCE, RSSI, position)
                        .numAttemptedMeasurements(0).build());
        assertThrows(IllegalArgumentException.class,
                () -> RangingAndRssiReadingLocated2D.builder(ap, DISTANCE, RSSI, position)
                        .numSuccessfulMeasurements(-1).build());
        assertThrows(IllegalArgumentException.class,
                () -> RangingAndRssiReadingLocated2D.builder(ap, DISTANCE, RSSI, position)
                        .positionCovariance(wrongRows).build());
        assertThrows(IllegalArgumentException.class,
                () -> RangingAndRssiReadingLocated2D.builder(ap, DISTANCE, RSSI, position)
                        .positionCovariance(wrongColumns).build());
    }
}
