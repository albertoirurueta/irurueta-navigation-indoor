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
package com.irurueta.navigation.indoor.position;

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.Matrix;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.Point3D;
import com.irurueta.navigation.LockedException;
import com.irurueta.navigation.NotReadyException;
import com.irurueta.navigation.indoor.Fingerprint;
import com.irurueta.navigation.indoor.RangingAndRssiReading;
import com.irurueta.navigation.indoor.RangingReading;
import com.irurueta.navigation.indoor.Reading;
import com.irurueta.navigation.indoor.RssiReading;
import com.irurueta.navigation.indoor.Utils;
import com.irurueta.navigation.indoor.WifiAccessPoint;
import com.irurueta.navigation.indoor.WifiAccessPointWithPowerAndLocated3D;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.function.Consumer;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.verify;

/**
 * Tests of the builder of {@link NonLinearMixedPositionEstimator3D}.
 */
class NonLinearMixedPositionEstimator3DBuilderTest {

    /**
     * Number of dimensions.
     */
    private static final int DIMS = 3;

    /**
     * Frequency of the radio sources expressed in Hz.
     */
    private static final double FREQUENCY = 2.4e9;

    /**
     * Transmitted power of the radio sources expressed in dBm.
     */
    private static final double TRANSMITTED_POWER_DBM = -50.0;

    /**
     * Path loss exponent.
     */
    private static final double PATH_LOSS_EXPONENT = 2.0;

    /**
     * Speed of light expressed in m/s.
     */
    private static final double SPEED_OF_LIGHT = 299792458.0;

    /**
     * Maximum allowed error.
     */
    private static final double ABSOLUTE_ERROR = 1e-6;

    /**
     * Fallback distance standard deviation.
     */
    private static final double FALLBACK_STANDARD_DEVIATION = 0.5;

    /**
     * Checks that a builder without values creates the same estimator as the constructor without arguments.
     */
    @Test
    void build_whenNoParameters_usesDefaultValues() {
        assertSameState(new NonLinearMixedPositionEstimator3D(), NonLinearMixedPositionEstimator3D.builder().build());
    }

    /**
     * Checks that every builder method reaches its getter.
     *
     * @throws AlgebraException if covariance cannot be created.
     */
    @Test
    void build_whenAllParametersSet_estimatorHasThoseValues() throws AlgebraException {
        final var sources = sources();
        final var fingerprint = fingerprint();
        final var listener = listener();
        final var initialPosition = mobilePosition();

        final var estimator = NonLinearMixedPositionEstimator3D.builder()
                .sources(sources)
                .fingerprint(fingerprint)
                .initialPosition(initialPosition)
                .radioSourcePositionCovarianceUsed(true)
                .fallbackDistanceStandardDeviation(FALLBACK_STANDARD_DEVIATION)
                .listener(listener)
                .build();

        assertSame(sources, estimator.getSources());
        assertSame(fingerprint, estimator.getFingerprint());
        assertSame(listener, estimator.getListener());
        assertSame(initialPosition, estimator.getInitialPosition());
        assertTrue(estimator.isRadioSourcePositionCovarianceUsed());
        assertEquals(FALLBACK_STANDARD_DEVIATION, estimator.getFallbackDistanceStandardDeviation(), 0.0);
        assertTrue(estimator.isReady());
    }

    /**
     * Checks that values rejected by the setters are rejected when building.
     *
     * @throws AlgebraException if covariance cannot be created.
     */
    @Test
    void build_whenInvalidValues_throwsException() throws AlgebraException {
        final var minSources = new NonLinearMixedPositionEstimator3D().getMinRequiredSources();
        final var tooFew = sources().subList(0, minSources - 1);

        final var nullSources = NonLinearMixedPositionEstimator3D.builder().sources(null);
        assertThrows(IllegalArgumentException.class, nullSources::build);
        final var fewSources = NonLinearMixedPositionEstimator3D.builder().sources(tooFew);
        assertThrows(IllegalArgumentException.class, fewSources::build);
        final var nullFingerprint = NonLinearMixedPositionEstimator3D.builder().fingerprint(null);
        assertThrows(IllegalArgumentException.class, nullFingerprint::build);
    }

    /**
     * Checks that every order of the calls to the builder gives the same result as calling the setters.
     *
     * @throws AlgebraException if covariance cannot be created.
     * @throws LockedException  never happens.
     */
    @Test
    void build_whenParametersSetInAnyOrder_buildsEquivalentEstimator() throws AlgebraException, LockedException {
        final var sources = sources();
        final var fingerprint = fingerprint();
        final var listener = listener();

        final var expected = new NonLinearMixedPositionEstimator3D();
        expected.setInitialPosition(mobilePosition());
        expected.setRadioSourcePositionCovarianceUsed(true);
        expected.setFallbackDistanceStandardDeviation(FALLBACK_STANDARD_DEVIATION);
        expected.setSources(sources);
        expected.setFingerprint(fingerprint);
        expected.setListener(listener);
        final var initialPosition = expected.getInitialPosition();

        final var calls = List.<Consumer<NonLinearMixedPositionEstimator3D.Builder>>of(
                builder -> builder.sources(sources),
                builder -> builder.fingerprint(fingerprint),
                builder -> builder.listener(listener),
                builder -> builder.initialPosition(initialPosition),
                builder -> builder.radioSourcePositionCovarianceUsed(true),
                builder -> builder.fallbackDistanceStandardDeviation(FALLBACK_STANDARD_DEVIATION));

        for (final var permutation : permutations(calls)) {
            final var builder = NonLinearMixedPositionEstimator3D.builder();
            permutation.forEach(call -> call.accept(builder));

            assertSameState(expected, builder.build());
        }
    }

    /**
     * Checks that the fallback standard deviation is applied before the sources and fingerprint are processed.
     *
     * @throws AlgebraException if covariance cannot be created.
     */
    @Test
    void build_whenFallbackStandardDeviationSet_appliesItToAllDistances() throws AlgebraException {
        final var estimator = NonLinearMixedPositionEstimator3D.builder()
                .sources(sources())
                .fingerprint(fingerprint())
                .fallbackDistanceStandardDeviation(FALLBACK_STANDARD_DEVIATION)
                .build();

        for (final var standardDeviation : estimator.getDistanceStandardDeviations()) {
            assertEquals(FALLBACK_STANDARD_DEVIATION, standardDeviation, 0.0);
        }
    }

    /**
     * Checks that every call to build returns a new instance.
     */
    @Test
    void build_whenCalledTwice_returnsNewInstances() {
        final var builder = NonLinearMixedPositionEstimator3D.builder();

        assertNotSame(builder.build(), builder.build());
    }

    /**
     * Checks that a built estimator estimates the position.
     *
     * @throws AlgebraException            if covariance cannot be created.
     * @throws LockedException             never happens.
     * @throws NotReadyException           never happens.
     * @throws PositionEstimationException if estimation fails.
     */
    @Test
    void estimate_whenBuiltWithBuilder_estimatesPosition() throws AlgebraException, LockedException, NotReadyException,
            PositionEstimationException {
        final var listener = listener();
        final var estimator = NonLinearMixedPositionEstimator3D.builder()
                .sources(sources())
                .fingerprint(fingerprint())
                .listener(listener)
                .build();

        estimator.estimate();

        assertTrue(mobilePosition().equals(estimator.getEstimatedPosition(), ABSOLUTE_ERROR));
        verify(listener).onEstimateStart(estimator);
        verify(listener).onEstimateEnd(estimator);
    }

    /**
     * Creates a mocked listener.
     *
     * @return a listener.
     */
    @SuppressWarnings("unchecked")
    private static MixedPositionEstimatorListener<Point3D> listener() {
        return mock(MixedPositionEstimatorListener.class);
    }

    /**
     * Checks that two estimators have the same values in all their getters.
     *
     * @param expected expected estimator.
     * @param actual   actual estimator.
     */
    private static void assertSameState(final NonLinearMixedPositionEstimator3D expected,
            final NonLinearMixedPositionEstimator3D actual) {
        assertSame(expected.getSources(), actual.getSources());
        assertSame(expected.getFingerprint(), actual.getFingerprint());
        assertSame(expected.getListener(), actual.getListener());
        assertEquals(expected.getMinRequiredSources(), actual.getMinRequiredSources());
        assertEquals(expected.isReady(), actual.isReady());
        assertEquals(expected.isLocked(), actual.isLocked());
        assertEquals(expected.getEstimatedPosition(), actual.getEstimatedPosition());
        assertArrayEquals(expected.getEstimatedPositionCoordinates(), actual.getEstimatedPositionCoordinates());
        assertArrayEquals(expected.getPositions(), actual.getPositions());
        assertArrayEquals(expected.getDistances(), actual.getDistances());
        assertSame(expected.getInitialPosition(), actual.getInitialPosition());
        assertEquals(expected.isRadioSourcePositionCovarianceUsed(), actual.isRadioSourcePositionCovarianceUsed());
        assertEquals(expected.getFallbackDistanceStandardDeviation(),
                actual.getFallbackDistanceStandardDeviation(), 0.0);
        assertArrayEquals(expected.getDistanceStandardDeviations(), actual.getDistanceStandardDeviations());
        assertEquals(expected.getCovariance(), actual.getCovariance());
    }

    /**
     * Gets every ordering of provided elements.
     *
     * @param elements elements to be ordered.
     * @param <T>      type of element.
     * @return every ordering of the elements.
     */
    private static <T> List<List<T>> permutations(final List<T> elements) {
        if (elements.isEmpty()) {
            return List.of(List.of());
        }
        final var result = new ArrayList<List<T>>();
        for (final var first : elements) {
            final var rest = new ArrayList<>(elements);
            rest.remove(first);
            for (final var tail : permutations(rest)) {
                final var permutation = new ArrayList<T>();
                permutation.add(first);
                permutation.addAll(tail);
                result.add(permutation);
            }
        }
        return result;
    }

    /**
     * Creates located radio sources at fixed positions.
     *
     * @return located radio sources.
     * @throws AlgebraException if covariance cannot be created.
     */
    private static List<WifiAccessPointWithPowerAndLocated3D> sources() throws AlgebraException {
        final var result = new ArrayList<WifiAccessPointWithPowerAndLocated3D>();
        final var positions = positions();
        for (var i = 0; i < positions.size(); i++) {
            final var bssid = String.valueOf(i);
            final var position = positions.get(i);
            final var covariance = Matrix.identity(DIMS, DIMS);
            result.add(WifiAccessPointWithPowerAndLocated3D.builder(bssid, FREQUENCY, TRANSMITTED_POWER_DBM, position)
                    .positionCovariance(covariance)
                    .build());
        }
        return result;
    }

    /**
     * Gets fixed positions of the radio sources.
     *
     * @return positions of radio sources.
     */
    private static List<Point3D> positions() {
        return List.of(
                new InhomogeneousPoint3D(-10.0, -8.0, -3.0),
                new InhomogeneousPoint3D(12.0, -7.0, 5.0),
                new InhomogeneousPoint3D(9.0, 11.0, -6.0),
                new InhomogeneousPoint3D(-11.0, 13.0, 8.0),
                new InhomogeneousPoint3D(2.0, -15.0, 9.0),
                new InhomogeneousPoint3D(16.0, 3.0, -11.0));
    }

    /**
     * Creates a fingerprint having exact readings taken at {@link #mobilePosition()}.
     *
     * @return a fingerprint.
     */
    private static Fingerprint<WifiAccessPoint, Reading<WifiAccessPoint>> fingerprint() {
        final var result = new ArrayList<Reading<WifiAccessPoint>>();
        final var positions = positions();
        for (var i = 0; i < positions.size(); i++) {
            final var accessPoint = new WifiAccessPoint(String.valueOf(i), FREQUENCY);
            final var distance = mobilePosition().distanceTo(positions.get(i));
            final var rssi = rssi(distance);
            switch (i % 3) {
                case 0 -> result.add(new RssiReading<>(accessPoint, rssi));
                case 1 -> result.add(new RangingReading<>(accessPoint, distance));
                default -> result.add(new RangingAndRssiReading<>(accessPoint, distance, rssi));
            }
        }
        final var readings = result;
        return new Fingerprint<>(readings);
    }

    /**
     * Gets the position where readings are taken.
     *
     * @return position of the device.
     */
    private static Point3D mobilePosition() {
        return new InhomogeneousPoint3D(1.5, 2.5, 0.5);
    }

    /**
     * Computes the received power at provided distance.
     *
     * @param distance distance to the radio source expressed in meters.
     * @return received power expressed in dBm.
     */
    private static double rssi(final double distance) {
        final var k = Math.pow(SPEED_OF_LIGHT / (4.0 * Math.PI * FREQUENCY), PATH_LOSS_EXPONENT);
        return Utils.powerTodBm(Utils.dBmToPower(TRANSMITTED_POWER_DBM) * k
                / Math.pow(distance, PATH_LOSS_EXPONENT));
    }
}
