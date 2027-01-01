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
import com.irurueta.navigation.indoor.RangingAndRssiFingerprint;
import com.irurueta.navigation.indoor.RangingAndRssiReading;
import com.irurueta.navigation.indoor.Utils;
import com.irurueta.navigation.indoor.WifiAccessPoint;
import com.irurueta.navigation.indoor.WifiAccessPointWithPowerAndLocated3D;
import com.irurueta.numerical.robust.RobustEstimatorException;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Random;
import java.util.function.Consumer;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.verify;

/**
 * Tests of the builder of {@link RobustRangingAndRssiPositionEstimator3D}.
 */
class RobustRangingAndRssiPositionEstimator3DBuilderTest {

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
    private static final double ABSOLUTE_ERROR = 1e-4;

    /**
     * Size of preliminary subsets.
     */
    private static final int PRELIMINARY_SUBSET_SIZE = 5;

    /**
     * Progress delta.
     */
    private static final float PROGRESS_DELTA = 0.25f;

    /**
     * Confidence.
     */
    private static final double CONFIDENCE = 0.8;

    /**
     * Maximum number of iterations.
     */
    private static final int MAX_ITERATIONS = 500;

    /**
     * Fallback distance standard deviation.
     */
    private static final double FALLBACK_STANDARD_DEVIATION = 0.5;

    /**
     * Threshold.
     */
    private static final double THRESHOLD = 0.5;

    /**
     * Stop threshold.
     */
    private static final double STOP_THRESHOLD = 0.25;

    /**
     * Value rejected by every validated setting.
     */
    private static final double INVALID_VALUE = -1.0;

    /**
     * Number of random orderings.
     */
    private static final int SHUFFLES = 50;

    /**
     * Seed of the random orderings.
     */
    private static final long SEED = 1L;

    /**
     * Checks that each robust method builds an estimator of its class.
     */
    @Test
    void build_whenAnyMethod_returnsEstimatorOfThatMethod() {
        for (final var method : RobustEstimatorMethod.values()) {
            final var estimator = RobustRangingAndRssiPositionEstimator3D.builder(method).build();

            assertEquals(RobustRangingAndRssiPositionEstimator3D.create(method).getClass(), estimator.getClass());
            assertEquals(method, estimator.getMethod());
        }
    }

    /**
     * Checks that a builder without values creates the same estimator as the factory method.
     */
    @Test
    void build_whenNoParameters_usesDefaultValues() {
        for (final var method : RobustEstimatorMethod.values()) {
            assertSameState(RobustRangingAndRssiPositionEstimator3D.create(method),
                    RobustRangingAndRssiPositionEstimator3D.builder(method).build());
        }
    }

    /**
     * Checks that every setting common to all methods reaches its getter.
     *
     * @throws AlgebraException if covariance cannot be created.
     */
    @Test
    void build_whenCommonParametersSet_estimatorHasThoseValues() throws AlgebraException {
        final var sources = sources();
        final var fingerprint = fingerprint();
        final var listener = listener();
        final var initialPosition = mobilePosition();

        for (final var method : RobustEstimatorMethod.values()) {
            final var defaults = RobustRangingAndRssiPositionEstimator3D.create(method);

            final var estimator = RobustRangingAndRssiPositionEstimator3D.builder(method)
                    .evenlyDistributeReadings(!defaults.getEvenlyDistributeReadings())
                    .sources(sources)
                    .fingerprint(fingerprint)
                    .initialPosition(initialPosition)
                    .preliminarySubsetSize(PRELIMINARY_SUBSET_SIZE)
                    .radioSourcePositionCovarianceUsed(!defaults.isRadioSourcePositionCovarianceUsed())
                    .fallbackDistanceStandardDeviation(FALLBACK_STANDARD_DEVIATION)
                    .progressDelta(PROGRESS_DELTA)
                    .confidence(CONFIDENCE)
                    .maxIterations(MAX_ITERATIONS)
                    .resultRefined(!defaults.isResultRefined())
                    .covarianceKept(!defaults.isCovarianceKept())
                    .linearSolverUsed(!defaults.isLinearSolverUsed())
                    .homogeneousLinearSolverUsed(!defaults.isHomogeneousLinearSolverUsed())
                    .preliminarySolutionRefined(!defaults.isPreliminarySolutionRefined())
                    .listener(listener)
                    .build();

            assertEquals(!defaults.getEvenlyDistributeReadings(), estimator.getEvenlyDistributeReadings());
            assertSame(sources, estimator.getSources());
            assertSame(fingerprint, estimator.getFingerprint());
            assertSame(initialPosition, estimator.getInitialPosition());
            assertEquals(PRELIMINARY_SUBSET_SIZE, estimator.getPreliminarySubsetSize());
            assertEquals(!defaults.isRadioSourcePositionCovarianceUsed(),
                    estimator.isRadioSourcePositionCovarianceUsed());
            assertEquals(FALLBACK_STANDARD_DEVIATION, estimator.getFallbackDistanceStandardDeviation(), 0.0);
            assertEquals(PROGRESS_DELTA, estimator.getProgressDelta(), 0.0f);
            assertEquals(CONFIDENCE, estimator.getConfidence(), 0.0);
            assertEquals(MAX_ITERATIONS, estimator.getMaxIterations());
            assertEquals(!defaults.isResultRefined(), estimator.isResultRefined());
            assertEquals(!defaults.isCovarianceKept(), estimator.isCovarianceKept());
            assertEquals(!defaults.isLinearSolverUsed(), estimator.isLinearSolverUsed());
            assertEquals(!defaults.isHomogeneousLinearSolverUsed(), estimator.isHomogeneousLinearSolverUsed());
            assertEquals(!defaults.isPreliminarySolutionRefined(), estimator.isPreliminarySolutionRefined());
            assertSame(listener, estimator.getListener());
        }
    }

    /**
     * Checks that the RANSAC method takes its settings and ignores the ones it does not support.
     *
     * @throws AlgebraException if covariance cannot be created.
     */
    @Test
    void build_whenRansacSettingsSet_appliesOnlySupportedSettings() throws AlgebraException {
        final var defaults = (RANSACRobustRangingAndRssiPositionEstimator3D)
                RobustRangingAndRssiPositionEstimator3D.create(RobustEstimatorMethod.RANSAC);

        final var estimator = (RANSACRobustRangingAndRssiPositionEstimator3D) RobustRangingAndRssiPositionEstimator3D
                .builder(RobustEstimatorMethod.RANSAC)
                .threshold(THRESHOLD)
                .stopThreshold(INVALID_VALUE)
                .computeAndKeepInliers(!defaults.isComputeAndKeepInliersEnabled())
                .computeAndKeepResiduals(!defaults.isComputeAndKeepResiduals())
                .sourceQualityScores(new double[0])
                .fingerprintReadingsQualityScores(new double[0])
                .build();

        assertEquals(THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(!defaults.isComputeAndKeepInliersEnabled(), estimator.isComputeAndKeepInliersEnabled());
        assertEquals(!defaults.isComputeAndKeepResiduals(), estimator.isComputeAndKeepResiduals());
        assertNull(estimator.getSourceQualityScores());
        assertNull(estimator.getFingerprintReadingsQualityScores());
    }

    /**
     * Checks that the LMedS method takes its settings and ignores the ones it does not support.
     *
     * @throws AlgebraException if covariance cannot be created.
     */
    @Test
    void build_whenLMedSSettingsSet_appliesOnlySupportedSettings() throws AlgebraException {
        final var estimator = (LMedSRobustRangingAndRssiPositionEstimator3D) RobustRangingAndRssiPositionEstimator3D
                .builder(RobustEstimatorMethod.LMEDS)
                .threshold(INVALID_VALUE)
                .stopThreshold(STOP_THRESHOLD)
                .computeAndKeepInliers(true)
                .computeAndKeepResiduals(true)
                .sourceQualityScores(new double[0])
                .fingerprintReadingsQualityScores(new double[0])
                .build();

        assertEquals(STOP_THRESHOLD, estimator.getStopThreshold(), 0.0);
        assertNull(estimator.getSourceQualityScores());
        assertNull(estimator.getFingerprintReadingsQualityScores());
    }

    /**
     * Checks that the MSAC method takes its settings and ignores the ones it does not support.
     *
     * @throws AlgebraException if covariance cannot be created.
     */
    @Test
    void build_whenMsacSettingsSet_appliesOnlySupportedSettings() throws AlgebraException {
        final var estimator = (MSACRobustRangingAndRssiPositionEstimator3D) RobustRangingAndRssiPositionEstimator3D
                .builder(RobustEstimatorMethod.MSAC)
                .threshold(THRESHOLD)
                .stopThreshold(INVALID_VALUE)
                .computeAndKeepInliers(true)
                .computeAndKeepResiduals(true)
                .sourceQualityScores(new double[0])
                .fingerprintReadingsQualityScores(new double[0])
                .build();

        assertEquals(THRESHOLD, estimator.getThreshold(), 0.0);
        assertNull(estimator.getSourceQualityScores());
        assertNull(estimator.getFingerprintReadingsQualityScores());
    }

    /**
     * Checks that the PROSAC method takes its settings and ignores the ones it does not support.
     *
     * @throws AlgebraException if covariance cannot be created.
     */
    @Test
    void build_whenProsacSettingsSet_appliesOnlySupportedSettings() throws AlgebraException {
        final var sourceScores = scores(sources().size());
        final var readingScores = scores(fingerprint().getReadings().size());

        final var defaults = (PROSACRobustRangingAndRssiPositionEstimator3D)
                RobustRangingAndRssiPositionEstimator3D.create(RobustEstimatorMethod.PROSAC);

        final var estimator = (PROSACRobustRangingAndRssiPositionEstimator3D) RobustRangingAndRssiPositionEstimator3D
                .builder(RobustEstimatorMethod.PROSAC)
                .threshold(THRESHOLD)
                .stopThreshold(INVALID_VALUE)
                .computeAndKeepInliers(!defaults.isComputeAndKeepInliersEnabled())
                .computeAndKeepResiduals(!defaults.isComputeAndKeepResiduals())
                .sourceQualityScores(sourceScores)
                .fingerprintReadingsQualityScores(readingScores)
                .build();

        assertEquals(THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(!defaults.isComputeAndKeepInliersEnabled(), estimator.isComputeAndKeepInliersEnabled());
        assertEquals(!defaults.isComputeAndKeepResiduals(), estimator.isComputeAndKeepResiduals());
        assertSame(sourceScores, estimator.getSourceQualityScores());
        assertSame(readingScores, estimator.getFingerprintReadingsQualityScores());
    }

    /**
     * Checks that the PROMedS method takes its settings and ignores the ones it does not support.
     *
     * @throws AlgebraException if covariance cannot be created.
     */
    @Test
    void build_whenPromedsSettingsSet_appliesOnlySupportedSettings() throws AlgebraException {
        final var sourceScores = scores(sources().size());
        final var readingScores = scores(fingerprint().getReadings().size());

        final var estimator = (PROMedSRobustRangingAndRssiPositionEstimator3D) RobustRangingAndRssiPositionEstimator3D
                .builder(RobustEstimatorMethod.PROMEDS)
                .threshold(INVALID_VALUE)
                .stopThreshold(STOP_THRESHOLD)
                .computeAndKeepInliers(true)
                .computeAndKeepResiduals(true)
                .sourceQualityScores(sourceScores)
                .fingerprintReadingsQualityScores(readingScores)
                .build();

        assertEquals(STOP_THRESHOLD, estimator.getStopThreshold(), 0.0);
        assertSame(sourceScores, estimator.getSourceQualityScores());
        assertSame(readingScores, estimator.getFingerprintReadingsQualityScores());
    }

    /**
     * Checks that quality scores are not modified when readings are not evenly distributed, whatever the order
     * of the calls.
     *
     * @throws AlgebraException if covariance cannot be created.
     */
    @Test
    void build_whenReadingsNotEvenlyDistributed_keepsQualityScores() throws AlgebraException {
        for (final var method : List.of(RobustEstimatorMethod.PROSAC, RobustEstimatorMethod.PROMEDS)) {
            for (var i = 0; i < 2; i++) {
                final var sourceScores = scores(sources().size());
                final var readingScores = scores(fingerprint().getReadings().size());

                final var builder = RobustRangingAndRssiPositionEstimator3D.builder(method);
                if (i == 0) {
                    builder.evenlyDistributeReadings(false);
                }
                builder.sources(sources())
                        .fingerprint(fingerprint())
                        .sourceQualityScores(sourceScores)
                        .fingerprintReadingsQualityScores(readingScores);
                if (i == 1) {
                    builder.evenlyDistributeReadings(false);
                }
                final var estimator = builder.build();

                assertArrayEquals(scores(sourceScores.length), estimator.getSourceQualityScores(), 0.0);
                assertArrayEquals(scores(readingScores.length), estimator.getFingerprintReadingsQualityScores(),
                        0.0);
            }
        }
    }

    /**
     * Checks that values rejected by the setters are rejected when building.
     *
     * @throws AlgebraException if covariance cannot be created.
     */
    @Test
    void build_whenInvalidValues_throwsException() throws AlgebraException {
        final var tooFew = sources().subList(0, DIMS);

        for (final var method : RobustEstimatorMethod.values()) {
            assertRejected(method, builder -> builder.sources(null));
            assertRejected(method, builder -> builder.sources(tooFew));
            assertRejected(method, builder -> builder.fingerprint(null));
            assertRejected(method, builder -> builder.preliminarySubsetSize(DIMS));
            assertRejected(method, builder -> builder.progressDelta((float) INVALID_VALUE));
            assertRejected(method, builder -> builder.confidence(INVALID_VALUE));
            assertRejected(method, builder -> builder.maxIterations(0));
        }

        for (final var method : List.of(RobustEstimatorMethod.RANSAC, RobustEstimatorMethod.MSAC,
                RobustEstimatorMethod.PROSAC)) {
            assertRejected(method, builder -> builder.threshold(INVALID_VALUE));
        }

        for (final var method : List.of(RobustEstimatorMethod.LMEDS, RobustEstimatorMethod.PROMEDS)) {
            assertRejected(method, builder -> builder.stopThreshold(INVALID_VALUE));
        }

        for (final var method : List.of(RobustEstimatorMethod.PROSAC, RobustEstimatorMethod.PROMEDS)) {
            assertRejected(method, builder -> builder.sourceQualityScores(null));
            assertRejected(method, builder -> builder.sourceQualityScores(scores(DIMS)));
            assertRejected(method, builder -> builder.fingerprintReadingsQualityScores(null));
            assertRejected(method, builder -> builder.fingerprintReadingsQualityScores(scores(DIMS)));
        }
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
        final var initialPosition = mobilePosition();
        final var sourceScores = scores(sources.size());
        final var readingScores = scores(fingerprint.getReadings().size());

        for (final var method : RobustEstimatorMethod.values()) {
            final var expected = RobustRangingAndRssiPositionEstimator3D.create(method);
            expected.setEvenlyDistributeReadings(false);
            expected.setSources(sources);
            expected.setFingerprint(fingerprint);
            expected.setInitialPosition(initialPosition);
            expected.setSourceQualityScores(sourceScores);
            expected.setFingerprintReadingsQualityScores(readingScores);
            expected.setPreliminarySubsetSize(PRELIMINARY_SUBSET_SIZE);
            expected.setRadioSourcePositionCovarianceUsed(true);
            expected.setFallbackDistanceStandardDeviation(FALLBACK_STANDARD_DEVIATION);
            expected.setListener(listener);

            final var calls = List.<Consumer<RobustRangingAndRssiPositionEstimator3D.Builder>>of(
                    builder -> builder.evenlyDistributeReadings(false),
                    builder -> builder.sources(sources),
                    builder -> builder.fingerprint(fingerprint),
                    builder -> builder.initialPosition(initialPosition),
                    builder -> builder.sourceQualityScores(sourceScores),
                    builder -> builder.fingerprintReadingsQualityScores(readingScores),
                    builder -> builder.preliminarySubsetSize(PRELIMINARY_SUBSET_SIZE),
                    builder -> builder.radioSourcePositionCovarianceUsed(true),
                    builder -> builder.fallbackDistanceStandardDeviation(FALLBACK_STANDARD_DEVIATION),
                    builder -> builder.listener(listener));

            for (final var ordering : orderings(calls)) {
                final var builder = RobustRangingAndRssiPositionEstimator3D.builder(method);
                ordering.forEach(call -> call.accept(builder));

                assertSameState(expected, builder.build());
            }
        }
    }

    /**
     * Checks that every call to build returns a new instance.
     */
    @Test
    void build_whenCalledTwice_returnsNewInstances() {
        final var builder = RobustRangingAndRssiPositionEstimator3D.builder(RobustEstimatorMethod.RANSAC);

        assertNotSame(builder.build(), builder.build());
    }

    /**
     * Checks that built estimators estimate the position.
     *
     * @throws AlgebraException         if covariance cannot be created.
     * @throws LockedException          never happens.
     * @throws NotReadyException        never happens.
     * @throws RobustEstimatorException if estimation fails.
     */
    @Test
    void estimate_whenBuiltWithBuilder_estimatesPosition() throws AlgebraException, LockedException, NotReadyException,
            RobustEstimatorException {
        for (final var method : RobustEstimatorMethod.values()) {
            final var listener = listener();
            final var fingerprint = fingerprint();
            final var estimator = RobustRangingAndRssiPositionEstimator3D.builder(method)
                    .sources(sources())
                    .fingerprint(fingerprint)
                    .sourceQualityScores(scores(sources().size()))
                    .fingerprintReadingsQualityScores(scores(fingerprint.getReadings().size()))
                    .listener(listener)
                    .build();

            final var position = estimator.estimate();

            assertTrue(mobilePosition().equals(position, ABSOLUTE_ERROR));
            verify(listener).onEstimateStart(estimator);
            verify(listener).onEstimateEnd(estimator);
        }
    }

    /**
     * Creates a mocked listener.
     *
     * @return a listener.
     */
    @SuppressWarnings("unchecked")
    private static RobustRangingAndRssiPositionEstimatorListener<Point3D> listener() {
        return mock(RobustRangingAndRssiPositionEstimatorListener.class);
    }

    /**
     * Creates quality scores.
     *
     * @param length number of scores.
     * @return quality scores.
     */
    private static double[] scores(final int length) {
        final var result = new double[length];
        Arrays.setAll(result, i -> i + 1.0);
        return result;
    }

    /**
     * Checks that building with a given setting fails.
     *
     * @param method  robust method.
     * @param setting call providing an invalid value.
     */
    private static void assertRejected(final RobustEstimatorMethod method,
            final Consumer<RobustRangingAndRssiPositionEstimator3D.Builder> setting) {
        final var builder = RobustRangingAndRssiPositionEstimator3D.builder(method);
        setting.accept(builder);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * Checks that two estimators have the same values in all their getters.
     *
     * @param expected expected estimator.
     * @param actual   actual estimator.
     */
    private static void assertSameState(final RobustRangingAndRssiPositionEstimator3D expected,
            final RobustRangingAndRssiPositionEstimator3D actual) {
        assertEquals(expected.getClass(), actual.getClass());
        assertEquals(expected.getMethod(), actual.getMethod());
        assertSame(expected.getSources(), actual.getSources());
        assertSame(expected.getFingerprint(), actual.getFingerprint());
        assertSame(expected.getListener(), actual.getListener());
        assertSame(expected.getInitialPosition(), actual.getInitialPosition());
        assertSame(expected.getSourceQualityScores(), actual.getSourceQualityScores());
        assertSame(expected.getFingerprintReadingsQualityScores(), actual.getFingerprintReadingsQualityScores());
        assertEquals(expected.getEvenlyDistributeReadings(), actual.getEvenlyDistributeReadings());
        assertEquals(expected.getPreliminarySubsetSize(), actual.getPreliminarySubsetSize());
        assertEquals(expected.isRadioSourcePositionCovarianceUsed(), actual.isRadioSourcePositionCovarianceUsed());
        assertEquals(expected.getFallbackDistanceStandardDeviation(),
                actual.getFallbackDistanceStandardDeviation(), 0.0);
        assertEquals(expected.getProgressDelta(), actual.getProgressDelta(), 0.0f);
        assertEquals(expected.getConfidence(), actual.getConfidence(), 0.0);
        assertEquals(expected.getMaxIterations(), actual.getMaxIterations());
        assertEquals(expected.isResultRefined(), actual.isResultRefined());
        assertEquals(expected.isCovarianceKept(), actual.isCovarianceKept());
        assertEquals(expected.isLinearSolverUsed(), actual.isLinearSolverUsed());
        assertEquals(expected.isHomogeneousLinearSolverUsed(), actual.isHomogeneousLinearSolverUsed());
        assertEquals(expected.isPreliminarySolutionRefined(), actual.isPreliminarySolutionRefined());
        assertEquals(expected.getMinRequiredSources(), actual.getMinRequiredSources());
        assertEquals(expected.getNumberOfDimensions(), actual.getNumberOfDimensions());
        assertEquals(expected.isReady(), actual.isReady());
        assertEquals(expected.isLocked(), actual.isLocked());
        assertEquals(expected.getEstimatedPosition(), actual.getEstimatedPosition());
        assertEquals(expected.getCovariance(), actual.getCovariance());
        assertEquals(expected.getInliersData(), actual.getInliersData());
        assertArrayEquals(expected.getPositions(), actual.getPositions());
        assertArrayEquals(expected.getDistances(), actual.getDistances());
        assertArrayEquals(expected.getDistanceStandardDeviations(), actual.getDistanceStandardDeviations());
    }

    /**
     * Gets several orderings of provided elements: the given one, the reversed one and some random ones.
     *
     * @param elements elements to be ordered.
     * @param <T>      type of element.
     * @return orderings of the elements.
     */
    private static <T> List<List<T>> orderings(final List<T> elements) {
        final var result = new ArrayList<List<T>>();
        final var reversed = new ArrayList<>(elements);
        Collections.reverse(reversed);
        result.add(elements);
        result.add(reversed);
        final var random = new Random(SEED);
        for (var i = 0; i < SHUFFLES; i++) {
            final var shuffled = new ArrayList<>(elements);
            Collections.shuffle(shuffled, random);
            result.add(shuffled);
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
    private static RangingAndRssiFingerprint<WifiAccessPoint, RangingAndRssiReading<WifiAccessPoint>> fingerprint() {
        final var result = new ArrayList<RangingAndRssiReading<WifiAccessPoint>>();
        final var positions = positions();
        for (var i = 0; i < positions.size(); i++) {
            final var accessPoint = new WifiAccessPoint(String.valueOf(i), FREQUENCY);
            final var distance = mobilePosition().distanceTo(positions.get(i));
            final var rssi = rssi(distance);
            result.add(new RangingAndRssiReading<>(accessPoint, distance, rssi));
        }
        final var readings = result;
        return new RangingAndRssiFingerprint<>(readings);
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
