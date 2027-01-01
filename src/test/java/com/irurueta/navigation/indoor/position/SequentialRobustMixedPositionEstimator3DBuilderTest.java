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
 * Tests of the builder of {@link SequentialRobustMixedPositionEstimator3D}.
 */
class SequentialRobustMixedPositionEstimator3DBuilderTest {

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
     * Checks that a builder without values creates the same estimator as the constructor without arguments.
     */
    @Test
    void build_whenNoParameters_usesDefaultValues() {
        assertSameState(new SequentialRobustMixedPositionEstimator3D(),
                SequentialRobustMixedPositionEstimator3D.builder().build());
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
        final var sourceQualityScores = scores(sources.size());
        final var fingerprintReadingsQualityScores = scores(fingerprint.getReadings().size());
        final var defaults = new SequentialRobustMixedPositionEstimator3D();

        final var estimator = SequentialRobustMixedPositionEstimator3D.builder()
                .rangingRobustMethod(RobustEstimatorMethod.RANSAC)
                .rssiRobustMethod(RobustEstimatorMethod.MSAC)
                .sources(sources)
                .fingerprint(fingerprint)
                .initialPosition(initialPosition)
                .sourceQualityScores(sourceQualityScores)
                .fingerprintReadingsQualityScores(fingerprintReadingsQualityScores)
                .rangingPreliminarySubsetSize(PRELIMINARY_SUBSET_SIZE)
                .rssiPreliminarySubsetSize(PRELIMINARY_SUBSET_SIZE)
                .rangingRadioSourcePositionCovarianceUsed(!defaults.isRangingRadioSourcePositionCovarianceUsed())
                .rssiRadioSourcePositionCovarianceUsed(!defaults.isRssiRadioSourcePositionCovarianceUsed())
                .rangingReadingsEvenlyDistributed(!defaults.isRangingReadingsEvenlyDistributed())
                .rssiReadingsEvenlyDistributed(!defaults.isRssiReadingsEvenlyDistributed())
                .rangingFallbackDistanceStandardDeviation(FALLBACK_STANDARD_DEVIATION)
                .rssiFallbackDistanceStandardDeviation(FALLBACK_STANDARD_DEVIATION)
                .progressDelta(PROGRESS_DELTA)
                .rangingConfidence(CONFIDENCE)
                .rssiConfidence(CONFIDENCE)
                .rangingMaxIterations(MAX_ITERATIONS)
                .rssiMaxIterations(MAX_ITERATIONS)
                .resultRefined(!defaults.isResultRefined())
                .covarianceKept(!defaults.isCovarianceKept())
                .rangingLinearSolverUsed(!defaults.isRangingLinearSolverUsed())
                .rssiLinearSolverUsed(!defaults.isRssiLinearSolverUsed())
                .rangingHomogeneousLinearSolverUsed(!defaults.isRangingHomogeneousLinearSolverUsed())
                .rssiHomogeneousLinearSolverUsed(!defaults.isRssiHomogeneousLinearSolverUsed())
                .rangingPreliminarySolutionRefined(!defaults.isRangingPreliminarySolutionRefined())
                .rssiPreliminarySolutionRefined(!defaults.isRssiPreliminarySolutionRefined())
                .rangingThreshold(THRESHOLD)
                .rssiThreshold(THRESHOLD)
                .listener(listener)
                .build();

        assertEquals(RobustEstimatorMethod.RANSAC, estimator.getRangingRobustMethod());
        assertEquals(RobustEstimatorMethod.MSAC, estimator.getRssiRobustMethod());
        assertSame(sources, estimator.getSources());
        assertSame(fingerprint, estimator.getFingerprint());
        assertSame(initialPosition, estimator.getInitialPosition());
        assertSame(sourceQualityScores, estimator.getSourceQualityScores());
        assertSame(fingerprintReadingsQualityScores, estimator.getFingerprintReadingsQualityScores());
        assertEquals(PRELIMINARY_SUBSET_SIZE, estimator.getRangingPreliminarySubsetSize());
        assertEquals(PRELIMINARY_SUBSET_SIZE, estimator.getRssiPreliminarySubsetSize());
        assertEquals(!defaults.isRangingRadioSourcePositionCovarianceUsed(),
                estimator.isRangingRadioSourcePositionCovarianceUsed());
        assertEquals(!defaults.isRssiRadioSourcePositionCovarianceUsed(),
                estimator.isRssiRadioSourcePositionCovarianceUsed());
        assertEquals(!defaults.isRangingReadingsEvenlyDistributed(), estimator.isRangingReadingsEvenlyDistributed());
        assertEquals(!defaults.isRssiReadingsEvenlyDistributed(), estimator.isRssiReadingsEvenlyDistributed());
        assertEquals(FALLBACK_STANDARD_DEVIATION, estimator.getRangingFallbackDistanceStandardDeviation(), 0.0);
        assertEquals(FALLBACK_STANDARD_DEVIATION, estimator.getRssiFallbackDistanceStandardDeviation(), 0.0);
        assertEquals(PROGRESS_DELTA, estimator.getProgressDelta(), 0.0f);
        assertEquals(CONFIDENCE, estimator.getRangingConfidence(), 0.0);
        assertEquals(CONFIDENCE, estimator.getRssiConfidence(), 0.0);
        assertEquals(MAX_ITERATIONS, estimator.getRangingMaxIterations());
        assertEquals(MAX_ITERATIONS, estimator.getRssiMaxIterations());
        assertEquals(!defaults.isResultRefined(), estimator.isResultRefined());
        assertEquals(!defaults.isCovarianceKept(), estimator.isCovarianceKept());
        assertEquals(!defaults.isRangingLinearSolverUsed(), estimator.isRangingLinearSolverUsed());
        assertEquals(!defaults.isRssiLinearSolverUsed(), estimator.isRssiLinearSolverUsed());
        assertEquals(!defaults.isRangingHomogeneousLinearSolverUsed(),
                estimator.isRangingHomogeneousLinearSolverUsed());
        assertEquals(!defaults.isRssiHomogeneousLinearSolverUsed(), estimator.isRssiHomogeneousLinearSolverUsed());
        assertEquals(!defaults.isRangingPreliminarySolutionRefined(), estimator.isRangingPreliminarySolutionRefined());
        assertEquals(!defaults.isRssiPreliminarySolutionRefined(), estimator.isRssiPreliminarySolutionRefined());
        assertEquals(THRESHOLD, estimator.getRangingThreshold());
        assertEquals(THRESHOLD, estimator.getRssiThreshold());
        assertSame(listener, estimator.getListener());
    }

    /**
     * Checks that values rejected by the setters are rejected when building.
     *
     * @throws AlgebraException if covariance cannot be created.
     */
    @Test
    void build_whenInvalidValues_throwsException() throws AlgebraException {
        final var tooFew = sources().subList(0, DIMS);

        assertRejected(builder -> builder.sources(null));
        assertRejected(builder -> builder.sources(tooFew));
        assertRejected(builder -> builder.fingerprint(null));
        assertRejected(builder -> builder.sourceQualityScores(null));
        assertRejected(builder -> builder.sourceQualityScores(scores(DIMS)));
        assertRejected(builder -> builder.fingerprintReadingsQualityScores(null));
        assertRejected(builder -> builder.fingerprintReadingsQualityScores(scores(DIMS)));
        assertRejected(builder -> builder.rangingPreliminarySubsetSize(DIMS));
        assertRejected(builder -> builder.rssiPreliminarySubsetSize(DIMS));
        assertRejected(builder -> builder.progressDelta((float) INVALID_VALUE));
        assertRejected(builder -> builder.rangingConfidence(INVALID_VALUE));
        assertRejected(builder -> builder.rssiConfidence(INVALID_VALUE));
        assertRejected(builder -> builder.rangingMaxIterations(0));
        assertRejected(builder -> builder.rssiMaxIterations(0));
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
        final var sourceQualityScores = scores(sources.size());
        final var fingerprintReadingsQualityScores = scores(fingerprint.getReadings().size());
        final var defaults = new SequentialRobustMixedPositionEstimator3D();

        final var expected = new SequentialRobustMixedPositionEstimator3D();
        expected.setRangingRobustMethod(RobustEstimatorMethod.RANSAC);
        expected.setRssiRobustMethod(RobustEstimatorMethod.MSAC);
        expected.setSources(sources);
        expected.setFingerprint(fingerprint);
        expected.setInitialPosition(initialPosition);
        expected.setSourceQualityScores(sourceQualityScores);
        expected.setFingerprintReadingsQualityScores(fingerprintReadingsQualityScores);
        expected.setRangingPreliminarySubsetSize(PRELIMINARY_SUBSET_SIZE);
        expected.setRssiPreliminarySubsetSize(PRELIMINARY_SUBSET_SIZE);
        expected.setRangingRadioSourcePositionCovarianceUsed(!defaults.isRangingRadioSourcePositionCovarianceUsed());
        expected.setRssiRadioSourcePositionCovarianceUsed(!defaults.isRssiRadioSourcePositionCovarianceUsed());
        expected.setRangingReadingsEvenlyDistributed(!defaults.isRangingReadingsEvenlyDistributed());
        expected.setRssiReadingsEvenlyDistributed(!defaults.isRssiReadingsEvenlyDistributed());
        expected.setRangingFallbackDistanceStandardDeviation(FALLBACK_STANDARD_DEVIATION);
        expected.setRssiFallbackDistanceStandardDeviation(FALLBACK_STANDARD_DEVIATION);
        expected.setProgressDelta(PROGRESS_DELTA);
        expected.setRangingConfidence(CONFIDENCE);
        expected.setRssiConfidence(CONFIDENCE);
        expected.setRangingMaxIterations(MAX_ITERATIONS);
        expected.setRssiMaxIterations(MAX_ITERATIONS);
        expected.setResultRefined(!defaults.isResultRefined());
        expected.setCovarianceKept(!defaults.isCovarianceKept());
        expected.setRangingLinearSolverUsed(!defaults.isRangingLinearSolverUsed());
        expected.setRssiLinearSolverUsed(!defaults.isRssiLinearSolverUsed());
        expected.setRangingHomogeneousLinearSolverUsed(!defaults.isRangingHomogeneousLinearSolverUsed());
        expected.setRssiHomogeneousLinearSolverUsed(!defaults.isRssiHomogeneousLinearSolverUsed());
        expected.setRangingPreliminarySolutionRefined(!defaults.isRangingPreliminarySolutionRefined());
        expected.setRssiPreliminarySolutionRefined(!defaults.isRssiPreliminarySolutionRefined());
        expected.setRangingThreshold(THRESHOLD);
        expected.setRssiThreshold(THRESHOLD);
        expected.setListener(listener);

        final var calls = List.<Consumer<SequentialRobustMixedPositionEstimator3D.Builder>>of(
                builder -> builder.rangingRobustMethod(RobustEstimatorMethod.RANSAC),
                builder -> builder.rssiRobustMethod(RobustEstimatorMethod.MSAC),
                builder -> builder.sources(sources),
                builder -> builder.fingerprint(fingerprint),
                builder -> builder.initialPosition(initialPosition),
                builder -> builder.sourceQualityScores(sourceQualityScores),
                builder -> builder.fingerprintReadingsQualityScores(fingerprintReadingsQualityScores),
                builder -> builder.rangingPreliminarySubsetSize(PRELIMINARY_SUBSET_SIZE),
                builder -> builder.rssiPreliminarySubsetSize(PRELIMINARY_SUBSET_SIZE),
                builder -> builder.rangingRadioSourcePositionCovarianceUsed(
                        !defaults.isRangingRadioSourcePositionCovarianceUsed()),
                builder -> builder.rssiRadioSourcePositionCovarianceUsed(
                        !defaults.isRssiRadioSourcePositionCovarianceUsed()),
                builder -> builder.rangingReadingsEvenlyDistributed(!defaults.isRangingReadingsEvenlyDistributed()),
                builder -> builder.rssiReadingsEvenlyDistributed(!defaults.isRssiReadingsEvenlyDistributed()),
                builder -> builder.rangingFallbackDistanceStandardDeviation(FALLBACK_STANDARD_DEVIATION),
                builder -> builder.rssiFallbackDistanceStandardDeviation(FALLBACK_STANDARD_DEVIATION),
                builder -> builder.progressDelta(PROGRESS_DELTA),
                builder -> builder.rangingConfidence(CONFIDENCE),
                builder -> builder.rssiConfidence(CONFIDENCE),
                builder -> builder.rangingMaxIterations(MAX_ITERATIONS),
                builder -> builder.rssiMaxIterations(MAX_ITERATIONS),
                builder -> builder.resultRefined(!defaults.isResultRefined()),
                builder -> builder.covarianceKept(!defaults.isCovarianceKept()),
                builder -> builder.rangingLinearSolverUsed(!defaults.isRangingLinearSolverUsed()),
                builder -> builder.rssiLinearSolverUsed(!defaults.isRssiLinearSolverUsed()),
                builder -> builder.rangingHomogeneousLinearSolverUsed(
                        !defaults.isRangingHomogeneousLinearSolverUsed()),
                builder -> builder.rssiHomogeneousLinearSolverUsed(!defaults.isRssiHomogeneousLinearSolverUsed()),
                builder -> builder.rangingPreliminarySolutionRefined(!defaults.isRangingPreliminarySolutionRefined()),
                builder -> builder.rssiPreliminarySolutionRefined(!defaults.isRssiPreliminarySolutionRefined()),
                builder -> builder.rangingThreshold(THRESHOLD),
                builder -> builder.rssiThreshold(THRESHOLD),
                builder -> builder.listener(listener));

        for (final var ordering : orderings(calls)) {
            final var builder = SequentialRobustMixedPositionEstimator3D.builder();
            ordering.forEach(call -> call.accept(builder));

            assertSameState(expected, builder.build());
        }
    }

    /**
     * Checks that every call to build returns a new instance.
     */
    @Test
    void build_whenCalledTwice_returnsNewInstances() {
        final var builder = SequentialRobustMixedPositionEstimator3D.builder();

        assertNotSame(builder.build(), builder.build());
    }

    /**
     * Checks that a built estimator estimates the position.
     *
     * @throws AlgebraException         if covariance cannot be created.
     * @throws LockedException          never happens.
     * @throws NotReadyException        never happens.
     * @throws RobustEstimatorException if estimation fails.
     */
    @Test
    void estimate_whenBuiltWithBuilder_estimatesPosition() throws AlgebraException, LockedException, NotReadyException,
            RobustEstimatorException {
        final var listener = listener();
        final var fingerprint = fingerprint();
        final var estimator = SequentialRobustMixedPositionEstimator3D.builder()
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

    /**
     * Creates a mocked listener.
     *
     * @return a listener.
     */
    @SuppressWarnings("unchecked")
    private static SequentialRobustMixedPositionEstimatorListener<Point3D> listener() {
        return mock(SequentialRobustMixedPositionEstimatorListener.class);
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
     * @param setting call providing an invalid value.
     */
    private static void assertRejected(final Consumer<SequentialRobustMixedPositionEstimator3D.Builder> setting) {
        final var builder = SequentialRobustMixedPositionEstimator3D.builder();
        setting.accept(builder);

        assertThrows(IllegalArgumentException.class, builder::build);
    }

    /**
     * Checks that two estimators have the same values in all their getters.
     *
     * @param expected expected estimator.
     * @param actual   actual estimator.
     */
    private static void assertSameState(final SequentialRobustMixedPositionEstimator3D expected,
            final SequentialRobustMixedPositionEstimator3D actual) {
        assertEquals(expected.getRangingRobustMethod(), actual.getRangingRobustMethod());
        assertEquals(expected.getRssiRobustMethod(), actual.getRssiRobustMethod());
        assertSame(expected.getSources(), actual.getSources());
        assertSame(expected.getFingerprint(), actual.getFingerprint());
        assertSame(expected.getInitialPosition(), actual.getInitialPosition());
        assertSame(expected.getSourceQualityScores(), actual.getSourceQualityScores());
        assertSame(expected.getFingerprintReadingsQualityScores(), actual.getFingerprintReadingsQualityScores());
        assertEquals(expected.getRangingPreliminarySubsetSize(), actual.getRangingPreliminarySubsetSize());
        assertEquals(expected.getRssiPreliminarySubsetSize(), actual.getRssiPreliminarySubsetSize());
        assertEquals(expected.isRangingRadioSourcePositionCovarianceUsed(),
                actual.isRangingRadioSourcePositionCovarianceUsed());
        assertEquals(expected.isRssiRadioSourcePositionCovarianceUsed(),
                actual.isRssiRadioSourcePositionCovarianceUsed());
        assertEquals(expected.isRangingReadingsEvenlyDistributed(), actual.isRangingReadingsEvenlyDistributed());
        assertEquals(expected.isRssiReadingsEvenlyDistributed(), actual.isRssiReadingsEvenlyDistributed());
        assertEquals(expected.getRangingFallbackDistanceStandardDeviation(),
                actual.getRangingFallbackDistanceStandardDeviation(), 0.0);
        assertEquals(expected.getRssiFallbackDistanceStandardDeviation(),
                actual.getRssiFallbackDistanceStandardDeviation(), 0.0);
        assertEquals(expected.getProgressDelta(), actual.getProgressDelta(), 0.0f);
        assertEquals(expected.getRangingConfidence(), actual.getRangingConfidence(), 0.0);
        assertEquals(expected.getRssiConfidence(), actual.getRssiConfidence(), 0.0);
        assertEquals(expected.getRangingMaxIterations(), actual.getRangingMaxIterations());
        assertEquals(expected.getRssiMaxIterations(), actual.getRssiMaxIterations());
        assertEquals(expected.isResultRefined(), actual.isResultRefined());
        assertEquals(expected.isCovarianceKept(), actual.isCovarianceKept());
        assertEquals(expected.isRangingLinearSolverUsed(), actual.isRangingLinearSolverUsed());
        assertEquals(expected.isRssiLinearSolverUsed(), actual.isRssiLinearSolverUsed());
        assertEquals(expected.isRangingHomogeneousLinearSolverUsed(), actual.isRangingHomogeneousLinearSolverUsed());
        assertEquals(expected.isRssiHomogeneousLinearSolverUsed(), actual.isRssiHomogeneousLinearSolverUsed());
        assertEquals(expected.isRangingPreliminarySolutionRefined(), actual.isRangingPreliminarySolutionRefined());
        assertEquals(expected.isRssiPreliminarySolutionRefined(), actual.isRssiPreliminarySolutionRefined());
        assertEquals(expected.getRangingThreshold(), actual.getRangingThreshold());
        assertEquals(expected.getRssiThreshold(), actual.getRssiThreshold());
        assertSame(expected.getListener(), actual.getListener());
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
