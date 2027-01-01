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
package com.irurueta.navigation.indoor.radiosource;

import com.irurueta.geometry.Point3D;
import com.irurueta.navigation.indoor.RangingAndRssiReadingLocated3D;
import com.irurueta.navigation.indoor.WifiAccessPoint;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Random;
import java.util.function.Consumer;

import static com.irurueta.navigation.indoor.radiosource.BuilderTestData.*;
import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.verify;

/**
 * Tests of the builder of {@link SequentialRobustRangingAndRssiRadioSourceEstimator3D}.
 */
class SequentialRobustRangingAndRssiRadioSourceEstimator3DBuilderTest {

    /**
     * Number of readings.
     */
    private static final int NUMBER_OF_READINGS = 10;

    /**
     * Maximum position error.
     */
    private static final double ABSOLUTE_ERROR = 1e-4;

    /**
     * Number of random orderings.
     */
    private static final int SHUFFLES = 20;

    /**
     * Seed of the random orderings.
     */
    private static final long SEED = 1L;

    /**
     * Ranging preliminary subset size.
     */
    private static final int SUBSET_SIZE = 7;

    /**
     * RSSI preliminary subset size.
     */
    private static final int RSSI_SUBSET_SIZE = 8;

    /**
     * Progress delta.
     */
    private static final float PROGRESS_DELTA = 0.25f;

    /**
     * Ranging confidence.
     */
    private static final double CONFIDENCE = 0.8;

    /**
     * RSSI confidence.
     */
    private static final double RSSI_CONFIDENCE = 0.7;

    /**
     * Ranging maximum number of iterations.
     */
    private static final int MAX_ITERATIONS = 500;

    /**
     * RSSI maximum number of iterations.
     */
    private static final int RSSI_MAX_ITERATIONS = 600;

    /**
     * Ranging threshold.
     */
    private static final Double THRESHOLD = 0.5;

    /**
     * RSSI threshold.
     */
    private static final Double RSSI_THRESHOLD = 0.6;

    /**
     * Initial transmitted power expressed in mW.
     */
    private static final double POWER = 0.5;

    /**
     * Maximum error of converted values.
     */
    private static final double ERROR = 1e-8;

    /**
     * Initial path loss exponent.
     */
    private static final double PATH_LOSS_EXPONENT_VALUE = 1.8;

    /**
     * Checks that a builder without values creates the same estimator as the constructor without
     * arguments.
     */
    @Test
    void build_whenNoParameters_usesDefaultValues() {
        assertSameState(new SequentialRobustRangingAndRssiRadioSourceEstimator3D<WifiAccessPoint>(),
                SequentialRobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder().build());
    }

    /**
     * Checks that every builder method reaches its getter.
     */
    @Test
    void build_whenAllParametersSet_estimatorHasThoseValues() {
        final var defaults = new SequentialRobustRangingAndRssiRadioSourceEstimator3D<WifiAccessPoint>();
        final var readings = rangingAndRssiReadings3D(NUMBER_OF_READINGS);
        final var listener = listener();
        final var initialPosition = sourcePosition3D();
        final var qualityScores = scores(readings.size());

        final var estimator = SequentialRobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder()
                .readings(readings)
                .listener(listener)
                .qualityScores(qualityScores)
                .initialPosition(initialPosition)
                .initialTransmittedPowerdBm(TRANSMITTED_POWER_DBM)
                .initialPathLossExponent(PATH_LOSS_EXPONENT_VALUE)
                .rangingRobustMethod(RobustEstimatorMethod.RANSAC)
                .rssiRobustMethod(RobustEstimatorMethod.MSAC)
                .rangingPreliminarySubsetSize(SUBSET_SIZE)
                .rssiPreliminarySubsetSize(RSSI_SUBSET_SIZE)
                .rangingThreshold(THRESHOLD)
                .rssiThreshold(RSSI_THRESHOLD)
                .rangingConfidence(CONFIDENCE)
                .rssiConfidence(RSSI_CONFIDENCE)
                .rangingMaxIterations(MAX_ITERATIONS)
                .rssiMaxIterations(RSSI_MAX_ITERATIONS)
                .progressDelta(PROGRESS_DELTA)
                .transmittedPowerEstimationEnabled(!defaults.isTransmittedPowerEstimationEnabled())
                .pathLossEstimationEnabled(!defaults.isPathLossEstimationEnabled())
                .resultRefined(!defaults.isResultRefined())
                .covarianceKept(!defaults.isCovarianceKept())
                .useReadingPositionCovariances(!defaults.getUseReadingPositionCovariance())
                .homogeneousRangingLinearSolverUsed(!defaults.isHomogeneousRangingLinearSolverUsed())
                .build();

        assertEquals(readings, estimator.getReadings());
        assertSame(listener, estimator.getListener());
        assertSame(qualityScores, estimator.getQualityScores());
        assertSame(initialPosition, estimator.getInitialPosition());
        assertEquals(TRANSMITTED_POWER_DBM, estimator.getInitialTransmittedPowerdBm(), 0.0);
        assertEquals(PATH_LOSS_EXPONENT_VALUE, estimator.getInitialPathLossExponent(), 0.0);
        assertEquals(RobustEstimatorMethod.RANSAC, estimator.getRangingRobustMethod());
        assertEquals(RobustEstimatorMethod.MSAC, estimator.getRssiRobustMethod());
        assertEquals(SUBSET_SIZE, estimator.getRangingPreliminarySubsetSize());
        assertEquals(RSSI_SUBSET_SIZE, estimator.getRssiPreliminarySubsetSize());
        assertEquals(THRESHOLD, estimator.getRangingThreshold());
        assertEquals(RSSI_THRESHOLD, estimator.getRssiThreshold());
        assertEquals(CONFIDENCE, estimator.getRangingConfidence());
        assertEquals(RSSI_CONFIDENCE, estimator.getRssiConfidence());
        assertEquals(MAX_ITERATIONS, estimator.getRangingMaxIterations());
        assertEquals(RSSI_MAX_ITERATIONS, estimator.getRssiMaxIterations());
        assertEquals(PROGRESS_DELTA, estimator.getProgressDelta());
        assertEquals(!defaults.isTransmittedPowerEstimationEnabled(), estimator.isTransmittedPowerEstimationEnabled());
        assertEquals(!defaults.isPathLossEstimationEnabled(), estimator.isPathLossEstimationEnabled());
        assertEquals(!defaults.isResultRefined(), estimator.isResultRefined());
        assertEquals(!defaults.isCovarianceKept(), estimator.isCovarianceKept());
        assertEquals(!defaults.getUseReadingPositionCovariance(), estimator.getUseReadingPositionCovariance());
        assertEquals(!defaults.isHomogeneousRangingLinearSolverUsed(),
                estimator.isHomogeneousRangingLinearSolverUsed());

        final var estimator2 = SequentialRobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder()
                .initialTransmittedPower(POWER)
                .build();
        assertEquals(POWER, estimator2.getInitialTransmittedPower(), ERROR);
    }

    /**
     * Checks that invalid values of every validated setting are rejected when building.
     */
    @Test
    void build_whenInvalidValues_throwsException() {
        final var fewReadings = rangingAndRssiReadings3D(1).subList(0, 1);
        assertThrows(IllegalArgumentException.class,
                () -> SequentialRobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder()
                        .readings(null).build());
        assertThrows(IllegalArgumentException.class,
                () -> SequentialRobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder()
                        .readings(fewReadings).build());
        assertThrows(IllegalArgumentException.class,
                () -> SequentialRobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder()
                        .qualityScores(null).build());
        assertThrows(IllegalArgumentException.class,
                () -> SequentialRobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder()
                        .qualityScores(scores(1)).build());
        assertThrows(IllegalArgumentException.class,
                () -> SequentialRobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder()
                        .rangingPreliminarySubsetSize(1).build());
        assertThrows(IllegalArgumentException.class,
                () -> SequentialRobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder()
                        .rssiPreliminarySubsetSize(1).build());
        assertThrows(IllegalArgumentException.class,
                () -> SequentialRobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder()
                        .rangingConfidence(-1.0).build());
        assertThrows(IllegalArgumentException.class,
                () -> SequentialRobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder()
                        .rssiConfidence(2.0).build());
        assertThrows(IllegalArgumentException.class,
                () -> SequentialRobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder()
                        .rangingMaxIterations(0).build());
        assertThrows(IllegalArgumentException.class,
                () -> SequentialRobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder()
                        .rssiMaxIterations(0).build());
        assertThrows(IllegalArgumentException.class,
                () -> SequentialRobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder()
                        .progressDelta(-1.0f).build());
        assertThrows(IllegalArgumentException.class,
                () -> SequentialRobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder()
                        .progressDelta(2.0f).build());
        assertThrows(IllegalArgumentException.class,
                () -> SequentialRobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder()
                        .initialTransmittedPower(-1.0).build());
    }

    /**
     * Checks that the order of the calls does not change the result.
     */
    @Test
    void build_whenParametersSetInAnyOrder_returnsEquivalentEstimators() {
        final var readings = rangingAndRssiReadings3D(NUMBER_OF_READINGS);
        final var listener = listener();
        final var initialPosition = sourcePosition3D();
        final var qualityScores = scores(readings.size());
        final var calls = new ArrayList<
                Consumer<SequentialRobustRangingAndRssiRadioSourceEstimator3D.Builder<WifiAccessPoint>>>(List.of(
                b -> b.readings(readings),
                b -> b.listener(listener),
                b -> b.qualityScores(qualityScores),
                b -> b.initialPosition(initialPosition),
                b -> b.initialTransmittedPowerdBm(TRANSMITTED_POWER_DBM),
                b -> b.initialPathLossExponent(PATH_LOSS_EXPONENT_VALUE),
                b -> b.rangingRobustMethod(RobustEstimatorMethod.RANSAC),
                b -> b.rssiRobustMethod(RobustEstimatorMethod.MSAC),
                b -> b.rangingPreliminarySubsetSize(SUBSET_SIZE),
                b -> b.rssiPreliminarySubsetSize(RSSI_SUBSET_SIZE),
                b -> b.rangingThreshold(THRESHOLD),
                b -> b.rssiThreshold(RSSI_THRESHOLD),
                b -> b.rangingConfidence(CONFIDENCE),
                b -> b.rssiConfidence(RSSI_CONFIDENCE),
                b -> b.rangingMaxIterations(MAX_ITERATIONS),
                b -> b.rssiMaxIterations(RSSI_MAX_ITERATIONS),
                b -> b.progressDelta(PROGRESS_DELTA),
                b -> b.transmittedPowerEstimationEnabled(false),
                b -> b.pathLossEstimationEnabled(true),
                b -> b.resultRefined(false),
                b -> b.covarianceKept(false),
                b -> b.useReadingPositionCovariances(false),
                b -> b.homogeneousRangingLinearSolverUsed(false)));

        final var expected = build(calls);
        final var random = new Random(SEED);
        for (var i = 0; i < SHUFFLES; i++) {
            Collections.shuffle(calls, random);
            assertSameState(expected, build(calls));
        }
    }

    /**
     * Checks that readings, quality scores and subset sizes which are only valid with the given
     * flags are accepted regardless of the order of the calls.
     */
    @Test
    void build_whenFlagsSetBeforeOrAfterReadings_returnsEquivalentEstimators() {
        final var readings =
                new ArrayList<RangingAndRssiReadingLocated3D<WifiAccessPoint>>(rangingAndRssiReadings3D(4));
        final var qualityScores = scores(readings.size());

        assertThrows(IllegalArgumentException.class,
                () -> SequentialRobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder()
                        .readings(readings).build());

        final var before = SequentialRobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder()
                .transmittedPowerEstimationEnabled(false)
                .pathLossEstimationEnabled(false)
                .readings(readings)
                .qualityScores(qualityScores)
                .rangingPreliminarySubsetSize(readings.size())
                .rssiPreliminarySubsetSize(readings.size())
                .build();
        final var after = SequentialRobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder()
                .rssiPreliminarySubsetSize(readings.size())
                .rangingPreliminarySubsetSize(readings.size())
                .qualityScores(qualityScores)
                .readings(readings)
                .transmittedPowerEstimationEnabled(false)
                .pathLossEstimationEnabled(false)
                .build();

        assertEquals(readings, before.getReadings());
        assertEquals(readings.size(), before.getRangingPreliminarySubsetSize());
        assertEquals(readings.size(), before.getRssiPreliminarySubsetSize());
        assertSameState(before, after);
    }

    /**
     * Checks that the default preliminary subset sizes are the minimum number of readings.
     */
    @Test
    void build_whenPreliminarySubsetSizesNotSet_usesMinReadings() {
        for (var combination = 0; combination < 4; combination++) {
            final var estimator = SequentialRobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder()
                    .transmittedPowerEstimationEnabled((combination & 1) != 0)
                    .pathLossEstimationEnabled((combination & 2) != 0)
                    .build();

            assertEquals(estimator.getMinReadings(), estimator.getRangingPreliminarySubsetSize());
            assertEquals(estimator.getMinReadings(), estimator.getRssiPreliminarySubsetSize());
        }
    }

    /**
     * Checks that the last given initial transmitted power is the one used.
     */
    @Test
    void builder_whenTransmittedPowerSetTwice_keepsLastValue() {
        final var last = SequentialRobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder()
                .initialTransmittedPower(-1.0)
                .initialTransmittedPowerdBm(TRANSMITTED_POWER_DBM)
                .build();
        assertEquals(TRANSMITTED_POWER_DBM, last.getInitialTransmittedPowerdBm(), 0.0);

        final var last2 = SequentialRobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder()
                .initialTransmittedPowerdBm(TRANSMITTED_POWER_DBM)
                .initialTransmittedPower(POWER)
                .build();
        assertEquals(POWER, last2.getInitialTransmittedPower(), ERROR);
    }

    /**
     * Checks that every call to build returns a new instance.
     */
    @Test
    void build_whenCalledTwice_returnsDifferentInstances() {
        final var builder = SequentialRobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder();

        assertNotSame(builder.build(), builder.build());
    }

    /**
     * Checks that a built estimator estimates the radio source.
     * 
     * @throws Exception if something fails.
     */
    @Test
    void estimate_whenNoErrorAndBuiltWithBuilder_estimatesPosition() throws Exception {
        final var listener = listener();
        final var readings = rangingAndRssiReadings3D(NUMBER_OF_READINGS);
        final var estimator = SequentialRobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder()
                .readings(readings)
                .qualityScores(scores(readings.size()))
                .initialPosition(sourcePosition3D())
                .initialTransmittedPowerdBm(TRANSMITTED_POWER_DBM)
                .listener(listener)
                .build();

        assertTrue(estimator.isReady());
        estimator.estimate();

        assertEquals(0.0, estimator.getEstimatedPosition().distanceTo(sourcePosition3D()), ABSOLUTE_ERROR);
        verify(listener).onEstimateStart(estimator);
    }

    /**
     * Checks that every robust method estimates the radio source with its default thresholds.
     *
     * @throws Exception if something fails.
     */
    @Test
    void estimate_whenEveryRobustMethodWithDefaultThresholds_estimatesPosition() throws Exception {
        final var readings = rangingAndRssiReadings3D(NUMBER_OF_READINGS);

        for (final var method : RobustEstimatorMethod.values()) {
            final var estimator = SequentialRobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder()
                    .rangingRobustMethod(method)
                    .rssiRobustMethod(method)
                    .readings(readings)
                    .qualityScores(scores(readings.size()))
                    .initialPosition(sourcePosition3D())
                    .initialTransmittedPowerdBm(TRANSMITTED_POWER_DBM)
                    .build();

            estimator.estimate();

            assertEquals(0.0, estimator.getEstimatedPosition().distanceTo(sourcePosition3D()), ABSOLUTE_ERROR,
                    method.name());
        }
    }

    /**
     * Builds an estimator applying the given calls in order.
     * 
     * @param calls calls to the builder.
     * @return built estimator.
     */
    private static SequentialRobustRangingAndRssiRadioSourceEstimator3D<WifiAccessPoint> build(
            final List<Consumer<SequentialRobustRangingAndRssiRadioSourceEstimator3D.Builder<WifiAccessPoint>>> calls) {
        final var builder = SequentialRobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder();
        calls.forEach(c -> c.accept(builder));
        return builder.build();
    }

    /**
     * Creates a mocked listener.
     * 
     * @return a listener.
     */
    @SuppressWarnings("unchecked")
    private static SequentialRobustRangingAndRssiRadioSourceEstimatorListener<WifiAccessPoint, Point3D> listener() {
        return mock(SequentialRobustRangingAndRssiRadioSourceEstimatorListener.class);
    }
}
