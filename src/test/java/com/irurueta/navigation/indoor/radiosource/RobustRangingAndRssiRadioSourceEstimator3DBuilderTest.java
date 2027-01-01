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
 * Tests of the builder of {@link RobustRangingAndRssiRadioSourceEstimator3D}.
 */
class RobustRangingAndRssiRadioSourceEstimator3DBuilderTest {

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
     * Preliminary subset size.
     */
    private static final int SUBSET_SIZE = 7;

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
     * Threshold.
     */
    private static final double THRESHOLD = 0.5;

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
     * Checks that a builder without values creates the same estimator as the factory method, for
     * every robust method.
     */
    @Test
    void build_whenNoParameters_usesDefaultValues() {
        for (final var method : RobustEstimatorMethod.values()) {
            final var estimator = RobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder(method).build();

            assertEquals(method, estimator.getMethod());
            assertSameState(RobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>create(method), estimator);
        }
    }

    /**
     * Checks that the estimator of each robust method is created.
     */
    @Test
    void build_whenEachRobustMethod_returnsEstimatorOfThatMethod() {
        assertInstanceOf(RANSACRobustRangingAndRssiRadioSourceEstimator3D.class,
                RobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder(RobustEstimatorMethod.RANSAC)
                        .build());
        assertInstanceOf(LMedSRobustRangingAndRssiRadioSourceEstimator3D.class,
                RobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder(RobustEstimatorMethod.LMEDS)
                        .build());
        assertInstanceOf(MSACRobustRangingAndRssiRadioSourceEstimator3D.class,
                RobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder(RobustEstimatorMethod.MSAC)
                        .build());
        assertInstanceOf(PROSACRobustRangingAndRssiRadioSourceEstimator3D.class,
                RobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder(RobustEstimatorMethod.PROSAC)
                        .build());
        assertInstanceOf(PROMedSRobustRangingAndRssiRadioSourceEstimator3D.class,
                RobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder(RobustEstimatorMethod.PROMEDS)
                        .build());
    }

    /**
     * Checks that every setting shared by all robust methods reaches its getter.
     */
    @Test
    void build_whenCommonParametersSet_estimatorHasThoseValues() {
        final var readings = rangingAndRssiReadings3D(NUMBER_OF_READINGS);
        final var listener = listener();
        final var initialPosition = sourcePosition3D();
        for (final var method : RobustEstimatorMethod.values()) {
            final var defaults = RobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>create(method);
            final var estimator = RobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder(method)
                    .readings(readings)
                    .listener(listener)
                    .transmittedPowerEstimationEnabled(!defaults.isTransmittedPowerEstimationEnabled())
                    .pathLossEstimationEnabled(!defaults.isPathLossEstimationEnabled())
                    .initialPosition(initialPosition)
                    .initialTransmittedPowerdBm(TRANSMITTED_POWER_DBM)
                    .initialPathLossExponent(PATH_LOSS_EXPONENT_VALUE)
                    .useReadingPositionCovariances(!defaults.getUseReadingPositionCovariance())
                    .homogeneousRangingLinearSolverUsed(!defaults.isHomogeneousRangingLinearSolverUsed())
                    .preliminarySubsetSize(SUBSET_SIZE)
                    .progressDelta(PROGRESS_DELTA)
                    .confidence(CONFIDENCE)
                    .maxIterations(MAX_ITERATIONS)
                    .resultRefined(!defaults.isResultRefined())
                    .covarianceKept(!defaults.isCovarianceKept())
                    .build();

            assertEquals(readings, estimator.getReadings());
            assertSame(listener, estimator.getListener());
            assertEquals(!defaults.isTransmittedPowerEstimationEnabled(),
                    estimator.isTransmittedPowerEstimationEnabled());
            assertEquals(!defaults.isPathLossEstimationEnabled(), estimator.isPathLossEstimationEnabled());
            assertSame(initialPosition, estimator.getInitialPosition());
            assertEquals(TRANSMITTED_POWER_DBM, estimator.getInitialTransmittedPowerdBm(), 0.0);
            assertEquals(PATH_LOSS_EXPONENT_VALUE, estimator.getInitialPathLossExponent(), 0.0);
            assertEquals(!defaults.getUseReadingPositionCovariance(), estimator.getUseReadingPositionCovariance());
            assertEquals(!defaults.isHomogeneousRangingLinearSolverUsed(),
                    estimator.isHomogeneousRangingLinearSolverUsed());
            assertEquals(SUBSET_SIZE, estimator.getPreliminarySubsetSize());
            assertEquals(PROGRESS_DELTA, estimator.getProgressDelta(), 0.0f);
            assertEquals(CONFIDENCE, estimator.getConfidence(), 0.0);
            assertEquals(MAX_ITERATIONS, estimator.getMaxIterations());
            assertEquals(!defaults.isResultRefined(), estimator.isResultRefined());
            assertEquals(!defaults.isCovarianceKept(), estimator.isCovarianceKept());

            final var estimator2 = RobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder(method)
                    .initialTransmittedPower(POWER)
                    .build();
            assertEquals(POWER, estimator2.getInitialTransmittedPower(), ERROR);
        }
    }

    /**
     * Checks the settings of the RANSAC method, and that the others are ignored.
     */
    @Test
    void build_whenRansacMethod_appliesOnlySupportedParameters() {
        final var method = RobustEstimatorMethod.RANSAC;
        final var estimator = (RANSACRobustRangingAndRssiRadioSourceEstimator3D<WifiAccessPoint>)
                RobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder(method)
                .threshold(THRESHOLD)
                .stopThreshold(-1.0)
                .computeAndKeepInliers(true)
                .computeAndKeepResiduals(true)
                .qualityScores(scores(1))
                .build();

        assertEquals(THRESHOLD, estimator.getThreshold(), 0.0);
        assertTrue(estimator.isComputeAndKeepInliersEnabled());
        assertTrue(estimator.isComputeAndKeepResidualsEnabled());

        // settings which are not supported by the method are ignored
        final var expected = RobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder(method)
                .threshold(THRESHOLD)
                .computeAndKeepInliers(true)
                .computeAndKeepResiduals(true)
                .build();
        assertSameState(expected, estimator);
    }

    /**
     * Checks the settings of the LMedS method, and that the others are ignored.
     */
    @Test
    void build_whenLmedsMethod_appliesOnlySupportedParameters() {
        final var method = RobustEstimatorMethod.LMEDS;
        final var estimator = (LMedSRobustRangingAndRssiRadioSourceEstimator3D<WifiAccessPoint>)
                RobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder(method)
                .threshold(-1.0)
                .stopThreshold(THRESHOLD)
                .computeAndKeepInliers(true)
                .computeAndKeepResiduals(true)
                .qualityScores(scores(1))
                .build();

        assertEquals(THRESHOLD, estimator.getStopThreshold(), 0.0);

        // settings which are not supported by the method are ignored
        final var expected = RobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder(method)
                .stopThreshold(THRESHOLD)
                .build();
        assertSameState(expected, estimator);
    }

    /**
     * Checks the settings of the MSAC method, and that the others are ignored.
     */
    @Test
    void build_whenMsacMethod_appliesOnlySupportedParameters() {
        final var method = RobustEstimatorMethod.MSAC;
        final var estimator = (MSACRobustRangingAndRssiRadioSourceEstimator3D<WifiAccessPoint>)
                RobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder(method)
                .threshold(THRESHOLD)
                .stopThreshold(-1.0)
                .computeAndKeepInliers(true)
                .computeAndKeepResiduals(true)
                .qualityScores(scores(1))
                .build();

        assertEquals(THRESHOLD, estimator.getThreshold(), 0.0);

        // settings which are not supported by the method are ignored
        final var expected = RobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder(method)
                .threshold(THRESHOLD)
                .build();
        assertSameState(expected, estimator);
    }

    /**
     * Checks the settings of the PROSAC method, and that the others are ignored.
     */
    @Test
    void build_whenProsacMethod_appliesOnlySupportedParameters() {
        final var qualityScores = scores(NUMBER_OF_READINGS);
        final var method = RobustEstimatorMethod.PROSAC;
        final var estimator = (PROSACRobustRangingAndRssiRadioSourceEstimator3D<WifiAccessPoint>)
                RobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder(method)
                .threshold(THRESHOLD)
                .stopThreshold(-1.0)
                .computeAndKeepInliers(true)
                .computeAndKeepResiduals(true)
                .qualityScores(qualityScores)
                .build();

        assertEquals(THRESHOLD, estimator.getThreshold(), 0.0);
        assertTrue(estimator.isComputeAndKeepInliersEnabled());
        assertTrue(estimator.isComputeAndKeepResidualsEnabled());
        assertSame(qualityScores, estimator.getQualityScores());

        // settings which are not supported by the method are ignored
        final var expected = RobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder(method)
                .threshold(THRESHOLD)
                .computeAndKeepInliers(true)
                .computeAndKeepResiduals(true)
                .qualityScores(qualityScores)
                .build();
        assertSameState(expected, estimator);
    }

    /**
     * Checks the settings of the PROMedS method, and that the others are ignored.
     */
    @Test
    void build_whenPromedsMethod_appliesOnlySupportedParameters() {
        final var qualityScores = scores(NUMBER_OF_READINGS);
        final var method = RobustEstimatorMethod.PROMEDS;
        final var estimator = (PROMedSRobustRangingAndRssiRadioSourceEstimator3D<WifiAccessPoint>)
                RobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder(method)
                .threshold(-1.0)
                .stopThreshold(THRESHOLD)
                .computeAndKeepInliers(true)
                .computeAndKeepResiduals(true)
                .qualityScores(qualityScores)
                .build();

        assertEquals(THRESHOLD, estimator.getStopThreshold(), 0.0);
        assertSame(qualityScores, estimator.getQualityScores());

        // settings which are not supported by the method are ignored
        final var expected = RobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder(method)
                .stopThreshold(THRESHOLD)
                .qualityScores(qualityScores)
                .build();
        assertSameState(expected, estimator);
    }

    /**
     * Checks that invalid values of every validated setting are rejected when building.
     */
    @Test
    void build_whenInvalidValues_throwsException() {
        final var fewReadings = rangingAndRssiReadings3D(1).subList(0, 1);
        for (final var method : RobustEstimatorMethod.values()) {
            assertThrows(IllegalArgumentException.class,
                    () -> RobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder(method)
                            .readings(null).build());
            assertThrows(IllegalArgumentException.class,
                    () -> RobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder(method)
                            .readings(fewReadings).build());
            assertThrows(IllegalArgumentException.class,
                    () -> RobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder(method)
                            .progressDelta(-1.0f).build());
            assertThrows(IllegalArgumentException.class,
                    () -> RobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder(method)
                            .progressDelta(2.0f).build());
            assertThrows(IllegalArgumentException.class,
                    () -> RobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder(method)
                            .confidence(-1.0).build());
            assertThrows(IllegalArgumentException.class,
                    () -> RobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder(method)
                            .confidence(2.0).build());
            assertThrows(IllegalArgumentException.class,
                    () -> RobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder(method)
                            .maxIterations(0).build());
            assertThrows(IllegalArgumentException.class,
                    () -> RobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder(method)
                            .preliminarySubsetSize(1).build());
            assertThrows(IllegalArgumentException.class,
                    () -> RobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder(method)
                            .initialTransmittedPower(-1.0).build());
        }
        assertThrows(IllegalArgumentException.class, () -> RobustRangingAndRssiRadioSourceEstimator3D
                .<WifiAccessPoint>builder(RobustEstimatorMethod.RANSAC).threshold(-1.0).build());
        assertThrows(IllegalArgumentException.class, () -> RobustRangingAndRssiRadioSourceEstimator3D
                .<WifiAccessPoint>builder(RobustEstimatorMethod.MSAC).threshold(-1.0).build());
        assertThrows(IllegalArgumentException.class, () -> RobustRangingAndRssiRadioSourceEstimator3D
                .<WifiAccessPoint>builder(RobustEstimatorMethod.PROSAC).threshold(-1.0).build());
        assertThrows(IllegalArgumentException.class, () -> RobustRangingAndRssiRadioSourceEstimator3D
                .<WifiAccessPoint>builder(RobustEstimatorMethod.LMEDS).stopThreshold(-1.0).build());
        assertThrows(IllegalArgumentException.class, () -> RobustRangingAndRssiRadioSourceEstimator3D
                .<WifiAccessPoint>builder(RobustEstimatorMethod.PROMEDS).stopThreshold(-1.0).build());
        assertThrows(IllegalArgumentException.class, () -> RobustRangingAndRssiRadioSourceEstimator3D
                .<WifiAccessPoint>builder(RobustEstimatorMethod.PROSAC).qualityScores(scores(1)).build());
        assertThrows(IllegalArgumentException.class, () -> RobustRangingAndRssiRadioSourceEstimator3D
                .<WifiAccessPoint>builder(RobustEstimatorMethod.PROMEDS).qualityScores(scores(1)).build());
    }

    /**
     * Checks that the order of the calls does not change the result.
     */
    @Test
    void build_whenParametersSetInAnyOrder_returnsEquivalentEstimators() {
        final var readings = rangingAndRssiReadings3D(NUMBER_OF_READINGS);
        final var listener = listener();
        final var initialPosition = sourcePosition3D();
        final var qualityScores = scores(NUMBER_OF_READINGS);
        final var calls =
                new ArrayList<Consumer<RobustRangingAndRssiRadioSourceEstimator3D.Builder<WifiAccessPoint>>>(List.of(
                b -> b.readings(readings),
                b -> b.listener(listener),
                b -> b.transmittedPowerEstimationEnabled(false),
                b -> b.pathLossEstimationEnabled(true),
                b -> b.initialPosition(initialPosition),
                b -> b.initialTransmittedPowerdBm(TRANSMITTED_POWER_DBM),
                b -> b.initialPathLossExponent(PATH_LOSS_EXPONENT_VALUE),
                b -> b.useReadingPositionCovariances(false),
                b -> b.homogeneousRangingLinearSolverUsed(false),
                b -> b.qualityScores(qualityScores),
                b -> b.preliminarySubsetSize(SUBSET_SIZE),
                b -> b.progressDelta(PROGRESS_DELTA),
                b -> b.confidence(CONFIDENCE),
                b -> b.maxIterations(MAX_ITERATIONS),
                b -> b.resultRefined(false),
                b -> b.covarianceKept(false),
                b -> b.threshold(THRESHOLD),
                b -> b.stopThreshold(THRESHOLD),
                b -> b.computeAndKeepInliers(true),
                b -> b.computeAndKeepResiduals(true)));
        final var random = new Random(SEED);

        for (final var method : RobustEstimatorMethod.values()) {
            final var expected = build(method, calls);
            for (var i = 0; i < SHUFFLES; i++) {
                Collections.shuffle(calls, random);
                assertSameState(expected, build(method, calls));
            }
        }
    }

    /**
     * Checks that readings, quality scores and subset size which are only valid with the given
     * flags are accepted regardless of the order of the calls.
     */
    @Test
    void build_whenFlagsSetBeforeOrAfterReadings_returnsEquivalentEstimators() {
        final var readings =
                new ArrayList<RangingAndRssiReadingLocated3D<WifiAccessPoint>>(rangingAndRssiReadings3D(4));
        final var qualityScores = scores(readings.size());
        for (final var method : RobustEstimatorMethod.values()) {
            assertThrows(IllegalArgumentException.class,
                    () -> RobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder(method)
                            .readings(readings).build());

            final var before = RobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder(method)
                    .transmittedPowerEstimationEnabled(false)
                    .pathLossEstimationEnabled(false)
                    .readings(readings)
                    .qualityScores(qualityScores)
                    .preliminarySubsetSize(readings.size())
                    .build();
            final var after = RobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder(method)
                    .preliminarySubsetSize(readings.size())
                    .qualityScores(qualityScores)
                    .readings(readings)
                    .transmittedPowerEstimationEnabled(false)
                    .pathLossEstimationEnabled(false)
                    .build();

            assertEquals(readings, before.getReadings());
            assertEquals(readings.size(), before.getPreliminarySubsetSize());
            assertSameState(before, after);
        }
    }

    /**
     * Checks that the last given initial transmitted power is the one used.
     */
    @Test
    void builder_whenTransmittedPowerSetTwice_keepsLastValue() {
        for (final var method : RobustEstimatorMethod.values()) {
            final var last = RobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder(method)
                    .initialTransmittedPower(-1.0)
                    .initialTransmittedPowerdBm(TRANSMITTED_POWER_DBM)
                    .build();
            assertEquals(TRANSMITTED_POWER_DBM, last.getInitialTransmittedPowerdBm(), 0.0);

            final var last2 = RobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder(method)
                    .initialTransmittedPowerdBm(TRANSMITTED_POWER_DBM)
                    .initialTransmittedPower(POWER)
                    .build();
            assertEquals(POWER, last2.getInitialTransmittedPower(), ERROR);
        }
    }

    /**
     * Checks that the default preliminary subset size is the minimum number of readings.
     */
    @Test
    void build_whenPreliminarySubsetSizeNotSet_usesMinReadings() {
        for (var combination = 0; combination < 4; combination++) {
            for (final var method : RobustEstimatorMethod.values()) {
                final var transmittedPowerEstimationEnabled = (combination & 1) != 0;
                final var pathLossEstimationEnabled = (combination & 2) != 0;
                final var estimator = RobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder(method)
                        .transmittedPowerEstimationEnabled(transmittedPowerEstimationEnabled)
                        .pathLossEstimationEnabled(pathLossEstimationEnabled)
                        .build();

                assertEquals(estimator.getMinReadings(), estimator.getPreliminarySubsetSize());
            }
        }
    }

    /**
     * Checks that every call to build returns a new instance.
     */
    @Test
    void build_whenCalledTwice_returnsDifferentInstances() {
        for (final var method : RobustEstimatorMethod.values()) {
            final var builder = RobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder(method);

            assertNotSame(builder.build(), builder.build());
        }
    }

    /**
     * Checks that a built estimator of every robust method estimates the radio
     * source.
     * 
     * @throws Exception if something fails.
     */
    @Test
    void estimate_whenNoErrorAndBuiltWithBuilder_estimatesPosition() throws Exception {
        for (final var method : RobustEstimatorMethod.values()) {
            final var listener = listener();
            final var estimator = RobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder(method)
                    .readings(rangingAndRssiReadings3D(NUMBER_OF_READINGS))
                    .qualityScores(scores(NUMBER_OF_READINGS))
                    .initialPosition(sourcePosition3D())
                    .initialTransmittedPowerdBm(TRANSMITTED_POWER_DBM)
                    .listener(listener)
                    .build();

            assertTrue(estimator.isReady());
            estimator.estimate();

            assertEquals(0.0, estimator.getEstimatedPosition().distanceTo(sourcePosition3D()), ABSOLUTE_ERROR);
            verify(listener).onEstimateStart(estimator);
        }
    }

    /**
     * Builds an estimator applying the given calls in order.
     * 
     * @param method robust estimator method.
     * @param calls calls to the builder.
     * @return built estimator.
     */
    private static RobustRangingAndRssiRadioSourceEstimator3D<WifiAccessPoint> build(
            final RobustEstimatorMethod method,
            final List<Consumer<RobustRangingAndRssiRadioSourceEstimator3D.Builder<WifiAccessPoint>>> calls) {
        final var builder = RobustRangingAndRssiRadioSourceEstimator3D.<WifiAccessPoint>builder(method);
        calls.forEach(c -> c.accept(builder));
        return builder.build();
    }

    /**
     * Creates a mocked listener.
     * 
     * @return a listener.
     */
    @SuppressWarnings("unchecked")
    private static RobustRangingAndRssiRadioSourceEstimatorListener<WifiAccessPoint, Point3D> listener() {
        return mock(RobustRangingAndRssiRadioSourceEstimatorListener.class);
    }
}
