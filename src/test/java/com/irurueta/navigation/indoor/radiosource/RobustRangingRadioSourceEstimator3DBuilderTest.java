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
 * Tests of the builder of {@link RobustRangingRadioSourceEstimator3D}.
 */
class RobustRangingRadioSourceEstimator3DBuilderTest {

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
     * Checks that a builder without values creates the same estimator as the factory method, for
     * every robust method.
     */
    @Test
    void build_whenNoParameters_usesDefaultValues() {
        for (final var method : RobustEstimatorMethod.values()) {
            final var estimator = RobustRangingRadioSourceEstimator3D.<WifiAccessPoint>builder(method).build();

            assertEquals(method, estimator.getMethod());
            assertSameState(RobustRangingRadioSourceEstimator3D.<WifiAccessPoint>create(method), estimator);
        }
    }

    /**
     * Checks that the estimator of each robust method is created.
     */
    @Test
    void build_whenEachRobustMethod_returnsEstimatorOfThatMethod() {
        assertInstanceOf(RANSACRobustRangingRadioSourceEstimator3D.class,
                RobustRangingRadioSourceEstimator3D.<WifiAccessPoint>builder(RobustEstimatorMethod.RANSAC).build());
        assertInstanceOf(LMedSRobustRangingRadioSourceEstimator3D.class,
                RobustRangingRadioSourceEstimator3D.<WifiAccessPoint>builder(RobustEstimatorMethod.LMEDS).build());
        assertInstanceOf(MSACRobustRangingRadioSourceEstimator3D.class,
                RobustRangingRadioSourceEstimator3D.<WifiAccessPoint>builder(RobustEstimatorMethod.MSAC).build());
        assertInstanceOf(PROSACRobustRangingRadioSourceEstimator3D.class,
                RobustRangingRadioSourceEstimator3D.<WifiAccessPoint>builder(RobustEstimatorMethod.PROSAC).build());
        assertInstanceOf(PROMedSRobustRangingRadioSourceEstimator3D.class,
                RobustRangingRadioSourceEstimator3D.<WifiAccessPoint>builder(RobustEstimatorMethod.PROMEDS).build());
    }

    /**
     * Checks that every setting shared by all robust methods reaches its getter.
     */
    @Test
    void build_whenCommonParametersSet_estimatorHasThoseValues() {
        final var readings = rangingReadings3D(NUMBER_OF_READINGS);
        final var listener = listener();
        final var initialPosition = sourcePosition3D();
        for (final var method : RobustEstimatorMethod.values()) {
            final var defaults = RobustRangingRadioSourceEstimator3D.<WifiAccessPoint>create(method);
            final var estimator = RobustRangingRadioSourceEstimator3D.<WifiAccessPoint>builder(method)
                    .readings(readings)
                    .listener(listener)
                    .initialPosition(initialPosition)
                    .useReadingPositionCovariances(!defaults.getUseReadingPositionCovariance())
                    .homogeneousLinearSolverUsed(!defaults.isHomogeneousLinearSolverUsed())
                    .preliminarySubsetSize(SUBSET_SIZE)
                    .progressDelta(PROGRESS_DELTA)
                    .confidence(CONFIDENCE)
                    .maxIterations(MAX_ITERATIONS)
                    .resultRefined(!defaults.isResultRefined())
                    .covarianceKept(!defaults.isCovarianceKept())
                    .build();

            assertEquals(readings, estimator.getReadings());
            assertSame(listener, estimator.getListener());
            assertSame(initialPosition, estimator.getInitialPosition());
            assertEquals(!defaults.getUseReadingPositionCovariance(), estimator.getUseReadingPositionCovariance());
            assertEquals(!defaults.isHomogeneousLinearSolverUsed(), estimator.isHomogeneousLinearSolverUsed());
            assertEquals(SUBSET_SIZE, estimator.getPreliminarySubsetSize());
            assertEquals(PROGRESS_DELTA, estimator.getProgressDelta(), 0.0f);
            assertEquals(CONFIDENCE, estimator.getConfidence(), 0.0);
            assertEquals(MAX_ITERATIONS, estimator.getMaxIterations());
            assertEquals(!defaults.isResultRefined(), estimator.isResultRefined());
            assertEquals(!defaults.isCovarianceKept(), estimator.isCovarianceKept());
        }
    }

    /**
     * Checks the settings of the RANSAC method, and that the others are ignored.
     */
    @Test
    void build_whenRansacMethod_appliesOnlySupportedParameters() {
        final var method = RobustEstimatorMethod.RANSAC;
        final var estimator = (RANSACRobustRangingRadioSourceEstimator3D<WifiAccessPoint>)
                RobustRangingRadioSourceEstimator3D.<WifiAccessPoint>builder(method)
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
        final var expected = RobustRangingRadioSourceEstimator3D.<WifiAccessPoint>builder(method)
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
        final var estimator = (LMedSRobustRangingRadioSourceEstimator3D<WifiAccessPoint>)
                RobustRangingRadioSourceEstimator3D.<WifiAccessPoint>builder(method)
                .threshold(-1.0)
                .stopThreshold(THRESHOLD)
                .computeAndKeepInliers(true)
                .computeAndKeepResiduals(true)
                .qualityScores(scores(1))
                .build();

        assertEquals(THRESHOLD, estimator.getStopThreshold(), 0.0);

        // settings which are not supported by the method are ignored
        final var expected = RobustRangingRadioSourceEstimator3D.<WifiAccessPoint>builder(method)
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
        final var estimator = (MSACRobustRangingRadioSourceEstimator3D<WifiAccessPoint>)
                RobustRangingRadioSourceEstimator3D.<WifiAccessPoint>builder(method)
                .threshold(THRESHOLD)
                .stopThreshold(-1.0)
                .computeAndKeepInliers(true)
                .computeAndKeepResiduals(true)
                .qualityScores(scores(1))
                .build();

        assertEquals(THRESHOLD, estimator.getThreshold(), 0.0);

        // settings which are not supported by the method are ignored
        final var expected = RobustRangingRadioSourceEstimator3D.<WifiAccessPoint>builder(method)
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
        final var estimator = (PROSACRobustRangingRadioSourceEstimator3D<WifiAccessPoint>)
                RobustRangingRadioSourceEstimator3D.<WifiAccessPoint>builder(method)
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
        final var expected = RobustRangingRadioSourceEstimator3D.<WifiAccessPoint>builder(method)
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
        final var estimator = (PROMedSRobustRangingRadioSourceEstimator3D<WifiAccessPoint>)
                RobustRangingRadioSourceEstimator3D.<WifiAccessPoint>builder(method)
                .threshold(-1.0)
                .stopThreshold(THRESHOLD)
                .computeAndKeepInliers(true)
                .computeAndKeepResiduals(true)
                .qualityScores(qualityScores)
                .build();

        assertEquals(THRESHOLD, estimator.getStopThreshold(), 0.0);
        assertSame(qualityScores, estimator.getQualityScores());

        // settings which are not supported by the method are ignored
        final var expected = RobustRangingRadioSourceEstimator3D.<WifiAccessPoint>builder(method)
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
        final var fewReadings = rangingReadings3D(1).subList(0, 1);
        for (final var method : RobustEstimatorMethod.values()) {
            assertThrows(IllegalArgumentException.class,
                    () -> RobustRangingRadioSourceEstimator3D.<WifiAccessPoint>builder(method).readings(null).build());
            assertThrows(IllegalArgumentException.class,
                    () -> RobustRangingRadioSourceEstimator3D.<WifiAccessPoint>builder(method)
                            .readings(fewReadings).build());
            assertThrows(IllegalArgumentException.class,
                    () -> RobustRangingRadioSourceEstimator3D.<WifiAccessPoint>builder(method)
                            .progressDelta(-1.0f).build());
            assertThrows(IllegalArgumentException.class,
                    () -> RobustRangingRadioSourceEstimator3D.<WifiAccessPoint>builder(method)
                            .progressDelta(2.0f).build());
            assertThrows(IllegalArgumentException.class,
                    () -> RobustRangingRadioSourceEstimator3D.<WifiAccessPoint>builder(method)
                            .confidence(-1.0).build());
            assertThrows(IllegalArgumentException.class,
                    () -> RobustRangingRadioSourceEstimator3D.<WifiAccessPoint>builder(method).confidence(2.0).build());
            assertThrows(IllegalArgumentException.class,
                    () -> RobustRangingRadioSourceEstimator3D.<WifiAccessPoint>builder(method)
                            .maxIterations(0).build());
            assertThrows(IllegalArgumentException.class,
                    () -> RobustRangingRadioSourceEstimator3D.<WifiAccessPoint>builder(method)
                            .preliminarySubsetSize(1).build());
        }
        assertThrows(IllegalArgumentException.class, () -> RobustRangingRadioSourceEstimator3D
                .<WifiAccessPoint>builder(RobustEstimatorMethod.RANSAC).threshold(-1.0).build());
        assertThrows(IllegalArgumentException.class, () -> RobustRangingRadioSourceEstimator3D
                .<WifiAccessPoint>builder(RobustEstimatorMethod.MSAC).threshold(-1.0).build());
        assertThrows(IllegalArgumentException.class, () -> RobustRangingRadioSourceEstimator3D
                .<WifiAccessPoint>builder(RobustEstimatorMethod.PROSAC).threshold(-1.0).build());
        assertThrows(IllegalArgumentException.class, () -> RobustRangingRadioSourceEstimator3D
                .<WifiAccessPoint>builder(RobustEstimatorMethod.LMEDS).stopThreshold(-1.0).build());
        assertThrows(IllegalArgumentException.class, () -> RobustRangingRadioSourceEstimator3D
                .<WifiAccessPoint>builder(RobustEstimatorMethod.PROMEDS).stopThreshold(-1.0).build());
        assertThrows(IllegalArgumentException.class, () -> RobustRangingRadioSourceEstimator3D
                .<WifiAccessPoint>builder(RobustEstimatorMethod.PROSAC).qualityScores(scores(1)).build());
        assertThrows(IllegalArgumentException.class, () -> RobustRangingRadioSourceEstimator3D
                .<WifiAccessPoint>builder(RobustEstimatorMethod.PROMEDS).qualityScores(scores(1)).build());
    }

    /**
     * Checks that the order of the calls does not change the result.
     */
    @Test
    void build_whenParametersSetInAnyOrder_returnsEquivalentEstimators() {
        final var readings = rangingReadings3D(NUMBER_OF_READINGS);
        final var listener = listener();
        final var initialPosition = sourcePosition3D();
        final var qualityScores = scores(NUMBER_OF_READINGS);
        final var calls =
                new ArrayList<Consumer<RobustRangingRadioSourceEstimator3D.Builder<WifiAccessPoint>>>(List.of(
                b -> b.readings(readings),
                b -> b.listener(listener),
                b -> b.initialPosition(initialPosition),
                b -> b.useReadingPositionCovariances(false),
                b -> b.homogeneousLinearSolverUsed(false),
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
     * Checks that the default preliminary subset size is the minimum number of readings.
     */
    @Test
    void build_whenPreliminarySubsetSizeNotSet_usesMinReadings() {
        for (final var method : RobustEstimatorMethod.values()) {
            final var estimator = RobustRangingRadioSourceEstimator3D.<WifiAccessPoint>builder(method).build();

            assertEquals(estimator.getMinReadings(), estimator.getPreliminarySubsetSize());
        }
    }

    /**
     * Checks that every call to build returns a new instance.
     */
    @Test
    void build_whenCalledTwice_returnsDifferentInstances() {
        for (final var method : RobustEstimatorMethod.values()) {
            final var builder = RobustRangingRadioSourceEstimator3D.<WifiAccessPoint>builder(method);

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
            final var estimator = RobustRangingRadioSourceEstimator3D.<WifiAccessPoint>builder(method)
                    .readings(rangingReadings3D(NUMBER_OF_READINGS))
                    .qualityScores(scores(NUMBER_OF_READINGS))
                    .initialPosition(sourcePosition3D())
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
    private static RobustRangingRadioSourceEstimator3D<WifiAccessPoint> build(
            final RobustEstimatorMethod method,
            final List<Consumer<RobustRangingRadioSourceEstimator3D.Builder<WifiAccessPoint>>> calls) {
        final var builder = RobustRangingRadioSourceEstimator3D.<WifiAccessPoint>builder(method);
        calls.forEach(c -> c.accept(builder));
        return builder.build();
    }

    /**
     * Creates a mocked listener.
     * 
     * @return a listener.
     */
    @SuppressWarnings("unchecked")
    private static RobustRangingRadioSourceEstimatorListener<WifiAccessPoint, Point3D> listener() {
        return mock(RobustRangingRadioSourceEstimatorListener.class);
    }
}
