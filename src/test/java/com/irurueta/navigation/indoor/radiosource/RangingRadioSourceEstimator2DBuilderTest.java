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

import com.irurueta.geometry.Point2D;
import com.irurueta.navigation.indoor.RangingReadingLocated2D;
import com.irurueta.navigation.indoor.WifiAccessPoint;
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
 * Tests of the builder of {@link RangingRadioSourceEstimator2D}.
 */
class RangingRadioSourceEstimator2DBuilderTest {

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
    private static final int SHUFFLES = 50;

    /**
     * Seed of the random orderings.
     */
    private static final long SEED = 1L;

    /**
     * Checks that a builder without values creates the same estimator as the constructor without
     * arguments.
     */
    @Test
    void build_whenNoParameters_usesDefaultValues() {
        assertSameState(new RangingRadioSourceEstimator2D<WifiAccessPoint>(),
                RangingRadioSourceEstimator2D.<WifiAccessPoint>builder().build());
    }

    /**
     * Checks that every builder method reaches its getter.
     */
    @Test
    void build_whenAllParametersSet_estimatorHasThoseValues() {
        final var defaults = new RangingRadioSourceEstimator2D<WifiAccessPoint>();
        final var readings = rangingReadings2D(NUMBER_OF_READINGS);
        final var listener = listener();
        final var initialPosition = sourcePosition2D();

        final var estimator = RangingRadioSourceEstimator2D.<WifiAccessPoint>builder()
                .readings(readings)
                .listener(listener)
                .initialPosition(initialPosition)
                .nonLinearSolverEnabled(!defaults.isNonLinearSolverEnabled())
                .homogeneousLinearSolverUsed(!defaults.isHomogeneousLinearSolverUsed())
                .useReadingPositionCovariances(!defaults.getUseReadingPositionCovariance())
                .build();

        assertEquals(readings, estimator.getReadings());
        assertSame(listener, estimator.getListener());
        assertSame(initialPosition, estimator.getInitialPosition());
        assertEquals(!defaults.isNonLinearSolverEnabled(), estimator.isNonLinearSolverEnabled());
        assertEquals(!defaults.isHomogeneousLinearSolverUsed(), estimator.isHomogeneousLinearSolverUsed());
        assertEquals(!defaults.getUseReadingPositionCovariance(), estimator.getUseReadingPositionCovariance());
    }

    /**
     * Checks that invalid values are rejected when building.
     */
    @Test
    void build_whenInvalidValues_throwsException() {
        assertThrows(IllegalArgumentException.class,
                () -> RangingRadioSourceEstimator2D.<WifiAccessPoint>builder().readings(null).build());
        final var fewReadings = rangingReadings2D(1).subList(0, 1);
        assertThrows(IllegalArgumentException.class,
                () -> RangingRadioSourceEstimator2D.<WifiAccessPoint>builder().readings(fewReadings).build());
    }

    /**
     * Checks that the order of the calls does not change the result.
     */
    @Test
    void build_whenParametersSetInAnyOrder_returnsEquivalentEstimators() {
        final var readings = rangingReadings2D(NUMBER_OF_READINGS);
        final var listener = listener();
        final var initialPosition = sourcePosition2D();
        final var calls = new ArrayList<Consumer<RangingRadioSourceEstimator2D.Builder<WifiAccessPoint>>>(List.of(
                b -> b.readings(readings),
                b -> b.listener(listener),
                b -> b.initialPosition(initialPosition),
                b -> b.nonLinearSolverEnabled(false),
                b -> b.homogeneousLinearSolverUsed(false),
                b -> b.useReadingPositionCovariances(false)));

        final var expected = build(calls);
        final var random = new Random(SEED);
        for (var i = 0; i < SHUFFLES; i++) {
            Collections.shuffle(calls, random);
            assertSameState(expected, build(calls));
        }
    }

    /**
     * Checks that every call to build returns a new instance.
     */
    @Test
    void build_whenCalledTwice_returnsDifferentInstances() {
        final var builder = RangingRadioSourceEstimator2D.<WifiAccessPoint>builder();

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
        final var estimator = RangingRadioSourceEstimator2D.<WifiAccessPoint>builder()
                .readings(rangingReadings2D(NUMBER_OF_READINGS))
                .initialPosition(sourcePosition2D())
                .listener(listener)
                .build();

        assertTrue(estimator.isReady());
        estimator.estimate();

        assertEquals(0.0, estimator.getEstimatedPosition().distanceTo(sourcePosition2D()), ABSOLUTE_ERROR);
        verify(listener).onEstimateStart(estimator);
    }

    /**
     * Builds an estimator applying the given calls in order.
     * 
     * @param calls calls to the builder.
     * @return built estimator.
     */
    private static RangingRadioSourceEstimator2D<WifiAccessPoint> build(
            final List<Consumer<RangingRadioSourceEstimator2D.Builder<WifiAccessPoint>>> calls) {
        final var builder = RangingRadioSourceEstimator2D.<WifiAccessPoint>builder();
        calls.forEach(c -> c.accept(builder));
        return builder.build();
    }

    /**
     * Creates a mocked listener.
     * 
     * @return a listener.
     */
    @SuppressWarnings("unchecked")
    private static RangingRadioSourceEstimatorListener<WifiAccessPoint, Point2D> listener() {
        return mock(RangingRadioSourceEstimatorListener.class);
    }
}
