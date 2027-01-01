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
import com.irurueta.navigation.indoor.RangingAndRssiReadingLocated2D;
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
 * Tests of the builder of {@link RangingAndRssiRadioSourceEstimator2D}.
 */
class RangingAndRssiRadioSourceEstimator2DBuilderTest {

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
        assertSameState(new RangingAndRssiRadioSourceEstimator2D<WifiAccessPoint>(),
                RangingAndRssiRadioSourceEstimator2D.<WifiAccessPoint>builder().build());
    }

    /**
     * Checks that every builder method reaches its getter.
     */
    @Test
    void build_whenAllParametersSet_estimatorHasThoseValues() {
        final var defaults = new RangingAndRssiRadioSourceEstimator2D<WifiAccessPoint>();
        final var readings = rangingAndRssiReadings2D(NUMBER_OF_READINGS);
        final var listener = listener();
        final var initialPosition = sourcePosition2D();

        final var estimator = RangingAndRssiRadioSourceEstimator2D.<WifiAccessPoint>builder()
                .readings(readings)
                .listener(listener)
                .transmittedPowerEstimationEnabled(!defaults.isTransmittedPowerEstimationEnabled())
                .pathLossEstimationEnabled(!defaults.isPathLossEstimationEnabled())
                .initialPosition(initialPosition)
                .initialTransmittedPowerdBm(TRANSMITTED_POWER_DBM)
                .initialPathLossExponent(PATH_LOSS_EXPONENT_VALUE)
                .useReadingPositionCovariances(!defaults.getUseReadingPositionCovariance())
                .homogeneousRangingLinearSolverUsed(!defaults.isHomogeneousRangingLinearSolverUsed())
                .build();

        assertEquals(readings, estimator.getReadings());
        assertSame(listener, estimator.getListener());
        assertEquals(!defaults.isTransmittedPowerEstimationEnabled(), estimator.isTransmittedPowerEstimationEnabled());
        assertEquals(!defaults.isPathLossEstimationEnabled(), estimator.isPathLossEstimationEnabled());
        assertSame(initialPosition, estimator.getInitialPosition());
        assertEquals(TRANSMITTED_POWER_DBM, estimator.getInitialTransmittedPowerdBm(), 0.0);
        assertEquals(PATH_LOSS_EXPONENT_VALUE, estimator.getInitialPathLossExponent(), 0.0);
        assertEquals(!defaults.getUseReadingPositionCovariance(), estimator.getUseReadingPositionCovariance());
        assertEquals(!defaults.isHomogeneousRangingLinearSolverUsed(),
                estimator.isHomogeneousRangingLinearSolverUsed());

        final var estimator2 = RangingAndRssiRadioSourceEstimator2D.<WifiAccessPoint>builder()
                .initialTransmittedPower(POWER)
                .build();
        assertEquals(POWER, estimator2.getInitialTransmittedPower(), ERROR);
    }

    /**
     * Checks that invalid values are rejected when building.
     */
    @Test
    void build_whenInvalidValues_throwsException() {
        assertThrows(IllegalArgumentException.class,
                () -> RangingAndRssiRadioSourceEstimator2D.<WifiAccessPoint>builder().readings(null).build());
        final var fewReadings = rangingAndRssiReadings2D(1).subList(0, 1);
        assertThrows(IllegalArgumentException.class,
                () -> RangingAndRssiRadioSourceEstimator2D.<WifiAccessPoint>builder().readings(fewReadings).build());
        assertThrows(IllegalArgumentException.class,
                () -> RangingAndRssiRadioSourceEstimator2D.<WifiAccessPoint>builder()
                        .initialTransmittedPower(-1.0).build());
    }

    /**
     * Checks that the order of the calls does not change the result.
     */
    @Test
    void build_whenParametersSetInAnyOrder_returnsEquivalentEstimators() {
        final var readings = rangingAndRssiReadings2D(NUMBER_OF_READINGS);
        final var listener = listener();
        final var initialPosition = sourcePosition2D();
        final var calls =
                new ArrayList<Consumer<RangingAndRssiRadioSourceEstimator2D.Builder<WifiAccessPoint>>>(List.of(
                b -> b.readings(readings),
                b -> b.listener(listener),
                b -> b.transmittedPowerEstimationEnabled(false),
                b -> b.pathLossEstimationEnabled(true),
                b -> b.initialPosition(initialPosition),
                b -> b.initialTransmittedPowerdBm(TRANSMITTED_POWER_DBM),
                b -> b.initialPathLossExponent(PATH_LOSS_EXPONENT_VALUE),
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
     * Checks that readings which are only enough with the given flags are accepted regardless of the
     * order of the calls.
     */
    @Test
    void build_whenFlagsSetBeforeOrAfterReadings_returnsEquivalentEstimators() {
        final var readings =
                new ArrayList<RangingAndRssiReadingLocated2D<WifiAccessPoint>>(rangingAndRssiReadings2D(3));

        assertThrows(IllegalArgumentException.class,
                () -> RangingAndRssiRadioSourceEstimator2D.<WifiAccessPoint>builder().readings(readings).build());

        final var before = RangingAndRssiRadioSourceEstimator2D.<WifiAccessPoint>builder()
                .transmittedPowerEstimationEnabled(false)
                .pathLossEstimationEnabled(false)
                .readings(readings)
                .build();
        final var after = RangingAndRssiRadioSourceEstimator2D.<WifiAccessPoint>builder()
                .readings(readings)
                .transmittedPowerEstimationEnabled(false)
                .pathLossEstimationEnabled(false)
                .build();

        assertEquals(readings, before.getReadings());
        assertSameState(before, after);
    }

    /**
     * Checks that the last given initial transmitted power is the one used.
     */
    @Test
    void builder_whenTransmittedPowerSetTwice_keepsLastValue() {
        final var last = RangingAndRssiRadioSourceEstimator2D.<WifiAccessPoint>builder()
                .initialTransmittedPower(-1.0)
                .initialTransmittedPowerdBm(TRANSMITTED_POWER_DBM)
                .build();
        assertEquals(TRANSMITTED_POWER_DBM, last.getInitialTransmittedPowerdBm(), 0.0);

        final var last2 = RangingAndRssiRadioSourceEstimator2D.<WifiAccessPoint>builder()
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
        final var builder = RangingAndRssiRadioSourceEstimator2D.<WifiAccessPoint>builder();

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
        final var estimator = RangingAndRssiRadioSourceEstimator2D.<WifiAccessPoint>builder()
                .readings(rangingAndRssiReadings2D(NUMBER_OF_READINGS))
                .initialPosition(sourcePosition2D())
                .initialTransmittedPowerdBm(TRANSMITTED_POWER_DBM)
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
    private static RangingAndRssiRadioSourceEstimator2D<WifiAccessPoint> build(
            final List<Consumer<RangingAndRssiRadioSourceEstimator2D.Builder<WifiAccessPoint>>> calls) {
        final var builder = RangingAndRssiRadioSourceEstimator2D.<WifiAccessPoint>builder();
        calls.forEach(c -> c.accept(builder));
        return builder.build();
    }

    /**
     * Creates a mocked listener.
     * 
     * @return a listener.
     */
    @SuppressWarnings("unchecked")
    private static RangingAndRssiRadioSourceEstimatorListener<WifiAccessPoint, Point2D> listener() {
        return mock(RangingAndRssiRadioSourceEstimatorListener.class);
    }
}
