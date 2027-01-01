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

import com.irurueta.geometry.Point2D;
import com.irurueta.navigation.indoor.RadioSource;
import com.irurueta.navigation.indoor.RangingAndRssiReading;
import com.irurueta.navigation.indoor.WifiAccessPoint;
import com.irurueta.numerical.robust.RobustEstimatorException;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.when;

/**
 * Tests {@link SequentialPositionEstimatorHelper}.
 */
class SequentialPositionEstimatorHelperTest {

    /**
     * Frequency of the radio source used in tests, expressed in Hz.
     */
    private static final double FREQUENCY = 2.4e9;

    @Test
    void createRangingReading_whenRangingAndRssiReading_copiesRangingData() {
        final var reading = createReading();

        final var result = SequentialPositionEstimatorHelper.createRangingReading(reading);

        assertSame(reading.getSource(), result.getSource());
        assertEquals(reading.getDistance(), result.getDistance());
        assertEquals(reading.getDistanceStandardDeviation(), result.getDistanceStandardDeviation());
        assertEquals(reading.getNumAttemptedMeasurements(), result.getNumAttemptedMeasurements());
        assertEquals(reading.getNumSuccessfulMeasurements(), result.getNumSuccessfulMeasurements());
    }

    @Test
    void createRssiReading_whenRangingAndRssiReading_copiesRssiData() {
        final var reading = createReading();

        final var result = SequentialPositionEstimatorHelper.createRssiReading(reading);

        assertSame(reading.getSource(), result.getSource());
        assertEquals(reading.getRssi(), result.getRssi());
        assertEquals(reading.getRssiStandardDeviation(), result.getRssiStandardDeviation());
    }

    @Test
    void estimateOrNull_whenRobustEstimationFails_returnsNull() throws Exception {
        final RobustRssiPositionEstimator<Point2D> estimator = mock();
        when(estimator.estimate()).thenThrow(RobustEstimatorException.class);

        assertNull(SequentialPositionEstimatorHelper.estimateOrNull(estimator));
    }

    @Test
    void estimateOrNull_whenEstimationSucceeds_returnsPosition() throws Exception {
        final RobustRssiPositionEstimator<Point2D> estimator = mock();
        final Point2D position = mock();
        when(estimator.estimate()).thenReturn(position);

        assertSame(position, SequentialPositionEstimatorHelper.estimateOrNull(estimator));
    }

    @Test
    void rssiProgressListener_whenProgressChanges_forwardsOnlyProgress() {
        final var values = new ArrayList<Float>();
        final RobustRssiPositionEstimatorListener<Point2D> listener =
                SequentialPositionEstimatorHelper.rssiProgressListener(values::add);
        final RobustRssiPositionEstimator<Point2D> estimator = mock();

        listener.onEstimateStart(estimator);
        listener.onEstimateNextIteration(estimator, 1);
        listener.onEstimateProgressChange(estimator, 0.5f);
        listener.onEstimateEnd(estimator);

        assertEquals(1, values.size());
        assertEquals(0.5f, values.getFirst());
    }

    @Test
    void rangingProgressListener_whenProgressChanges_forwardsOnlyProgress() {
        final var values = new ArrayList<Float>();
        final RobustRangingPositionEstimatorListener<Point2D> listener =
                SequentialPositionEstimatorHelper.rangingProgressListener(values::add);
        final RobustRangingPositionEstimator<Point2D> estimator = mock();

        listener.onEstimateStart(estimator);
        listener.onEstimateNextIteration(estimator, 1);
        listener.onEstimateProgressChange(estimator, 0.25f);
        listener.onEstimateEnd(estimator);

        assertEquals(1, values.size());
        assertEquals(0.25f, values.getFirst());
    }

    /**
     * Creates a ranging and RSSI reading.
     *
     * @return a new reading.
     */
    private static RangingAndRssiReading<RadioSource> createReading() {
        return new RangingAndRssiReading<>(new WifiAccessPoint("bssid", FREQUENCY), 2.0, -50.0, 0.1, 1.5,
                8, 7);
    }
}
