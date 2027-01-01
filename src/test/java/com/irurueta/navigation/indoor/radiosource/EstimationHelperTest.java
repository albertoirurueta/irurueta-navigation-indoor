/*
 * Copyright (C) 2027 Alberto Irurueta Carro (alberto@irurueta.com)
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

import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.Point2D;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;

/**
 * Tests {@link EstimationHelper}.
 */
class EstimationHelperTest {

    /**
     * Frequency of the radio source expressed in Hertz.
     */
    private static final double FREQUENCY = 2.4e9;

    /**
     * Absolute error tolerance.
     */
    private static final double ABSOLUTE_ERROR = 1e-9;

    /**
     * Checks that the residual is the absolute difference with the RSSI given by the path loss model.
     */
    @Test
    void rssiResidual_whenRssiDiffersFromModel_returnsAbsoluteDifference() {
        final Point2D sourcePosition = new InhomogeneousPoint2D(0.0, 0.0);
        final Point2D readingPosition = new InhomogeneousPoint2D(3.0, 4.0);
        final var k = RssiRadioSourceEstimator.SPEED_OF_LIGHT / (4.0 * Math.PI * FREQUENCY);
        final var expected = 20.0 * Math.log10(k) - 50.0 - 20.0 * Math.log10(5.0);

        final var result = EstimationHelper.rssiResidual(FREQUENCY, 2.0, readingPosition, sourcePosition, -50.0,
                expected - 3.0);

        assertEquals(3.0, result, ABSOLUTE_ERROR);
    }
}
