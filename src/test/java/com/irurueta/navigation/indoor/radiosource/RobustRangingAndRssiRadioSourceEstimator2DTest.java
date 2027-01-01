/*
 * Copyright (C) 2018 Alberto Irurueta Carro (alberto@irurueta.com)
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

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.Matrix;
import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.Point2D;
import com.irurueta.navigation.indoor.RangingAndRssiReadingLocated2D;
import com.irurueta.navigation.indoor.WifiAccessPoint;
import com.irurueta.numerical.robust.InliersData;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import org.junit.jupiter.api.Test;

import java.util.BitSet;
import java.util.List;


import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.when;

class RobustRangingAndRssiRadioSourceEstimator2DTest implements
        RobustRangingAndRssiRadioSourceEstimatorListener<WifiAccessPoint, Point2D> {

    /**
     * Transmitted power of a preliminary solution expressed in dBm.
     */
    private static final double INITIAL_TRANSMITTED_POWER_DBM = -50.0;

    /**
     * Path loss exponent of a preliminary solution.
     */
    private static final double INITIAL_PATH_LOSS_EXPONENT = 1.8;

    private static final double FREQUENCY = 2.4e9; // (Hz)

    private static final double MAX_RSSI = -50.0;

    private static final double MIN_PATH_LOSS_EXPONENT = 1.6;

    @Override
    public void onEstimateStart(final RobustRangingAndRssiRadioSourceEstimator<WifiAccessPoint, Point2D> estimator) {
        // no action needed
    }

    @Override
    public void onEstimateEnd(final RobustRangingAndRssiRadioSourceEstimator<WifiAccessPoint, Point2D> estimator) {
        // no action needed
    }

    @Override
    public void onEstimateNextIteration(
            final RobustRangingAndRssiRadioSourceEstimator<WifiAccessPoint, Point2D> estimator, final int iteration) {
        // no action needed
    }

    @Override
    public void onEstimateProgressChange(
            final RobustRangingAndRssiRadioSourceEstimator<WifiAccessPoint, Point2D> estimator, final float progress) {
        // no action needed
    }

    @Test
    void create_whenCalledWithOrWithoutMethod_returnsExpectedEstimator() {
        // create with method

        // RANSAC
        var estimator = RobustRangingAndRssiRadioSourceEstimator2D.<WifiAccessPoint>create(
                RobustEstimatorMethod.RANSAC);

        // check
        assertInstanceOf(RANSACRobustRangingAndRssiRadioSourceEstimator2D.class, estimator);

        // LMedS
        estimator = RobustRangingAndRssiRadioSourceEstimator2D.create(RobustEstimatorMethod.LMEDS);

        // check
        assertInstanceOf(LMedSRobustRangingAndRssiRadioSourceEstimator2D.class, estimator);

        // MSAC
        estimator = RobustRangingAndRssiRadioSourceEstimator2D.create(RobustEstimatorMethod.MSAC);

        // check
        assertInstanceOf(MSACRobustRangingAndRssiRadioSourceEstimator2D.class, estimator);

        // PROSAC
        estimator = RobustRangingAndRssiRadioSourceEstimator2D.create(RobustEstimatorMethod.PROSAC);

        // check
        assertInstanceOf(PROSACRobustRangingAndRssiRadioSourceEstimator2D.class, estimator);

        // PROMedS
        estimator = RobustRangingAndRssiRadioSourceEstimator2D.create(RobustEstimatorMethod.PROMEDS);

        // check
        assertInstanceOf(PROMedSRobustRangingAndRssiRadioSourceEstimator2D.class, estimator);

        // create with default method
        estimator = RobustRangingAndRssiRadioSourceEstimator2D.create();

        // check
        assertEquals(RobustRssiRadioSourceEstimator.DEFAULT_ROBUST_METHOD, estimator.getMethod());
    }

    /**
     * Refines a preliminary solution using a single inlier, which is not enough for the inner estimator, and checks
     * that the preliminary solution is kept and no covariance is available.
     *
     * @throws AlgebraException if the previous covariance cannot be created.
     */
    @Test
    void attemptRefine_whenInliersAreNotEnough_keepsInputSolution() throws AlgebraException {
        final var estimator = RobustRangingAndRssiRadioSourceEstimator2D.<WifiAccessPoint>create();

        final var inliers = new BitSet();
        inliers.set(0);
        final var inliersData = mock(InliersData.class);
        when(inliersData.getInliers()).thenReturn(inliers);

        final RangingAndRssiReadingLocated2D<WifiAccessPoint> reading = mock();
        estimator.readings = List.of(reading);
        estimator.inliersData = inliersData;
        estimator.covariance = new Matrix(1, 1);

        final var initialPosition = new InhomogeneousPoint2D();
        estimator.attemptRefine(new RobustRangingAndRssiRadioSourceEstimator.Solution<>(initialPosition, INITIAL_TRANSMITTED_POWER_DBM, INITIAL_PATH_LOSS_EXPONENT));

        assertSame(initialPosition, estimator.getEstimatedPosition());
        assertNull(estimator.getCovariance());
        assertNull(estimator.getEstimatedPositionCovariance());
        assertEquals(INITIAL_TRANSMITTED_POWER_DBM, estimator.getEstimatedTransmittedPowerdBm(), 0.0);
        assertEquals(INITIAL_PATH_LOSS_EXPONENT, estimator.getEstimatedPathLossExponent(), 0.0);
        assertNull(estimator.getEstimatedTransmittedPowerVariance());
        assertNull(estimator.getEstimatedPathLossExponentVariance());
    }
}
