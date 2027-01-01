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
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.Point3D;
import com.irurueta.navigation.indoor.RangingReadingLocated3D;
import com.irurueta.navigation.indoor.WifiAccessPoint;
import com.irurueta.numerical.robust.InliersData;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import org.junit.jupiter.api.Test;

import java.util.BitSet;
import java.util.List;


import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.when;

class RobustRangingRadioSourceEstimator3DTest implements
        RobustRangingRadioSourceEstimatorListener<WifiAccessPoint, Point3D> {

    private static final double FREQUENCY = 2.4e9; // (Hz)

    @Override
    public void onEstimateStart(final RobustRangingRadioSourceEstimator<WifiAccessPoint, Point3D> estimator) {
        // no action needed
    }

    @Override
    public void onEstimateEnd(final RobustRangingRadioSourceEstimator<WifiAccessPoint, Point3D> estimator) {
        // no action needed
    }

    @Override
    public void onEstimateNextIteration(final RobustRangingRadioSourceEstimator<WifiAccessPoint, Point3D> estimator,
                                        final int iteration) {
        // no action needed
    }

    @Override
    public void onEstimateProgressChange(final RobustRangingRadioSourceEstimator<WifiAccessPoint, Point3D> estimator,
                                         final float progress) {
        // no action needed
    }

    @Test
    void create_whenCalledWithOrWithoutMethod_returnsExpectedEstimator() {
        // create with method

        // RANSAC
        var estimator = RobustRangingRadioSourceEstimator3D.<WifiAccessPoint>create(RobustEstimatorMethod.RANSAC);

        // check
        assertInstanceOf(RANSACRobustRangingRadioSourceEstimator3D.class, estimator);

        // LMedS
        estimator = RobustRangingRadioSourceEstimator3D.create(RobustEstimatorMethod.LMEDS);

        // check
        assertInstanceOf(LMedSRobustRangingRadioSourceEstimator3D.class, estimator);

        // MSAC
        estimator = RobustRangingRadioSourceEstimator3D.create(RobustEstimatorMethod.MSAC);

        // check
        assertInstanceOf(MSACRobustRangingRadioSourceEstimator3D.class, estimator);

        // PROSAC
        estimator = RobustRangingRadioSourceEstimator3D.create(RobustEstimatorMethod.PROSAC);

        // check
        assertInstanceOf(PROSACRobustRangingRadioSourceEstimator3D.class, estimator);

        // PROMedS
        estimator = RobustRangingRadioSourceEstimator3D.create(RobustEstimatorMethod.PROMEDS);

        // check
        assertInstanceOf(PROMedSRobustRangingRadioSourceEstimator3D.class, estimator);
    }

    /**
     * Refines a preliminary solution using a single inlier, which is not enough for the inner estimator, and checks
     * that the preliminary solution is kept and no covariance is available.
     *
     * @throws AlgebraException if the previous covariance cannot be created.
     */
    @Test
    void attemptRefine_whenInliersAreNotEnough_keepsInputSolution() throws AlgebraException {
        final var estimator = RobustRangingRadioSourceEstimator3D.<WifiAccessPoint>create(RobustEstimatorMethod.RANSAC);

        final var inliers = new BitSet();
        inliers.set(0);
        final var inliersData = mock(InliersData.class);
        when(inliersData.getInliers()).thenReturn(inliers);

        final RangingReadingLocated3D<WifiAccessPoint> reading = mock();
        estimator.readings = List.of(reading);
        estimator.inliersData = inliersData;
        estimator.covariance = new Matrix(1, 1);

        final var initialPosition = new InhomogeneousPoint3D();
        estimator.attemptRefine(new RobustRangingRadioSourceEstimator.Solution<>(initialPosition));

        assertSame(initialPosition, estimator.getEstimatedPosition());
        assertNull(estimator.getCovariance());
        assertNull(estimator.getEstimatedPositionCovariance());
    }
}
