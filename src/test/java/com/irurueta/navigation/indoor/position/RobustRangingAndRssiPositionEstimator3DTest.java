/*
 * Copyright (C) 2019 Alberto Irurueta Carro (alberto@irurueta.com)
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

import com.irurueta.geometry.Point3D;
import com.irurueta.navigation.indoor.*;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import org.junit.jupiter.api.Test;


import static org.junit.jupiter.api.Assertions.*;

class RobustRangingAndRssiPositionEstimator3DTest implements RobustRangingAndRssiPositionEstimatorListener<Point3D> {

    @Override
    public void onEstimateStart(final RobustRangingAndRssiPositionEstimator<Point3D> estimator) {
        // no action needed
    }

    @Override
    public void onEstimateEnd(final RobustRangingAndRssiPositionEstimator<Point3D> estimator) {
        // no action needed
    }

    @Override
    public void onEstimateNextIteration(final RobustRangingAndRssiPositionEstimator<Point3D> estimator,
                                        final int iteration) {
        // no action needed
    }

    @Override
    public void onEstimateProgressChange(final RobustRangingAndRssiPositionEstimator<Point3D> estimator,
                                         final float progress) {
        // no action needed
    }

    @Test
    void create_whenCalledWithOrWithoutMethod_returnsExpectedEstimator() {
        // create with method

        // RANSAC
        var estimator = RobustRangingAndRssiPositionEstimator3D.create(RobustEstimatorMethod.RANSAC);

        // check
        assertInstanceOf(RANSACRobustRangingAndRssiPositionEstimator3D.class, estimator);

        // LMedS
        estimator = RobustRangingAndRssiPositionEstimator3D.create(RobustEstimatorMethod.LMEDS);

        // check
        assertInstanceOf(LMedSRobustRangingAndRssiPositionEstimator3D.class, estimator);

        // MSAC
        estimator = RobustRangingAndRssiPositionEstimator3D.create(RobustEstimatorMethod.MSAC);

        // check
        assertInstanceOf(MSACRobustRangingAndRssiPositionEstimator3D.class, estimator);

        // PROSAC
        estimator = RobustRangingAndRssiPositionEstimator3D.create(RobustEstimatorMethod.PROSAC);

        // check
        assertInstanceOf(PROSACRobustRangingAndRssiPositionEstimator3D.class, estimator);

        // PROMedS
        estimator = RobustRangingAndRssiPositionEstimator3D.create(RobustEstimatorMethod.PROMEDS);

        // check
        assertInstanceOf(PROMedSRobustRangingAndRssiPositionEstimator3D.class, estimator);

        // create with default method
        estimator = RobustRangingAndRssiPositionEstimator3D.create();

        // check
        assertInstanceOf(PROMedSRobustRangingAndRssiPositionEstimator3D.class, estimator);
    }
}
