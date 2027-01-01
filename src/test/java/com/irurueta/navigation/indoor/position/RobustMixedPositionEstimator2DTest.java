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

import com.irurueta.geometry.Point2D;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

class RobustMixedPositionEstimator2DTest implements RobustMixedPositionEstimatorListener<Point2D> {

    @Override
    public void onEstimateStart(final RobustMixedPositionEstimator<Point2D> estimator) {
        // no action needed
    }

    @Override
    public void onEstimateEnd(final RobustMixedPositionEstimator<Point2D> estimator) {
        // no action needed
    }

    @Override
    public void onEstimateNextIteration(final RobustMixedPositionEstimator<Point2D> estimator, final int iteration) {
        // no action needed
    }

    @Override
    public void onEstimateProgressChange(final RobustMixedPositionEstimator<Point2D> estimator, final float progress) {
        // no action needed
    }

    @Test
    void create_whenCalledWithOrWithoutMethod_returnsExpectedEstimator() {
        // create with method

        // RANSAC
        var estimator = RobustMixedPositionEstimator2D.create(RobustEstimatorMethod.RANSAC);

        // check
        assertInstanceOf(RANSACRobustMixedPositionEstimator2D.class, estimator);

        // LMedS
        estimator = RobustMixedPositionEstimator2D.create(RobustEstimatorMethod.LMEDS);

        // check
        assertInstanceOf(LMedSRobustMixedPositionEstimator2D.class, estimator);

        // MSAC
        estimator = RobustMixedPositionEstimator2D.create(RobustEstimatorMethod.MSAC);

        // check
        assertInstanceOf(MSACRobustMixedPositionEstimator2D.class, estimator);

        // PROSAC
        estimator = RobustMixedPositionEstimator2D.create(RobustEstimatorMethod.PROSAC);

        // check
        assertInstanceOf(PROSACRobustMixedPositionEstimator2D.class, estimator);

        // PROMedS
        estimator = RobustMixedPositionEstimator2D.create(RobustEstimatorMethod.PROMEDS);

        // check
        assertInstanceOf(PROMedSRobustMixedPositionEstimator2D.class, estimator);

        // create with default method
        estimator = RobustMixedPositionEstimator2D.create();

        // check
        assertInstanceOf(PROMedSRobustMixedPositionEstimator2D.class, estimator);
    }
}
