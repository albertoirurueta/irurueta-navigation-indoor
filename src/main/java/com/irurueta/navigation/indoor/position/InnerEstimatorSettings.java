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

import com.irurueta.geometry.Point;

/**
 * Settings of one of the internal estimators of a sequential estimator.
 *
 * @param radioSourcePositionCovarianceUsed true to take radio source position covariance into account.
 * @param readingsEvenlyDistributed         true to evenly distribute readings among radio sources.
 * @param fallbackDistanceStandardDeviation distance standard deviation used when none can be determined.
 * @param progressDelta                     amount of progress variation before notifying a progress change.
 * @param confidence                        required confidence of the estimation.
 * @param maxIterations                     maximum number of iterations.
 * @param resultRefined                     true to refine the result, or null to keep the default value of the
 *                                          internal estimator.
 * @param covarianceKept                    true to keep covariance.
 * @param initialPosition                   initial position.
 * @param linearSolverUsed                  true to use a linear solver for preliminary solutions.
 * @param homogeneousLinearSolverUsed       true to use a homogeneous linear solver.
 * @param preliminarySolutionRefined        true to refine preliminary solutions.
 * @param sourceQualityScores               quality scores of radio sources.
 * @param fingerprintReadingsQualityScores  quality scores of fingerprint readings.
 * @param preliminarySubsetSize             size of preliminary subsets, which is raised to the minimum required
 *                                          number of sources of the internal estimator.
 * @param <P>                               a {@link Point} type.
 */
record InnerEstimatorSettings<P extends Point<?>>(
        boolean radioSourcePositionCovarianceUsed,
        boolean readingsEvenlyDistributed,
        double fallbackDistanceStandardDeviation,
        float progressDelta,
        double confidence,
        int maxIterations,
        Boolean resultRefined,
        boolean covarianceKept,
        P initialPosition,
        boolean linearSolverUsed,
        boolean homogeneousLinearSolverUsed,
        boolean preliminarySolutionRefined,
        double[] sourceQualityScores,
        double[] fingerprintReadingsQualityScores,
        int preliminarySubsetSize) {
}
