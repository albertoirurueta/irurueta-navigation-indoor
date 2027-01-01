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

import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.Point2D;
import com.irurueta.navigation.LockedException;
import com.irurueta.navigation.indoor.RadioSource;
import com.irurueta.navigation.indoor.RangingAndRssiReading;
import com.irurueta.numerical.robust.RobustEstimatorMethod;

import java.util.List;

/**
 * Base class for robust ranging+RSSI 2D position estimators using located radio sources
 * and their ranging+RSSI readings at unknown locations.
 * These kind of estimators can be used to robustly determine the 2D position of a given
 * device by getting ranging+RSSI readings at an unknown location of different radio
 * sources whose locations are known.
 * Implementations of this class should be able to detect and discard outliers in order
 * to find the best solution.
 */
@SuppressWarnings("DuplicatedCode")
public abstract class RobustRangingAndRssiPositionEstimator2D extends RobustRangingAndRssiPositionEstimator<Point2D> {

    /**
     * Constructor.
     */
    protected RobustRangingAndRssiPositionEstimator2D() {
        super();
        preliminarySubsetSize = getMinRequiredSources();
    }

    /**
     * Constructor.
     *
     * @param listener listener in charge of handling events.
     */
    protected RobustRangingAndRssiPositionEstimator2D(
            final RobustRangingAndRssiPositionEstimatorListener<Point2D> listener) {
        super(listener);
        preliminarySubsetSize = getMinRequiredSources();
    }

    /**
     * Gets minimum required number of located radio sources to perform lateration.
     *
     * @return minimum required number of located radio sources to perform lateration.
     */
    @Override
    public int getMinRequiredSources() {
        return Point2D.POINT2D_HOMOGENEOUS_COORDINATES_LENGTH;
    }


    /**
     * Creates a robust 2D position estimator.
     *
     * @param method robust estimator method.
     * @return a robust 2D position estimator.
     */
    public static RobustRangingAndRssiPositionEstimator2D create(final RobustEstimatorMethod method) {
        return switch (method) {
            case RANSAC -> new RANSACRobustRangingAndRssiPositionEstimator2D();
            case LMEDS -> new LMedSRobustRangingAndRssiPositionEstimator2D();
            case MSAC -> new MSACRobustRangingAndRssiPositionEstimator2D();
            case PROSAC -> new PROSACRobustRangingAndRssiPositionEstimator2D();
            default -> new PROMedSRobustRangingAndRssiPositionEstimator2D();
        };
    }

    /**
     * Creates a robust 2D position estimator.
     *
     * @return a robust 2D position estimator.
     */
    public static RobustRangingAndRssiPositionEstimator2D create() {
        return create(DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a builder of {@link RobustRangingAndRssiPositionEstimator2D} instances using provided robust method.
     *
     * @param method robust estimator method.
     * @return a new builder.
     */
    public static Builder builder(final RobustEstimatorMethod method) {
        return new Builder(method);
    }

    /**
     * Sets positions, distances and standard deviations of distances on internal
     * lateration solver.
     *
     * @param positions                  positions to be set.
     * @param distances                  distances to be set.
     * @param distanceStandardDeviations standard deviations of distances to be set.
     * @param distanceQualityScores      distance quality scores or null if not
     *                                   required.
     */
    @Override
    protected void setPositionsDistancesDistanceStandardDeviationsAndQualityScores(
            final List<Point2D> positions, final List<Double> distances, final List<Double> distanceStandardDeviations,
            final List<Double> distanceQualityScores) {
        final var size = positions.size();
        Point2D[] positionsArray = new InhomogeneousPoint2D[size];
        positionsArray = positions.toArray(positionsArray);

        final var distancesArray = new double[size];
        final var distanceStandardDeviationsArray = new double[size];

        double[] qualityScoresArray = null;
        if (distanceQualityScores != null) {
            qualityScoresArray = new double[size];
        }

        for (var i = 0; i < size; i++) {
            distancesArray[i] = distances.get(i);
            distanceStandardDeviationsArray[i] = distanceStandardDeviations.get(i);

            if (qualityScoresArray != null) {
                qualityScoresArray[i] = distanceQualityScores.get(i);
            }
        }

        try {
            laterationSolver.setPositionsDistancesAndStandardDeviations(positionsArray, distancesArray,
                    distanceStandardDeviationsArray);

            if (qualityScoresArray != null) {
                laterationSolver.setQualityScores(qualityScoresArray);
            }
        } catch (final LockedException e) {
            throw new IllegalArgumentException(e);
        }
    }

    /**
     * Builder of {@link RobustRangingAndRssiPositionEstimator2D} instances.
     */
    public static final class Builder extends RobustPositionEstimator.Builder<Point2D,
            RangingAndRssiReading<? extends RadioSource>, RobustRangingAndRssiPositionEstimatorListener<Point2D>,
            RobustRangingAndRssiPositionEstimator2D, Builder> {

        /**
         * Robust estimator method.
         */
        private final RobustEstimatorMethod method;

        /**
         * Constructor.
         *
         * @param method robust estimator method.
         */
        private Builder(final RobustEstimatorMethod method) {
            this.method = method;
        }

        @Override
        Builder self() {
            return this;
        }

        @Override
        RobustRangingAndRssiPositionEstimator2D create() {
            return RobustRangingAndRssiPositionEstimator2D.create(method);
        }
    }
}
