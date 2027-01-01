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

import com.irurueta.numerical.robust.LMedSRobustEstimator;
import com.irurueta.numerical.robust.MSACRobustEstimator;
import com.irurueta.numerical.robust.PROMedSRobustEstimator;
import com.irurueta.numerical.robust.PROSACRobustEstimator;
import com.irurueta.numerical.robust.RANSACRobustEstimator;
import com.irurueta.numerical.robust.RobustEstimator;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/**
 * Internal robust estimator of any robust method, along with the access to the settings that all methods have
 * but {@link RobustEstimator} does not declare.
 *
 * @param <T> type of the solutions of the problem.
 * @param <R> type of the internal robust estimator.
 * @param estimator           internal robust estimator.
 * @param confidenceSetter    sets the confidence of the estimator.
 * @param maxIterationsSetter sets the maximum number of iterations of the estimator.
 */
record InnerRobustEstimator<T, R extends RobustEstimator<T>>(
        R estimator, ConfidenceSetter confidenceSetter, MaxIterationsSetter maxIterationsSetter) {

    /**
     * Creates the internal estimator of the RANSAC method.
     *
     * @param <T>     type of the solutions of the problem.
     * @param problem problem being solved.
     * @param threshold supplies the threshold.
     * @return the internal estimator.
     */
    static <T> InnerRobustEstimator<T, RANSACRobustEstimator<T>>
        ransac(
            final RobustEstimationProblem<T> problem,
            final DoubleSupplier threshold) {
        final var estimator = new RANSACRobustEstimator<>(new RobustListener.Ransac<>(problem, threshold));
        return new InnerRobustEstimator<>(estimator, estimator::setConfidence, estimator::setMaxIterations);
    }

    /**
     * Creates the internal estimator of the LMedS method.
     *
     * @param <T>     type of the solutions of the problem.
     * @param problem problem being solved.
     * @return the internal estimator.
     */
    static <T> InnerRobustEstimator<T, LMedSRobustEstimator<T>>
        lmeds(
            final RobustEstimationProblem<T> problem) {
        final var estimator = new LMedSRobustEstimator<>(new RobustListener.LMedS<>(problem));
        return new InnerRobustEstimator<>(estimator, estimator::setConfidence, estimator::setMaxIterations);
    }

    /**
     * Creates the internal estimator of the MSAC method.
     *
     * @param <T>     type of the solutions of the problem.
     * @param problem problem being solved.
     * @param threshold supplies the threshold.
     * @return the internal estimator.
     */
    static <T> InnerRobustEstimator<T, MSACRobustEstimator<T>>
        msac(
            final RobustEstimationProblem<T> problem,
            final DoubleSupplier threshold) {
        final var estimator = new MSACRobustEstimator<>(new RobustListener.Msac<>(problem, threshold));
        return new InnerRobustEstimator<>(estimator, estimator::setConfidence, estimator::setMaxIterations);
    }

    /**
     * Creates the internal estimator of the PROSAC method.
     *
     * @param <T>     type of the solutions of the problem.
     * @param problem problem being solved.
     * @param threshold     supplies the threshold.
     * @param qualityScores supplies the quality scores.
     * @return the internal estimator.
     */
    static <T> InnerRobustEstimator<T, PROSACRobustEstimator<T>>
        prosac(
            final RobustEstimationProblem<T> problem,
            final DoubleSupplier threshold, final Supplier<double[]> qualityScores) {
        final var estimator = new PROSACRobustEstimator<>(
                new RobustListener.Prosac<>(problem, threshold, qualityScores));
        return new InnerRobustEstimator<>(estimator, estimator::setConfidence, estimator::setMaxIterations);
    }

    /**
     * Creates the internal estimator of the PROMedS method.
     *
     * @param <T>     type of the solutions of the problem.
     * @param problem problem being solved.
     * @param stopThreshold supplies the stop threshold.
     * @param qualityScores supplies the quality scores.
     * @return the internal estimator.
     */
    static <T> InnerRobustEstimator<T, PROMedSRobustEstimator<T>>
        promeds(
            final RobustEstimationProblem<T> problem,
            final DoubleSupplier stopThreshold, final Supplier<double[]> qualityScores) {
        final var estimator = new PROMedSRobustEstimator<>(
                new RobustListener.Promeds<>(problem, stopThreshold, qualityScores));
        return new InnerRobustEstimator<>(estimator, estimator::setConfidence, estimator::setMaxIterations);
    }

    /**
     * Sets the confidence of an internal estimator.
     */
    @FunctionalInterface
    interface ConfidenceSetter {

        /**
         * Sets the confidence.
         *
         * @param confidence confidence to be set.
         * @throws com.irurueta.numerical.LockedException if the estimator is locked.
         */
        void set(double confidence) throws com.irurueta.numerical.LockedException;
    }

    /**
     * Sets the maximum number of iterations of an internal estimator.
     */
    @FunctionalInterface
    interface MaxIterationsSetter {

        /**
         * Sets the maximum number of iterations.
         *
         * @param maxIterations maximum number of iterations to be set.
         * @throws com.irurueta.numerical.LockedException if the estimator is locked.
         */
        void set(int maxIterations) throws com.irurueta.numerical.LockedException;
    }
}
