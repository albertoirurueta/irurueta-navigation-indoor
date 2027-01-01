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

import com.irurueta.numerical.robust.LMedSRobustEstimatorListener;
import com.irurueta.numerical.robust.MSACRobustEstimatorListener;
import com.irurueta.numerical.robust.PROMedSRobustEstimatorListener;
import com.irurueta.numerical.robust.PROSACRobustEstimatorListener;
import com.irurueta.numerical.robust.RANSACRobustEstimatorListener;
import com.irurueta.numerical.robust.RobustEstimator;
import com.irurueta.numerical.robust.RobustEstimatorListener;

import java.util.List;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/**
 * Behaviour common to the listeners of the internal robust estimators used by robust radio source
 * estimators, for all robust methods.
 *
 * @param <T> type of the solutions of the problem.
 */
abstract class RobustListener<T> implements RobustEstimatorListener<T> {

    /**
     * Problem being solved.
     */
    private final RobustEstimationProblem<T> problem;

    /**
     * Constructor.
     *
     * @param problem problem being solved.
     */
    RobustListener(final RobustEstimationProblem<T> problem) {
        this.problem = problem;
    }

    /**
     * Gets the number of samples.
     *
     * @return number of samples.
     */
    public int getTotalSamples() {
        return problem.getTotalSamples();
    }

    /**
     * Gets the size of the subsets used to compute preliminary solutions.
     *
     * @return subset size.
     */
    public int getSubsetSize() {
        return problem.getSubsetSize();
    }

    /**
     * Computes preliminary solutions for a subset of samples.
     *
     * @param samplesIndices indices of subset samples.
     * @param solutions      list where solutions are added.
     */
    public void estimatePreliminarSolutions(final int[] samplesIndices, final List<T> solutions) {
        problem.solve(samplesIndices, solutions);
    }

    /**
     * Computes the residual of a solution for a sample.
     *
     * @param currentEstimation solution being evaluated.
     * @param i                 position of the sample.
     * @return the residual.
     */
    public double computeResidual(final T currentEstimation, final int i) {
        return problem.residual(currentEstimation, i);
    }

    @Override
    public boolean isReady() {
        return problem.isReady();
    }

    @Override
    public void onEstimateStart(final RobustEstimator<T> estimator) {
        // no action needed
    }

    @Override
    public void onEstimateEnd(final RobustEstimator<T> estimator) {
        // no action needed
    }

    @Override
    public void onEstimateNextIteration(final RobustEstimator<T> estimator, final int iteration) {
        problem.notifyNextIteration(iteration);
    }

    @Override
    public void onEstimateProgressChange(final RobustEstimator<T> estimator, final float progress) {
        problem.notifyProgressChange(progress);
    }

    /**
     * Listener of RANSAC robust estimators.
     *
     * @param <T> type of the solutions of the problem.
     */
    static final class Ransac<T> extends RobustListener<T> implements RANSACRobustEstimatorListener<T> {

        /**
         * Supplies the threshold.
         */
        private final DoubleSupplier threshold;

        /**
         * Constructor.
         *
         * @param problem problem being solved.
         * @param threshold supplies the threshold.
         */
        Ransac(final RobustEstimationProblem<T> problem,
                final DoubleSupplier threshold) {
            super(problem);
            this.threshold = threshold;
        }

        @Override
        public double getThreshold() {
            return threshold.getAsDouble();
        }
    }

    /**
     * Listener of LMedS robust estimators.
     *
     * @param <T> type of the solutions of the problem.
     */
    static final class LMedS<T> extends RobustListener<T> implements LMedSRobustEstimatorListener<T> {

        /**
         * Constructor.
         *
         * @param problem problem being solved.
         */
        LMedS(final RobustEstimationProblem<T> problem) {
            super(problem);
        }
    }

    /**
     * Listener of MSAC robust estimators.
     *
     * @param <T> type of the solutions of the problem.
     */
    static final class Msac<T> extends RobustListener<T> implements MSACRobustEstimatorListener<T> {

        /**
         * Supplies the threshold.
         */
        private final DoubleSupplier threshold;

        /**
         * Constructor.
         *
         * @param problem problem being solved.
         * @param threshold supplies the threshold.
         */
        Msac(final RobustEstimationProblem<T> problem,
                final DoubleSupplier threshold) {
            super(problem);
            this.threshold = threshold;
        }

        @Override
        public double getThreshold() {
            return threshold.getAsDouble();
        }
    }

    /**
     * Listener of PROSAC robust estimators.
     *
     * @param <T> type of the solutions of the problem.
     */
    static final class Prosac<T> extends RobustListener<T> implements PROSACRobustEstimatorListener<T> {

        /**
         * Supplies the threshold.
         */
        private final DoubleSupplier threshold;

        /**
         * Supplies the quality scores.
         */
        private final Supplier<double[]> qualityScores;

        /**
         * Constructor.
         *
         * @param problem problem being solved.
         * @param threshold supplies the threshold.
         * @param qualityScores supplies the quality scores.
         */
        Prosac(final RobustEstimationProblem<T> problem,
                final DoubleSupplier threshold,
                final Supplier<double[]> qualityScores) {
            super(problem);
            this.threshold = threshold;
            this.qualityScores = qualityScores;
        }

        @Override
        public double[] getQualityScores() {
            return qualityScores.get();
        }

        @Override
        public double getThreshold() {
            return threshold.getAsDouble();
        }
    }

    /**
     * Listener of PROMedS robust estimators.
     *
     * @param <T> type of the solutions of the problem.
     */
    static final class Promeds<T> extends RobustListener<T> implements PROMedSRobustEstimatorListener<T> {

        /**
         * Supplies the stop threshold.
         */
        private final DoubleSupplier stopThreshold;

        /**
         * Supplies the quality scores.
         */
        private final Supplier<double[]> qualityScores;

        /**
         * Constructor.
         *
         * @param problem problem being solved.
         * @param stopThreshold supplies the stop threshold.
         * @param qualityScores supplies the quality scores.
         */
        Promeds(final RobustEstimationProblem<T> problem,
                final DoubleSupplier stopThreshold,
                final Supplier<double[]> qualityScores) {
            super(problem);
            this.stopThreshold = stopThreshold;
            this.qualityScores = qualityScores;
        }

        @Override
        public double[] getQualityScores() {
            return qualityScores.get();
        }

        @Override
        public double getThreshold() {
            return stopThreshold.getAsDouble();
        }
    }
}
