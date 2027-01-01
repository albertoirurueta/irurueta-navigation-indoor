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

import java.util.List;
import java.util.function.BiConsumer;
import java.util.function.IntConsumer;

/**
 * Problem being solved by a robust radio source estimator, as seen by the listeners of the internal
 * robust estimators of any robust method.
 *
 * @param <T> type of the solutions of the problem.
 */
final class RobustEstimationProblem<T> {

    /**
     * Estimator solving the problem.
     */
    private final RobustRadioSourceEstimator<?, ?, ?> estimator;

    /**
     * Computes preliminary solutions for a subset of samples.
     */
    private final BiConsumer<int[], List<T>> solver;

    /**
     * Computes the residual of a solution for a sample.
     */
    private final Residual<T> residual;

    /**
     * Notifies the start of the estimation.
     */
    private final Runnable start;

    /**
     * Notifies the end of the estimation.
     */
    private final Runnable end;

    /**
     * Notifies that a new iteration has started.
     */
    private final IntConsumer nextIteration;

    /**
     * Notifies a change in the estimation progress.
     */
    private final ProgressNotifier progressChange;

    /**
     * Constructor.
     *
     * @param <E>       type of the estimator.
     * @param estimator estimator solving the problem.
     * @param listener  listener of the estimator, can be null.
     * @param solver    computes preliminary solutions for a subset of samples.
     * @param residual  computes the residual of a solution for a sample.
     */
    <E extends RobustRadioSourceEstimator<?, ?, ?>> RobustEstimationProblem(
            final E estimator, final RobustRadioSourceEstimatorListener<E> listener,
            final BiConsumer<int[], List<T>> solver, final Residual<T> residual) {
        this.estimator = estimator;
        this.solver = solver;
        this.residual = residual;
        start = () -> {
            if (listener != null) {
                listener.onEstimateStart(estimator);
            }
        };
        end = () -> {
            if (listener != null) {
                listener.onEstimateEnd(estimator);
            }
        };
        nextIteration = iteration -> {
            if (listener != null) {
                listener.onEstimateNextIteration(estimator, iteration);
            }
        };
        progressChange = progress -> {
            if (listener != null) {
                listener.onEstimateProgressChange(estimator, progress);
            }
        };
    }

    /**
     * Gets the number of samples.
     *
     * @return number of samples.
     */
    int getTotalSamples() {
        return estimator.readings.size();
    }

    /**
     * Gets the size of the subsets used to compute preliminary solutions.
     *
     * @return subset size.
     */
    int getSubsetSize() {
        return Math.max(estimator.preliminarySubsetSize, estimator.getMinReadings());
    }

    /**
     * Computes preliminary solutions for a subset of samples.
     *
     * @param samplesIndices indices of subset samples.
     * @param solutions      list where solutions are added.
     */
    void solve(final int[] samplesIndices, final List<T> solutions) {
        solver.accept(samplesIndices, solutions);
    }

    /**
     * Computes the residual of a solution for a sample.
     *
     * @param solution solution being evaluated.
     * @param i        position of the sample.
     * @return the residual.
     */
    double residual(final T solution, final int i) {
        return residual.compute(solution, i);
    }

    /**
     * Indicates whether the estimator is ready.
     *
     * @return true if ready, false otherwise.
     */
    boolean isReady() {
        return estimator.isReady();
    }

    /**
     * Notifies the start of the estimation to the listener of the estimator.
     */
    void notifyStart() {
        start.run();
    }

    /**
     * Notifies the end of the estimation to the listener of the estimator.
     */
    void notifyEnd() {
        end.run();
    }

    /**
     * Notifies a new iteration to the listener of the estimator.
     *
     * @param iteration number of the iteration.
     */
    void notifyNextIteration(final int iteration) {
        nextIteration.accept(iteration);
    }

    /**
     * Notifies a progress change to the listener of the estimator.
     *
     * @param progress progress of the estimation.
     */
    void notifyProgressChange(final float progress) {
        progressChange.notify(progress);
    }

    /**
     * Computes the residual of a solution for a sample.
     *
     * @param <T> type of the solutions.
     */
    @FunctionalInterface
    interface Residual<T> {

        /**
         * Computes the residual of a solution for a sample.
         *
         * @param solution solution being evaluated.
         * @param i        position of the sample.
         * @return the residual.
         */
        double compute(T solution, int i);
    }

    /**
     * Notifies a change in the estimation progress.
     */
    @FunctionalInterface
    private interface ProgressNotifier {

        /**
         * Notifies a change in the estimation progress.
         *
         * @param progress progress of the estimation.
         */
        void notify(float progress);
    }
}
