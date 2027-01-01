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

import com.irurueta.geometry.Point;
import com.irurueta.navigation.indoor.RadioSource;

/**
 * Listeners used by sequential estimators to follow the progress of their internal estimators.
 */
final class ProgressListeners {

    /**
     * Constructor.
     */
    private ProgressListeners() {
    }

    /**
     * Creates a listener of a robust Ranging estimator that only forwards the progress of the estimation.
     *
     * @param <S>      type of radio source.
     * @param <P>      type of point.
     * @param progress receives the progress of the estimation.
     * @return the listener.
     */
    static <S extends RadioSource, P extends Point<P>> RobustRangingRadioSourceEstimatorListener<S, P> ofRanging(
            final ProgressConsumer progress) {
        return new RobustRangingRadioSourceEstimatorListener<>() {
            @Override
            public void onEstimateStart(final RobustRangingRadioSourceEstimator<S, P> estimator) {
                // not used
            }

            @Override
            public void onEstimateEnd(final RobustRangingRadioSourceEstimator<S, P> estimator) {
                // not used
            }

            @Override
            public void onEstimateNextIteration(
                    final RobustRangingRadioSourceEstimator<S, P> estimator, final int iteration) {
                // not used
            }

            @Override
            public void onEstimateProgressChange(
                    final RobustRangingRadioSourceEstimator<S, P> estimator, final float value) {
                progress.accept(value);
            }
        };
    }

    /**
     * Creates a listener of a robust Rssi estimator that only forwards the progress of the estimation.
     *
     * @param <S>      type of radio source.
     * @param <P>      type of point.
     * @param progress receives the progress of the estimation.
     * @return the listener.
     */
    static <S extends RadioSource, P extends Point<P>> RobustRssiRadioSourceEstimatorListener<S, P> ofRssi(
            final ProgressConsumer progress) {
        return new RobustRssiRadioSourceEstimatorListener<>() {
            @Override
            public void onEstimateStart(final RobustRssiRadioSourceEstimator<S, P> estimator) {
                // not used
            }

            @Override
            public void onEstimateEnd(final RobustRssiRadioSourceEstimator<S, P> estimator) {
                // not used
            }

            @Override
            public void onEstimateNextIteration(
                    final RobustRssiRadioSourceEstimator<S, P> estimator, final int iteration) {
                // not used
            }

            @Override
            public void onEstimateProgressChange(
                    final RobustRssiRadioSourceEstimator<S, P> estimator, final float value) {
                progress.accept(value);
            }
        };
    }

    /**
     * Receives the progress of an estimation.
     */
    @FunctionalInterface
    interface ProgressConsumer {

        /**
         * Receives the progress of an estimation.
         *
         * @param progress progress between 0.0 and 1.0.
         */
        void accept(float progress);
    }
}
