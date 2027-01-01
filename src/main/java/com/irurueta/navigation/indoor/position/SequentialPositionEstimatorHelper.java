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
import com.irurueta.navigation.LockedException;
import com.irurueta.navigation.NotReadyException;
import com.irurueta.navigation.indoor.Fingerprint;
import com.irurueta.navigation.indoor.RadioSource;
import com.irurueta.navigation.indoor.RadioSourceLocated;
import com.irurueta.navigation.indoor.RangingAndRssiReading;
import com.irurueta.navigation.indoor.RangingReading;
import com.irurueta.navigation.indoor.Reading;
import com.irurueta.navigation.indoor.RssiReading;
import com.irurueta.numerical.robust.RobustEstimatorException;

import java.util.List;

/**
 * Logic shared by the sequential robust position estimators, which estimate a coarse position from RSSI readings
 * and then refine it using ranging readings.
 */
final class SequentialPositionEstimatorHelper {

    /**
     * Constructor to prevent instantiation.
     */
    private SequentialPositionEstimatorHelper() {
    }

    /**
     * Creates a ranging reading from the ranging data of a ranging and RSSI reading.
     *
     * @param reading ranging and RSSI reading.
     * @return a new ranging reading.
     */
    static RangingReading<RadioSource> createRangingReading(
            final RangingAndRssiReading<? extends RadioSource> reading) {
        return new RangingReading<>(reading.getSource(), reading.getDistance(), reading.getDistanceStandardDeviation(),
                reading.getNumAttemptedMeasurements(), reading.getNumSuccessfulMeasurements());
    }

    /**
     * Creates an RSSI reading from the RSSI data of a ranging and RSSI reading.
     *
     * @param reading ranging and RSSI reading.
     * @return a new RSSI reading.
     */
    static RssiReading<RadioSource> createRssiReading(final RangingAndRssiReading<? extends RadioSource> reading) {
        return new RssiReading<>(reading.getSource(), reading.getRssi(), reading.getRssiStandardDeviation());
    }

    /**
     * Sets data, settings and listener of an internal estimator.
     *
     * @param estimator   internal estimator.
     * @param sources     located radio sources.
     * @param fingerprint fingerprint containing the readings used by the internal estimator.
     * @param settings    settings of the internal estimator.
     * @param listener    listener of the internal estimator.
     * @param <P>         a {@link Point} type.
     * @param <R>         type of reading.
     * @param <L>         type of listener.
     * @throws LockedException if the internal estimator is locked.
     */
    static <P extends Point<?>, R extends Reading<? extends RadioSource>,
            L extends RobustPositionEstimatorListener<? extends RobustPositionEstimator<?, ?, ?>>> void configure(
            final RobustPositionEstimator<P, R, L> estimator, final List<? extends RadioSourceLocated<P>> sources,
            final Fingerprint<? extends RadioSource, ? extends R> fingerprint,
            final InnerEstimatorSettings<P> settings, final L listener) throws LockedException {
        estimator.setSources(sources);
        estimator.setFingerprint(fingerprint);
        estimator.setRadioSourcePositionCovarianceUsed(settings.radioSourcePositionCovarianceUsed());
        estimator.setEvenlyDistributeReadings(settings.readingsEvenlyDistributed());
        estimator.setFallbackDistanceStandardDeviation(settings.fallbackDistanceStandardDeviation());
        estimator.setProgressDelta(settings.progressDelta());
        estimator.setConfidence(settings.confidence());
        estimator.setMaxIterations(settings.maxIterations());
        if (settings.resultRefined() != null) {
            estimator.setResultRefined(settings.resultRefined());
        }
        estimator.setCovarianceKept(settings.covarianceKept());
        estimator.setInitialPosition(settings.initialPosition());
        estimator.setLinearSolverUsed(settings.linearSolverUsed());
        estimator.setHomogeneousLinearSolverUsed(settings.homogeneousLinearSolverUsed());
        estimator.setPreliminarySolutionRefined(settings.preliminarySolutionRefined());
        estimator.setSourceQualityScores(settings.sourceQualityScores());
        estimator.setFingerprintReadingsQualityScores(settings.fingerprintReadingsQualityScores());
        estimator.setListener(listener);

        estimator.setPreliminarySubsetSize(
                Math.max(settings.preliminarySubsetSize(), estimator.getMinRequiredSources()));
    }

    /**
     * Estimates the coarse position using the internal RSSI estimator.
     *
     * @param estimator internal RSSI estimator.
     * @param <P>       a {@link Point} type.
     * @return the estimated position, or null if the robust estimation fails.
     * @throws LockedException   if the internal estimator is locked.
     * @throws NotReadyException if the internal estimator is not ready.
     */
    static <P extends Point<?>> P estimateOrNull(final RobustRssiPositionEstimator<P> estimator)
            throws LockedException, NotReadyException {
        try {
            return estimator.estimate();
        } catch (final RobustEstimatorException e) {
            return null;
        }
    }

    /**
     * Creates a listener of the internal Rssi estimator which forwards its progress changes.
     *
     * @param forwarder receives the progress changes.
     * @param <P>       a {@link Point} type.
     * @return a new listener.
     */
    static <P extends Point<?>> RobustRssiPositionEstimatorListener<P> rssiProgressListener(
            final ProgressForwarder forwarder) {
        return new RobustRssiPositionEstimatorListener<>() {
            @Override
            public void onEstimateStart(final RobustRssiPositionEstimator<P> estimator) {
                // not used
            }

            @Override
            public void onEstimateEnd(final RobustRssiPositionEstimator<P> estimator) {
                // not used
            }

            @Override
            public void onEstimateNextIteration(final RobustRssiPositionEstimator<P> estimator, final int iteration) {
                // not used
            }

            @Override
            public void onEstimateProgressChange(
                    final RobustRssiPositionEstimator<P> estimator, final float progress) {
                forwarder.forward(progress);
            }
        };
    }

    /**
     * Creates a listener of the internal Ranging estimator which forwards its progress changes.
     *
     * @param forwarder receives the progress changes.
     * @param <P>       a {@link Point} type.
     * @return a new listener.
     */
    static <P extends Point<?>> RobustRangingPositionEstimatorListener<P> rangingProgressListener(
            final ProgressForwarder forwarder) {
        return new RobustRangingPositionEstimatorListener<>() {
            @Override
            public void onEstimateStart(final RobustRangingPositionEstimator<P> estimator) {
                // not used
            }

            @Override
            public void onEstimateEnd(final RobustRangingPositionEstimator<P> estimator) {
                // not used
            }

            @Override
            public void onEstimateNextIteration(
                    final RobustRangingPositionEstimator<P> estimator, final int iteration) {
                // not used
            }

            @Override
            public void onEstimateProgressChange(
                    final RobustRangingPositionEstimator<P> estimator, final float progress) {
                forwarder.forward(progress);
            }
        };
    }
}
