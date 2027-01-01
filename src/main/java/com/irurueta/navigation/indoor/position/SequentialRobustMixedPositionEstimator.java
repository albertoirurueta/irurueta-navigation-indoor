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

import com.irurueta.algebra.Matrix;
import com.irurueta.geometry.Point;
import com.irurueta.navigation.LockedException;
import com.irurueta.navigation.NotReadyException;
import com.irurueta.navigation.indoor.Fingerprint;
import com.irurueta.navigation.indoor.RadioSource;
import com.irurueta.navigation.indoor.RadioSourceLocated;
import com.irurueta.navigation.indoor.RangingAndRssiReading;
import com.irurueta.navigation.indoor.RangingFingerprint;
import com.irurueta.navigation.indoor.RangingReading;
import com.irurueta.navigation.indoor.Reading;
import com.irurueta.navigation.indoor.RssiFingerprint;
import com.irurueta.navigation.indoor.RssiReading;
import com.irurueta.numerical.robust.InliersData;
import com.irurueta.numerical.robust.RobustEstimatorException;
import com.irurueta.numerical.robust.RobustEstimatorMethod;

import java.util.ArrayList;
import java.util.EnumMap;
import java.util.List;
import java.util.Map;

/**
 * Base class for robust position estimation, using RSSI readings first to obtain
 * an initial coarse position estimation, and then ranging readings to refine such
 * estimation.
 * <p>
 * This implementation is like SequentialRobustRangingAndRssiPositionEstimator but
 * allows mixing different kinds of readings (ranging, RSSI or ranging+RSSI).
 *
 * @param <P> a {@link Point} type.
 */
@SuppressWarnings("DuplicatedCode")
public abstract class SequentialRobustMixedPositionEstimator<P extends Point<?>> {

    /**
     * Default robust estimator method for robust position estimation using ranging
     * data when no robust method is provided.
     */
    public static final RobustEstimatorMethod DEFAULT_RANGING_ROBUST_METHOD = RobustEstimatorMethod.PROMEDS;

    /**
     * Default robust method for coarse robust position estimation using RSSI
     * data when no robust method is provided.
     */
    public static final RobustEstimatorMethod DEFAULT_RSSI_ROBUST_METHOD = RobustEstimatorMethod.PROMEDS;

    /**
     * Indicates that by default located radio source position covariance is taken
     * into account (if available) to determine distance standard deviation for ranging
     * measurements.
     */
    public static final boolean DEFAULT_USE_RANGING_RADIO_SOURCE_POSITION_COVARIANCE = true;

    /**
     * Indicates that by default located radio source position covariance is taken
     * into account (if available) to determine distance standard deviation for RSSI
     * measurements.
     */
    public static final boolean DEFAULT_USE_RSSI_RADIO_SOURCE_POSITION_COVARIANCE = true;

    /**
     * Indicates that by default readings are distributed evenly among radio sources
     * taking into account quality scores of both radio sources and ranging readings.
     */
    public static final boolean DEFAULT_EVENLY_DISTRIBUTE_RANGING_READINGS = true;

    /**
     * Indicates that by default readings are distributed evenly among radio sources
     * taking into account quality scores of both radio sources and RSSI readings.
     */
    public static final boolean DEFAULT_EVENLY_DISTRIBUTE_RSSI_READINGS = true;

    /**
     * Distance standard deviation assumed for provided distances as a fallback when
     * none can be determined.
     */
    public static final double FALLBACK_DISTANCE_STANDARD_DEVIATION =
            RobustPositionEstimator.FALLBACK_DISTANCE_STANDARD_DEVIATION;

    /**
     * Default amount of progress variation before notifying a change in estimation progress.
     * By default, this is set to 5%.
     */
    public static final float DEFAULT_PROGRESS_DELTA = 0.05f;

    /**
     * Minimum allowed value for progress delta.
     */
    public static final float MIN_PROGRESS_DELTA = 0.0f;

    /**
     * Maximum allowed value for progress delta.
     */
    public static final float MAX_PROGRESS_DELTA = 1.0f;

    /**
     * Constant defining default confidence of the estimated result, which is
     * 99%. This means that with a probability of 99% estimation will be
     * accurate because chosen sub-samples will be inliers.
     */
    public static final double DEFAULT_CONFIDENCE = 0.99;

    /**
     * Default maximum allowed number of iterations.
     */
    public static final int DEFAULT_MAX_ITERATIONS = 5000;

    /**
     * Minimum allowed confidence value.
     */
    public static final double MIN_CONFIDENCE = 0.0;

    /**
     * Maximum allowed confidence value.
     */
    public static final double MAX_CONFIDENCE = 1.0;

    /**
     * Minimum allowed number of iterations.
     */
    public static final int MIN_ITERATIONS = 1;

    /**
     * Indicates that result is refined by default using all found inliers.
     */
    public static final boolean DEFAULT_REFINE_RESULT = true;

    /**
     * Indicates that covariance is kept by default after refining result.
     */
    public static final boolean DEFAULT_KEEP_COVARIANCE = true;

    /**
     * Indicates that by default a linear solver is used for preliminary solution
     * estimation using ranging measurements.
     * The result obtained on each preliminary solution might be later refined.
     */
    public static final boolean DEFAULT_USE_RANGING_LINEAR_SOLVER = true;

    /**
     * Indicates that by default a linear solver is used for preliminary solution
     * estimation using RSSI measurements.
     * The result obtained on each preliminary solution might be later refined.
     */
    public static final boolean DEFAULT_USE_RSSI_LINEAR_SOLVER = true;

    /**
     * Indicates that by default an homogeneous linear solver is used either to
     * estimate preliminary solutions or an initial solution for preliminary solutions
     * that will be later refined on the ranging fine estimation.
     */
    public static final boolean DEFAULT_USE_RANGING_HOMOGENEOUS_LINEAR_SOLVER = false;

    /**
     * Indicates that by default an homogeneous linear solver is used either to
     * estimate preliminary solutions or an initial solution for preliminary solutions
     * that will be later refined on the RSSI coarse estimation.
     */
    public static final boolean DEFAULT_USE_RSSI_HOMOGENEOUS_LINEAR_SOLVER = false;

    /**
     * Indicates that by default preliminary ranging solutions are refined.
     */
    public static final boolean DEFAULT_REFINE_RANGING_PRELIMINARY_SOLUTIONS = true;

    /**
     * Indicates that by default preliminary RSSI solutions are refined.
     */
    public static final boolean DEFAULT_REFINE_RSSI_PRELIMINARY_SOLUTIONS = true;

    /**
     * Internal robust estimator for position estimation using ranging readings.
     */
    protected RobustRangingPositionEstimator<P> rangingEstimator;

    /**
     * Internal robust estimator for coarse position estimation using RSSI readings.
     */
    protected RobustRssiPositionEstimator<P> rssiEstimator;

    /**
     * Robust method used for robust position estimation using ranging data.
     */
    protected RobustEstimatorMethod rangingRobustMethod = DEFAULT_RANGING_ROBUST_METHOD;

    /**
     * Robust method used for coarse robust position estimation using RSSI data.
     */
    protected RobustEstimatorMethod rssiRobustMethod = DEFAULT_RSSI_ROBUST_METHOD;

    /**
     * Size of subsets to be checked during robust estimation.
     */
    protected int rangingPreliminarySubsetSize;

    /**
     * Size of subsets to be checked during RSSI robust estimation.
     */
    protected int rssiPreliminarySubsetSize;

    /**
     * Threshold to determine when samples are inliers or not used during ranging
     * position estimation.
     * If not defined, default threshold will be used.
     */
    protected Double rangingThreshold;

    /**
     * Threshold to determine when samples are inliers or not used during RSSI
     * position estimation.
     * If not defined, default threshold will be used.
     */
    protected Double rssiThreshold;

    /**
     * Indicates whether located radio source position covariance is taken into account
     * (if available) to determine distance standard deviation for ranging measurements.
     */
    private boolean useRangingRadioSourcePositionCovariance = DEFAULT_USE_RANGING_RADIO_SOURCE_POSITION_COVARIANCE;

    /**
     * Indicates whether located radio source position covariance is taken into account
     * (if available) to determine distance standard deviation for RSSI measurements.
     */
    private boolean useRssiRadioSourcePositionCovariance = DEFAULT_USE_RSSI_RADIO_SOURCE_POSITION_COVARIANCE;

    /**
     * Indicates whether ranging readings are evenly distributed among radio sources
     * taking into account quality scores of both radio sources and ranging readings.
     */
    private boolean evenlyDistributeRangingReadings = DEFAULT_EVENLY_DISTRIBUTE_RANGING_READINGS;

    /**
     * Indicates whether RSSI readings are evenly distributed among radio sources
     * taking into account quality scores of both radio sources and RSSI readings.
     */
    private boolean evenlyDistributeRssiReadings = DEFAULT_EVENLY_DISTRIBUTE_RSSI_READINGS;

    /**
     * Distance standard deviation fallback value to use when none can be determined
     * from provided RSSI measurements.
     */
    private double rssiFallbackDistanceStandardDeviation = FALLBACK_DISTANCE_STANDARD_DEVIATION;

    /**
     * Distance standard deviation fallback value to use when none can be determined
     * from provided ranging measurements.
     */
    private double rangingFallbackDistanceStandardDeviation =
            FALLBACK_DISTANCE_STANDARD_DEVIATION;

    /**
     * Amount of progress variation before notifying a progress change during
     * estimation.
     */
    private float progressDelta = DEFAULT_PROGRESS_DELTA;

    /**
     * Amount of confidence expressed as a value between 0.0 and 1.0 (which is
     * equivalent to 100%) for robust position estimation on ranging data. The amount
     * of confidence indicates the probability that the estimated result is correct.
     * Usually this value will be close to 1.0, but not exactly 1.0.
     */
    private double rangingConfidence = DEFAULT_CONFIDENCE;

    /**
     * Amount of confidence expressed as a value between 0.0 and 1.0 (which is
     * equivalent to 100%) for robust position estimation on RSSI data. The amount
     * of confidence indicates the probability that the estimated result is correct.
     * Usually this value will be close to 1.0, but not exactly 1.0.
     */
    private double rssiConfidence = DEFAULT_CONFIDENCE;

    /**
     * Maximum allowed number of iterations for robust ranging position estimation.
     * When the maximum number of iterations is exceeded, an approximate result
     * might be available for retrieval.
     */
    private int rangingMaxIterations = DEFAULT_MAX_ITERATIONS;

    /**
     * Maximum allowed number of iterations for robust RSSI position estimation.
     * When the maximum number of iterations is exceeded, an approximate result
     * might be available for retrieval.
     */
    private int rssiMaxIterations = DEFAULT_MAX_ITERATIONS;

    /**
     * Indicates whether result is refined using all found inliers.
     */
    private boolean refineResult = DEFAULT_REFINE_RESULT;

    /**
     * Indicates that covariance is kept after refining result.
     */
    private boolean keepCovariance = DEFAULT_KEEP_COVARIANCE;

    /**
     * Indicates that a linear solver is used for preliminary solution estimation
     * using ranging measurements.
     * The result obtained on each preliminary solution might be later refined.
     */
    private boolean useRangingLinearSolver = DEFAULT_USE_RANGING_LINEAR_SOLVER;

    /**
     * Indicates that a linear solver is used for preliminary solution estimation
     * using RSSI measurements.
     * The result obtained on each preliminary solution might be later refined.
     */
    private boolean useRssiLinearSolver = DEFAULT_USE_RSSI_LINEAR_SOLVER;

    /**
     * Indicates whether an homogeneous linear solver is used either to estimate
     * preliminary solutions or an initial solution for preliminary solutions that
     * will be later refined on the ranging fine estimation.
     */
    private boolean useRangingHomogeneousLinearSolver = DEFAULT_USE_RANGING_HOMOGENEOUS_LINEAR_SOLVER;

    /**
     * Indicates whether an homogeneous linear solver is used either to estimate
     * preliminary solutions or an initial solution for preliminary solutions that
     * will be later refined on the RSSI coarse estimation.
     */
    private boolean useRssiHomogeneousLinearSolver = DEFAULT_USE_RSSI_HOMOGENEOUS_LINEAR_SOLVER;

    /**
     * Indicates whether preliminary ranging solutions are refined.
     */
    private boolean refineRangingPreliminarySolutions = DEFAULT_REFINE_RANGING_PRELIMINARY_SOLUTIONS;

    /**
     * Indicates whether preliminary RSSI solutions are refined.
     */
    private boolean refineRssiPreliminarySolutions = DEFAULT_REFINE_RSSI_PRELIMINARY_SOLUTIONS;

    /**
     * Listener in charge of handling events.
     */
    private SequentialRobustMixedPositionEstimatorListener<P> listener;

    /**
     * Located radio sources used for lateration.
     */
    private List<? extends RadioSourceLocated<P>> sources;

    /**
     * Fingerprint containing readings at an unknown location for provided located
     * radio sources.
     */
    private Fingerprint<? extends RadioSource, ? extends Reading<? extends RadioSource>> fingerprint;

    /**
     * Quality scores corresponding to each provided located radio source.
     * The larger the score value the better the quality of the radio source.
     */
    private double[] sourceQualityScores;

    /**
     * Quality scores corresponding to each reading with provided fingerprint.
     * The larger the score value the better the quality of the reading.
     */
    private double[] fingerprintReadingsQualityScores;

    /**
     * An initial position to start the estimation from. This can be useful if we only
     * intend to refine a previously known estimation.
     */
    private P initialPosition;

    /**
     * Indicates if this instance is locked because estimation is being executed.
     */
    private boolean locked;

    /**
     * Indicates whether ranging estimation must be available or not using
     * provided fingerprint readings.
     */
    private boolean rangingEstimatorAvailable;

    /**
     * Indicates whether RSSI estimation must be available or not using
     * provided fingerprint readings.
     */
    private boolean rssiEstimatorAvailable;

    /**
     * Number of ranging readings found on provided fingerprint.
     */
    private int numRangingReadings;

    /**
     * Number of RSSI readings found on provided fingerprint.
     */
    private int numRssiReadings;

    /**
     * Constructor.
     */
    protected SequentialRobustMixedPositionEstimator() {
    }

    /**
     * Constructor.
     *
     * @param listener listener in charge of handling events.
     */
    protected SequentialRobustMixedPositionEstimator(final SequentialRobustMixedPositionEstimatorListener<P> listener) {
        this.listener = listener;
    }

    /**
     * Constructor.
     *
     * @param sourceQualityScores             quality scores corresponding to each
     *                                        provided located radio source. The
     *                                        larger the score value the better the
     *                                        quality of the radio source.
     * @param fingerprintReadingQualityScores quality scores corresponding to readings
     *                                        within provided fingerprint. The larger
     *                                        the score the better the quality of the
     *                                        reading.
     * @param sources                         located radio sources used for
     *                                        lateration.
     * @param fingerprint                     fingerprint containing readings at an
     *                                        unknown location for provided located
     *                                        radio sources.
     * @throws IllegalArgumentException if either provided sources or fingerprint is null
     *                                  or the number of provided sources is less than the required minimum.
     */
    protected SequentialRobustMixedPositionEstimator(
            final double[] sourceQualityScores, final double[] fingerprintReadingQualityScores,
            final List<? extends RadioSourceLocated<P>> sources,
            final Fingerprint<? extends RadioSource, ? extends Reading<? extends RadioSource>> fingerprint) {
        internalSetSources(sources);
        internalSetFingerprint(fingerprint);
        internalSetSourceQualityScores(sourceQualityScores);
        internalSetFingerprintReadingsQualityScores(fingerprintReadingQualityScores);
    }

    /**
     * Constructor.
     *
     * @param sourceQualityScores             quality scores corresponding to each
     *                                        provided located radio source. The
     *                                        larger the score value the better the
     *                                        quality of the radio source.
     * @param fingerprintReadingQualityScores quality scores corresponding to readings
     *                                        within provided fingerprint. The larger
     *                                        the score the better the quality of the
     *                                        reading.
     * @param sources                         located radio sources used for
     *                                        lateration.
     * @param fingerprint                     fingerprint containing readings at an
     *                                        unknown location for provided located radio
     *                                        sources.
     * @param listener                        listener in charge of handling events.
     * @throws IllegalArgumentException if either provided sources or fingerprint is null
     *                                  or the number of provided sources is less than the required minimum.
     */
    protected SequentialRobustMixedPositionEstimator(
            final double[] sourceQualityScores, final double[] fingerprintReadingQualityScores,
            final List<? extends RadioSourceLocated<P>> sources,
            final Fingerprint<? extends RadioSource, ? extends Reading<? extends RadioSource>> fingerprint,
            final SequentialRobustMixedPositionEstimatorListener<P> listener) {
        this(sourceQualityScores, fingerprintReadingQualityScores, sources, fingerprint);
        this.listener = listener;
    }

    /**
     * Gets robust method used for robust position estimation using ranging data.
     *
     * @return robust method used for robust position estimation using ranging data.
     */
    public RobustEstimatorMethod getRangingRobustMethod() {
        return rangingRobustMethod;
    }

    /**
     * Sets robust method for robust position estimation using ranging data.
     *
     * @param rangingRobustMethod robust method used for robust position estimation
     *                            using ranging data.
     * @throws LockedException if this instance is locked.
     */
    public void setRangingRobustMethod(final RobustEstimatorMethod rangingRobustMethod) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }

        this.rangingRobustMethod = rangingRobustMethod;
    }

    /**
     * Gets robust method used for coarse robust position estimation using RSSI data.
     *
     * @return robust method used for coarse robust position estimation using RSSI
     * data.
     */
    public RobustEstimatorMethod getRssiRobustMethod() {
        return rssiRobustMethod;
    }

    /**
     * Sets robust method used for coarse robust position estimation using RSSI data.
     *
     * @param rssiRobustMethod robust method used for coarse robust position estimation
     *                         using RSSI data.
     * @throws LockedException if this instance is locked.
     */
    public void setRssiRobustMethod(final RobustEstimatorMethod rssiRobustMethod) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }

        this.rssiRobustMethod = rssiRobustMethod;
    }

    /**
     * Indicates whether located radio source position covariance is taken into account
     * (if available) to determine distance standard deviation for ranging measurements.
     *
     * @return true to take into account radio source position covariance during ranging
     * position estimation, false otherwise.
     */
    public boolean isRangingRadioSourcePositionCovarianceUsed() {
        return useRangingRadioSourcePositionCovariance;
    }

    /**
     * Specifies whether located radio source position covariance is taken into account
     * (if available) to determine distance standard deviation for ranging measurements.
     *
     * @param useRangingRadioSourcePositionCovariance true to take into account radio
     *                                                source position covariance during
     *                                                ranging position estimation,
     *                                                false otherwise.
     * @throws LockedException if this instance is locked.
     */
    public void setRangingRadioSourcePositionCovarianceUsed(
            final boolean useRangingRadioSourcePositionCovariance) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }

        this.useRangingRadioSourcePositionCovariance =
                useRangingRadioSourcePositionCovariance;
    }

    /**
     * Indicates whether located radio source position covariance is taken into account
     * (if available) to determine distance standard deviation for RSSI measurements.
     *
     * @return true to take into account radio source position covariance during RSSI
     * position estimation, false otherwise.
     */
    public boolean isRssiRadioSourcePositionCovarianceUsed() {
        return useRssiRadioSourcePositionCovariance;
    }

    /**
     * Specifies whether located radio source position covariance is taken into account
     * (if available) to determine distance standard deviation for RSSI measurements.
     *
     * @param useRssiRadioSourcePositionCovariance true to take into account radio
     *                                             source position covariance during
     *                                             RSSI position estimation, false
     *                                             otherwise.
     * @throws LockedException if this instance is locked.
     */
    public void setRssiRadioSourcePositionCovarianceUsed(final boolean useRssiRadioSourcePositionCovariance)
            throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }

        this.useRssiRadioSourcePositionCovariance = useRssiRadioSourcePositionCovariance;
    }

    /**
     * Indicates whether ranging readings are evenly distributed among radio sources
     * taking into account quality scores of both radio sources and ranging readings.
     *
     * @return true if ranging readings are evenly distributed among radio sources,
     * false otherwise.
     */
    public boolean isRangingReadingsEvenlyDistributed() {
        return evenlyDistributeRangingReadings;
    }

    /**
     * Specifies whether ranging readings are evenly distributed among radio sources
     * taking into account quality scores of both radio sources and ranging readings.
     *
     * @param evenlyDistributeRangingReadings true if ranging readings are evenly
     *                                        distributed among radio sources, false
     *                                        otherwise.
     * @throws LockedException if this instance is locked.
     */
    public void setRangingReadingsEvenlyDistributed(final boolean evenlyDistributeRangingReadings)
            throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }

        this.evenlyDistributeRangingReadings = evenlyDistributeRangingReadings;
    }

    /**
     * Gets distance standard deviation fallback value to use when none can be
     * determined from provided RSSI measurements.
     *
     * @return distance standard deviation fallback value to use when none can be
     * determined from provided RSSI measurements.
     */
    public double getRssiFallbackDistanceStandardDeviation() {
        return rssiFallbackDistanceStandardDeviation;
    }

    /**
     * Sets distance standard deviation fallback value to use when none can be
     * determined from provided RSSI measurements.
     *
     * @param rssiFallbackDistanceStandardDeviation distance standard deviation fallback
     *                                              value to use when none can be
     *                                              determined from provided RSSI
     *                                              measurements.
     * @throws LockedException if this instance is locked.
     */
    public void setRssiFallbackDistanceStandardDeviation(final double rssiFallbackDistanceStandardDeviation)
            throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        this.rssiFallbackDistanceStandardDeviation = rssiFallbackDistanceStandardDeviation;
    }

    /**
     * Gets distance standard deviation fallback value to use when none can be
     * determined from provided ranging measurements.
     *
     * @return distance standard deviation fallback value to use when none can be
     * determined from provided ranging measurements.
     */
    public double getRangingFallbackDistanceStandardDeviation() {
        return rangingFallbackDistanceStandardDeviation;
    }

    /**
     * Sets distance standard deviation fallback value to use when none can be
     * determined from provided ranging measurements.
     *
     * @param rangingFallbackDistanceStandardDeviation distance standard deviation
     *                                                 fallback value to use when none
     *                                                 can be determined from provided
     *                                                 ranging measurements.
     * @throws LockedException if this instance is locked.
     */
    public void setRangingFallbackDistanceStandardDeviation(final double rangingFallbackDistanceStandardDeviation)
            throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        this.rangingFallbackDistanceStandardDeviation = rangingFallbackDistanceStandardDeviation;
    }

    /**
     * Indicates whether RSSI readings are evenly distributed among radio sources
     * taking into account quality scores of both radio sources and RSSI readings.
     *
     * @return true if RSSI readings are evenly distributed among radio sources,
     * false otherwise.
     */
    public boolean isRssiReadingsEvenlyDistributed() {
        return evenlyDistributeRssiReadings;
    }

    /**
     * Specifies whether RSSI readings are evenly distributed among radio sources
     * taking into account quality scores of both radio sources and RSSI readings.
     *
     * @param evenlyDistributeRssiReadings true if RSSI readings are evenly distributed
     *                                     among radio sources, false otherwise.
     * @throws LockedException if this instance is locked.
     */
    public void setRssiReadingsEvenlyDistributed(final boolean evenlyDistributeRssiReadings) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }

        this.evenlyDistributeRssiReadings = evenlyDistributeRssiReadings;
    }

    /**
     * Gets amount of progress variation before notifying a progress change during
     * estimation.
     *
     * @return amount of progress variation before notifying a progress change during
     * estimation.
     */
    public float getProgressDelta() {
        return progressDelta;
    }

    /**
     * Sets amount of progress variation before notifying a progress change during
     * estimation.
     *
     * @param progressDelta amount of progress variation before notifying a progress
     *                      change during estimation.
     * @throws IllegalArgumentException if progress delta is less than zero or
     *                                  greater than 1.
     * @throws LockedException          if this instance is locked.
     */
    public void setProgressDelta(final float progressDelta) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        if (progressDelta < MIN_PROGRESS_DELTA || progressDelta > MAX_PROGRESS_DELTA) {
            throw new IllegalArgumentException();
        }
        this.progressDelta = progressDelta;
    }

    /**
     * Returns amount of confidence expressed as a value between 0.0 and 1.0 (which
     * is equivalent to 100%) for robust position estimation on ranging data. The
     * amount of confidence indicates the probability that the estimated result is
     * correct. Usually this value will be close to 1.0, but not exactly 1.0.
     *
     * @return amount of confidence for robust position estimation as a value between
     * 0.0 and 1.0.
     */
    public double getRangingConfidence() {
        return rangingConfidence;
    }

    /**
     * Sets amount of confidence expressed as a value between 0.0 and 1.0 (which is
     * equivalent to 100%) for robust position estimation on ranging data. The amount
     * of confidence indicates the probability that the estimated result is correct.
     * Usually this value will be close to 1.0, but not exactly 1.0.
     *
     * @param rangingConfidence confidence to be set for robust position estimation as
     *                          a value between 0.0 and 1.0.
     * @throws IllegalArgumentException if provided value is not between 0.0 and 1.0.
     * @throws LockedException          if estimator is locked.
     */
    public void setRangingConfidence(final double rangingConfidence) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        if (rangingConfidence < MIN_CONFIDENCE || rangingConfidence > MAX_CONFIDENCE) {
            throw new IllegalArgumentException();
        }
        this.rangingConfidence = rangingConfidence;
    }

    /**
     * Returns amount of confidence expressed as a value between 0.0 and 1.0 (which is
     * equivalent to 100%) for robust position estimation on RSSI data. The amount of
     * confidence indicates the probability that the estimated result is correct.
     * Usually this value will be close to 1.0, but not exactly 1.0.
     *
     * @return amount of confidence for robust position estimation as a value between
     * 0.0 and 1.0.
     */
    public double getRssiConfidence() {
        return rssiConfidence;
    }

    /**
     * Sets amount of confidence expressed as a value between 0.0 and 1.0 (which is
     * equivalent to 100%) for robust position estimation on RSSI data. The amount
     * of confidence indicates the probability that the estimated result is correct.
     * Usually this value will be close to 1.0, but not exactly 1.0.
     *
     * @param rssiConfidence amount of confidence for robust position estimation as
     *                       a value between 0.0 and 1.0.
     * @throws IllegalArgumentException if provided value is not between 0.0 and 1.0.
     * @throws LockedException          if estimator is locked.
     */
    public void setRssiConfidence(final double rssiConfidence) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        if (rssiConfidence < MIN_CONFIDENCE || rssiConfidence > MAX_CONFIDENCE) {
            throw new IllegalArgumentException();
        }
        this.rssiConfidence = rssiConfidence;
    }

    /**
     * Gets maximum allowed number of iterations for robust ranging position estimation.
     * When the maximum number of iterations is exceeded, an approximate result might
     * be available for retrieval.
     *
     * @return maximum allowed number of iterations for position estimation.
     */
    public int getRangingMaxIterations() {
        return rangingMaxIterations;
    }

    /**
     * Sets maximum allowed number of iterations for robust ranging position
     * estimation.
     * When the maximum number of iterations is exceeded, an approximate result might
     * be available for retrieval.
     *
     * @param rangingMaxIterations maximum allowed number of iterations to be set for
     *                             position estimation.
     * @throws IllegalArgumentException if provided value is less than 1.
     * @throws LockedException          if estimator is locked.
     */
    public void setRangingMaxIterations(final int rangingMaxIterations) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        if (rangingMaxIterations < MIN_ITERATIONS) {
            throw new IllegalArgumentException();
        }
        this.rangingMaxIterations = rangingMaxIterations;
    }

    /**
     * Gets maximum allowed number of iterations for robust RSSI position estimation.
     * When the maximum number of iterations is exceeded, an approximate result might
     * be available for retrieval.
     *
     * @return maximum allowed number of iterations for position estimation.
     */
    public int getRssiMaxIterations() {
        return rssiMaxIterations;
    }

    /**
     * Sets maximum allowed number of iterations for robust RSSI position estimation.
     * When the maximum number of iterations is exceeded, an approximate result might
     * be available for retrieval.
     *
     * @param rssiMaxIterations maximum allowed number of iterations to be set for
     *                          position estimation.
     * @throws IllegalArgumentException if provided value is less than 1.
     * @throws LockedException          if estimator is locked.
     */
    public void setRssiMaxIterations(final int rssiMaxIterations) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        if (rssiMaxIterations < MIN_ITERATIONS) {
            throw new IllegalArgumentException();
        }
        this.rssiMaxIterations = rssiMaxIterations;
    }

    /**
     * Indicates whether result is refined using all found inliers.
     *
     * @return true if result is refined, false otherwise.
     */
    public boolean isResultRefined() {
        return refineResult;
    }

    /**
     * Specifies whether result is refined using all found inliers.
     *
     * @param refineResult true if result is refined, false otherwise.
     * @throws LockedException if this instance is locked.
     */
    public void setResultRefined(final boolean refineResult) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }

        this.refineResult = refineResult;
    }

    /**
     * Indicates whether covariance must be kept after refining result.
     * This setting is only taken into account if result is refined.
     *
     * @return true if covariance must be kept after refining result, false otherwise.
     */
    public boolean isCovarianceKept() {
        return keepCovariance;
    }

    /**
     * Specifies whether covariance must be kept after refining result.
     * This setting is only taken into account if result is refined.
     *
     * @param keepCovariance true if covariance must be kept after refining result,
     *                       false otherwise.
     * @throws LockedException if estimator is locked.
     */
    public void setCovarianceKept(final boolean keepCovariance) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        this.keepCovariance = keepCovariance;
    }

    /**
     * Indicates whether a linear solver is used for preliminary solution estimation
     * using ranging measurements.
     * The result obtained on each preliminary solution might be later refined.
     *
     * @return true if a linear solver is used for preliminary solution estimation on
     * ranging readings.
     */
    public boolean isRangingLinearSolverUsed() {
        return useRangingLinearSolver;
    }

    /**
     * Specifies whether a linear solver is used for preliminary solution estimation
     * using ranging measurements.
     * The result obtained on each preliminary solution might be later refined.
     *
     * @param useRangingLinearSolver true if a linear solver is used for preliminary
     *                               solution estimation on ranging readings.
     * @throws LockedException if estimator is locked.
     */
    public void setRangingLinearSolverUsed(final boolean useRangingLinearSolver) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        this.useRangingLinearSolver = useRangingLinearSolver;
    }

    /**
     * Indicates whether a linear solver is used for preliminary solution estimation
     * using RSSI measurements.
     * The result obtained on each preliminary solution might be later refined.
     *
     * @return true if a linear solver is used for preliminary solution estimation on
     * RSSI readings.
     */
    public boolean isRssiLinearSolverUsed() {
        return useRssiLinearSolver;
    }

    /**
     * Specifies whether a linear solver is used for preliminary solution estimation
     * using RSSI measurements.
     * The result obtained on each preliminary solution might be later refined.
     *
     * @param useRssiLinearSolver true if a linear solver is used for preliminary
     *                            solution estimation on RSSI readings.
     * @throws LockedException if estimator is locked.
     */
    public void setRssiLinearSolverUsed(final boolean useRssiLinearSolver) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        this.useRssiLinearSolver = useRssiLinearSolver;
    }

    /**
     * Indicates whether an homogeneous linear solver is used either to estimate
     * preliminary solutions or an initial solution for preliminary solutions that
     * will be later refined on the ranging fine estimation.
     *
     * @return true to use an homogeneous linear solver for preliminary solutions
     * during ranging fine position estimation.
     */
    public boolean isRangingHomogeneousLinearSolverUsed() {
        return useRangingHomogeneousLinearSolver;
    }

    /**
     * Specifies whether an homogeneous linear solver is used either to estimate
     * preliminary solutions or an initial solution for preliminary solutions that
     * will be later refined on the ranging fine estimation.
     *
     * @param useRangingHomogeneousLinearSolver true to use an homogeneous linear
     *                                          solver for preliminary solutions during
     *                                          ranging fine position estimation.
     * @throws LockedException if estimator is locked.
     */
    public void setRangingHomogeneousLinearSolverUsed(final boolean useRangingHomogeneousLinearSolver)
            throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        this.useRangingHomogeneousLinearSolver = useRangingHomogeneousLinearSolver;
    }

    /**
     * Indicates whether an homogeneous linear solver is used either to estimate
     * preliminary solutions or an initial solution for preliminary solutions that
     * will be later refined on the RSSI coarse estimation.
     *
     * @return true to use an homogeneous linear solver for preliminary solutions
     * during RSSI coarse position estimation.
     */
    public boolean isRssiHomogeneousLinearSolverUsed() {
        return useRssiHomogeneousLinearSolver;
    }

    /**
     * Specifies whether an homogeneous linear solver is used either to estimate
     * preliminary solutions or an initial solution for preliminary solutions that
     * will be later refined on the RSSI coarse estimation.
     *
     * @param useRssiHomogeneousLinearSolver true to use an homogeneous linear
     *                                       solver for preliminary solutions during
     *                                       RSSI fine position estimation.
     * @throws LockedException if estimator is locked.
     */
    public void setRssiHomogeneousLinearSolverUsed(final boolean useRssiHomogeneousLinearSolver)
            throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        this.useRssiHomogeneousLinearSolver = useRssiHomogeneousLinearSolver;
    }

    /**
     * Indicates whether preliminary ranging solutions are refined after an initial
     * linear solution is found.
     * If no initial preliminary solution is found using a linear solver, a non-linear
     * solver will be used regardless of this value using an average solution
     * as the initial value to be refined.
     *
     * @return true if preliminary ranging solutions must be refined after an initial
     * linear solution, false otherwise.
     */
    public boolean isRangingPreliminarySolutionRefined() {
        return refineRangingPreliminarySolutions;
    }

    /**
     * Specifies whether preliminary ranging solutions are refined after an initial
     * linear solution is found.
     * If no initial preliminary solution is found using a linear solver, a non-linear
     * solver will be used regardless of this value using an average solution
     * as the initial value to be refined.
     *
     * @param refineRangingPreliminarySolutions true if preliminary ranging solutions
     *                                          must be refined after an initial linear
     *                                          solution, false otherwise.
     * @throws LockedException if estimator is locked.
     */
    public void setRangingPreliminarySolutionRefined(final boolean refineRangingPreliminarySolutions)
            throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        this.refineRangingPreliminarySolutions = refineRangingPreliminarySolutions;
    }

    /**
     * Indicates whether preliminary RSSI solutions are refined after an initial
     * linear solution is found.
     * If no initial preliminary solution is found using a linear solver, a non-linear
     * solver will be used regardless of this value using an average solution
     * as the initial value to be refined.
     *
     * @return true if preliminary RSSI solutions must be refined after an initial
     * linear solution, false otherwise.
     */
    public boolean isRssiPreliminarySolutionRefined() {
        return refineRssiPreliminarySolutions;
    }

    /**
     * Specifies whether preliminary RSSI solutions are refined after an initial
     * linear solution is found.
     * If no initial preliminary solution is found using a linear solver, a non-linear
     * solver will be used regardless of this value using an average solution
     * as the initial value ot be refined.
     *
     * @param refineRssiPreliminarySolutions true if preliminary RSSI solutions must
     *                                       be refined after an initial linear
     *                                       solution, false otherwise.
     * @throws LockedException if estimator is locked.
     */
    public void setRssiPreliminarySolutionRefined(final boolean refineRssiPreliminarySolutions) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        this.refineRssiPreliminarySolutions = refineRssiPreliminarySolutions;
    }

    /**
     * Gets size of subsets to be checked during ranging robust estimation.
     *
     * @return size of subsets to be checked during ranging robust estimation.
     */
    public int getRangingPreliminarySubsetSize() {
        return rangingPreliminarySubsetSize;
    }

    /**
     * Sets size of subsets to be checked during ranging robust estimation.
     *
     * @param rangingPreliminarySubsetSize size of subsets to be checked during
     *                                     ranging robust estimation.
     * @throws LockedException          if estimator is locked.
     * @throws IllegalArgumentException if provided value is less than {@link #getMinRequiredSources()}.
     */
    public void setRangingPreliminarySubsetSize(final int rangingPreliminarySubsetSize) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        if (rangingPreliminarySubsetSize < getMinRequiredSources()) {
            throw new IllegalArgumentException();
        }

        this.rangingPreliminarySubsetSize = rangingPreliminarySubsetSize;
    }

    /**
     * Gets size of subsets to be checked during RSSI robust estimation.
     *
     * @return size of subsets to be checked during RSSI robust estimation.
     */
    public int getRssiPreliminarySubsetSize() {
        return rssiPreliminarySubsetSize;
    }

    /**
     * Sets size of subsets to be checked during RSSI robust estimation.
     *
     * @param rssiPreliminarySubsetSize size of subsets to be checked during
     *                                  RSSI robust estimation.
     * @throws LockedException          if estimator is locked.
     * @throws IllegalArgumentException if provided value is less than {@link #getMinRequiredSources()}.
     */
    public void setRssiPreliminarySubsetSize(final int rssiPreliminarySubsetSize) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        if (rssiPreliminarySubsetSize < getMinRequiredSources()) {
            throw new IllegalArgumentException();
        }

        this.rssiPreliminarySubsetSize = rssiPreliminarySubsetSize;
    }

    /**
     * Gets threshold to determine when samples are inliers or not, used during robust
     * fine ranging position estimation.
     * If not defined, default threshold will be used.
     *
     * @return threshold for ranging estimation or null.
     */
    public Double getRangingThreshold() {
        return rangingThreshold;
    }

    /**
     * Sets threshold to determine when samples are inliers or not, used during robust
     * fine ranging position estimation.
     * If not defined, default threshold will be used.
     *
     * @param rangingThreshold threshold for ranging estimation or null.
     * @throws LockedException if estimator is locked.
     */
    public void setRangingThreshold(final Double rangingThreshold) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        this.rangingThreshold = rangingThreshold;
    }

    /**
     * Gets threshold to determine when samples are inliers or not, used during robust
     * coarse RSSI position estimation.
     * If not defined, default threshold will be used.
     *
     * @return threshold for RSSI estimation or null.
     */
    public Double getRssiThreshold() {
        return rssiThreshold;
    }

    /**
     * Sets threshold to determine when samples are inliers or not, used during robust
     * coarse RSSI position estimation.
     * If not defined, default threshold will be used.
     *
     * @param rssiThreshold threshold for RSSI estimation or null.
     * @throws LockedException if estimator is locked.
     */
    public void setRssiThreshold(final Double rssiThreshold) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        this.rssiThreshold = rssiThreshold;
    }

    /**
     * Gets located radio sources used for lateration.
     *
     * @return located radio sources used for lateration.
     */
    public List<RadioSourceLocated<P>> getSources() {
        //noinspection unchecked
        return (List<RadioSourceLocated<P>>) sources;
    }

    /**
     * Sets located radio sources used for lateration.
     *
     * @param sources located radio sources used for lateration.
     * @throws LockedException          if estimator is locked.
     * @throws IllegalArgumentException if provided value is null or the number of
     *                                  provided sources is less than the required
     *                                  minimum.
     */
    public void setSources(final List<? extends RadioSourceLocated<P>> sources) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }

        internalSetSources(sources);
    }

    /**
     * Gets fingerprint containing readings at an unknown location for provided located
     * radio sources.
     *
     * @return fingerprint containing readings at an unknown location for provided
     * located radio sources.
     */
    public Fingerprint<RadioSource, Reading<RadioSource>> getFingerprint() {
        //noinspection unchecked
        return (Fingerprint<RadioSource, Reading<RadioSource>>) fingerprint;
    }

    /**
     * Sets fingerprint containing readings at an unknown location for provided
     * located radio sources.
     *
     * @param fingerprint fingerprint containing readings at an unknown location for
     *                    provided located radio sources.
     * @throws LockedException if estimator is locked.
     */
    public void setFingerprint(
            final Fingerprint<? extends RadioSource, ? extends Reading<? extends RadioSource>> fingerprint)
            throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }

        internalSetFingerprint(fingerprint);
    }

    /**
     * Returns quality scores corresponding to each radio source.
     * The larger the score value the better the quality of the radio source.
     *
     * @return quality scores corresponding to each radio source.
     */
    public double[] getSourceQualityScores() {
        return sourceQualityScores;
    }

    /**
     * Sets quality scores corresponding to each radio source.
     * The larger the score value the better the quality of the radio source.
     *
     * @param sourceQualityScores quality scores corresponding to each radio source.
     * @throws LockedException          if this instance is locked.
     * @throws IllegalArgumentException if provided quality scores length is smaller
     *                                  than minimum required samples.
     */
    public void setSourceQualityScores(final double[] sourceQualityScores) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        internalSetSourceQualityScores(sourceQualityScores);
    }

    /**
     * Gets quality scores corresponding to each reading within provided fingerprint.
     * The larger the score value the better the quality of the reading.
     *
     * @return quality scores corresponding to each reading within provided fingerprint.
     */
    public double[] getFingerprintReadingsQualityScores() {
        return fingerprintReadingsQualityScores;
    }

    /**
     * Sets quality scores corresponding to each reading within provided fingerprint.
     * The larger the score value the better the quality of the reading.
     *
     * @param fingerprintReadingsQualityScores quality scores corresponding to each
     *                                         reading within provided fingerprint.
     * @throws LockedException          if this instance is locked.
     * @throws IllegalArgumentException if provided quality scores length is smaller
     *                                  than minimum required samples.
     */
    public void setFingerprintReadingsQualityScores(final double[] fingerprintReadingsQualityScores)
            throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        internalSetFingerprintReadingsQualityScores(fingerprintReadingsQualityScores);
    }

    /**
     * Gets listener to be notified of events raised by this instance.
     *
     * @return listener to be notified of events raised by this instance.
     */
    public SequentialRobustMixedPositionEstimatorListener<P> getListener() {
        return listener;
    }

    /**
     * Sets listener to be notified of events raised by this instance.
     *
     * @param listener listener to be notified of events raised by this instance.
     * @throws LockedException if estimator is locked.
     */
    public void setListener(final SequentialRobustMixedPositionEstimatorListener<P> listener) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        this.listener = listener;
    }

    /**
     * Gets initial position to use as a starting point to find a new solution.
     * This is optional, but if provided, when no linear solvers are used, this is
     * taken into account. If linear solvers are used, this is ignored.
     *
     * @return an initial position.
     */
    public P getInitialPosition() {
        return initialPosition;
    }

    /**
     * Sets initial position to use as a starting point to find a new solution.
     * This is optional, but if provided, when no linear solvers are used, this is
     * taken into account. If linear solvers are used, this is ignored.
     *
     * @param initialPosition an initial position.
     * @throws LockedException if estimator is locked.
     */
    public void setInitialPosition(final P initialPosition) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        this.initialPosition = initialPosition;
    }

    /**
     * Returns boolean indicating if estimator is locked because estimation is under
     * progress.
     *
     * @return true if estimator is locked, false otherwise.
     */
    public boolean isLocked() {
        return locked;
    }

    /**
     * Indicates whether this instance is ready to start the estimation.
     *
     * @return true if this instance is ready, false otherwise.
     */
    public boolean isReady() {
        checkFingerprint(fingerprint);

        final var numSources = sources != null ? sources.size() : 0;
        return numSources > getMinRequiredSources() && (rssiEstimatorAvailable || rangingEstimatorAvailable);
    }

    /**
     * Estimates position based on provided located radio sources and readings of such
     * sources at an unknown location.
     *
     * @return estimated position.
     * @throws LockedException          if estimator is locked.
     * @throws NotReadyException        if estimator is not ready.
     * @throws RobustEstimatorException if estimation fails for some other reason.
     */
    public P estimate() throws LockedException, NotReadyException, RobustEstimatorException {
        if (isLocked()) {
            throw new LockedException();
        }

        if (!isReady()) {
            throw new NotReadyException();
        }

        if (rssiEstimatorAvailable) {
            buildRssiEstimator();
            setupRssiEstimator();

            if (!rssiEstimator.isReady()) {
                throw new NotReadyException();
            }
        }

        if (rangingEstimatorAvailable) {
            buildRangingEstimator();
            setupRangingEstimator();

            if (!rangingEstimator.isReady()) {
                throw new NotReadyException();
            }
        }

        locked = true;
        if (listener != null) {
            listener.onEstimateStart(this);
        }

        var coarsePosition = initialPosition;
        if (rssiEstimator != null) {
            rssiEstimator.setInitialPosition(initialPosition);

            try {
                // estimate coarse position using RSSI data
                coarsePosition = rssiEstimator.estimate();
            } catch (final RobustEstimatorException e) {
                coarsePosition = null;
            }
        }

        // use coarse position as initial position for ranging estimation
        if (rangingEstimator != null) {
            rangingEstimator.setInitialPosition(coarsePosition != null ? coarsePosition : initialPosition);
        }

        try {
            final var result = rangingEstimator != null ? rangingEstimator.estimate() : coarsePosition;

            if (listener != null) {
                listener.onEstimateEnd(this);
            }

            return result;
        } finally {
            locked = false;
        }
    }

    /**
     * Gets data related to inliers found after estimation.
     *
     * @return data related to inliers found after estimation.
     */
    public InliersData getInliersData() {
        if (rangingEstimator != null) {
            return rangingEstimator.getInliersData();
        } else {
            return rssiEstimator != null ? rssiEstimator.getInliersData() : null;
        }
    }

    /**
     * Gets known positions of radio sources used internally to solve lateration.
     *
     * @return known positions used internally.
     */
    public P[] getPositions() {
        if (rangingEstimator != null) {
            return rangingEstimator.getPositions();
        } else {
            return rssiEstimator != null ? rssiEstimator.getPositions() : null;
        }
    }

    /**
     * Gets Euclidean distances from known located radio sources to the location of
     * provided readings in a fingerprint.
     * Distance values are used internally to solve lateration.
     *
     * @return Euclidean distances used internally.
     */
    public double[] getDistances() {
        if (rangingEstimator != null) {
            return rangingEstimator.getDistances();
        } else {
            return rssiEstimator != null ? rssiEstimator.getDistances() : null;
        }
    }

    /**
     * Gets standard deviation distances from known located radio sources to the
     * location of provided readings in a fingerprint.
     * Distance standard deviations are used internally to solve lateration.
     *
     * @return standard deviations used internally.
     */
    public double[] getDistanceStandardDeviations() {
        if (rangingEstimator != null) {
            return rangingEstimator.getDistanceStandardDeviations();
        } else {
            return rssiEstimator != null ? rssiEstimator.getDistanceStandardDeviations() : null;
        }
    }

    /**
     * Gets estimated covariance of estimated position if available.
     * This is only available when result has been refined and covariance is kept.
     *
     * @return estimated covariance or null.
     */
    public Matrix getCovariance() {
        if (rangingEstimator != null) {
            return rangingEstimator.getCovariance();
        } else {
            return rssiEstimator != null ? rssiEstimator.getCovariance() : null;
        }
    }

    /**
     * Gets estimated position.
     *
     * @return estimated position.
     */
    public P getEstimatedPosition() {
        if (rangingEstimator != null) {
            return rangingEstimator.getEstimatedPosition();
        } else {
            return rssiEstimator != null ? rssiEstimator.getEstimatedPosition() : null;
        }
    }

    /**
     * Gets number of dimensions of provided points.
     *
     * @return number of dimensions of provided points.
     */
    public abstract int getNumberOfDimensions();

    /**
     * Gets minimum required number of located radio sources to perform lateration.
     *
     * @return minimum required number of located radio sources to perform
     * lateration.
     */
    public abstract int getMinRequiredSources();

    /**
     * Builds ranging internal estimator.
     */
    protected abstract void buildRangingEstimator();

    /**
     * Builds RSSI internal estimator.
     */
    protected abstract void buildRssiEstimator();

    /**
     * Setup ranging internal estimator.
     *
     * @throws LockedException if estimator is locked.
     */
    protected void setupRangingEstimator() throws LockedException {
        if (fingerprint != null) {
            //builds separated ranging readings
            final var readings = fingerprint.getReadings();

            final var rangingReadings = new ArrayList<RangingReading<RadioSource>>();

            final var newFingerprintReadingsQualityScores = new double[numRangingReadings];
            var i = 0;
            var j = 0;
            for (final var reading : readings) {
                if (reading instanceof RangingReading) {
                    //noinspection unchecked
                    rangingReadings.add(
                            (RangingReading<RadioSource>) reading);
                    newFingerprintReadingsQualityScores[i] = this.fingerprintReadingsQualityScores[j];
                    i++;
                } else if (reading instanceof RangingAndRssiReading) {
                    //noinspection unchecked
                    rangingReadings.add(createRangingReading((RangingAndRssiReading<RadioSource>) reading));
                    newFingerprintReadingsQualityScores[i] = this.fingerprintReadingsQualityScores[j];
                    i++;
                }
                j++;
            }

            final var rangingFingerprint = new RangingFingerprint<>(rangingReadings);

            // set data and configuration on both internal estimators
            rangingEstimator.setSources(sources);
            rangingEstimator.setFingerprint(rangingFingerprint);
            rangingEstimator.setRadioSourcePositionCovarianceUsed(useRangingRadioSourcePositionCovariance);
            rangingEstimator.setEvenlyDistributeReadings(evenlyDistributeRangingReadings);
            rangingEstimator.setFallbackDistanceStandardDeviation(rangingFallbackDistanceStandardDeviation);
            rangingEstimator.setProgressDelta(2.0f * progressDelta);
            rangingEstimator.setConfidence(rangingConfidence);
            rangingEstimator.setMaxIterations(rangingMaxIterations);
            rangingEstimator.setCovarianceKept(keepCovariance);
            rangingEstimator.setInitialPosition(initialPosition);
            rangingEstimator.setLinearSolverUsed(useRangingLinearSolver);
            rangingEstimator.setHomogeneousLinearSolverUsed(useRangingHomogeneousLinearSolver);
            rangingEstimator.setPreliminarySolutionRefined(refineRangingPreliminarySolutions);
            rangingEstimator.setSourceQualityScores(sourceQualityScores);
            rangingEstimator.setFingerprintReadingsQualityScores(newFingerprintReadingsQualityScores);
            rangingEstimator.setListener(new RobustRangingPositionEstimatorListener<>() {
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
                    if (listener != null) {
                        final var p = rssiEstimatorAvailable ? 0.5f + 0.5f * progress : progress;
                        listener.onEstimateProgressChange(SequentialRobustMixedPositionEstimator.this, p);
                    }
                }
            });

            rangingEstimator.setPreliminarySubsetSize(
                    Math.max(rangingPreliminarySubsetSize, rangingEstimator.getMinRequiredSources()));
        }
    }

    /**
     * Setup RSSI internal estimator.
     *
     * @throws LockedException if estimator is locked.
     */
    protected void setupRssiEstimator() throws LockedException {
        if (fingerprint != null) {
            // builds separated RSSI readings
            final var readings = fingerprint.getReadings();

            final var rssiReadings = new ArrayList<RssiReading<RadioSource>>();

            final var newFingerprintReadingsQualityScores = new double[numRssiReadings];
            var i = 0;
            var j = 0;
            for (final var reading : readings) {
                if (reading instanceof RssiReading) {
                    //noinspection unchecked
                    rssiReadings.add((RssiReading<RadioSource>) reading);
                    newFingerprintReadingsQualityScores[i] = this.fingerprintReadingsQualityScores[j];
                    i++;
                } else if (reading instanceof RangingAndRssiReading) {
                    //noinspection unchecked
                    rssiReadings.add(createRssiReading((RangingAndRssiReading<RadioSource>) reading));
                    newFingerprintReadingsQualityScores[i] = this.fingerprintReadingsQualityScores[j];
                    i++;
                }
                j++;
            }

            final var rssiFingerprint = new RssiFingerprint<>(rssiReadings);

            // set data and configuration on both internal estimators
            rssiEstimator.setSources(sources);
            rssiEstimator.setFingerprint(rssiFingerprint);
            rssiEstimator.setRadioSourcePositionCovarianceUsed(useRssiRadioSourcePositionCovariance);
            rssiEstimator.setEvenlyDistributeReadings(evenlyDistributeRssiReadings);
            rssiEstimator.setFallbackDistanceStandardDeviation(rssiFallbackDistanceStandardDeviation);
            rssiEstimator.setProgressDelta(2.0f * progressDelta);
            rssiEstimator.setConfidence(rssiConfidence);
            rssiEstimator.setMaxIterations(rssiMaxIterations);
            rssiEstimator.setResultRefined(refineResult);
            rssiEstimator.setCovarianceKept(keepCovariance);
            rssiEstimator.setInitialPosition(initialPosition);
            rssiEstimator.setLinearSolverUsed(useRssiLinearSolver);
            rssiEstimator.setHomogeneousLinearSolverUsed(useRssiHomogeneousLinearSolver);
            rssiEstimator.setPreliminarySolutionRefined(refineRssiPreliminarySolutions);
            rssiEstimator.setSourceQualityScores(sourceQualityScores);
            rssiEstimator.setFingerprintReadingsQualityScores(newFingerprintReadingsQualityScores);
            rssiEstimator.setListener(new RobustRssiPositionEstimatorListener<>() {
                @Override
                public void onEstimateStart(final RobustRssiPositionEstimator<P> estimator) {
                    // not used
                }

                @Override
                public void onEstimateEnd(final RobustRssiPositionEstimator<P> estimator) {
                    // not used
                }

                @Override
                public void onEstimateNextIteration(
                        final RobustRssiPositionEstimator<P> estimator, final int iteration) {
                    // not used
                }

                @Override
                public void onEstimateProgressChange(
                        final RobustRssiPositionEstimator<P> estimator, final float progress) {
                    if (listener != null) {
                        final var p = rangingEstimatorAvailable ? 0.5f * progress : progress;
                        listener.onEstimateProgressChange(SequentialRobustMixedPositionEstimator.this, p);
                    }
                }
            });

            rssiEstimator.setPreliminarySubsetSize(
                    Math.max(rssiPreliminarySubsetSize, rssiEstimator.getMinRequiredSources()));
        }
    }

    /**
     * Internally sets located radio sources used for lateration.
     *
     * @param sources located radio sources used for lateration.
     * @throws IllegalArgumentException if provided value is null or the number of
     *                                  provided sources is less than the required minimum.
     */
    private void internalSetSources(final List<? extends RadioSourceLocated<P>> sources) {
        if (sources == null) {
            throw new IllegalArgumentException();
        }

        if (sources.size() < getMinRequiredSources()) {
            throw new IllegalArgumentException();
        }

        this.sources = sources;
    }

    /**
     * Internally sets fingerprint containing readings at an unknown location for
     * provided located radio sources.
     *
     * @param fingerprint fingerprint containing readings at an unknown location for
     *                    provided located radio sources.
     * @throws IllegalArgumentException if provided value is null.
     */
    private void internalSetFingerprint(
            final Fingerprint<? extends RadioSource, ? extends Reading<? extends RadioSource>> fingerprint) {
        if (fingerprint == null) {
            throw new IllegalArgumentException();
        }

        this.fingerprint = fingerprint;
    }

    /**
     * Sets quality scores corresponding to each provided located radio source.
     * This method is used internally and does not check whether instance is
     * locked or not.
     *
     * @param sourceQualityScores quality scores to be set.
     * @throws IllegalArgumentException if provided quality scores length is
     *                                  smaller than 3 samples for 2D or 4 samples for 3D.
     */
    private void internalSetSourceQualityScores(final double[] sourceQualityScores) {
        if (sourceQualityScores == null ||
                sourceQualityScores.length < getMinRequiredSources()) {
            throw new IllegalArgumentException();
        }

        this.sourceQualityScores = sourceQualityScores;
    }

    /**
     * Sets quality scores corresponding to each provided reading within provided
     * fingerprint.
     * This method is used internally and does not check whether instance is locked
     * or not.
     *
     * @param fingerprintReadingsQualityScores quality scores to be set.
     * @throws IllegalArgumentException if provided quality scores length is smaller
     *                                  than 3 samples for 2D or 4 samples for 3D.
     */
    private void internalSetFingerprintReadingsQualityScores(final double[] fingerprintReadingsQualityScores) {
        if (fingerprintReadingsQualityScores == null
                || fingerprintReadingsQualityScores.length < getMinRequiredSources()) {
            throw new IllegalArgumentException();
        }

        this.fingerprintReadingsQualityScores = fingerprintReadingsQualityScores;
    }

    /**
     * Creates a ranging reading from a ranging and RSSI reading.
     *
     * @param reading input reading to convert from.
     * @return a ranging reading containing only the ranging data of input reading.
     */
    private RangingReading<RadioSource> createRangingReading(
            final RangingAndRssiReading<? extends RadioSource> reading) {
        return new RangingReading<>(reading.getSource(), reading.getDistance(), reading.getDistanceStandardDeviation(),
                reading.getNumAttemptedMeasurements(), reading.getNumSuccessfulMeasurements());
    }

    /**
     * Creates an RSSI reading from a ranging and RSSI reading.
     *
     * @param reading input reading to convert from.
     * @return an RSSI reading containing only the RSSI data of input reading.
     */
    private RssiReading<RadioSource> createRssiReading(final RangingAndRssiReading<? extends RadioSource> reading) {
        return new RssiReading<>(reading.getSource(), reading.getRssi(), reading.getRssiStandardDeviation());
    }

    /**
     * Checks readings within provided fingerprint to determine the amount of available
     * ranging or RSSI readings.
     *
     * @param fingerprint fingerprint to be checked.
     */
    private void checkFingerprint(
            final Fingerprint<? extends RadioSource, ? extends Reading<? extends RadioSource>> fingerprint) {
        checkReadings(fingerprint != null ? fingerprint.getReadings() : null);
    }

    /**
     * Checks number of available ranging readings and number of available RSSI
     * readings. Also determines whether position must be estimated using ranging
     * data or RSSI data.
     *
     * @param readings readings to be checked.
     */
    private void checkReadings(final List<? extends Reading<?>> readings) {
        numRssiReadings = 0;
        numRangingReadings = 0;
        rangingEstimatorAvailable = rssiEstimatorAvailable = false;

        if (readings == null) {
            return;
        }

        for (final var reading : readings) {
            if (reading instanceof RangingReading) {
                numRangingReadings++;
            } else if (reading instanceof RssiReading) {
                numRssiReadings++;
            } else if (reading instanceof RangingAndRssiReading) {
                numRangingReadings++;
                numRssiReadings++;
            }
        }

        final var min = getMinRequiredSources();
        rangingEstimatorAvailable = numRangingReadings >= min;
        rssiEstimatorAvailable = numRssiReadings >= min;
    }

    /**
     * Base builder of {@link SequentialRobustMixedPositionEstimator} instances. It only stores the provided
     * values; {@link #build()} creates the estimator with its default values and then calls the setters of the provided
     * values in a fixed order, so that the order of the calls to the builder does not change the result.
     *
     * @param <P> a {@link Point} type.
     * @param <E> type of estimator being built.
     * @param <B> type of builder.
     */
    public abstract static class Builder<P extends Point<?>,
            E extends SequentialRobustMixedPositionEstimator<P>,
            B extends Builder<P, E, B>> {

        /**
         * Calls to setters of the provided values, iterated in the order in which they must be made.
         */
        private final Map<Setting, BuilderSetting<E>> settings = new EnumMap<>(Setting.class);

        /**
         * Constructor.
         */
        Builder() {
        }

        /**
         * Sets robust method used for position estimation on ranging data.
         *
         * @param rangingRobustMethod robust method for ranging data.
         * @return this builder.
         */
        public B rangingRobustMethod(final RobustEstimatorMethod rangingRobustMethod) {
            return set(Setting.RANGING_ROBUST_METHOD,
                    estimator -> estimator.setRangingRobustMethod(rangingRobustMethod));
        }

        /**
         * Sets robust method used for position estimation on RSSI data.
         *
         * @param rssiRobustMethod robust method for RSSI data.
         * @return this builder.
         */
        public B rssiRobustMethod(final RobustEstimatorMethod rssiRobustMethod) {
            return set(Setting.RSSI_ROBUST_METHOD, estimator -> estimator.setRssiRobustMethod(rssiRobustMethod));
        }

        /**
         * Sets located radio sources used for lateration.
         *
         * @param sources located radio sources.
         * @return this builder.
         */
        public B sources(final List<? extends RadioSourceLocated<P>> sources) {
            return set(Setting.SOURCES, estimator -> estimator.setSources(sources));
        }

        /**
         * Sets fingerprint containing readings at an unknown location.
         *
         * @param fingerprint fingerprint containing readings at an unknown location.
         * @return this builder.
         */
        public B fingerprint(
                final Fingerprint<? extends RadioSource, ? extends Reading<? extends RadioSource>> fingerprint) {
            return set(Setting.FINGERPRINT, estimator -> estimator.setFingerprint(fingerprint));
        }

        /**
         * Sets initial position to start position estimation.
         *
         * @param initialPosition initial position.
         * @return this builder.
         */
        public B initialPosition(final P initialPosition) {
            return set(Setting.INITIAL_POSITION, estimator -> estimator.setInitialPosition(initialPosition));
        }

        /**
         * Sets quality scores of the radio sources.
         *
         * @param sourceQualityScores quality scores of the radio sources.
         * @return this builder.
         */
        public B sourceQualityScores(final double[] sourceQualityScores) {
            return set(Setting.SOURCE_QUALITY_SCORES,
                    estimator -> estimator.setSourceQualityScores(sourceQualityScores));
        }

        /**
         * Sets quality scores of the fingerprint readings.
         *
         * @param fingerprintReadingsQualityScores quality scores of the fingerprint readings.
         * @return this builder.
         */
        public B fingerprintReadingsQualityScores(final double[] fingerprintReadingsQualityScores) {
            return set(Setting.FINGERPRINT_READINGS_QUALITY_SCORES,
                    estimator -> estimator.setFingerprintReadingsQualityScores(fingerprintReadingsQualityScores));
        }

        /**
         * Sets size of preliminary subsets used on ranging data.
         *
         * @param rangingPreliminarySubsetSize size of preliminary subsets for ranging data.
         * @return this builder.
         */
        public B rangingPreliminarySubsetSize(final int rangingPreliminarySubsetSize) {
            return set(Setting.RANGING_PRELIMINARY_SUBSET_SIZE,
                    estimator -> estimator.setRangingPreliminarySubsetSize(rangingPreliminarySubsetSize));
        }

        /**
         * Sets size of preliminary subsets used on RSSI data.
         *
         * @param rssiPreliminarySubsetSize size of preliminary subsets for RSSI data.
         * @return this builder.
         */
        public B rssiPreliminarySubsetSize(final int rssiPreliminarySubsetSize) {
            return set(Setting.RSSI_PRELIMINARY_SUBSET_SIZE,
                    estimator -> estimator.setRssiPreliminarySubsetSize(rssiPreliminarySubsetSize));
        }

        /**
         * Specifies whether radio source position covariance is taken into account on ranging data.
         *
         * @param rangingRadioSourcePositionCovarianceUsed true to take it into account for ranging data.
         * @return this builder.
         */
        public B rangingRadioSourcePositionCovarianceUsed(final boolean rangingRadioSourcePositionCovarianceUsed) {
            return set(Setting.RANGING_RADIO_SOURCE_POSITION_COVARIANCE_USED,
                    estimator -> estimator.setRangingRadioSourcePositionCovarianceUsed(
                            rangingRadioSourcePositionCovarianceUsed));
        }

        /**
         * Specifies whether radio source position covariance is taken into account on RSSI data.
         *
         * @param rssiRadioSourcePositionCovarianceUsed true to take it into account for RSSI data.
         * @return this builder.
         */
        public B rssiRadioSourcePositionCovarianceUsed(final boolean rssiRadioSourcePositionCovarianceUsed) {
            return set(Setting.RSSI_RADIO_SOURCE_POSITION_COVARIANCE_USED,
                    estimator -> estimator.setRssiRadioSourcePositionCovarianceUsed(
                            rssiRadioSourcePositionCovarianceUsed));
        }

        /**
         * Specifies whether ranging readings are evenly distributed among radio sources.
         *
         * @param rangingReadingsEvenlyDistributed true to distribute ranging readings evenly.
         * @return this builder.
         */
        public B rangingReadingsEvenlyDistributed(final boolean rangingReadingsEvenlyDistributed) {
            return set(Setting.RANGING_READINGS_EVENLY_DISTRIBUTED,
                    estimator -> estimator.setRangingReadingsEvenlyDistributed(rangingReadingsEvenlyDistributed));
        }

        /**
         * Specifies whether RSSI readings are evenly distributed among radio sources.
         *
         * @param rssiReadingsEvenlyDistributed true to distribute RSSI readings evenly.
         * @return this builder.
         */
        public B rssiReadingsEvenlyDistributed(final boolean rssiReadingsEvenlyDistributed) {
            return set(Setting.RSSI_READINGS_EVENLY_DISTRIBUTED,
                    estimator -> estimator.setRssiReadingsEvenlyDistributed(rssiReadingsEvenlyDistributed));
        }

        /**
         * Sets distance standard deviation used on ranging data when none can be determined.
         *
         * @param rangingFallbackDistanceStandardDeviation fallback distance standard deviation for ranging data.
         * @return this builder.
         */
        public B rangingFallbackDistanceStandardDeviation(final double rangingFallbackDistanceStandardDeviation) {
            return set(Setting.RANGING_FALLBACK_DISTANCE_STANDARD_DEVIATION,
                    estimator -> estimator.setRangingFallbackDistanceStandardDeviation(
                            rangingFallbackDistanceStandardDeviation));
        }

        /**
         * Sets distance standard deviation used on RSSI data when none can be determined.
         *
         * @param rssiFallbackDistanceStandardDeviation fallback distance standard deviation for RSSI data.
         * @return this builder.
         */
        public B rssiFallbackDistanceStandardDeviation(final double rssiFallbackDistanceStandardDeviation) {
            return set(Setting.RSSI_FALLBACK_DISTANCE_STANDARD_DEVIATION,
                    estimator -> estimator.setRssiFallbackDistanceStandardDeviation(
                            rssiFallbackDistanceStandardDeviation));
        }

        /**
         * Sets amount of progress variation before notifying a progress change.
         *
         * @param progressDelta amount of progress variation.
         * @return this builder.
         */
        public B progressDelta(final float progressDelta) {
            return set(Setting.PROGRESS_DELTA, estimator -> estimator.setProgressDelta(progressDelta));
        }

        /**
         * Sets required confidence of the estimation on ranging data.
         *
         * @param rangingConfidence confidence for ranging data, between 0.0 and 1.0.
         * @return this builder.
         */
        public B rangingConfidence(final double rangingConfidence) {
            return set(Setting.RANGING_CONFIDENCE, estimator -> estimator.setRangingConfidence(rangingConfidence));
        }

        /**
         * Sets required confidence of the estimation on RSSI data.
         *
         * @param rssiConfidence confidence for RSSI data, between 0.0 and 1.0.
         * @return this builder.
         */
        public B rssiConfidence(final double rssiConfidence) {
            return set(Setting.RSSI_CONFIDENCE, estimator -> estimator.setRssiConfidence(rssiConfidence));
        }

        /**
         * Sets maximum allowed number of iterations on ranging data.
         *
         * @param rangingMaxIterations maximum number of iterations for ranging data.
         * @return this builder.
         */
        public B rangingMaxIterations(final int rangingMaxIterations) {
            return set(Setting.RANGING_MAX_ITERATIONS,
                    estimator -> estimator.setRangingMaxIterations(rangingMaxIterations));
        }

        /**
         * Sets maximum allowed number of iterations on RSSI data.
         *
         * @param rssiMaxIterations maximum number of iterations for RSSI data.
         * @return this builder.
         */
        public B rssiMaxIterations(final int rssiMaxIterations) {
            return set(Setting.RSSI_MAX_ITERATIONS, estimator -> estimator.setRssiMaxIterations(rssiMaxIterations));
        }

        /**
         * Specifies whether the result is refined.
         *
         * @param resultRefined true to refine the result.
         * @return this builder.
         */
        public B resultRefined(final boolean resultRefined) {
            return set(Setting.RESULT_REFINED, estimator -> estimator.setResultRefined(resultRefined));
        }

        /**
         * Specifies whether covariance is kept after refining the result.
         *
         * @param covarianceKept true to keep covariance.
         * @return this builder.
         */
        public B covarianceKept(final boolean covarianceKept) {
            return set(Setting.COVARIANCE_KEPT, estimator -> estimator.setCovarianceKept(covarianceKept));
        }

        /**
         * Specifies whether a linear solver is used for preliminary solutions on ranging data.
         *
         * @param rangingLinearSolverUsed true to use a linear solver for ranging data.
         * @return this builder.
         */
        public B rangingLinearSolverUsed(final boolean rangingLinearSolverUsed) {
            return set(Setting.RANGING_LINEAR_SOLVER_USED,
                    estimator -> estimator.setRangingLinearSolverUsed(rangingLinearSolverUsed));
        }

        /**
         * Specifies whether a linear solver is used for preliminary solutions on RSSI data.
         *
         * @param rssiLinearSolverUsed true to use a linear solver for RSSI data.
         * @return this builder.
         */
        public B rssiLinearSolverUsed(final boolean rssiLinearSolverUsed) {
            return set(Setting.RSSI_LINEAR_SOLVER_USED,
                    estimator -> estimator.setRssiLinearSolverUsed(rssiLinearSolverUsed));
        }

        /**
         * Specifies whether the linear solver used on ranging data is homogeneous.
         *
         * @param rangingHomogeneousLinearSolverUsed true to use an homogeneous linear solver for ranging data.
         * @return this builder.
         */
        public B rangingHomogeneousLinearSolverUsed(final boolean rangingHomogeneousLinearSolverUsed) {
            return set(Setting.RANGING_HOMOGENEOUS_LINEAR_SOLVER_USED,
                    estimator -> estimator.setRangingHomogeneousLinearSolverUsed(rangingHomogeneousLinearSolverUsed));
        }

        /**
         * Specifies whether the linear solver used on RSSI data is homogeneous.
         *
         * @param rssiHomogeneousLinearSolverUsed true to use an homogeneous linear solver for RSSI data.
         * @return this builder.
         */
        public B rssiHomogeneousLinearSolverUsed(final boolean rssiHomogeneousLinearSolverUsed) {
            return set(Setting.RSSI_HOMOGENEOUS_LINEAR_SOLVER_USED,
                    estimator -> estimator.setRssiHomogeneousLinearSolverUsed(rssiHomogeneousLinearSolverUsed));
        }

        /**
         * Specifies whether preliminary solutions are refined on ranging data.
         *
         * @param rangingPreliminarySolutionRefined true to refine preliminary solutions for ranging data.
         * @return this builder.
         */
        public B rangingPreliminarySolutionRefined(final boolean rangingPreliminarySolutionRefined) {
            return set(Setting.RANGING_PRELIMINARY_SOLUTION_REFINED,
                    estimator -> estimator.setRangingPreliminarySolutionRefined(rangingPreliminarySolutionRefined));
        }

        /**
         * Specifies whether preliminary solutions are refined on RSSI data.
         *
         * @param rssiPreliminarySolutionRefined true to refine preliminary solutions for RSSI data.
         * @return this builder.
         */
        public B rssiPreliminarySolutionRefined(final boolean rssiPreliminarySolutionRefined) {
            return set(Setting.RSSI_PRELIMINARY_SOLUTION_REFINED,
                    estimator -> estimator.setRssiPreliminarySolutionRefined(rssiPreliminarySolutionRefined));
        }

        /**
         * Sets threshold to determine whether ranging samples are inliers.
         *
         * @param rangingThreshold threshold for ranging data, or null to use the default one.
         * @return this builder.
         */
        public B rangingThreshold(final Double rangingThreshold) {
            return set(Setting.RANGING_THRESHOLD, estimator -> estimator.setRangingThreshold(rangingThreshold));
        }

        /**
         * Sets threshold to determine whether RSSI samples are inliers.
         *
         * @param rssiThreshold threshold for RSSI data, or null to use the default one.
         * @return this builder.
         */
        public B rssiThreshold(final Double rssiThreshold) {
            return set(Setting.RSSI_THRESHOLD, estimator -> estimator.setRssiThreshold(rssiThreshold));
        }

        /**
         * Sets listener to be notified of events raised by the built estimator.
         *
         * @param listener listener to be notified of events.
         * @return this builder.
         */
        public B listener(final SequentialRobustMixedPositionEstimatorListener<P> listener) {
            return set(Setting.LISTENER, estimator -> estimator.setListener(listener));
        }

        /**
         * Builds a new estimator with the values provided to this builder. Values which have not been provided
         * keep their defaults. It can be called more than once, returning a new instance each time.
         *
         * @return a new estimator.
         * @throws IllegalArgumentException if any of the provided values is rejected by the estimator: located
         *                                  radio sources which are null or fewer than required, a null
         *                                  fingerprint, preliminary subset sizes smaller than the required number
         *                                  of sources, or a progress delta, confidences, maximum numbers of
         *                                  iterations or quality scores out of range.
         */
        public E build() {
            final var estimator = create();
            try {
                for (final var setting : settings.values()) {
                    setting.applyTo(estimator);
                }
            } catch (final LockedException ignored) {
                // never happens
            }
            return estimator;
        }

        /**
         * Gets this builder.
         *
         * @return this builder.
         */
        abstract B self();

        /**
         * Creates an estimator with default values.
         *
         * @return a new estimator.
         */
        abstract E create();

        /**
         * Stores the call to a setter, replacing any previous one for the same setting.
         *
         * @param setting setting being provided.
         * @param call    call to the setter.
         * @return this builder.
         */
        private B set(final Setting setting, final BuilderSetting<E> call) {
            settings.put(setting, call);
            return self();
        }

        /**
         * Settings of the estimator, declared in the order in which their setters must be called.
         */
        private enum Setting {
            /**
             * Setting of rangingRobustMethod.
             */
            RANGING_ROBUST_METHOD,
            /**
             * Setting of rssiRobustMethod.
             */
            RSSI_ROBUST_METHOD,
            /**
             * Setting of sources.
             */
            SOURCES,
            /**
             * Setting of fingerprint.
             */
            FINGERPRINT,
            /**
             * Setting of initialPosition.
             */
            INITIAL_POSITION,
            /**
             * Setting of sourceQualityScores.
             */
            SOURCE_QUALITY_SCORES,
            /**
             * Setting of fingerprintReadingsQualityScores.
             */
            FINGERPRINT_READINGS_QUALITY_SCORES,
            /**
             * Setting of rangingPreliminarySubsetSize.
             */
            RANGING_PRELIMINARY_SUBSET_SIZE,
            /**
             * Setting of rssiPreliminarySubsetSize.
             */
            RSSI_PRELIMINARY_SUBSET_SIZE,
            /**
             * Setting of rangingRadioSourcePositionCovarianceUsed.
             */
            RANGING_RADIO_SOURCE_POSITION_COVARIANCE_USED,
            /**
             * Setting of rssiRadioSourcePositionCovarianceUsed.
             */
            RSSI_RADIO_SOURCE_POSITION_COVARIANCE_USED,
            /**
             * Setting of rangingReadingsEvenlyDistributed.
             */
            RANGING_READINGS_EVENLY_DISTRIBUTED,
            /**
             * Setting of rssiReadingsEvenlyDistributed.
             */
            RSSI_READINGS_EVENLY_DISTRIBUTED,
            /**
             * Setting of rangingFallbackDistanceStandardDeviation.
             */
            RANGING_FALLBACK_DISTANCE_STANDARD_DEVIATION,
            /**
             * Setting of rssiFallbackDistanceStandardDeviation.
             */
            RSSI_FALLBACK_DISTANCE_STANDARD_DEVIATION,
            /**
             * Setting of progressDelta.
             */
            PROGRESS_DELTA,
            /**
             * Setting of rangingConfidence.
             */
            RANGING_CONFIDENCE,
            /**
             * Setting of rssiConfidence.
             */
            RSSI_CONFIDENCE,
            /**
             * Setting of rangingMaxIterations.
             */
            RANGING_MAX_ITERATIONS,
            /**
             * Setting of rssiMaxIterations.
             */
            RSSI_MAX_ITERATIONS,
            /**
             * Setting of resultRefined.
             */
            RESULT_REFINED,
            /**
             * Setting of covarianceKept.
             */
            COVARIANCE_KEPT,
            /**
             * Setting of rangingLinearSolverUsed.
             */
            RANGING_LINEAR_SOLVER_USED,
            /**
             * Setting of rssiLinearSolverUsed.
             */
            RSSI_LINEAR_SOLVER_USED,
            /**
             * Setting of rangingHomogeneousLinearSolverUsed.
             */
            RANGING_HOMOGENEOUS_LINEAR_SOLVER_USED,
            /**
             * Setting of rssiHomogeneousLinearSolverUsed.
             */
            RSSI_HOMOGENEOUS_LINEAR_SOLVER_USED,
            /**
             * Setting of rangingPreliminarySolutionRefined.
             */
            RANGING_PRELIMINARY_SOLUTION_REFINED,
            /**
             * Setting of rssiPreliminarySolutionRefined.
             */
            RSSI_PRELIMINARY_SOLUTION_REFINED,
            /**
             * Setting of rangingThreshold.
             */
            RANGING_THRESHOLD,
            /**
             * Setting of rssiThreshold.
             */
            RSSI_THRESHOLD,
            /**
             * Setting of listener.
             */
            LISTENER
        }
    }
}
