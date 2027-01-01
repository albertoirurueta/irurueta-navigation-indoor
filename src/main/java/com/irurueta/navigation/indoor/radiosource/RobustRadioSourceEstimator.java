/*
 * Copyright (C) 2018 Alberto Irurueta Carro (alberto@irurueta.com)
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

import com.irurueta.algebra.Matrix;
import com.irurueta.geometry.Point;
import com.irurueta.navigation.LockedException;
import com.irurueta.navigation.NotReadyException;
import com.irurueta.navigation.indoor.RadioSourceLocated;
import com.irurueta.navigation.indoor.ReadingLocated;
import com.irurueta.numerical.robust.InliersData;
import com.irurueta.numerical.robust.RobustEstimator;
import com.irurueta.numerical.robust.RobustEstimatorException;
import com.irurueta.numerical.robust.RobustEstimatorMethod;

import java.util.EnumMap;
import java.util.List;
import java.util.Map;
import java.util.function.Consumer;
import java.util.function.Function;

/**
 * Robustly estimates a radio source. Usually this implies at least the estimation of
 * the radio source location, however, implementations of this class might estimate
 * additional parameters.
 *
 * @param <P> a {@link Point} type.
 * @param <R> a {@link ReadingLocated} type.
 * @param <L> a {@link RobustRadioSourceEstimatorListener} type.
 */
public abstract class RobustRadioSourceEstimator<P extends Point<?>, R extends ReadingLocated<P>,
        L extends RobustRadioSourceEstimatorListener<? extends RobustRadioSourceEstimator<?, ?, ?>>> {

    /**
     * Default robust estimator method when none is provided.
     */
    public static final RobustEstimatorMethod DEFAULT_ROBUST_METHOD = RobustEstimatorMethod.PROMEDS;

    /**
     * Indicates that result is refined by default using all found inliers.
     */
    public static final boolean DEFAULT_REFINE_RESULT = true;

    /**
     * Indicates that covariance is kept by default after refining result.
     */
    public static final boolean DEFAULT_KEEP_COVARIANCE = true;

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
     * Signal readings belonging to the same radio source to be estimated.
     */
    protected List<? extends R> readings;

    /**
     * Listener to be notified of events such as when estimation starts, ends or its
     * progress significantly changes.
     */
    protected L listener;

    /**
     * Estimated position.
     */
    protected P estimatedPosition;

    /**
     * Indicates if this instance is locked because estimation is being executed.
     */
    protected boolean locked;

    /**
     * Amount of progress variation before notifying a progress change during estimation.
     */
    protected float progressDelta = DEFAULT_PROGRESS_DELTA;

    /**
     * Amount of confidence expressed as a value between 0.0 and 1.0 (which is equivalent
     * to 100%). The amount of confidence indicates the probability that the estimated
     * result is correct. Usually this value will be close to 1.0, but not exactly 1.0.
     */
    protected double confidence = DEFAULT_CONFIDENCE;

    /**
     * Maximum allowed number of iterations. When the maximum number of iterations is
     * exceeded, result will not be available, however an approximate result will be
     * available for retrieval.
     */
    protected int maxIterations = DEFAULT_MAX_ITERATIONS;

    /**
     * Data related to inliers found after estimation.
     */
    protected InliersData inliersData;

    /**
     * Indicates whether result must be refined using found inliers.
     * If true, inliers will be computed and kept in any implementation regardless of the
     * settings.
     */
    protected boolean refineResult = DEFAULT_REFINE_RESULT;

    /**
     * Indicates whether covariance must be kept after refining result.
     * This setting is only taken into account if result is refined.
     */
    protected boolean keepCovariance = DEFAULT_KEEP_COVARIANCE;

    /**
     * Covariance of estimated position, power and/or path-loss exponent.
     * This is only available when result has been refined and covariance is kept.
     */
    protected Matrix covariance;

    /**
     * Covariance of estimated position.
     * Size of this matrix will depend on the number of dimensions
     * of estimated position (either 2 or 3).
     * This value will only be available when position estimation is enabled.
     */
    protected Matrix estimatedPositionCovariance;

    /**
     * Size of subsets to be checked during robust estimation.
     */
    protected int preliminarySubsetSize;

    /**
     * Constructor.
     */
    protected RobustRadioSourceEstimator() {
    }

    /**
     * Constructor.
     * Sets located radio signal readings belonging to the same radio source.
     *
     * @param readings radio signal readings belonging to the same
     *                 radio source.
     * @throws IllegalArgumentException if readings are not valid.
     */
    protected RobustRadioSourceEstimator(final List<? extends R> readings) {
        internalSetReadings(readings);
    }

    /**
     * Constructor.
     *
     * @param listener listener in charge of attending events raised by this instance.
     */
    protected RobustRadioSourceEstimator(final L listener) {
        this.listener = listener;
    }

    /**
     * Constructor.
     * Sets located radio signal readings belonging to the same radio source.
     *
     * @param readings radio signal readings belonging to the same
     *                 radio source.
     * @param listener listener in charge of attending events raised by this instance.
     * @throws IllegalArgumentException if readings are not valid.
     */
    protected RobustRadioSourceEstimator(final List<? extends R> readings, final L listener) {
        this(readings);
        this.listener = listener;
    }

    /**
     * Indicates whether estimator is locked during estimation.
     *
     * @return true if estimator is locked, false otherwise.
     */
    public boolean isLocked() {
        return locked;
    }

    /**
     * Returns amount of progress variation before notifying a progress change during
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
     * @throws IllegalArgumentException if progress delta is less than zero or greater than 1.
     * @throws LockedException          if this estimator is locked.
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
     * Returns amount of confidence expressed as a value between 0.0 and 1.0
     * (which is equivalent to 100%). The amount of confidence indicates the probability
     * that the estimated result is correct. Usually this value will be close to 1.0, but
     * not exactly 1.0.
     *
     * @return amount of confidence as a value between 0.0 and 1.0.
     */
    public double getConfidence() {
        return confidence;
    }

    /**
     * Sets amount of confidence expressed as a value between 0.0 and 1.0 (which is
     * equivalent to 100%). The amount of confidence indicates the probability that
     * the estimated result is correct. Usually this value will be close to 1.0, but
     * not exactly 1.0.
     *
     * @param confidence confidence to be set as a value between 0.0 and 1.0.
     * @throws IllegalArgumentException if provided value is not between 0.0 and 1.0.
     * @throws LockedException          if estimator is locked.
     */
    public void setConfidence(final double confidence) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        if (confidence < MIN_CONFIDENCE || confidence > MAX_CONFIDENCE) {
            throw new IllegalArgumentException();
        }
        this.confidence = confidence;
    }

    /**
     * Returns maximum allowed number of iterations. If maximum allowed number of
     * iterations is achieved without converging to a result when calling estimate(),
     * a RobustEstimatorException will be raised.
     *
     * @return maximum allowed number of iterations.
     */
    public int getMaxIterations() {
        return maxIterations;
    }

    /**
     * Sets maximum allowed number of iterations. When the maximum number of iterations
     * is exceeded, result will not be available, however an approximate result will be
     * available for retrieval.
     *
     * @param maxIterations maximum allowed number of iterations to be set.
     * @throws IllegalArgumentException if provided value is less than 1.
     * @throws LockedException          if this estimator is locked.
     */
    public void setMaxIterations(final int maxIterations) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        if (maxIterations < MIN_ITERATIONS) {
            throw new IllegalArgumentException();
        }
        this.maxIterations = maxIterations;
    }

    /**
     * Gets data related to inliers found after estimation.
     *
     * @return data related to inliers found after estimation.
     */
    public InliersData getInliersData() {
        return inliersData;
    }

    /**
     * Indicates whether result must be refined using a non-linear solver over found inliers.
     *
     * @return true to refine result, false to simply use result found by robust estimator
     * without further refining.
     */
    public boolean isResultRefined() {
        return refineResult;
    }

    /**
     * Specifies whether result must be refined using a non-linear solver over found inliers.
     *
     * @param refineResult true to refine result, false to simply use result found by robust
     *                     estimator without further refining.
     * @throws LockedException if estimator is locked.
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
     * Gets signal readings belonging to the same radio source.
     *
     * @return signal readings belonging to the same radio source.
     */
    public List<R> getReadings() {
        //noinspection unchecked
        return (List<R>) readings;
    }

    /**
     * Sets signal readings belonging to the same radio source.
     *
     * @param readings signal readings belonging to the same
     *                 radio source.
     * @throws LockedException          if estimator is locked.
     * @throws IllegalArgumentException if readings are not valid.
     */
    public void setReadings(final List<? extends R> readings) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }

        internalSetReadings(readings);
    }

    /**
     * Gets listener in charge of attending events raised by this instance.
     *
     * @return listener in charge of attending events raised by this instance.
     */
    public L getListener() {
        return listener;
    }

    /**
     * Sets listener in charge of attending events raised by this instance.
     *
     * @param listener listener in charge of attending events raised by this
     *                 instance.
     * @throws LockedException if estimator is locked.
     */
    public void setListener(final L listener) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }

        this.listener = listener;
    }

    /**
     * Returns quality scores corresponding to each pair of
     * positions and distances (i.e. sample).
     * The larger the score value the better the quality of the sample.
     * This implementation always returns null.
     * Subclasses using quality scores must implement proper behavior.
     *
     * @return quality scores corresponding to each sample.
     */
    public double[] getQualityScores() {
        return null;
    }

    /**
     * Sets quality scores corresponding to each pair of positions and
     * distances (i.e. sample).
     * The larger the score value the better the quality of the sample.
     * This implementation makes no action.
     * Subclasses using quality scores must implement proper behaviour.
     *
     * @param qualityScores quality scores corresponding to each pair of
     *                      matched points.
     * @throws IllegalArgumentException if provided quality scores length
     *                                  is smaller than minimum required samples.
     * @throws LockedException          if robust solver is locked because an
     *                                  estimation is already in progress.
     */
    public void setQualityScores(final double[] qualityScores) throws LockedException {
    }

    /**
     * Gets size of subsets to be checked during robust estimation.
     * This has to be at least {@link #getMinReadings()}
     *
     * @return size of subsets to be checked during robust estimation.
     */
    public int getPreliminarySubsetSize() {
        return preliminarySubsetSize;
    }

    /**
     * Sets size of subsets to be checked during estimation.
     * This has to be at least {@link #getMinReadings()}.
     *
     * @param preliminarySubsetSize size of subsets to be checked during robust estimation.
     * @throws LockedException          if instance is busy solving the lateration problem.
     * @throws IllegalArgumentException if provided value is less than {@link #getMinReadings()}.
     */
    public void setPreliminarySubsetSize(final int preliminarySubsetSize) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        if (preliminarySubsetSize < getMinReadings()) {
            throw new IllegalArgumentException();
        }

        this.preliminarySubsetSize = preliminarySubsetSize;
    }

    /**
     * Gets covariance for estimated position, power and path-loss.
     * Matrix contains information in the following order:
     * Top-left sub-matrix contains covariance of position,
     * then follows transmitted power variance, and finally
     * the last element contains path-loss exponent variance.
     * This is only available when result has been refined and covariance is kept.
     *
     * @return covariance for estimated position and power.
     */
    public Matrix getCovariance() {
        return covariance;
    }

    /**
     * Gets estimated position covariance.
     * Size of this matrix will depend on the number of dimensions
     * of estimated position (either 2 or 3).
     * This is only available when result has been refined and covariance is kept.
     *
     * @return estimated position covariance.
     */
    public Matrix getEstimatedPositionCovariance() {
        return estimatedPositionCovariance;
    }

    /**
     * Gets estimated position.
     *
     * @return estimated position.
     */
    public P getEstimatedPosition() {
        return estimatedPosition;
    }

    /**
     * Indicates whether readings are valid or not.
     * Readings are considered valid when there are enough readings.
     *
     * @param readings readings to be validated.
     * @return true if readings are valid, false otherwise.
     */
    public boolean areValidReadings(final List<? extends R> readings) {
        return readings != null && readings.size() >= getMinReadings();
    }

    /**
     * Indicates whether this instance is ready to start the estimation.
     *
     * @return true if this instance is ready, false otherwise.
     */
    public abstract boolean isReady();

    /**
     * Gets minimum required number of readings to estimate
     * power, position and path-loss exponent.
     * This value depends on the number of parameters to
     * be estimated, but for position only, this is 3
     * readings for 2D, and 4 readings for 3D.
     *
     * @return minimum required number of readings.
     */
    public abstract int getMinReadings();

    /**
     * Gets number of dimensions of position points.
     *
     * @return number of dimensions of position points.
     */
    public abstract int getNumberOfDimensions();

    /**
     * Robustly estimates position, transmitted power and path-loss exponent for a
     * radio source.
     *
     * @throws LockedException          if instance is busy during estimation.
     * @throws NotReadyException        if estimator is not ready.
     * @throws RobustEstimatorException if estimation fails for any reason
     *                                  (i.e. numerical instability, no solution available, etc).
     */
    public abstract void estimate() throws LockedException, NotReadyException, RobustEstimatorException;

    /**
     * Gets estimated located radio source.
     *
     * @param <S> type of located radio source.
     * @return estimated located radio source.
     */
    public abstract <S extends RadioSourceLocated<P>> S getEstimatedRadioSource();

    /**
     * Internally sets signal readings belonging to the same radio source.
     *
     * @param readings signal readings belonging to the same radio source.
     * @throws IllegalArgumentException if readings are null, not enough readings
     *                                  are available, or readings do not belong to the same access point.
     */
    protected void internalSetReadings(final List<? extends R> readings) {
        if (!areValidReadings(readings)) {
            throw new IllegalArgumentException();
        }

        this.readings = readings;
    }

    /**
     * Runs the robust estimation of a problem with the internal robust estimator of a robust method.
     *
     * @param <T>           type of the solutions of the problem.
     * @param <R>           type of the internal robust estimator.
     * @param problem       problem being solved.
     * @param factory       creates the internal robust estimator for the problem.
     * @param configuration applies the settings specific to the robust method to the internal estimator.
     * @param refine        refines the obtained solution and stores it as the result.
     * @throws LockedException          if instance is busy during estimation.
     * @throws NotReadyException        if estimator is not ready.
     * @throws RobustEstimatorException if estimation fails for any reason
     *                                  (i.e. numerical instability, no solution available, etc).
     */
    final <T, R extends RobustEstimator<T>> void estimateRobustly(
            final RobustEstimationProblem<T> problem,
            final Function<RobustEstimationProblem<T>, InnerRobustEstimator<T, R>> factory,
            final InnerConfiguration<R> configuration, final Consumer<T> refine)
            throws LockedException, NotReadyException, RobustEstimatorException {
        if (isLocked()) {
            throw new LockedException();
        }
        if (!isReady()) {
            throw new NotReadyException();
        }

        final var inner = factory.apply(problem);
        final var innerEstimator = inner.estimator();

        try {
            locked = true;

            problem.notifyStart();

            inliersData = null;
            configuration.apply(innerEstimator);
            inner.confidenceSetter().set(confidence);
            inner.maxIterationsSetter().set(maxIterations);
            innerEstimator.setProgressDelta(progressDelta);
            final var result = innerEstimator.estimate();
            inliersData = innerEstimator.getInliersData();
            refine.accept(result);

            problem.notifyEnd();

        } catch (final com.irurueta.numerical.LockedException e) {
            throw new LockedException(e);
        } catch (final com.irurueta.numerical.NotReadyException e) {
            throw new NotReadyException(e);
        } finally {
            locked = false;
        }
    }

    /**
     * Replaces the contents of a list of readings with the readings of a subset of samples.
     *
     * @param samplesIndices indices of subset samples.
     * @param result         list to be filled.
     */
    final void selectSamples(final int[] samplesIndices, final List<R> result) {
        result.clear();
        for (final var samplesIndex : samplesIndices) {
            result.add(readings.get(samplesIndex));
        }
    }

    /**
     * Replaces the contents of a list of readings with the readings considered inliers.
     *
     * @param result list to be filled.
     */
    final void selectInliers(final List<R> result) {
        final var inliers = inliersData.getInliers();
        final var nSamples = readings.size();

        result.clear();

        for (var i = 0; i < nSamples; i++) {
            if (inliers.get(i)) {
                // sample is inlier
                result.add(readings.get(i));
            }
        }
    }

    /**
     * Sets threshold to determine whether samples are inliers. It does nothing: the estimators of the robust
     * methods that support this setting override it. It is used by the builders.
     *
     * @param threshold value to be set.
     * @throws LockedException if estimator is locked.
     */
    void setThreshold(final double threshold) throws LockedException {
        // setting not supported by the robust method
    }

    /**
     * Sets threshold to stop the algorithm. It does nothing: the estimators of the robust methods that support
     * this setting override it. It is used by the builders.
     *
     * @param stopThreshold value to be set.
     * @throws LockedException if estimator is locked.
     */
    void setStopThreshold(final double stopThreshold) throws LockedException {
        // setting not supported by the robust method
    }

    /**
     * Sets whether inliers are computed and kept. It does nothing: the estimators of the robust methods that
     * support this setting override it. It is used by the builders.
     *
     * @param computeAndKeepInliers value to be set.
     * @throws LockedException if estimator is locked.
     */
    void setComputeAndKeepInliersEnabled(final boolean computeAndKeepInliers) throws LockedException {
        // setting not supported by the robust method
    }

    /**
     * Sets whether residuals are computed and kept. It does nothing: the estimators of the robust methods that
     * support this setting override it. It is used by the builders.
     *
     * @param computeAndKeepResiduals value to be set.
     * @throws LockedException if estimator is locked.
     */
    void setComputeAndKeepResidualsEnabled(final boolean computeAndKeepResiduals) throws LockedException {
        // setting not supported by the robust method
    }

    /**
     * Base builder of robust radio source estimators. It only stores the provided values; {@link #build()} creates
     * the estimator of the chosen robust method with its default values and then calls the setters of the provided
     * values in a fixed order, so that the order of the calls to the builder does not change the result:
     * estimation flags, readings and initial values, quality scores, preliminary subset size, remaining settings
     * and listener. Settings that the chosen method does not support are ignored.
     *
     * @param <P> a {@link Point} type.
     * @param <R> a {@link ReadingLocated} type.
     * @param <L> a listener type.
     * @param <E> type of estimator being built.
     * @param <B> type of builder.
     */
    public abstract static class Builder<P extends Point<?>,
            R extends ReadingLocated<P>,
            L extends RobustRadioSourceEstimatorListener<? extends RobustRadioSourceEstimator<?, ?, ?>>,
            E extends RobustRadioSourceEstimator<P, R, L>,
            B extends Builder<P, R, L, E, B>> {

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
         * Sets located readings belonging to the radio source to be estimated.
         *
         * @param readings located readings.
         * @return this builder.
         */
        public B readings(final List<? extends R> readings) {
            return set(Setting.READINGS, estimator -> estimator.setReadings(readings));
        }

        /**
         * Sets quality scores of the readings. The larger the score, the better the reading. This setting is only
         * used by PROSAC and PROMedS estimators, others ignore it. The array is not copied.
         *
         * @param qualityScores quality scores, one per reading.
         * @return this builder.
         */
        public B qualityScores(final double[] qualityScores) {
            return set(Setting.QUALITY_SCORES, estimator -> estimator.setQualityScores(qualityScores));
        }

        /**
         * Sets size of the subsets of readings used during robust estimation. When it is not provided, the minimum
         * number of readings required by the estimation flags is used.
         *
         * @param preliminarySubsetSize preliminary subset size.
         * @return this builder.
         */
        public B preliminarySubsetSize(final int preliminarySubsetSize) {
            return set(Setting.PRELIMINARY_SUBSET_SIZE,
                    estimator -> estimator.setPreliminarySubsetSize(preliminarySubsetSize));
        }

        /**
         * Sets amount of progress variation before the listener is notified.
         *
         * @param progressDelta progress delta.
         * @return this builder.
         */
        public B progressDelta(final float progressDelta) {
            return set(Setting.PROGRESS_DELTA, estimator -> estimator.setProgressDelta(progressDelta));
        }

        /**
         * Sets confidence of the robust estimation.
         *
         * @param confidence confidence, between 0.0 and 1.0.
         * @return this builder.
         */
        public B confidence(final double confidence) {
            return set(Setting.CONFIDENCE, estimator -> estimator.setConfidence(confidence));
        }

        /**
         * Sets maximum number of iterations of the robust estimation.
         *
         * @param maxIterations maximum number of iterations.
         * @return this builder.
         */
        public B maxIterations(final int maxIterations) {
            return set(Setting.MAX_ITERATIONS, estimator -> estimator.setMaxIterations(maxIterations));
        }

        /**
         * Specifies whether the result is refined using the found inliers.
         *
         * @param resultRefined true to refine the result.
         * @return this builder.
         */
        public B resultRefined(final boolean resultRefined) {
            return set(Setting.RESULT_REFINED, estimator -> estimator.setResultRefined(resultRefined));
        }

        /**
         * Specifies whether covariance of the refined result is kept.
         *
         * @param covarianceKept true to keep covariance.
         * @return this builder.
         */
        public B covarianceKept(final boolean covarianceKept) {
            return set(Setting.COVARIANCE_KEPT, estimator -> estimator.setCovarianceKept(covarianceKept));
        }

        /**
         * Sets threshold to determine whether samples are inliers. This setting is only used by RANSAC, MSAC and
         * PROSAC estimators, others ignore it.
         *
         * @param threshold threshold.
         * @return this builder.
         */
        public B threshold(final double threshold) {
            return set(Setting.THRESHOLD, estimator -> estimator.setThreshold(threshold));
        }

        /**
         * Sets threshold to stop the algorithm. This setting is only used by LMedS and PROMedS estimators, others
         * ignore it.
         *
         * @param stopThreshold stop threshold.
         * @return this builder.
         */
        public B stopThreshold(final double stopThreshold) {
            return set(Setting.STOP_THRESHOLD, estimator -> estimator.setStopThreshold(stopThreshold));
        }

        /**
         * Specifies whether inliers are computed and kept. This setting is only used by RANSAC and PROSAC
         * estimators, others ignore it.
         *
         * @param computeAndKeepInliers true to compute and keep inliers.
         * @return this builder.
         */
        public B computeAndKeepInliers(final boolean computeAndKeepInliers) {
            return set(Setting.COMPUTE_AND_KEEP_INLIERS,
                    estimator -> estimator.setComputeAndKeepInliersEnabled(computeAndKeepInliers));
        }

        /**
         * Specifies whether residuals are computed and kept. This setting is only used by RANSAC and PROSAC
         * estimators, others ignore it.
         *
         * @param computeAndKeepResiduals true to compute and keep residuals.
         * @return this builder.
         */
        public B computeAndKeepResiduals(final boolean computeAndKeepResiduals) {
            return set(Setting.COMPUTE_AND_KEEP_RESIDUALS,
                    estimator -> estimator.setComputeAndKeepResidualsEnabled(computeAndKeepResiduals));
        }

        /**
         * Sets listener in charge of attending events raised by the estimator.
         *
         * @param listener listener.
         * @return this builder.
         */
        public B listener(final L listener) {
            return set(Setting.LISTENER, estimator -> estimator.setListener(listener));
        }

        /**
         * Builds a new estimator of the chosen robust method with the values provided to this builder. Values
         * which have not been provided keep their defaults, except the preliminary subset size, which is the
         * minimum number of readings required by the estimation flags. It can be called more than once, returning
         * a new instance each time.
         *
         * @return a new estimator.
         * @throws IllegalArgumentException if any of the provided values is rejected by the estimator: readings or
         *                                  quality scores which are null or not enough for the values to be
         *                                  estimated, a preliminary subset size smaller than required, a negative
         *                                  initial transmitted power, or a progress delta, confidence, maximum
         *                                  number of iterations, threshold or stop threshold out of range.
         *                                  Settings ignored by the robust method are not validated.
         */
        public E build() {
            final var estimator = create();
            final var calls = new EnumMap<>(settings);
            // the default depends on the estimation flags, which are applied before it
            calls.putIfAbsent(Setting.PRELIMINARY_SUBSET_SIZE,
                    e -> e.setPreliminarySubsetSize(e.getMinReadings()));
            try {
                for (final var call : calls.values()) {
                    call.applyTo(estimator);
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
         * Creates an estimator of the chosen robust method with default values.
         *
         * @return a new estimator.
         */
        abstract E create();

        /**
         * Stores a call to a setter, replacing any previous call for the same value.
         *
         * @param setting value being set.
         * @param call call to the setter.
         * @return this builder.
         */
        final B set(final Setting setting, final BuilderSetting<E> call) {
            settings.put(setting, call);
            return self();
        }

        /**
         * Values that can be provided to the builder, declared in the order in which their setters must be called.
         */
        enum Setting {
            /**
             * Transmitted power estimation enabled.
             */
            TRANSMITTED_POWER_ESTIMATION_ENABLED,
            /**
             * Position estimation enabled.
             */
            POSITION_ESTIMATION_ENABLED,
            /**
             * Path loss estimation enabled.
             */
            PATH_LOSS_ESTIMATION_ENABLED,
            /**
             * Readings.
             */
            READINGS,
            /**
             * Initial position.
             */
            INITIAL_POSITION,
            /**
             * Initial transmitted power.
             */
            INITIAL_TRANSMITTED_POWER,
            /**
             * Initial path loss exponent.
             */
            INITIAL_PATH_LOSS_EXPONENT,
            /**
             * Quality scores.
             */
            QUALITY_SCORES,
            /**
             * Preliminary subset size.
             */
            PRELIMINARY_SUBSET_SIZE,
            /**
             * Progress delta.
             */
            PROGRESS_DELTA,
            /**
             * Confidence.
             */
            CONFIDENCE,
            /**
             * Max iterations.
             */
            MAX_ITERATIONS,
            /**
             * Result refined.
             */
            RESULT_REFINED,
            /**
             * Covariance kept.
             */
            COVARIANCE_KEPT,
            /**
             * Use reading position covariances.
             */
            USE_READING_POSITION_COVARIANCES,
            /**
             * Homogeneous linear solver used.
             */
            HOMOGENEOUS_LINEAR_SOLVER_USED,
            /**
             * Homogeneous ranging linear solver used.
             */
            HOMOGENEOUS_RANGING_LINEAR_SOLVER_USED,
            /**
             * Threshold.
             */
            THRESHOLD,
            /**
             * Stop threshold.
             */
            STOP_THRESHOLD,
            /**
             * Compute and keep inliers.
             */
            COMPUTE_AND_KEEP_INLIERS,
            /**
             * Compute and keep residuals.
             */
            COMPUTE_AND_KEEP_RESIDUALS,
            /**
             * Listener.
             */
            LISTENER
        }
    }

    /**
     * Applies settings specific to a robust method to an internal robust estimator.
     *
     * @param <R> type of the internal robust estimator.
     */
    @FunctionalInterface
    interface InnerConfiguration<R> {

        /**
         * Applies the settings.
         *
         * @param estimator internal robust estimator.
         * @throws com.irurueta.numerical.LockedException if the estimator is locked.
         */
        void apply(R estimator) throws com.irurueta.numerical.LockedException;
    }
}
