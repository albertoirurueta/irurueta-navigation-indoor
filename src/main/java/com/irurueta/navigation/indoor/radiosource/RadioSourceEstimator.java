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

import java.util.EnumMap;
import java.util.List;
import java.util.Map;

/**
 * Estimates a radio source. Usually this implies at least the estimation of
 * the radio source location, however, implementations of this class might
 * estimate additional parameters.
 *
 * @param <P> a {@link Point} type.
 * @param <R> a {@link ReadingLocated} type.
 * @param <L> a {@link RadioSourceEstimatorListener} type.
 */
public abstract class RadioSourceEstimator<P extends Point<?>, R extends ReadingLocated<P>,
        L extends RadioSourceEstimatorListener<? extends RadioSourceEstimator<?, ?, ?>>> {

    /**
     * Estimated position.
     */
    protected double[] estimatedPositionCoordinates;

    /**
     * Covariance of estimated parameters (position, transmitted power and path-loss exponent).
     * Size of this matrix will depend on which parameters estimation is enabled.
     */
    protected Matrix estimatedCovariance;

    /**
     * Covariance of estimated position.
     * Size of this matrix will depend on the number of dimensions
     * of estimated position (either 2 or 3).
     * This value will only be available when position estimation is enabled.
     */
    protected Matrix estimatedPositionCovariance;


    /**
     * Located signal readings belonging to the same radio source to be estimated.
     */
    protected List<? extends R> readings;

    /**
     * Indicates whether estimator is locked during estimation.
     */
    protected boolean locked;

    /**
     * Listener in charge of attending events raised by this instance.
     */
    protected L listener;

    /**
     * Constructor.
     */
    protected RadioSourceEstimator() {
    }

    /**
     * Constructor.
     * Sets located radio signal readings belonging to the same radio source.
     *
     * @param readings radio signal readings belonging to the same
     *                 radio source.
     * @throws IllegalArgumentException if readings are not valid.
     */
    protected RadioSourceEstimator(final List<? extends R> readings) {
        internalSetReadings(readings);
    }

    /**
     * Constructor.
     *
     * @param listener listener in charge of attending events raised by this instance.
     */
    protected RadioSourceEstimator(final L listener) {
        this.listener = listener;
    }

    /**
     * Constructor.
     * Sets radio signal readings belonging to the same radio source.
     *
     * @param readings radio signal readings belonging to the same radio source.
     * @param listener listener in charge of attending events raised by this instance.
     * @throws IllegalArgumentException if fingerprints are not valid.
     */
    protected RadioSourceEstimator(final List<? extends R> readings, final L listener) {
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
     * Gets radio signal readings belonging to the same radio source to be estimated.
     *
     * @return radio signal readings belonging to the same radio source.
     */
    public List<R> getReadings() {
        //noinspection unchecked
        return (List<R>) readings;
    }

    /**
     * Sets radio signal readings belonging to the same radio source.
     *
     * @param readings Wi-Fi signal readings belonging to the same radio source.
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
     * Gets estimated inhomogeneous position coordinates.
     *
     * @return estimated inhomogeneous position coordinates.
     */
    public double[] getEstimatedPositionCoordinates() {
        return estimatedPositionCoordinates;
    }

    /**
     * Gets estimated position and stores result into provided instance.
     *
     * @param estimatedPosition instance where estimated position will be stored.
     */
    public void getEstimatedPosition(final P estimatedPosition) {
        if (estimatedPositionCoordinates != null) {
            for (int i = 0; i < estimatedPositionCoordinates.length; i++) {
                estimatedPosition.setInhomogeneousCoordinate(i, estimatedPositionCoordinates[i]);
            }
        }
    }

    /**
     * Gets covariance for estimated position and power.
     * Matrix contains information in the following order:
     * Top-left sub-matrix contains covariance of position,
     * then follows transmitted power variance, and finally
     * the last element contains path-loss exponent variance.
     *
     * @return covariance for estimated parameters.
     */
    public Matrix getEstimatedCovariance() {
        return estimatedCovariance;
    }

    /**
     * Gets estimated position covariance.
     * Size of this matrix will depend on the number of dimensions
     * of estimated position (either 2 or 3).
     * This value will only be available when position estimation is enabled.
     *
     * @return estimated position covariance or null.
     */
    public Matrix getEstimatedPositionCovariance() {
        return estimatedPositionCovariance;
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
     * Gets estimated radio source position.
     *
     * @return estimated radio source position.
     */
    public abstract P getEstimatedPosition();

    /**
     * Gets estimated located radio source.
     *
     * @param <S> type of located radio source.
     * @return estimated located radio source.
     */
    public abstract <S extends RadioSourceLocated<P>> S getEstimatedRadioSource();

    /**
     * Estimate radio source.
     *
     * @throws RadioSourceEstimationException if estimation fails.
     * @throws NotReadyException              if estimator is not ready.
     * @throws LockedException                if estimator is locked.
     */
    public abstract void estimate() throws RadioSourceEstimationException, NotReadyException, LockedException;

    /**
     * Internally sets radio signal readings belonging to the same radio source.
     *
     * @param readings radio signal readings belonging to the same radio source.
     * @throws IllegalArgumentException if readings are null or not enough readings
     *                                  are available.
     */
    protected void internalSetReadings(final List<? extends R> readings) {
        if (!areValidReadings(readings)) {
            throw new IllegalArgumentException();
        }

        this.readings = readings;
    }

    /**
     * Base builder of radio source estimators. It only stores the provided values; {@link #build()} creates the
     * estimator with its default values and then calls the setters of the provided values in a fixed order, so
     * that the order of the calls to the builder does not change the result: estimation flags first, then readings
     * and initial values, and finally the remaining settings and the listener.
     *
     * @param <P> a {@link Point} type.
     * @param <R> a {@link ReadingLocated} type.
     * @param <L> a listener type.
     * @param <E> type of estimator being built.
     * @param <B> type of builder.
     */
    public abstract static class Builder<P extends Point<?>,
            R extends ReadingLocated<P>,
            L extends RadioSourceEstimatorListener<? extends RadioSourceEstimator<?, ?, ?>>,
            E extends RadioSourceEstimator<P, R, L>,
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
         * Sets listener in charge of attending events raised by the estimator.
         *
         * @param listener listener.
         * @return this builder.
         */
        public B listener(final L listener) {
            return set(Setting.LISTENER, estimator -> estimator.setListener(listener));
        }

        /**
         * Builds a new estimator with the values provided to this builder. Values which have not been provided
         * keep their defaults. It can be called more than once, returning a new instance each time.
         *
         * @return a new estimator.
         * @throws IllegalArgumentException if any of the provided values is rejected by the estimator: readings
         *                                  which are null or not enough for the values to be estimated, or a
         *                                  negative initial transmitted power.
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
             * Non linear solver enabled.
             */
            NON_LINEAR_SOLVER_ENABLED,
            /**
             * Homogeneous linear solver used.
             */
            HOMOGENEOUS_LINEAR_SOLVER_USED,
            /**
             * Homogeneous ranging linear solver used.
             */
            HOMOGENEOUS_RANGING_LINEAR_SOLVER_USED,
            /**
             * Use reading position covariances.
             */
            USE_READING_POSITION_COVARIANCES,
            /**
             * Listener.
             */
            LISTENER
        }
    }
}
