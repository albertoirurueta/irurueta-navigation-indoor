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

import com.irurueta.geometry.Point;
import com.irurueta.navigation.LockedException;
import com.irurueta.navigation.NotReadyException;
import com.irurueta.navigation.indoor.Fingerprint;
import com.irurueta.navigation.indoor.RadioSource;
import com.irurueta.navigation.indoor.RadioSourceLocated;
import com.irurueta.navigation.indoor.Reading;

import java.util.List;

/**
 * Base class for position estimators using located radio sources and their readings at
 * an unknown location (i.e. a non located fingerprint).
 * These kind of estimators can be used to determine the position of a given device by
 * getting readings at an unknown location of different radio sources whose locations
 * are known.
 *
 * @param <P> a {@link Point} type.
 * @param <R> a {@link Reading} type.
 * @param <L> a {@link PositionEstimatorListener} type.
 */
public abstract class PositionEstimator<P extends Point<?>,
        R extends Reading<? extends RadioSource>,
        L extends PositionEstimatorListener<? extends PositionEstimator<?, ?, ?>>> {

    /**
     * Located radio sources used for lateration.
     */
    protected List<? extends RadioSourceLocated<P>> sources;

    /**
     * Fingerprint containing readings at an unknown location for provided located radio sources.
     */
    protected Fingerprint<? extends RadioSource, ? extends R> fingerprint;

    /**
     * Listener to be notified of events raised by this instance.
     */
    protected L listener;

    /**
     * Estimated inhomogeneous position coordinates.
     */
    protected double[] estimatedPositionCoordinates;

    /**
     * Constructor.
     */
    protected PositionEstimator() {
    }

    /**
     * Constructor.
     *
     * @param listener listener in charge of handling events.
     */
    protected PositionEstimator(final L listener) {
        this.listener = listener;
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
     * @throws IllegalArgumentException if provided value is null or the number of provided
     *                                  sources is less than the required minimum.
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
     * Sets fingerprint containing readings at an unknown location for provided located
     * radio sources.
     *
     * @param fingerprint fingerprint containing readings at an unknown location for
     *                    provided located radio sources.
     * @throws LockedException          if estimator is locked.
     * @throws IllegalArgumentException if provided value is null.
     */
    public void setFingerprint(final Fingerprint<? extends RadioSource, ? extends R> fingerprint)
            throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }

        internalSetFingerprint(fingerprint);
    }

    /**
     * Gets listener to be notified of events raised by this instance.
     *
     * @return listener to be notified of events raised by this instance.
     */
    public L getListener() {
        return listener;
    }

    /**
     * Sets listener to be notified of events raised by this instance.
     *
     * @param listener listener to be notified of events raised by this instance.
     * @throws LockedException if estimator is locked.
     */
    public void setListener(final L listener) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        this.listener = listener;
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
     * Gets estimated position.
     *
     * @return estimated position.
     */
    public abstract P getEstimatedPosition();

    /**
     * Gets estimated position and stores result into provided instance.
     *
     * @param estimatedPosition instance where estimated position will be stored.
     */
    public void getEstimatedPosition(final P estimatedPosition) {
        if (estimatedPositionCoordinates != null) {
            for (var i = 0; i < estimatedPositionCoordinates.length; i++) {
                estimatedPosition.setInhomogeneousCoordinate(i, estimatedPositionCoordinates[i]);
            }
        }
    }

    /**
     * Gets minimum required number of located radio sources to perform lateration.
     *
     * @return minimum required number of located radio sources to perform
     * lateration.
     */
    public abstract int getMinRequiredSources();

    /**
     * Indicates whether estimator is ready to find a solution.
     *
     * @return true if estimator is ready, false otherwise.
     */
    public abstract boolean isReady();

    /**
     * Returns boolean indicating whether this estimator is locked because an
     * estimation is already in progress.
     *
     * @return true if estimator is locked, false otherwise.
     */
    public abstract boolean isLocked();

    /**
     * Estimates position based on provided located radio sources and readings of such
     * radio sources at an unknown location.
     *
     * @throws LockedException             if estimator is locked.
     * @throws NotReadyException           if estimator is not ready.
     * @throws PositionEstimationException if estimation fails for some other reason.
     */
    public abstract void estimate() throws LockedException, NotReadyException, PositionEstimationException;

    /**
     * Gets known positions of radio sources used internally to solve lateration.
     *
     * @return known positions used internally.
     */
    public abstract P[] getPositions();

    /**
     * Gets Euclidean distances from known located radio sources to
     * the location of provided readings in a fingerprint.
     * Distance values are used internally to solve lateration.
     *
     * @return Euclidean distances used internally.
     */
    public abstract double[] getDistances();

    /**
     * Internally sets located radio sources used for lateration.
     *
     * @param sources located radio sources used for lateration.
     * @throws IllegalArgumentException if provided value is null or the number of
     *                                  provided sources is less than the required
     *                                  minimum.
     */
    @SuppressWarnings("Duplicates")
    protected void internalSetSources(final List<? extends RadioSourceLocated<P>> sources) {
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
    protected void internalSetFingerprint(final Fingerprint<? extends RadioSource, ? extends R> fingerprint) {
        if (fingerprint == null) {
            throw new IllegalArgumentException();
        }

        this.fingerprint = fingerprint;
    }

    /**
     * Base builder of position estimators. It only stores the provided values; {@link #build()} creates the
     * estimator with its default values and then calls the setters of the provided values in a fixed order, so
     * that the order of the calls to the builder does not change the result.
     *
     * @param <P> a {@link Point} type.
     * @param <R> a {@link Reading} type.
     * @param <L> a {@link PositionEstimatorListener} type.
     * @param <E> type of estimator being built.
     * @param <B> type of builder.
     */
    public abstract static class Builder<P extends Point<?>,
            R extends Reading<? extends RadioSource>,
            L extends PositionEstimatorListener<? extends PositionEstimator<?, ?, ?>>,
            E extends PositionEstimator<P, R, L>,
            B extends Builder<P, R, L, E, B>> {

        /**
         * Sets located radio sources, or null if not provided.
         */
        private BuilderSetting<E> sources;

        /**
         * Sets the fingerprint, or null if not provided.
         */
        private BuilderSetting<E> fingerprint;

        /**
         * Sets the listener, or null if not provided.
         */
        private BuilderSetting<E> listener;

        /**
         * Constructor.
         */
        Builder() {
        }

        /**
         * Sets located radio sources used for lateration.
         *
         * @param sources located radio sources used for lateration.
         * @return this builder.
         */
        public B sources(final List<? extends RadioSourceLocated<P>> sources) {
            this.sources = estimator -> estimator.setSources(sources);
            return self();
        }

        /**
         * Sets fingerprint containing readings at an unknown location for provided located radio sources.
         *
         * @param fingerprint fingerprint containing readings at an unknown location.
         * @return this builder.
         */
        public B fingerprint(final Fingerprint<? extends RadioSource, ? extends R> fingerprint) {
            this.fingerprint = estimator -> estimator.setFingerprint(fingerprint);
            return self();
        }

        /**
         * Sets listener to be notified of events raised by the built estimator.
         *
         * @param listener listener to be notified of events.
         * @return this builder.
         */
        public B listener(final L listener) {
            this.listener = estimator -> estimator.setListener(listener);
            return self();
        }

        /**
         * Builds a new estimator with the values provided to this builder. Values which have not been provided
         * keep their defaults. It can be called more than once, returning a new instance each time.
         *
         * @return a new estimator.
         * @throws IllegalArgumentException if any of the provided values is rejected by the estimator: located
         *                                  radio sources which are null or fewer than required, or a null
         *                                  fingerprint.
         */
        public E build() {
            final var estimator = create();
            try {
                applySettingsBeforeInputs(estimator);
                apply(sources, estimator);
                apply(fingerprint, estimator);
                apply(listener, estimator);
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
         * Sets on the estimator the provided values which affect how sources and fingerprint are processed, and
         * therefore must be set before them.
         *
         * @param estimator estimator being built.
         * @throws LockedException if estimator is locked, which cannot happen on a new instance.
         */
        void applySettingsBeforeInputs(final E estimator) throws LockedException {
            // there are no such settings by default
        }

        /**
         * Calls the setter of a value, if it has been provided.
         *
         * @param setting   stored call to the setter, or null if the value has not been provided.
         * @param estimator estimator being built.
         * @param <E>       type of estimator.
         * @throws LockedException if estimator is locked, which cannot happen on a new instance.
         */
        private static <E> void apply(final BuilderSetting<E> setting, final E estimator) throws LockedException {
            if (setting != null) {
                setting.applyTo(estimator);
            }
        }
    }
}
