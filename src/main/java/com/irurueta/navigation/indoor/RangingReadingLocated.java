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
package com.irurueta.navigation.indoor;

import com.irurueta.algebra.Matrix;
import com.irurueta.geometry.Point;

/**
 * Contains a located ranging reading associated to a given radio source (e.g. Wi-Fi access point or
 * bluetooth beacon), indicating the distance to such access point.
 *
 * @param <S> a {@link RadioSource} type.
 * @param <P> a {@link Point} type.
 */
public class RangingReadingLocated<S extends RadioSource, P extends Point<?>> extends RangingReading<S>
        implements ReadingLocated<P> {

    /**
     * Version of the serialized form of this class.
     */
    private static final long serialVersionUID = 996881906513917101L;

    /**
     * Position where Wi-Fi reading was made.
     */
    private P position;

    /**
     * Covariance of inhomogeneous coordinates of current position
     * (if available).
     */
    private Matrix positionCovariance;

    /**
     * Constructor.
     *
     * @param source   radio source associated to this reading.
     * @param distance distance in meters to the radio source.
     * @param position position where reading was made.
     * @throws IllegalArgumentException if radio source data is null, distance is negative
     *                                  or position is null.
     */
    public RangingReadingLocated(final S source, final double distance, final P position) {
        super(source, distance);

        if (position == null) {
            throw new IllegalArgumentException();
        }

        this.position = position;
    }

    /**
     * Constructor.
     *
     * @param source                    radio source associated to this reading.
     * @param distance                  distance in meters to the radio source.
     * @param position                  position where reading was made.
     * @param distanceStandardDeviation standard deviation of distance, if available.
     * @param positionCovariance        covariance of inhomogeneous coordinates of
     *                                  current position (if available).
     * @param numAttemptedMeasurements  number of attempted measurements used in the RTT exchange.
     * @param numSuccessfulMeasurements number of successful measurements used to calculate the
     *                                  distance and standard deviation.
     * @throws IllegalArgumentException if radio source data is null, distance is negative,
     *                                  position is null, distance standard deviation is zero or negative, position
     *                                  covariance has wrong size, number of attempted measures is less than 1 or
     *                                  number of successful measures is negative.
     */
    public RangingReadingLocated(
            final S source, final double distance, final P position, final Double distanceStandardDeviation,
            final Matrix positionCovariance, final int numAttemptedMeasurements, final int numSuccessfulMeasurements) {
        super(source, distance, distanceStandardDeviation, numAttemptedMeasurements, numSuccessfulMeasurements);

        if (position == null) {
            throw new IllegalArgumentException();
        }

        if (positionCovariance != null) {
            final var dims = position.getDimensions();
            if (positionCovariance.getRows() != dims || positionCovariance.getColumns() != dims) {
                throw new IllegalArgumentException();
            }
        }

        this.position = position;
        this.positionCovariance = positionCovariance;
    }

    /**
     * Empty constructor.
     */
    protected RangingReadingLocated() {
        super();
    }

    /**
     * Gets position where reading was made.
     *
     * @return position where reading was made.
     */
    @Override
    public P getPosition() {
        return position;
    }

    /**
     * Gets covariance of inhomogeneous coordinates of current position (if available).
     *
     * @return covariance of position or null.
     */
    @Override
    public Matrix getPositionCovariance() {
        return positionCovariance;
    }

    /**
     * Base class of the builders of located subclasses of {@link RangingReadingLocated}.
     * <p>
     * Code that runs once per measurement should use the shortest constructor instead, which does not require
     * allocating a builder.
     *
     * @param <S> a {@link RadioSource} type.
     * @param <P> a {@link Point} type.
     * @param <T> type of reading being built.
     * @param <B> the actual builder type.
     */
    public abstract static class AbstractLocatedBuilder<S extends RadioSource, P extends Point<?>,
            T extends RangingReadingLocated<S, P>, B extends AbstractLocatedBuilder<S, P, T, B>>
            extends RangingReading.AbstractBuilder<S, T, B> {

        /**
         * Position where reading was made.
         */
        private final P position;

        /**
         * Covariance of inhomogeneous coordinates of position, or null if not available.
         */
        private Matrix positionCovariance;

        /**
         * Constructor.
         *
         * @param source   radio source associated to the reading.
         * @param distance distance in meters to the radio source.
         * @param position position where reading was made.
         */
        AbstractLocatedBuilder(final S source, final double distance, final P position) {
            super(source, distance);
            this.position = position;
        }

        /**
         * Sets covariance of inhomogeneous coordinates of position.
         *
         * @param positionCovariance covariance of inhomogeneous coordinates of position, or null if not
         *                           available.
         * @return this builder.
         */
        public B positionCovariance(final Matrix positionCovariance) {
            this.positionCovariance = positionCovariance;
            return self();
        }

        /**
         * Gets position where reading was made.
         *
         * @return position where reading was made.
         */
        P getPosition() {
            return position;
        }

        /**
         * Gets covariance of inhomogeneous coordinates of position, or null if not available.
         *
         * @return covariance of inhomogeneous coordinates of position, or null if not available.
         */
        Matrix getPositionCovariance() {
            return positionCovariance;
        }
    }
}
