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
 * Contains a located signal strength reading associated to a given radio source
 * (e.g. Wi-Fi access point or bluetooth beacon).
 *
 * @param <S> a {@link RadioSource} type.
 * @param <P> a {@link Point} type.
 */
public class RssiReadingLocated<S extends RadioSource, P extends Point<?>> extends RssiReading<S> implements
        ReadingLocated<P> {

    /**
     * Version of the serialized form of this class.
     */
    private static final long serialVersionUID = 4370388316657373680L;

    /**
     * Position where radio source reading was made.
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
     * @param rssi     received signal strength indicator in dBm.
     * @param position position where reading was made.
     * @throws IllegalArgumentException if either radio source data or position
     *                                  are null.
     */
    public RssiReadingLocated(final S source, final double rssi, final P position) {
        super(source, rssi);

        if (position == null) {
            throw new IllegalArgumentException();
        }

        this.position = position;
    }

    /**
     * Constructor.
     *
     * @param source                radio source associated to this reading.
     * @param rssi                  received signal strength indicator in dBm.
     * @param position              position where reading was made.
     * @param rssiStandardDeviation standard deviation of RSSI, if available.
     * @throws IllegalArgumentException if either radio source data or position
     *                                  are null.
     */
    public RssiReadingLocated(final S source, final double rssi, final P position, final Double rssiStandardDeviation) {
        super(source, rssi, rssiStandardDeviation);

        if (position == null) {
            throw new IllegalArgumentException();
        }

        this.position = position;
    }

    /**
     * Constructor.
     *
     * @param source             radio source associated to this reading.
     * @param rssi               received signal strength indicator in dBm.
     * @param position           position where reading was made.
     * @param positionCovariance covariance of inhomogeneous coordinates of
     *                           current position (if available).
     * @throws IllegalArgumentException if either radio source or position are
     *                                  null, or covariance has invalid size.
     */
    public RssiReadingLocated(final S source, final double rssi, final P position, final Matrix positionCovariance) {
        this(source, rssi, position);

        if (positionCovariance != null) {
            final var dims = position.getDimensions();
            if (positionCovariance.getRows() != dims || positionCovariance.getColumns() != dims) {
                throw new IllegalArgumentException();
            }
        }
        this.positionCovariance = positionCovariance;
    }

    /**
     * Constructor.
     *
     * @param source                radio source associated to this reading.
     * @param rssi                  received signal strength indicator in dBm.
     * @param position              position where reading was made.
     * @param rssiStandardDeviation standard deviation of RSSI, if available.
     * @param positionCovariance    covariance of inhomogeneous coordinates of
     *                              current position (if available).
     * @throws IllegalArgumentException if either radio source or position are
     *                                  null, or covariance has invalid size.
     */
    public RssiReadingLocated(
            final S source, final double rssi, final P position, final Double rssiStandardDeviation,
            final Matrix positionCovariance) {
        this(source, rssi, position, rssiStandardDeviation);

        if (positionCovariance != null) {
            final var dims = position.getDimensions();
            if (positionCovariance.getRows() != dims || positionCovariance.getColumns() != dims) {
                throw new IllegalArgumentException();
            }
        }
        this.positionCovariance = positionCovariance;
    }

    /**
     * Empty constructor.
     */
    protected RssiReadingLocated() {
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
     * Base class of the builders of located subclasses of {@link RssiReadingLocated}.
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
            T extends RssiReadingLocated<S, P>, B extends AbstractLocatedBuilder<S, P, T, B>> {

        /**
         * Radio source associated to the reading.
         */
        private final S source;

        /**
         * Received signal strength indicator in dBm.
         */
        private final double rssi;

        /**
         * Position where reading was made.
         */
        private final P position;

        /**
         * Standard deviation of RSSI, or null if not available.
         */
        private Double rssiStandardDeviation;

        /**
         * Covariance of inhomogeneous coordinates of position, or null if not available.
         */
        private Matrix positionCovariance;

        /**
         * Constructor.
         *
         * @param source   radio source associated to the reading.
         * @param rssi     received signal strength indicator in dBm.
         * @param position position where reading was made.
         */
        AbstractLocatedBuilder(final S source, final double rssi, final P position) {
            this.source = source;
            this.rssi = rssi;
            this.position = position;
        }

        /**
         * Sets standard deviation of RSSI.
         *
         * @param rssiStandardDeviation standard deviation of RSSI, or null if not available.
         * @return this builder.
         */
        public B rssiStandardDeviation(final Double rssiStandardDeviation) {
            this.rssiStandardDeviation = rssiStandardDeviation;
            return self();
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
         * Creates a new reading using the values held by this builder.
         *
         * @return a new reading.
         * @throws IllegalArgumentException if any of the values is invalid.
         */
        public abstract T build();

        /**
         * Returns this builder typed as its actual class, so that calls can be chained.
         *
         * @return this builder.
         */
        abstract B self();

        /**
         * Gets radio source associated to the reading.
         *
         * @return radio source associated to the reading.
         */
        S getSource() {
            return source;
        }

        /**
         * Gets received signal strength indicator in dBm.
         *
         * @return received signal strength indicator in dBm.
         */
        double getRssi() {
            return rssi;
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
         * Gets standard deviation of RSSI, or null if not available.
         *
         * @return standard deviation of RSSI, or null if not available.
         */
        Double getRssiStandardDeviation() {
            return rssiStandardDeviation;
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
