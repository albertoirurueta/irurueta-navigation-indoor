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
import com.irurueta.geometry.Point3D;

/**
 * Contains a 3D located reading associated to a given radio source (e.g. Wi-Fi access point
 * or bluetooth beacon) containing signal strength and distance to associated access point.
 *
 * @param <S> a {@link RadioSource} type.
 */
public class RangingAndRssiReadingLocated3D<S extends RadioSource> extends RangingAndRssiReadingLocated<S, Point3D> {

    /**
     * Version of the serialized form of this class.
     */
    private static final long serialVersionUID = -8868330027302722785L;

    /**
     * Constructor.
     *
     * @param source   radio source associated to this reading.
     * @param distance distance in meters to the radio source.
     * @param rssi     received signal strength indicator in dBm.
     * @param position position where reading was made.
     * @throws IllegalArgumentException if radio source data is null, distance is negative
     *                                  or position is null.
     */
    public RangingAndRssiReadingLocated3D(
            final S source, final double distance, final double rssi, final Point3D position) {
        super(source, distance, rssi, position);
    }

    /**
     * Constructor.
     *
     * @param source                    radio source associated to this reading.
     * @param distance                  distance in meters to the radio source.
     * @param rssi                      received signal strength indicator in dBm.
     * @param position                  position where reading was made.
     * @param distanceStandardDeviation standard deviation of distance, if available.
     * @param rssiStandardDeviation     standard deviation of RSSI value.
     * @param positionCovariance        covariance of inhomogeneous coordinates of
     *                                  current position (if available).
     * @param numAttemptedMeasurements  number of attempted measurements used in the RTT exchange.
     * @param numSuccessfulMeasurements number of successful measurements used to calculate the
     *                                  distance and standard deviation.
     * @throws IllegalArgumentException if radio source data is null, distance is negative,
     *                                  position is null, any of the standard deviations is zero or negative,
     *                                  position covariance has wrong size, number of attempted
     *                                  measures is less than 1 or number of successful measures is negative.
     */
    public RangingAndRssiReadingLocated3D(
            final S source, final double distance, final double rssi, final Point3D position,
            final Double distanceStandardDeviation, final Double rssiStandardDeviation, final Matrix positionCovariance,
            final int numAttemptedMeasurements, final int numSuccessfulMeasurements) {
        super(source, distance, rssi, position, distanceStandardDeviation, rssiStandardDeviation, positionCovariance,
                numAttemptedMeasurements, numSuccessfulMeasurements);
    }

    /**
     * Empty constructor.
     */
    protected RangingAndRssiReadingLocated3D() {
        super();
    }

    /**
     * Creates a builder of {@link RangingAndRssiReadingLocated3D} instances.
     * <p>
     * Code that runs once per measurement should use the shortest constructor instead, which does not require
     * allocating a builder.
     * <p>
     * Static methods are inherited, so {@link RangingAndRssiReading#builder(RadioSource, double, double)}
     * is also reachable through this class. Calling it with fewer arguments than this method compiles, but
     * builds a {@link RangingAndRssiReading} instead of an instance of this class.
     *
     * @param <S>      a {@link RadioSource} type.
     * @param source   radio source associated to the reading.
     * @param distance distance in meters to the radio source.
     * @param rssi     received signal strength indicator in dBm.
     * @param position position where reading was made.
     * @return a new builder.
     */
    public static <S extends RadioSource> Builder<S> builder(
            final S source, final double distance, final double rssi, final Point3D position) {
        return new Builder<>(source, distance, rssi, position);
    }

    /**
     * Builder of {@link RangingAndRssiReadingLocated3D} instances.
     * <p>
     * Code that runs once per measurement should use the shortest constructor instead, which does not require
     * allocating a builder.
     *
     * @param <S> a {@link RadioSource} type.
     */
    public static final class Builder<S extends RadioSource>
            extends AbstractLocatedBuilder<S, Point3D, RangingAndRssiReadingLocated3D<S>, Builder<S>> {

        /**
         * Constructor.
         *
         * @param source   radio source associated to the reading.
         * @param distance distance in meters to the radio source.
         * @param rssi     received signal strength indicator in dBm.
         * @param position position where reading was made.
         */
        private Builder(final S source, final double distance, final double rssi, final Point3D position) {
            super(source, distance, rssi, position);
        }

        /**
         * Creates a new {@link RangingAndRssiReadingLocated3D} using the values held by this builder.
         *
         * @return a new reading.
         * @throws IllegalArgumentException if any of the values is invalid.
         */
        @Override
        public RangingAndRssiReadingLocated3D<S> build() {
            return new RangingAndRssiReadingLocated3D<>(getSource(), getDistance(), getRssi(), getPosition(),
                    getDistanceStandardDeviation(), getRssiStandardDeviation(), getPositionCovariance(),
                    getNumAttemptedMeasurements(), getNumSuccessfulMeasurements());
        }

        /**
         * Returns this builder.
         *
         * @return this builder.
         */
        @Override
        Builder<S> self() {
            return this;
        }
    }
}
