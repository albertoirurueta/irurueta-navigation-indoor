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
import com.irurueta.geometry.Point2D;

/**
 * Data related to a Wi-Fi access point with estimated transmitted power and
 * known 2D location.
 */
public class WifiAccessPointWithPowerAndLocated2D extends WifiAccessPointWithPowerAndLocated<Point2D> {

    /**
     * Version of the serialized form of this class.
     */
    private static final long serialVersionUID = -1755509576306368840L;

    /**
     * Constructor.
     *
     * @param bssid            basic service set identifier of this access point in the form of a six-byte MAC address:
     *                         xx:xx:xx:xx:xx:xx.
     * @param frequency        frequency used by this Access Point (expressed in Hz).
     * @param transmittedPower transmitted power by this access point (expressed in dBm's).
     * @param position         position where access point is located.
     * @throws IllegalArgumentException if BSSID is null or frequency is negative.
     */
    public WifiAccessPointWithPowerAndLocated2D(
            final String bssid, final double frequency, final double transmittedPower, final Point2D position) {
        super(bssid, frequency, transmittedPower, position);
    }

    /**
     * Constructor.
     *
     * @param bssid                             basic service set identifier of this access point in the form of a six-byte MAC address:
     *                                          xx:xx:xx:xx:xx:xx.
     * @param frequency                         frequency used by this Access Point (expressed in Hz).
     * @param ssid                              service set identifier (SSID) of this 802.11 network.
     * @param transmittedPower                  transmitted power by this access point (expressed in dBM's).
     * @param transmittedPowerStandardDeviation standard deviation of transmitted power value or null
     *                                          if unknown.
     * @param pathLossExponent                  path loss exponent. By default, this is 2.0.
     * @param pathLossExponentStandardDeviation standard deviation of path loss exponent or null if
     *                                          unknown.
     * @param position                          position where access point is located.
     * @param positionCovariance                covariance of inhomogeneous coordinates of current
     *                                          position (if available).
     * @throws IllegalArgumentException if either BSSID is null, frequency is negative,
     *                                  any standard deviation is negative or covariance has invalid size.
     */
    public WifiAccessPointWithPowerAndLocated2D(
            final String bssid, final double frequency, final String ssid, final double transmittedPower,
            final Double transmittedPowerStandardDeviation, final double pathLossExponent,
            final Double pathLossExponentStandardDeviation, final Point2D position, final Matrix positionCovariance) {
        super(bssid, frequency, ssid, transmittedPower, transmittedPowerStandardDeviation, pathLossExponent,
                pathLossExponentStandardDeviation, position, positionCovariance);
    }

    /**
     * Empty constructor.
     */
    protected WifiAccessPointWithPowerAndLocated2D() {
        super();
    }

    /**
     * Creates a builder of WifiAccessPointWithPowerAndLocated2D instances, holding the required values and the
     * defaults of the rest.
     * <p>
     * Static methods are inherited, so {@link WifiAccessPoint#builder(String, double)} and
     * {@link WifiAccessPointWithPower#builder(String, double, double)}
     * are also reachable through this class. Calling them with fewer arguments than this method compiles, but
     * builds a {@link WifiAccessPoint} or {@link WifiAccessPointWithPower} instead of an instance of this class.
     *
     * @param bssid            Basic Service Set Identifier of the access point.
     * @param frequency        frequency used by the access point expressed in Hz.
     * @param transmittedPower transmitted power expressed in dBm's.
     * @param position         position where the access point is located.
     * @return                 a new builder.
     */
    public static Builder builder(final String bssid, final double frequency, final double transmittedPower,
            final Point2D position) {
        return new Builder(bssid, frequency, transmittedPower, position);
    }

    /**
     * Builder of WifiAccessPointWithPowerAndLocated2D instances. Holds the values to build them, starting from their
     * default values.
     */
    public static final class Builder
            extends WifiAccessPointWithPowerAndLocated.Builder<WifiAccessPointWithPowerAndLocated2D, Point2D, Builder> {

        /**
         * Constructor.
         *
         * @param bssid            Basic Service Set Identifier of the access point.
         * @param frequency        frequency used by the access point expressed in Hz.
         * @param transmittedPower transmitted power expressed in dBm's.
         * @param position         position where the access point is located.
         */
        private Builder(final String bssid, final double frequency, final double transmittedPower,
                final Point2D position) {
            super(bssid, frequency, transmittedPower, position);
        }

        /**
         * Builds a new access point with the values held by this builder.
         *
         * @return                          a new access point.
         * @throws IllegalArgumentException if bssid or position are null, frequency or any standard deviation is
         *                                  negative, or position covariance has an invalid size.
         */
        @Override
        public WifiAccessPointWithPowerAndLocated2D build() {
            return new WifiAccessPointWithPowerAndLocated2D(getBssid(), getFrequency(), getSsid(),
                    getTransmittedPower(), getTransmittedPowerStandardDeviation(), getPathLossExponent(),
                    getPathLossExponentStandardDeviation(), getPosition(), getPositionCovariance());
        }

        /**
         * {@inheritDoc}
         */
        @Override
        protected Builder self() {
            return this;
        }
    }
}
