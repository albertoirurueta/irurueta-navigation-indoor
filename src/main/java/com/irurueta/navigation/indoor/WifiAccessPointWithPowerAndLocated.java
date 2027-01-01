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
 * Data related to a Wi-Fi access point with estimated transmitted power and
 * known location.
 *
 * @param <P> a {@link Point} type.
 */
public class WifiAccessPointWithPowerAndLocated<P extends Point<?>> extends WifiAccessPointWithPower implements
        RadioSourceWithPowerAndLocated<P> {

    /**
     * Version of the serialized form of this class.
     */
    private static final long serialVersionUID = 7755203222445779029L;

    /**
     * Position where access point is located.
     */
    private P position;

    /**
     * Covariance of inhomogeneous coordinates of current position (if available).
     */
    private Matrix positionCovariance;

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
    public WifiAccessPointWithPowerAndLocated(
            final String bssid, final double frequency, final double transmittedPower, final P position) {
        super(bssid, frequency, transmittedPower);

        if (position == null) {
            throw new IllegalArgumentException();
        }

        this.position = position;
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
    public WifiAccessPointWithPowerAndLocated(
            final String bssid, final double frequency, final String ssid, final double transmittedPower,
            final Double transmittedPowerStandardDeviation, final double pathLossExponent,
            final Double pathLossExponentStandardDeviation, final P position, final Matrix positionCovariance) {
        super(bssid, frequency, ssid, transmittedPower, transmittedPowerStandardDeviation, pathLossExponent,
                pathLossExponentStandardDeviation);

        if (position == null) {
            throw new IllegalArgumentException();
        }

        this.position = position;

        if (positionCovariance != null && (positionCovariance.getRows() != position.getDimensions()
                || positionCovariance.getColumns() != position.getDimensions())) {
            throw new IllegalArgumentException();
        }
        this.positionCovariance = positionCovariance;
    }

    /**
     * Empty constructor.
     */
    protected WifiAccessPointWithPowerAndLocated() {
        super();
    }

    /**
     * Gets position where access point is located.
     *
     * @return position where access point is located.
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
     * Builder of WifiAccessPointWithPowerAndLocated instances. Holds the values to build them, starting from their
     * default values.
     *
     * @param <T> type of the instances being built.
     * @param <P> type of the position.
     * @param <B> concrete type of the builder, returned by every method to chain calls.
     */
    public abstract static class Builder<T extends WifiAccessPointWithPowerAndLocated<P>, P extends Point<?>,
            B extends Builder<T, P, B>> extends WifiAccessPointWithPower.Builder<T, B> {

        /**
         * Position where the access point is located.
         */
        private final P position;

        /**
         * Position covariance or null if unknown.
         */
        private Matrix positionCovariance;

        /**
         * Constructor.
         *
         * @param bssid            Basic Service Set Identifier of the access point.
         * @param frequency        frequency used by the access point expressed in Hz.
         * @param transmittedPower transmitted power expressed in dBm's.
         * @param position         position where the access point is located.
         */
        protected Builder(final String bssid, final double frequency, final double transmittedPower, final P position) {
            super(bssid, frequency, transmittedPower);
            this.position = position;
        }

        /**
         * Sets position covariance or null if unknown.
         *
         * @param positionCovariance position covariance or null if unknown.
         * @return                   this builder.
         */
        public B positionCovariance(final Matrix positionCovariance) {
            this.positionCovariance = positionCovariance;
            return self();
        }

        /**
         * Gets position where the access point is located.
         *
         * @return position where the access point is located.
         */
        P getPosition() {
            return position;
        }

        /**
         * Gets position covariance or null if unknown.
         *
         * @return position covariance or null if unknown.
         */
        Matrix getPositionCovariance() {
            return positionCovariance;
        }
    }
}
