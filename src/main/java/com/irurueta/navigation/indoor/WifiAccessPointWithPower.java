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

/**
 * Data related to a Wi-Fi access point with estimated transmitted power.
 */
public class WifiAccessPointWithPower extends WifiAccessPoint implements RadioSourceWithPower {

    /**
     * Default exponent typically used on free space for path loss propagation in
     * terms of distance. This value is used for free space environments.
     */
    public static final double DEFAULT_PATH_LOSS_EXPONENT = 2.0;

    /**
     * Version of the serialized form of this class.
     */
    private static final long serialVersionUID = 2022518220215818653L;

    /**
     * Transmitted power expressed in dBm's.
     */
    private double transmittedPower;

    /**
     * Standard deviation of transmitted power value or null if unknown.
     */
    private Double transmittedPowerStandardDeviation;

    /**
     * Exponent typically used on free space for path loss propagation in
     * terms of distance.
     * On different environments path loss exponent might have different values:
     * - Free space: 2.0
     * - Urban Area: 2.7 to 3.5
     * - Suburban Area: 3 to 5
     * - Indoor (line-of-sight): 1.6 to 1.8
     * If path loss exponent estimation is not enabled, this value will always be equal to
     * {@link #DEFAULT_PATH_LOSS_EXPONENT}
     */
    private double pathLossExponent = DEFAULT_PATH_LOSS_EXPONENT;

    /**
     * Standard deviation of path loss exponent or null if unknown.
     */
    private Double pathLossExponentStandardDeviation;

    /**
     * Constructor.
     *
     * @param bssid            basic service set identifier of this access point in the form of a six-byte MAC address:
     *                         xx:xx:xx:xx:xx:xx.
     * @param frequency        frequency used by this Access Point (expressed in Hz).
     * @param transmittedPower transmitted power by this access point (expressed in dBm's).
     * @throws IllegalArgumentException if BSSID is null or frequency is negative.
     */
    public WifiAccessPointWithPower(final String bssid, final double frequency, final double transmittedPower) {
        super(bssid, frequency);
        this.transmittedPower = transmittedPower;
    }

    /**
     * Constructor.
     *
     * @param bssid                             basic service set identifier of this access point in the form of a six-byte MAC address:
     *                                          xx:xx:xx:xx:xx:xx.
     * @param frequency                         frequency used by this Access Point (expressed in Hz).
     * @param ssid                              service set identifier (SSID) of this 802.11 network.
     * @param transmittedPower                  transmitted power by this access point (expressed in dBM's).
     * @param transmittedPowerStandardDeviation standard deviation of transmitted power value or null if
     *                                          unknown.
     * @param pathLossExponent                  path loss exponent. By default, this is 2.0.
     * @param pathLossExponentStandardDeviation standard deviation of path loss exponent or null if
     *                                          unknown.
     * @throws IllegalArgumentException if either BSSID is null, frequency is negative,
     *                                  or transmitted power standard deviation is negative.
     */
    public WifiAccessPointWithPower(
            final String bssid, final double frequency, final String ssid, final double transmittedPower,
            final Double transmittedPowerStandardDeviation, final double pathLossExponent,
            final Double pathLossExponentStandardDeviation) {
        super(bssid, frequency, ssid);
        this.transmittedPower = transmittedPower;

        if (transmittedPowerStandardDeviation != null && transmittedPowerStandardDeviation < 0.0) {
            throw new IllegalArgumentException();
        }
        this.transmittedPowerStandardDeviation = transmittedPowerStandardDeviation;
        this.pathLossExponent = pathLossExponent;

        if (pathLossExponentStandardDeviation != null && pathLossExponentStandardDeviation < 0.0) {
            throw new IllegalArgumentException();
        }
        this.pathLossExponentStandardDeviation = pathLossExponentStandardDeviation;
    }

    /**
     * Empty constructor.
     */
    protected WifiAccessPointWithPower() {
        super();
    }

    /**
     * Creates a builder of WifiAccessPointWithPower instances, holding the required values and the defaults of the
     * rest.
     * <p>
     * Static methods are inherited, so {@link WifiAccessPoint#builder(String, double)}
     * is also reachable through this class. Calling it with fewer arguments than this method compiles, but
     * builds a {@link WifiAccessPoint} instead of an instance of this class.
     *
     * @param bssid            Basic Service Set Identifier of the access point.
     * @param frequency        frequency used by the access point expressed in Hz.
     * @param transmittedPower transmitted power expressed in dBm's.
     * @return                 a new builder.
     */
    public static Builder<?, ?> builder(final String bssid, final double frequency, final double transmittedPower) {
        return new DefaultBuilder(bssid, frequency, transmittedPower);
    }

    /**
     * Gets transmitted power expressed in dBm's.
     *
     * @return transmitted power expressed in dBm's.
     */
    @Override
    public double getTransmittedPower() {
        return transmittedPower;
    }

    /**
     * Gets standard deviation of transmitted power value or null if unknown.
     *
     * @return standard deviation of transmitted power value or null if unknown.
     */
    @Override
    public Double getTransmittedPowerStandardDeviation() {
        return transmittedPowerStandardDeviation;
    }

    /**
     * Gets exponent typically used on free space for path loss propagation in
     * terms of distance.
     * On different environments path loss exponent might have different values:
     * - Free space: 2.0
     * - Urban Area: 2.7 to 3.5
     * - Suburban Area: 3 to 5
     * - Indoor (line-of-sight): 1.6 to 1.8
     * If path loss exponent estimation is not enabled, this value will always be equal to
     * {@link #DEFAULT_PATH_LOSS_EXPONENT}
     *
     * @return path loss exponent.
     */
    @Override
    public double getPathLossExponent() {
        return pathLossExponent;
    }

    /**
     * Gets standard deviation of path loss exponent or null if unknown.
     *
     * @return standard deviation of path loss exponent or null if unknown.
     */
    @Override
    public Double getPathLossExponentStandardDeviation() {
        return pathLossExponentStandardDeviation;
    }

    /**
     * Builder of WifiAccessPointWithPower instances. Holds the values to build them, starting from their default
     * values.
     *
     * @param <T> type of the instances being built.
     * @param <B> concrete type of the builder, returned by every method to chain calls.
     */
    public abstract static class Builder<T extends WifiAccessPointWithPower, B extends Builder<T, B>>
            extends WifiAccessPoint.Builder<T, B> {

        /**
         * Transmitted power expressed in dBm's.
         */
        private final double transmittedPower;

        /**
         * Standard deviation of transmitted power value or null if unknown.
         */
        private Double transmittedPowerStandardDeviation;

        /**
         * Path loss exponent.
         */
        private double pathLossExponent = DEFAULT_PATH_LOSS_EXPONENT;

        /**
         * Standard deviation of path loss exponent or null if unknown.
         */
        private Double pathLossExponentStandardDeviation;

        /**
         * Constructor.
         *
         * @param bssid            Basic Service Set Identifier of the access point.
         * @param frequency        frequency used by the access point expressed in Hz.
         * @param transmittedPower transmitted power expressed in dBm's.
         */
        protected Builder(final String bssid, final double frequency, final double transmittedPower) {
            super(bssid, frequency);
            this.transmittedPower = transmittedPower;
        }

        /**
         * Sets standard deviation of transmitted power value or null if unknown.
         *
         * @param transmittedPowerStandardDeviation standard deviation of transmitted power value or null if unknown.
         * @return                                  this builder.
         */
        public B transmittedPowerStandardDeviation(final Double transmittedPowerStandardDeviation) {
            this.transmittedPowerStandardDeviation = transmittedPowerStandardDeviation;
            return self();
        }

        /**
         * Sets path loss exponent.
         *
         * @param pathLossExponent path loss exponent.
         * @return                 this builder.
         */
        public B pathLossExponent(final double pathLossExponent) {
            this.pathLossExponent = pathLossExponent;
            return self();
        }

        /**
         * Sets standard deviation of path loss exponent or null if unknown.
         *
         * @param pathLossExponentStandardDeviation standard deviation of path loss exponent or null if unknown.
         * @return                                  this builder.
         */
        public B pathLossExponentStandardDeviation(final Double pathLossExponentStandardDeviation) {
            this.pathLossExponentStandardDeviation = pathLossExponentStandardDeviation;
            return self();
        }

        /**
         * Gets transmitted power expressed in dBm's.
         *
         * @return transmitted power expressed in dBm's.
         */
        double getTransmittedPower() {
            return transmittedPower;
        }

        /**
         * Gets standard deviation of transmitted power value or null if unknown.
         *
         * @return standard deviation of transmitted power value or null if unknown.
         */
        Double getTransmittedPowerStandardDeviation() {
            return transmittedPowerStandardDeviation;
        }

        /**
         * Gets path loss exponent.
         *
         * @return path loss exponent.
         */
        double getPathLossExponent() {
            return pathLossExponent;
        }

        /**
         * Gets standard deviation of path loss exponent or null if unknown.
         *
         * @return standard deviation of path loss exponent or null if unknown.
         */
        Double getPathLossExponentStandardDeviation() {
            return pathLossExponentStandardDeviation;
        }
    }

    /**
     * Implementation of the builder of WifiAccessPointWithPower instances.
     */
    private static final class DefaultBuilder extends Builder<WifiAccessPointWithPower, DefaultBuilder> {

        /**
         * Constructor.
         *
         * @param bssid            Basic Service Set Identifier of the access point.
         * @param frequency        frequency used by the access point expressed in Hz.
         * @param transmittedPower transmitted power expressed in dBm's.
         */
        private DefaultBuilder(final String bssid, final double frequency, final double transmittedPower) {
            super(bssid, frequency, transmittedPower);
        }

        /**
         * Builds a new access point with the values held by this builder.
         *
         * @return                          a new access point.
         * @throws IllegalArgumentException if bssid is null, or frequency or any standard deviation is negative.
         */
        @Override
        public WifiAccessPointWithPower build() {
            return new WifiAccessPointWithPower(getBssid(), getFrequency(), getSsid(), getTransmittedPower(),
                    getTransmittedPowerStandardDeviation(), getPathLossExponent(),
                    getPathLossExponentStandardDeviation());
        }

        /**
         * {@inheritDoc}
         */
        @Override
        protected DefaultBuilder self() {
            return this;
        }
    }
}
