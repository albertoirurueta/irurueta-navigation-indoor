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

import java.io.Serializable;

/**
 * Data related to a WiFi access point.
 */
public class WifiAccessPoint implements Serializable, RadioSource {

    /**
     * Basic service set identifier of this access point in the form of a six-byte MAC address:
     * xx:xx:xx:xx:xx:xx.
     */
    private String bssid;

    /**
     * Frequency used by this Access Point (expressed in Hz).
     */
    private double frequency;

    /**
     * Service set identifier (SSID) of this 802.11 network. This value is optional.
     */
    private String ssid;

    /**
     * Constructor.
     *
     * @param bssid     basic service set identifier of this access point in the form of a six-byte MAC address:
     *                  xx:xx:xx:xx:xx:xx.
     * @param frequency frequency used by this Access Point (expressed in Hz).
     * @throws IllegalArgumentException if BSSID is null or frequency is negative.
     */
    public WifiAccessPoint(final String bssid, final double frequency) {
        if (bssid == null) {
            throw new IllegalArgumentException();
        }

        if (frequency < 0.0) {
            throw new IllegalArgumentException();
        }

        this.bssid = bssid;
        this.frequency = frequency;
    }

    /**
     * Constructor.
     *
     * @param bssid     basic service set identifier of this access point in the form of a six-byte MAC address:
     *                  xx:xx:xx:xx:xx:xx.
     * @param frequency frequency used by this Access Point (expressed in Hz).
     * @param ssid      service set identifier (SSID) of this 802.11 network.
     * @throws IllegalArgumentException if BSSID is null or frequency is negative.
     */
    public WifiAccessPoint(final String bssid, final double frequency, final String ssid) {
        this(bssid, frequency);
        this.ssid = ssid;
    }

    /**
     * Empty constructor.
     */
    protected WifiAccessPoint() {
    }

    /**
     * Creates a builder of WifiAccessPoint instances, holding the required values and the defaults of the rest.
     *
     * @param bssid     Basic Service Set Identifier of the access point.
     * @param frequency frequency used by the access point expressed in Hz.
     * @return          a new builder.
     */
    public static Builder<?, ?> builder(final String bssid, final double frequency) {
        return new DefaultBuilder(bssid, frequency);
    }

    /**
     * Gets the basic service set identifier of this access point in the form of a six-byte MAC address:
     * xx:xx:xx:xx:xx:xx.
     *
     * @return the basic service set identifier.
     */
    public String getBssid() {
        return bssid;
    }

    /**
     * Gets frequency used by this Access Point (expressed in Hz).
     *
     * @return frequency used by this Access Point (expressed in Hz).
     */
    @Override
    public double getFrequency() {
        return frequency;
    }

    /**
     * Gets service set identifier (SSID) of this 802.11 network.
     *
     * @return service set identifier (SSID).
     */
    public String getSsid() {
        return ssid;
    }

    /**
     * Indicates whether two access points are considered to be equal or not.
     * Two access points are considered equal if they have the same BSSID.
     *
     * @param obj other object to be compared.
     * @return true if both access points are considered to be equal, false otherwise.
     */
    @Override
    public boolean equals(final Object obj) {
        if (obj == null) {
            return false;
        }
        if (obj == this) {
            return true;
        }

        if (!(obj instanceof WifiAccessPoint other)) {
            return false;
        }

        return bssid.equals(other.bssid);
    }

    /**
     * Returns hashcode associated to this access point.
     *
     * @return hashcode associated to this access point.
     */
    @Override
    public int hashCode() {
        return bssid.hashCode();
    }

    /**
     * Gets radio source type, which can be either a Wi-Fi Access point or a bluetooth Beacon.
     *
     * @return radio source type.
     */
    @Override
    public RadioSourceType getType() {
        return RadioSourceType.WIFI_ACCESS_POINT;
    }

    /**
     * Builder of WifiAccessPoint instances. Holds the values to build them, starting from their default values.
     *
     * @param <T> type of the instances being built.
     * @param <B> concrete type of the builder, returned by every method to chain calls.
     */
    public abstract static class Builder<T extends WifiAccessPoint, B extends Builder<T, B>> {

        /**
         * Basic Service Set Identifier of the access point.
         */
        private final String bssid;

        /**
         * Frequency used by the access point expressed in Hz.
         */
        private final double frequency;

        /**
         * Service Set Identifier of the access point or null if unknown.
         */
        private String ssid;

        /**
         * Constructor.
         *
         * @param bssid     Basic Service Set Identifier of the access point.
         * @param frequency frequency used by the access point expressed in Hz.
         */
        protected Builder(final String bssid, final double frequency) {
            this.bssid = bssid;
            this.frequency = frequency;
        }

        /**
         * Sets Service Set Identifier of the access point or null if unknown.
         *
         * @param ssid Service Set Identifier of the access point or null if unknown.
         * @return     this builder.
         */
        public B ssid(final String ssid) {
            this.ssid = ssid;
            return self();
        }

        /**
         * Builds a new access point with the values held by this builder.
         *
         * @return                          a new access point.
         * @throws IllegalArgumentException if bssid is null or frequency is negative.
         */
        public abstract T build();

        /**
         * Gets this builder typed as its concrete type, so that calls can be chained.
         *
         * @return this builder.
         */
        protected abstract B self();

        /**
         * Gets basic Service Set Identifier of the access point.
         *
         * @return basic Service Set Identifier of the access point.
         */
        String getBssid() {
            return bssid;
        }

        /**
         * Gets frequency used by the access point expressed in Hz.
         *
         * @return frequency used by the access point expressed in Hz.
         */
        double getFrequency() {
            return frequency;
        }

        /**
         * Gets service Set Identifier of the access point or null if unknown.
         *
         * @return service Set Identifier of the access point or null if unknown.
         */
        String getSsid() {
            return ssid;
        }
    }

    /**
     * Implementation of the builder of WifiAccessPoint instances.
     */
    private static final class DefaultBuilder extends Builder<WifiAccessPoint, DefaultBuilder> {

        /**
         * Constructor.
         *
         * @param bssid     Basic Service Set Identifier of the access point.
         * @param frequency frequency used by the access point expressed in Hz.
         */
        private DefaultBuilder(final String bssid, final double frequency) {
            super(bssid, frequency);
        }

        /**
         * Builds a new access point with the values held by this builder.
         *
         * @return                          a new access point.
         * @throws IllegalArgumentException if bssid is null or frequency is negative.
         */
        @Override
        public WifiAccessPoint build() {
            return new WifiAccessPoint(getBssid(), getFrequency(), getSsid());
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
