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
 * Data related to a Wi-Fi access point whose 2D location is known.
 */
public class WifiAccessPointLocated2D extends WifiAccessPointLocated<Point2D> {

    /**
     * Version of the serialized form of this class.
     */
    private static final long serialVersionUID = 6423480493524683956L;

    /**
     * Constructor.
     *
     * @param bssid     basic service set identifier of this access point in the form of a six-byte MAC address:
     *                  xx:xx:xx:xx:xx:xx.
     * @param frequency frequency used by this Access Point (expressed in Hz).
     * @param position  position where access point is located.
     * @throws IllegalArgumentException if either BSSID or position are null or
     *                                  frequency is negative.
     */
    public WifiAccessPointLocated2D(final String bssid, final double frequency, final Point2D position) {
        super(bssid, frequency, position);
    }

    /**
     * Constructor.
     *
     * @param bssid     basic service set identifier of this access point in the form of a six-byte MAC address:
     *                  xx:xx:xx:xx:xx:xx.
     * @param frequency frequency used by this Access Point (expressed in Hz).
     * @param ssid      service set identifier (SSID) of this 802.11 network.
     * @param position  position where access point is located.
     * @throws IllegalArgumentException if either BSSID or position are null or
     *                                  frequency is negative.
     */
    public WifiAccessPointLocated2D(
            final String bssid, final double frequency, final String ssid, final Point2D position) {
        super(bssid, frequency, ssid, position);
    }

    /**
     * Constructor.
     *
     * @param bssid              basic service set identifier of this access point in the form of a six-byte MAC address:
     *                           xx:xx:xx:xx:xx:xx.
     * @param frequency          frequency used by this Access Point (expressed in Hz).
     * @param position           position where access point is located.
     * @param positionCovariance covariance of inhomogeneous coordinates of current
     *                           position (if available).
     * @throws IllegalArgumentException if either BSSID or position are null or
     *                                  frequency is negative.
     */
    public WifiAccessPointLocated2D(
            final String bssid, final double frequency, final Point2D position, final Matrix positionCovariance) {
        super(bssid, frequency, position, positionCovariance);
    }

    /**
     * Constructor.
     *
     * @param bssid              basic service set identifier of this access point in the form of a six-byte MAC address:
     *                           xx:xx:xx:xx:xx:xx.
     * @param frequency          frequency used by this Access Point (expressed in Hz).
     * @param ssid               service set identifier (SSID) of this 802.11 network.
     * @param position           position where access point is located.
     * @param positionCovariance covariance of inhomogeneous coordinates of current
     *                           position (if available).*
     * @throws IllegalArgumentException if either BSSID or position are null or
     *                                  frequency is negative.
     */
    public WifiAccessPointLocated2D(
            final String bssid, final double frequency, final String ssid, final Point2D position,
            final Matrix positionCovariance) {
        super(bssid, frequency, ssid, position, positionCovariance);
    }

    /**
     * Empty constructor.
     */
    protected WifiAccessPointLocated2D() {
        super();
    }

    /**
     * Creates a builder of WifiAccessPointLocated2D instances, holding the required values and the defaults of the
     * rest.
     * <p>
     * Static methods are inherited, so {@link WifiAccessPoint#builder(String, double)}
     * is also reachable through this class. Calling it with fewer arguments than this method compiles, but
     * builds a {@link WifiAccessPoint} instead of an instance of this class.
     *
     * @param bssid     Basic Service Set Identifier of the access point.
     * @param frequency frequency used by the access point expressed in Hz.
     * @param position  position where the access point is located.
     * @return          a new builder.
     */
    public static Builder builder(final String bssid, final double frequency, final Point2D position) {
        return new Builder(bssid, frequency, position);
    }

    /**
     * Builder of WifiAccessPointLocated2D instances. Holds the values to build them, starting from their default
     * values.
     */
    public static final class Builder
            extends WifiAccessPointLocated.Builder<WifiAccessPointLocated2D, Point2D, Builder> {

        /**
         * Constructor.
         *
         * @param bssid     Basic Service Set Identifier of the access point.
         * @param frequency frequency used by the access point expressed in Hz.
         * @param position  position where the access point is located.
         */
        private Builder(final String bssid, final double frequency, final Point2D position) {
            super(bssid, frequency, position);
        }

        /**
         * Builds a new access point with the values held by this builder.
         *
         * @return                          a new access point.
         * @throws IllegalArgumentException if bssid or position are null, frequency is negative or position
         *                                  covariance has an invalid size.
         */
        @Override
        public WifiAccessPointLocated2D build() {
            return new WifiAccessPointLocated2D(getBssid(), getFrequency(), getSsid(), getPosition(),
                    getPositionCovariance());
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
