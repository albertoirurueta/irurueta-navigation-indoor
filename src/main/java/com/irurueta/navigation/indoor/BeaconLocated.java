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

import java.util.List;

/**
 * Data related to a beacon whose location is known.
 *
 * @param <P> a {@link Point} type.
 */
public class BeaconLocated<P extends Point<?>> extends Beacon implements RadioSourceLocated<P> {

    /**
     * Version of the serialized form of this class.
     */
    private static final long serialVersionUID = -5773619582152786317L;

    /**
     * Position where beacon is located.
     */
    private P position;

    /**
     * Covariance of inhomogeneous coordinates of current position (if available).
     */
    private Matrix positionCovariance;

    /**
     * Constructor.
     *
     * @param identifiers      list of the multipart identifiers of the beacon.
     * @param transmittedPower calibrated measured Tx power of the Beacon in RSSI
     *                         (expressed in dBm's).
     * @param position         position where beacon is located.
     * @throws IllegalArgumentException if either identifiers or position are null.
     */
    public BeaconLocated(final List<BeaconIdentifier> identifiers, final double transmittedPower, final P position) {
        super(identifiers, transmittedPower);

        if (position == null) {
            throw new IllegalArgumentException();
        }

        this.position = position;
    }

    /**
     * Constructor.
     *
     * @param identifiers        list of the multipart identifiers of the beacon.
     * @param transmittedPower   calibrated measured Tx power of the Beacon in RSSI (expressed in dBm's).
     * @param frequency          frequency used by this Beacon.
     * @param bluetoothAddress   the bluetooth mac address.
     * @param beaconTypeCode     the two byte value indicating the type of beacon.
     * @param manufacturer       a two byte code indicating the beacon manufacturer.
     * @param serviceUuid        a 32 bit service uuid for the beacon.
     * @param bluetoothName      the bluetooth device name.
     * @param position           position where beacon is located.
     * @param positionCovariance covariance of inhomogeneous coordinates of current
     *                           position (if available).
     * @throws IllegalArgumentException if either identifiers or position are null or
     *                                  frequency is negative.
     */
    public BeaconLocated(final List<BeaconIdentifier> identifiers, final double transmittedPower,
                         final double frequency, final String bluetoothAddress, final int beaconTypeCode,
                         final int manufacturer, final int serviceUuid, final String bluetoothName, final P position,
                         final Matrix positionCovariance) {
        super(identifiers, transmittedPower, frequency, bluetoothAddress, beaconTypeCode, manufacturer, serviceUuid,
                bluetoothName);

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
    protected BeaconLocated() {
        super();
    }

    /**
     * Gets position where beacon is located.
     *
     * @return position where beacon is located.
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
     * Builder of BeaconLocated instances. Holds the values to build them, starting from their default values.
     *
     * @param <T> type of the instances being built.
     * @param <P> type of the position.
     * @param <B> concrete type of the builder, returned by every method to chain calls.
     */
    public abstract static class Builder<T extends BeaconLocated<P>, P extends Point<?>,
            B extends Builder<T, P, B>> extends Beacon.Builder<T, B> {

        /**
         * Position where the beacon is located.
         */
        private final P position;

        /**
         * Position covariance or null if unknown.
         */
        private Matrix positionCovariance;

        /**
         * Constructor.
         *
         * @param identifiers      list of the multipart identifiers of the beacon.
         * @param transmittedPower calibrated measured Tx power of the Beacon in RSSI (expressed in dBm's).
         * @param position         position where the beacon is located.
         */
        protected Builder(final List<BeaconIdentifier> identifiers, final double transmittedPower, final P position) {
            super(identifiers, transmittedPower);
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
         * Gets position where the beacon is located.
         *
         * @return position where the beacon is located.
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
