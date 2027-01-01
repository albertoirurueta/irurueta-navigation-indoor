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

import java.util.List;

/**
 * Data related to a beacon whose 3D location is known.
 */
public class BeaconLocated3D extends BeaconLocated<Point3D> {

    /**
     * Version of the serialized form of this class.
     */
    private static final long serialVersionUID = -1991214975736168626L;

    /**
     * Constructor.
     *
     * @param identifiers      list of the multipart identifiers of the beacon.
     * @param transmittedPower calibrated measured Tx power of the Beacon in RSSI
     *                         (expressed in dBm's).
     * @param position         position where beacon is located.
     * @throws IllegalArgumentException if either identifiers or position are null.
     */
    public BeaconLocated3D(final List<BeaconIdentifier> identifiers, final double transmittedPower,
                           final Point3D position) {
        super(identifiers, transmittedPower, position);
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
     * @throws IllegalArgumentException if either identifiers or position are null.
     */
    public BeaconLocated3D(final List<BeaconIdentifier> identifiers, final double transmittedPower,
                           final double frequency, final String bluetoothAddress, final int beaconTypeCode,
                           final int manufacturer, final int serviceUuid, final String bluetoothName,
                           final Point3D position, final Matrix positionCovariance) {
        super(identifiers, transmittedPower, frequency, bluetoothAddress, beaconTypeCode, manufacturer, serviceUuid,
                bluetoothName, position, positionCovariance);
    }

    /**
     * Empty constructor.
     */
    protected BeaconLocated3D() {
        super();
    }

    /**
     * Creates a builder of BeaconLocated3D instances, holding the required values and the defaults of the rest.
     * <p>
     * Static methods are inherited, so {@link Beacon#builder(List, double)}
     * is also reachable through this class. Calling it with fewer arguments than this method compiles, but
     * builds a {@link Beacon} instead of an instance of this class.
     *
     * @param identifiers      list of the multipart identifiers of the beacon.
     * @param transmittedPower calibrated measured Tx power of the Beacon in RSSI (expressed in dBm's).
     * @param position         position where the beacon is located.
     * @return                 a new builder.
     */
    public static Builder builder(final List<BeaconIdentifier> identifiers, final double transmittedPower,
            final Point3D position) {
        return new Builder(identifiers, transmittedPower, position);
    }

    /**
     * Builder of BeaconLocated3D instances. Holds the values to build them, starting from their default values.
     */
    public static final class Builder
            extends BeaconLocated.Builder<BeaconLocated3D, Point3D, Builder> {

        /**
         * Constructor.
         *
         * @param identifiers      list of the multipart identifiers of the beacon.
         * @param transmittedPower calibrated measured Tx power of the Beacon in RSSI (expressed in dBm's).
         * @param position         position where the beacon is located.
         */
        private Builder(final List<BeaconIdentifier> identifiers, final double transmittedPower,
                final Point3D position) {
            super(identifiers, transmittedPower, position);
        }

        /**
         * Builds a new beacon with the values held by this builder.
         *
         * @return                          a new beacon.
         * @throws IllegalArgumentException if identifiers or position are null, frequency is negative or position
         *                                  covariance has an invalid size.
         */
        @Override
        public BeaconLocated3D build() {
            return new BeaconLocated3D(getIdentifiers(), getTransmittedPower(), getFrequency(), getBluetoothAddress(),
                    getBeaconTypeCode(), getManufacturer(), getServiceUuid(), getBluetoothName(), getPosition(),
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
