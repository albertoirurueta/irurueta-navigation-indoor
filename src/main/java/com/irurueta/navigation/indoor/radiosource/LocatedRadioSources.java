/*
 * Copyright (C) 2026 Alberto Irurueta Carro (alberto@irurueta.com)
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
package com.irurueta.navigation.indoor.radiosource;

import com.irurueta.algebra.Matrix;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Point3D;
import com.irurueta.navigation.indoor.Beacon;
import com.irurueta.navigation.indoor.BeaconLocated2D;
import com.irurueta.navigation.indoor.BeaconLocated3D;
import com.irurueta.navigation.indoor.BeaconWithPowerAndLocated2D;
import com.irurueta.navigation.indoor.BeaconWithPowerAndLocated3D;
import com.irurueta.navigation.indoor.RadioSource;
import com.irurueta.navigation.indoor.RadioSourceLocated;
import com.irurueta.navigation.indoor.RadioSourceWithPowerAndLocated;
import com.irurueta.navigation.indoor.WifiAccessPoint;
import com.irurueta.navigation.indoor.WifiAccessPointLocated2D;
import com.irurueta.navigation.indoor.WifiAccessPointLocated3D;
import com.irurueta.navigation.indoor.WifiAccessPointWithPowerAndLocated2D;
import com.irurueta.navigation.indoor.WifiAccessPointWithPowerAndLocated3D;

/**
 * Builds the located radio sources returned by the radio source estimators.
 */
final class LocatedRadioSources {

    /**
     * Constructor.
     */
    private LocatedRadioSources() {
    }

    /**
     * Builds a located 2D radio source.
     *
     * @param source             radio source being located.
     * @param position           estimated position.
     * @param positionCovariance covariance of the estimated position, can be null.
     * @return the located radio source, or null if the type of source is not supported.
     */
    static RadioSourceLocated<Point2D> located2D(
            final RadioSource source, final Point2D position, final Matrix positionCovariance) {
        if (source instanceof WifiAccessPoint accessPoint) {
            return WifiAccessPointLocated2D.builder(accessPoint.getBssid(), accessPoint.getFrequency(), position)
                    .ssid(accessPoint.getSsid())
                    .positionCovariance(positionCovariance)
                    .build();
        } else if (source instanceof Beacon beacon) {
            return BeaconLocated2D.builder(beacon.getIdentifiers(), beacon.getTransmittedPower(), position)
                    .frequency(beacon.getFrequency())
                    .bluetoothAddress(beacon.getBluetoothAddress())
                    .beaconTypeCode(beacon.getBeaconTypeCode())
                    .manufacturer(beacon.getManufacturer())
                    .serviceUuid(beacon.getServiceUuid())
                    .bluetoothName(beacon.getBluetoothName())
                    .positionCovariance(positionCovariance)
                    .build();
        } else {
            return null;
        }
    }

    /**
     * Builds a located 2D radio source with transmitted power.
     *
     * @param source             radio source being located.
     * @param position           estimated position.
     * @param positionCovariance covariance of the estimated position, can be null.
     * @param power              estimated power, whose transmitted power must be known.
     * @param beaconPowerKept    true to keep the transmitted power broadcast by a beacon instead of
     *                           the estimated one.
     * @return the located radio source, or null if the type of source is not supported.
     */
    static RadioSourceWithPowerAndLocated<Point2D> withPower2D(
            final RadioSource source, final Point2D position, final Matrix positionCovariance,
            final PowerEstimation power, final boolean beaconPowerKept) {
        if (source instanceof WifiAccessPoint accessPoint) {
            return WifiAccessPointWithPowerAndLocated2D.builder(accessPoint.getBssid(), accessPoint.getFrequency(),
                            power.transmittedPowerdBm(), position)
                    .ssid(accessPoint.getSsid())
                    .transmittedPowerStandardDeviation(power.transmittedPowerStandardDeviation())
                    .pathLossExponent(power.pathLossExponent())
                    .pathLossExponentStandardDeviation(power.pathLossExponentStandardDeviation())
                    .positionCovariance(positionCovariance)
                    .build();
        } else if (source instanceof Beacon beacon) {
            final double transmittedPowerdBm =
                    beaconPowerKept ? beacon.getTransmittedPower() : power.transmittedPowerdBm();
            return BeaconWithPowerAndLocated2D.builder(beacon.getIdentifiers(), transmittedPowerdBm, position)
                    .frequency(beacon.getFrequency())
                    .bluetoothAddress(beacon.getBluetoothAddress())
                    .beaconTypeCode(beacon.getBeaconTypeCode())
                    .manufacturer(beacon.getManufacturer())
                    .serviceUuid(beacon.getServiceUuid())
                    .bluetoothName(beacon.getBluetoothName())
                    .pathLossExponent(power.pathLossExponent())
                    .transmittedPowerStandardDeviation(power.transmittedPowerStandardDeviation())
                    .pathLossExponentStandardDeviation(power.pathLossExponentStandardDeviation())
                    .positionCovariance(positionCovariance)
                    .build();
        } else {
            return null;
        }
    }

    /**
     * Builds the located 2D radio source estimated from mixed readings. When the transmitted power of
     * an access point is unknown, it is located without power. Beacons keep the transmitted power they
     * broadcast.
     *
     * @param source             radio source being located.
     * @param position           estimated position.
     * @param positionCovariance covariance of the estimated position, can be null.
     * @param power              estimated power.
     * @return the located radio source, or null if the type of source is not supported.
     */
    static RadioSourceLocated<Point2D> mixed2D(
            final RadioSource source, final Point2D position, final Matrix positionCovariance,
            final PowerEstimation power) {
        if (power.transmittedPowerdBm() == null && source instanceof WifiAccessPoint) {
            return located2D(source, position, positionCovariance);
        }
        return withPower2D(source, position, positionCovariance, power, true);
    }

    /**
     * Builds a located 3D radio source.
     *
     * @param source             radio source being located.
     * @param position           estimated position.
     * @param positionCovariance covariance of the estimated position, can be null.
     * @return the located radio source, or null if the type of source is not supported.
     */
    static RadioSourceLocated<Point3D> located3D(
            final RadioSource source, final Point3D position, final Matrix positionCovariance) {
        if (source instanceof WifiAccessPoint accessPoint) {
            return WifiAccessPointLocated3D.builder(accessPoint.getBssid(), accessPoint.getFrequency(), position)
                    .ssid(accessPoint.getSsid())
                    .positionCovariance(positionCovariance)
                    .build();
        } else if (source instanceof Beacon beacon) {
            return BeaconLocated3D.builder(beacon.getIdentifiers(), beacon.getTransmittedPower(), position)
                    .frequency(beacon.getFrequency())
                    .bluetoothAddress(beacon.getBluetoothAddress())
                    .beaconTypeCode(beacon.getBeaconTypeCode())
                    .manufacturer(beacon.getManufacturer())
                    .serviceUuid(beacon.getServiceUuid())
                    .bluetoothName(beacon.getBluetoothName())
                    .positionCovariance(positionCovariance)
                    .build();
        } else {
            return null;
        }
    }

    /**
     * Builds a located 3D radio source with transmitted power.
     *
     * @param source             radio source being located.
     * @param position           estimated position.
     * @param positionCovariance covariance of the estimated position, can be null.
     * @param power              estimated power, whose transmitted power must be known.
     * @param beaconPowerKept    true to keep the transmitted power broadcast by a beacon instead of
     *                           the estimated one.
     * @return the located radio source, or null if the type of source is not supported.
     */
    static RadioSourceWithPowerAndLocated<Point3D> withPower3D(
            final RadioSource source, final Point3D position, final Matrix positionCovariance,
            final PowerEstimation power, final boolean beaconPowerKept) {
        if (source instanceof WifiAccessPoint accessPoint) {
            return WifiAccessPointWithPowerAndLocated3D.builder(accessPoint.getBssid(), accessPoint.getFrequency(),
                            power.transmittedPowerdBm(), position)
                    .ssid(accessPoint.getSsid())
                    .transmittedPowerStandardDeviation(power.transmittedPowerStandardDeviation())
                    .pathLossExponent(power.pathLossExponent())
                    .pathLossExponentStandardDeviation(power.pathLossExponentStandardDeviation())
                    .positionCovariance(positionCovariance)
                    .build();
        } else if (source instanceof Beacon beacon) {
            final double transmittedPowerdBm =
                    beaconPowerKept ? beacon.getTransmittedPower() : power.transmittedPowerdBm();
            return BeaconWithPowerAndLocated3D.builder(beacon.getIdentifiers(), transmittedPowerdBm, position)
                    .frequency(beacon.getFrequency())
                    .bluetoothAddress(beacon.getBluetoothAddress())
                    .beaconTypeCode(beacon.getBeaconTypeCode())
                    .manufacturer(beacon.getManufacturer())
                    .serviceUuid(beacon.getServiceUuid())
                    .bluetoothName(beacon.getBluetoothName())
                    .pathLossExponent(power.pathLossExponent())
                    .transmittedPowerStandardDeviation(power.transmittedPowerStandardDeviation())
                    .pathLossExponentStandardDeviation(power.pathLossExponentStandardDeviation())
                    .positionCovariance(positionCovariance)
                    .build();
        } else {
            return null;
        }
    }

    /**
     * Builds the located 3D radio source estimated from mixed readings. When the transmitted power of
     * an access point is unknown, it is located without power. Beacons keep the transmitted power they
     * broadcast.
     *
     * @param source             radio source being located.
     * @param position           estimated position.
     * @param positionCovariance covariance of the estimated position, can be null.
     * @param power              estimated power.
     * @return the located radio source, or null if the type of source is not supported.
     */
    static RadioSourceLocated<Point3D> mixed3D(
            final RadioSource source, final Point3D position, final Matrix positionCovariance,
            final PowerEstimation power) {
        if (power.transmittedPowerdBm() == null && source instanceof WifiAccessPoint) {
            return located3D(source, position, positionCovariance);
        }
        return withPower3D(source, position, positionCovariance, power, true);
    }
}
