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
package com.irurueta.navigation.indoor;

import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.WrongSizeException;
import com.irurueta.geometry.InhomogeneousPoint3D;
import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Tests of the builder of {@link BeaconWithPowerAndLocated3D}.
 */
class BeaconWithPowerAndLocated3DBuilderTest {

    /**
     * Transmitted power expressed in dBm.
     */
    private static final double TRANSMITTED_POWER = -50.0;

    /**
     * Frequency expressed in Hz.
     */
    private static final double FREQUENCY = 5.0e9;

    /**
     * Bluetooth address.
     */
    private static final String BLUETOOTH_ADDRESS = "address";

    /**
     * Beacon type code.
     */
    private static final int BEACON_TYPE_CODE = 1;

    /**
     * Manufacturer code.
     */
    private static final int MANUFACTURER = 2;

    /**
     * Service UUID.
     */
    private static final int SERVICE_UUID = 3;

    /**
     * Bluetooth name.
     */
    private static final String BLUETOOTH_NAME = "name";

    /**
     * Path loss exponent.
     */
    private static final double PATH_LOSS_EXPONENT = 1.6;

    /**
     * Standard deviation of transmitted power.
     */
    private static final Double TRANSMITTED_POWER_STD = 0.5;

    /**
     * Standard deviation of path loss exponent.
     */
    private static final Double PATH_LOSS_EXPONENT_STD = 0.1;

    /**
     * Negative value rejected as a frequency or standard deviation.
     */
    private static final double NEGATIVE = -1.0;

    /**
     * Checks that only giving the required values is equivalent to the shortest constructor.
     */
    @Test
    void build_whenOnlyMandatoryParameters_usesDefaultValues() {
        final var identifiers = createIdentifiers();
        final var position = new InhomogeneousPoint3D(1.0, 2.0, 3.0);

        final var result = BeaconWithPowerAndLocated3D.builder(identifiers, TRANSMITTED_POWER, position)
                .build();
        final var expected = new BeaconWithPowerAndLocated3D(identifiers, TRANSMITTED_POWER, position);

        assertSameValues(expected, result);
        assertEquals(expected, result);
        assertEquals(expected.hashCode(), result.hashCode());
    }

    /**
     * Checks that every builder method reaches its getter.
     *
     * @throws WrongSizeException never expected.
     */
    @Test
    void build_whenAllParametersSet_objectHasThoseValues() throws WrongSizeException {
        final var identifiers = createIdentifiers();
        final var position = new InhomogeneousPoint3D(1.0, 2.0, 3.0);
        final var covariance = new Matrix(3, 3);

        final var result = BeaconWithPowerAndLocated3D.builder(identifiers, TRANSMITTED_POWER, position)
                .frequency(FREQUENCY)
                .bluetoothAddress(BLUETOOTH_ADDRESS)
                .beaconTypeCode(BEACON_TYPE_CODE)
                .manufacturer(MANUFACTURER)
                .serviceUuid(SERVICE_UUID)
                .bluetoothName(BLUETOOTH_NAME)
                .pathLossExponent(PATH_LOSS_EXPONENT)
                .transmittedPowerStandardDeviation(TRANSMITTED_POWER_STD)
                .pathLossExponentStandardDeviation(PATH_LOSS_EXPONENT_STD)
                .positionCovariance(covariance)
                .build();

        assertEquals(identifiers, result.getIdentifiers());
        assertEquals(TRANSMITTED_POWER, result.getTransmittedPower(), 0.0);
        assertSame(position, result.getPosition());
        assertEquals(FREQUENCY, result.getFrequency(), 0.0);
        assertEquals(BLUETOOTH_ADDRESS, result.getBluetoothAddress());
        assertEquals(BEACON_TYPE_CODE, result.getBeaconTypeCode());
        assertEquals(MANUFACTURER, result.getManufacturer());
        assertEquals(SERVICE_UUID, result.getServiceUuid());
        assertEquals(BLUETOOTH_NAME, result.getBluetoothName());
        assertEquals(PATH_LOSS_EXPONENT, result.getPathLossExponent(), 0.0);
        assertEquals(TRANSMITTED_POWER_STD, result.getTransmittedPowerStandardDeviation());
        assertEquals(PATH_LOSS_EXPONENT_STD, result.getPathLossExponentStandardDeviation());
        assertSame(covariance, result.getPositionCovariance());
    }

    /**
     * Checks that values rejected by the constructor are rejected when building.
     *
     * @throws WrongSizeException never expected.
     */
    @Test
    void build_whenInvalidValues_throwsException() throws WrongSizeException {
        final var identifiers = createIdentifiers();
        final var position = new InhomogeneousPoint3D(1.0, 2.0, 3.0);
        final var badRows = new Matrix(4, 3);
        final var badColumns = new Matrix(3, 4);

        assertThrows(IllegalArgumentException.class,
                () -> BeaconWithPowerAndLocated3D.builder(null, TRANSMITTED_POWER, position).build());
        assertThrows(IllegalArgumentException.class,
                () -> BeaconWithPowerAndLocated3D.builder(identifiers, TRANSMITTED_POWER, position)
                        .frequency(NEGATIVE).build());
        assertThrows(IllegalArgumentException.class,
                () -> BeaconWithPowerAndLocated3D.builder(identifiers, TRANSMITTED_POWER, position)
                        .transmittedPowerStandardDeviation(NEGATIVE).build());
        assertThrows(IllegalArgumentException.class,
                () -> BeaconWithPowerAndLocated3D.builder(identifiers, TRANSMITTED_POWER, position)
                        .pathLossExponentStandardDeviation(NEGATIVE).build());
        assertThrows(IllegalArgumentException.class,
                () -> BeaconWithPowerAndLocated3D.builder(identifiers, TRANSMITTED_POWER, null).build());
        assertThrows(IllegalArgumentException.class,
                () -> BeaconWithPowerAndLocated3D.builder(identifiers, TRANSMITTED_POWER, position)
                        .positionCovariance(badRows).build());
        assertThrows(IllegalArgumentException.class,
                () -> BeaconWithPowerAndLocated3D.builder(identifiers, TRANSMITTED_POWER, position)
                        .positionCovariance(badColumns).build());
    }

    /**
     * Checks that the order of the calls does not change the result.
     *
     * @throws WrongSizeException never expected.
     */
    @Test
    void builder_whenSettersCalledInDifferentOrder_buildsSameValues() throws WrongSizeException {
        final var identifiers = createIdentifiers();
        final var position = new InhomogeneousPoint3D(1.0, 2.0, 3.0);
        final var covariance = new Matrix(3, 3);

        final var result1 = BeaconWithPowerAndLocated3D.builder(identifiers, TRANSMITTED_POWER, position)
                .frequency(FREQUENCY)
                .bluetoothAddress(BLUETOOTH_ADDRESS)
                .beaconTypeCode(BEACON_TYPE_CODE)
                .manufacturer(MANUFACTURER)
                .serviceUuid(SERVICE_UUID)
                .bluetoothName(BLUETOOTH_NAME)
                .pathLossExponent(PATH_LOSS_EXPONENT)
                .transmittedPowerStandardDeviation(TRANSMITTED_POWER_STD)
                .pathLossExponentStandardDeviation(PATH_LOSS_EXPONENT_STD)
                .positionCovariance(covariance)
                .build();
        final var result2 = BeaconWithPowerAndLocated3D.builder(identifiers, TRANSMITTED_POWER, position)
                .positionCovariance(covariance)
                .pathLossExponentStandardDeviation(PATH_LOSS_EXPONENT_STD)
                .transmittedPowerStandardDeviation(TRANSMITTED_POWER_STD)
                .pathLossExponent(PATH_LOSS_EXPONENT)
                .bluetoothName(BLUETOOTH_NAME)
                .serviceUuid(SERVICE_UUID)
                .manufacturer(MANUFACTURER)
                .beaconTypeCode(BEACON_TYPE_CODE)
                .bluetoothAddress(BLUETOOTH_ADDRESS)
                .frequency(FREQUENCY)
                .build();

        assertSameValues(result1, result2);
    }

    /**
     * Checks that every call to build creates a new instance.
     */
    @Test
    void build_whenCalledTwice_returnsDifferentInstances() {
        final var identifiers = createIdentifiers();
        final var position = new InhomogeneousPoint3D(1.0, 2.0, 3.0);

        final var builder = BeaconWithPowerAndLocated3D.builder(identifiers, TRANSMITTED_POWER, position);

        assertNotSame(builder.build(), builder.build());
    }

    /**
     * Checks that the built instance has the exact expected class.
     */
    @Test
    void build_whenRequiredValuesProvided_returnsExactClass() {
        final var identifiers = createIdentifiers();
        final var position = new InhomogeneousPoint3D(1.0, 2.0, 3.0);

        final var result = BeaconWithPowerAndLocated3D.builder(identifiers, TRANSMITTED_POWER, position).build();

        assertEquals(BeaconWithPowerAndLocated3D.class, result.getClass());
    }

    /**
     * Checks that all getters of both instances return the same values.
     *
     * @param expected instance having the expected values.
     * @param actual   instance to be checked.
     */
    private static void assertSameValues(final BeaconWithPowerAndLocated3D expected,
            final BeaconWithPowerAndLocated3D actual) {
        assertEquals(expected.getIdentifiers(), actual.getIdentifiers());
        assertEquals(expected.getId1(), actual.getId1());
        assertEquals(expected.getId2(), actual.getId2());
        assertEquals(expected.getId3(), actual.getId3());
        assertEquals(expected.getTransmittedPower(), actual.getTransmittedPower(), 0.0);
        assertEquals(expected.getBluetoothAddress(), actual.getBluetoothAddress());
        assertEquals(expected.getBeaconTypeCode(), actual.getBeaconTypeCode());
        assertEquals(expected.getManufacturer(), actual.getManufacturer());
        assertEquals(expected.getServiceUuid(), actual.getServiceUuid());
        assertEquals(expected.getBluetoothName(), actual.getBluetoothName());
        assertEquals(expected.getFrequency(), actual.getFrequency(), 0.0);
        assertEquals(expected.getPathLossExponent(), actual.getPathLossExponent(), 0.0);
        assertEquals(expected.getTransmittedPowerStandardDeviation(), actual.getTransmittedPowerStandardDeviation());
        assertEquals(expected.getPathLossExponentStandardDeviation(), actual.getPathLossExponentStandardDeviation());
        assertEquals(expected.getPosition(), actual.getPosition());
        assertEquals(expected.getPositionCovariance(), actual.getPositionCovariance());
        assertEquals(expected.getType(), actual.getType());
    }

    /**
     * Creates the identifiers of a beacon.
     *
     * @return a list of identifiers.
     */
    private static List<BeaconIdentifier> createIdentifiers() {
        return List.of(BeaconIdentifier.fromInt(1), BeaconIdentifier.fromInt(2),
                BeaconIdentifier.fromInt(3));
    }
}
