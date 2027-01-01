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

import static org.junit.jupiter.api.Assertions.*;

/**
 * Tests of the builder of {@link WifiAccessPointWithPowerAndLocated3D}.
 */
class WifiAccessPointWithPowerAndLocated3DBuilderTest {

    /**
     * Basic Service Set Identifier.
     */
    private static final String BSSID = "bssid";

    /**
     * Frequency expressed in Hz.
     */
    private static final double FREQUENCY = 5.0e9;

    /**
     * Transmitted power expressed in dBm.
     */
    private static final double TRANSMITTED_POWER = -50.0;

    /**
     * Service Set Identifier.
     */
    private static final String SSID = "ssid";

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
        final var position = new InhomogeneousPoint3D(1.0, 2.0, 3.0);

        final var result = WifiAccessPointWithPowerAndLocated3D.builder(BSSID, FREQUENCY, TRANSMITTED_POWER, position)
                .build();
        final var expected = new WifiAccessPointWithPowerAndLocated3D(BSSID, FREQUENCY, TRANSMITTED_POWER, position);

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
        final var position = new InhomogeneousPoint3D(1.0, 2.0, 3.0);
        final var covariance = new Matrix(3, 3);

        final var result = WifiAccessPointWithPowerAndLocated3D.builder(BSSID, FREQUENCY, TRANSMITTED_POWER, position)
                .ssid(SSID)
                .pathLossExponent(PATH_LOSS_EXPONENT)
                .transmittedPowerStandardDeviation(TRANSMITTED_POWER_STD)
                .pathLossExponentStandardDeviation(PATH_LOSS_EXPONENT_STD)
                .positionCovariance(covariance)
                .build();

        assertEquals(BSSID, result.getBssid());
        assertEquals(FREQUENCY, result.getFrequency(), 0.0);
        assertEquals(TRANSMITTED_POWER, result.getTransmittedPower(), 0.0);
        assertSame(position, result.getPosition());
        assertEquals(SSID, result.getSsid());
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
        final var position = new InhomogeneousPoint3D(1.0, 2.0, 3.0);
        final var badRows = new Matrix(4, 3);
        final var badColumns = new Matrix(3, 4);

        assertThrows(IllegalArgumentException.class,
                () -> WifiAccessPointWithPowerAndLocated3D.builder(null, FREQUENCY, TRANSMITTED_POWER, position)
                        .build());
        assertThrows(IllegalArgumentException.class,
                () -> WifiAccessPointWithPowerAndLocated3D.builder(BSSID, NEGATIVE, TRANSMITTED_POWER, position)
                        .build());
        assertThrows(IllegalArgumentException.class,
                () -> WifiAccessPointWithPowerAndLocated3D.builder(BSSID, FREQUENCY, TRANSMITTED_POWER, position)
                        .transmittedPowerStandardDeviation(NEGATIVE).build());
        assertThrows(IllegalArgumentException.class,
                () -> WifiAccessPointWithPowerAndLocated3D.builder(BSSID, FREQUENCY, TRANSMITTED_POWER, position)
                        .pathLossExponentStandardDeviation(NEGATIVE).build());
        assertThrows(IllegalArgumentException.class,
                () -> WifiAccessPointWithPowerAndLocated3D.builder(BSSID, FREQUENCY, TRANSMITTED_POWER, null).build());
        assertThrows(IllegalArgumentException.class,
                () -> WifiAccessPointWithPowerAndLocated3D.builder(BSSID, FREQUENCY, TRANSMITTED_POWER, position)
                        .positionCovariance(badRows).build());
        assertThrows(IllegalArgumentException.class,
                () -> WifiAccessPointWithPowerAndLocated3D.builder(BSSID, FREQUENCY, TRANSMITTED_POWER, position)
                        .positionCovariance(badColumns).build());
    }

    /**
     * Checks that the order of the calls does not change the result.
     *
     * @throws WrongSizeException never expected.
     */
    @Test
    void builder_whenSettersCalledInDifferentOrder_buildsSameValues() throws WrongSizeException {
        final var position = new InhomogeneousPoint3D(1.0, 2.0, 3.0);
        final var covariance = new Matrix(3, 3);

        final var result1 = WifiAccessPointWithPowerAndLocated3D.builder(BSSID, FREQUENCY, TRANSMITTED_POWER, position)
                .ssid(SSID)
                .pathLossExponent(PATH_LOSS_EXPONENT)
                .transmittedPowerStandardDeviation(TRANSMITTED_POWER_STD)
                .pathLossExponentStandardDeviation(PATH_LOSS_EXPONENT_STD)
                .positionCovariance(covariance)
                .build();
        final var result2 = WifiAccessPointWithPowerAndLocated3D.builder(BSSID, FREQUENCY, TRANSMITTED_POWER, position)
                .positionCovariance(covariance)
                .pathLossExponentStandardDeviation(PATH_LOSS_EXPONENT_STD)
                .transmittedPowerStandardDeviation(TRANSMITTED_POWER_STD)
                .pathLossExponent(PATH_LOSS_EXPONENT)
                .ssid(SSID)
                .build();

        assertSameValues(result1, result2);
    }

    /**
     * Checks that every call to build creates a new instance.
     */
    @Test
    void build_whenCalledTwice_returnsDifferentInstances() {
        final var position = new InhomogeneousPoint3D(1.0, 2.0, 3.0);

        final var builder = WifiAccessPointWithPowerAndLocated3D.builder(BSSID, FREQUENCY, TRANSMITTED_POWER, position);

        assertNotSame(builder.build(), builder.build());
    }

    /**
     * Checks that the built instance has the exact expected class.
     */
    @Test
    void build_whenRequiredValuesProvided_returnsExactClass() {
        final var position = new InhomogeneousPoint3D(1.0, 2.0, 3.0);

        final var result = WifiAccessPointWithPowerAndLocated3D.builder(BSSID, FREQUENCY, TRANSMITTED_POWER, position)
                .build();

        assertEquals(WifiAccessPointWithPowerAndLocated3D.class, result.getClass());
    }

    /**
     * Checks that all getters of both instances return the same values.
     *
     * @param expected instance having the expected values.
     * @param actual   instance to be checked.
     */
    private static void assertSameValues(final WifiAccessPointWithPowerAndLocated3D expected,
            final WifiAccessPointWithPowerAndLocated3D actual) {
        assertEquals(expected.getBssid(), actual.getBssid());
        assertEquals(expected.getFrequency(), actual.getFrequency(), 0.0);
        assertEquals(expected.getSsid(), actual.getSsid());
        assertEquals(expected.getTransmittedPower(), actual.getTransmittedPower(), 0.0);
        assertEquals(expected.getPathLossExponent(), actual.getPathLossExponent(), 0.0);
        assertEquals(expected.getTransmittedPowerStandardDeviation(), actual.getTransmittedPowerStandardDeviation());
        assertEquals(expected.getPathLossExponentStandardDeviation(), actual.getPathLossExponentStandardDeviation());
        assertEquals(expected.getPosition(), actual.getPosition());
        assertEquals(expected.getPositionCovariance(), actual.getPositionCovariance());
        assertEquals(expected.getType(), actual.getType());
    }
}
