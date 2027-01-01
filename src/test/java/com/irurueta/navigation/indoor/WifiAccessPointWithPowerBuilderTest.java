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

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Tests of the builder of {@link WifiAccessPointWithPower}.
 */
class WifiAccessPointWithPowerBuilderTest {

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
        final var result = WifiAccessPointWithPower.builder(BSSID, FREQUENCY, TRANSMITTED_POWER)
                .build();
        final var expected = new WifiAccessPointWithPower(BSSID, FREQUENCY, TRANSMITTED_POWER);

        assertSameValues(expected, result);
        assertEquals(expected, result);
        assertEquals(expected.hashCode(), result.hashCode());
    }

    /**
     * Checks that every builder method reaches its getter.
     */
    @Test
    void build_whenAllParametersSet_objectHasThoseValues() {
        final var result = WifiAccessPointWithPower.builder(BSSID, FREQUENCY, TRANSMITTED_POWER)
                .ssid(SSID)
                .pathLossExponent(PATH_LOSS_EXPONENT)
                .transmittedPowerStandardDeviation(TRANSMITTED_POWER_STD)
                .pathLossExponentStandardDeviation(PATH_LOSS_EXPONENT_STD)
                .build();

        assertEquals(BSSID, result.getBssid());
        assertEquals(FREQUENCY, result.getFrequency(), 0.0);
        assertEquals(TRANSMITTED_POWER, result.getTransmittedPower(), 0.0);
        assertEquals(SSID, result.getSsid());
        assertEquals(PATH_LOSS_EXPONENT, result.getPathLossExponent(), 0.0);
        assertEquals(TRANSMITTED_POWER_STD, result.getTransmittedPowerStandardDeviation());
        assertEquals(PATH_LOSS_EXPONENT_STD, result.getPathLossExponentStandardDeviation());
    }

    /**
     * Checks that values rejected by the constructor are rejected when building.
     */
    @Test
    void build_whenInvalidValues_throwsException() {
        assertThrows(IllegalArgumentException.class,
                () -> WifiAccessPointWithPower.builder(null, FREQUENCY, TRANSMITTED_POWER).build());
        assertThrows(IllegalArgumentException.class,
                () -> WifiAccessPointWithPower.builder(BSSID, NEGATIVE, TRANSMITTED_POWER).build());
        assertThrows(IllegalArgumentException.class,
                () -> WifiAccessPointWithPower.builder(BSSID, FREQUENCY, TRANSMITTED_POWER)
                        .transmittedPowerStandardDeviation(NEGATIVE).build());
        assertThrows(IllegalArgumentException.class,
                () -> WifiAccessPointWithPower.builder(BSSID, FREQUENCY, TRANSMITTED_POWER)
                        .pathLossExponentStandardDeviation(NEGATIVE).build());
    }

    /**
     * Checks that the order of the calls does not change the result.
     */
    @Test
    void builder_whenSettersCalledInDifferentOrder_buildsSameValues() {
        final var result1 = WifiAccessPointWithPower.builder(BSSID, FREQUENCY, TRANSMITTED_POWER)
                .ssid(SSID)
                .pathLossExponent(PATH_LOSS_EXPONENT)
                .transmittedPowerStandardDeviation(TRANSMITTED_POWER_STD)
                .pathLossExponentStandardDeviation(PATH_LOSS_EXPONENT_STD)
                .build();
        final var result2 = WifiAccessPointWithPower.builder(BSSID, FREQUENCY, TRANSMITTED_POWER)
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
        final var builder = WifiAccessPointWithPower.builder(BSSID, FREQUENCY, TRANSMITTED_POWER);

        assertNotSame(builder.build(), builder.build());
    }

    /**
     * Checks that the built instance has the exact expected class.
     */
    @Test
    void build_whenRequiredValuesProvided_returnsExactClass() {
        final var result = WifiAccessPointWithPower.builder(BSSID, FREQUENCY, TRANSMITTED_POWER).build();

        assertEquals(WifiAccessPointWithPower.class, result.getClass());
    }

    /**
     * Checks that all getters of both instances return the same values.
     *
     * @param expected instance having the expected values.
     * @param actual   instance to be checked.
     */
    private static void assertSameValues(final WifiAccessPointWithPower expected,
            final WifiAccessPointWithPower actual) {
        assertEquals(expected.getBssid(), actual.getBssid());
        assertEquals(expected.getFrequency(), actual.getFrequency(), 0.0);
        assertEquals(expected.getSsid(), actual.getSsid());
        assertEquals(expected.getTransmittedPower(), actual.getTransmittedPower(), 0.0);
        assertEquals(expected.getPathLossExponent(), actual.getPathLossExponent(), 0.0);
        assertEquals(expected.getTransmittedPowerStandardDeviation(), actual.getTransmittedPowerStandardDeviation());
        assertEquals(expected.getPathLossExponentStandardDeviation(), actual.getPathLossExponentStandardDeviation());
        assertEquals(expected.getType(), actual.getType());
    }
}
