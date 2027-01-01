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
 * Tests of the builder of {@link WifiAccessPoint}.
 */
class WifiAccessPointBuilderTest {

    /**
     * Basic Service Set Identifier.
     */
    private static final String BSSID = "bssid";

    /**
     * Frequency expressed in Hz.
     */
    private static final double FREQUENCY = 5.0e9;

    /**
     * Service Set Identifier.
     */
    private static final String SSID = "ssid";

    /**
     * Negative value rejected as a frequency or standard deviation.
     */
    private static final double NEGATIVE = -1.0;

    /**
     * Checks that only giving the required values is equivalent to the shortest constructor.
     */
    @Test
    void build_whenOnlyMandatoryParameters_usesDefaultValues() {
        final var result = WifiAccessPoint.builder(BSSID, FREQUENCY)
                .build();
        final var expected = new WifiAccessPoint(BSSID, FREQUENCY);

        assertSameValues(expected, result);
        assertEquals(expected, result);
        assertEquals(expected.hashCode(), result.hashCode());
    }

    /**
     * Checks that every builder method reaches its getter.
     */
    @Test
    void build_whenAllParametersSet_objectHasThoseValues() {
        final var result = WifiAccessPoint.builder(BSSID, FREQUENCY)
                .ssid(SSID)
                .build();

        assertEquals(BSSID, result.getBssid());
        assertEquals(FREQUENCY, result.getFrequency(), 0.0);
        assertEquals(SSID, result.getSsid());
    }

    /**
     * Checks that values rejected by the constructor are rejected when building.
     */
    @Test
    void build_whenInvalidValues_throwsException() {
        assertThrows(IllegalArgumentException.class,
                () -> WifiAccessPoint.builder(null, FREQUENCY).build());
        assertThrows(IllegalArgumentException.class,
                () -> WifiAccessPoint.builder(BSSID, NEGATIVE).build());
    }

    /**
     * Checks that the order of the calls does not change the result.
     */
    @Test
    void builder_whenSettersCalledInDifferentOrder_buildsSameValues() {
        final var result1 = WifiAccessPoint.builder(BSSID, FREQUENCY)
                .ssid(SSID)
                .build();
        final var result2 = WifiAccessPoint.builder(BSSID, FREQUENCY)
                .ssid(SSID)
                .build();

        assertSameValues(result1, result2);
    }

    /**
     * Checks that every call to build creates a new instance.
     */
    @Test
    void build_whenCalledTwice_returnsDifferentInstances() {
        final var builder = WifiAccessPoint.builder(BSSID, FREQUENCY);

        assertNotSame(builder.build(), builder.build());
    }

    /**
     * Checks that the built instance has the exact expected class.
     */
    @Test
    void build_whenRequiredValuesProvided_returnsExactClass() {
        assertEquals(WifiAccessPoint.class, WifiAccessPoint.builder(BSSID, FREQUENCY).build().getClass());
    }

    /**
     * Checks that all getters of both instances return the same values.
     *
     * @param expected instance having the expected values.
     * @param actual   instance to be checked.
     */
    private static void assertSameValues(final WifiAccessPoint expected, final WifiAccessPoint actual) {
        assertEquals(expected.getBssid(), actual.getBssid());
        assertEquals(expected.getFrequency(), actual.getFrequency(), 0.0);
        assertEquals(expected.getSsid(), actual.getSsid());
        assertEquals(expected.getType(), actual.getType());
    }
}
