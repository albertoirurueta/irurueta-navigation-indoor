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
 * Tests of the builder of {@link WifiAccessPointLocated3D}.
 */
class WifiAccessPointLocated3DBuilderTest {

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
        final var position = new InhomogeneousPoint3D(1.0, 2.0, 3.0);

        final var result = WifiAccessPointLocated3D.builder(BSSID, FREQUENCY, position)
                .build();
        final var expected = new WifiAccessPointLocated3D(BSSID, FREQUENCY, position);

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

        final var result = WifiAccessPointLocated3D.builder(BSSID, FREQUENCY, position)
                .ssid(SSID)
                .positionCovariance(covariance)
                .build();

        assertEquals(BSSID, result.getBssid());
        assertEquals(FREQUENCY, result.getFrequency(), 0.0);
        assertSame(position, result.getPosition());
        assertEquals(SSID, result.getSsid());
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
                () -> WifiAccessPointLocated3D.builder(null, FREQUENCY, position).build());
        assertThrows(IllegalArgumentException.class,
                () -> WifiAccessPointLocated3D.builder(BSSID, NEGATIVE, position).build());
        assertThrows(IllegalArgumentException.class,
                () -> WifiAccessPointLocated3D.builder(BSSID, FREQUENCY, null).build());
        assertThrows(IllegalArgumentException.class,
                () -> WifiAccessPointLocated3D.builder(BSSID, FREQUENCY, position)
                        .positionCovariance(badRows).build());
        assertThrows(IllegalArgumentException.class,
                () -> WifiAccessPointLocated3D.builder(BSSID, FREQUENCY, position)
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

        final var result1 = WifiAccessPointLocated3D.builder(BSSID, FREQUENCY, position)
                .ssid(SSID)
                .positionCovariance(covariance)
                .build();
        final var result2 = WifiAccessPointLocated3D.builder(BSSID, FREQUENCY, position)
                .positionCovariance(covariance)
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

        final var builder = WifiAccessPointLocated3D.builder(BSSID, FREQUENCY, position);

        assertNotSame(builder.build(), builder.build());
    }

    /**
     * Checks that the built instance has the exact expected class.
     */
    @Test
    void build_whenRequiredValuesProvided_returnsExactClass() {
        final var position = new InhomogeneousPoint3D(1.0, 2.0, 3.0);

        final var result = WifiAccessPointLocated3D.builder(BSSID, FREQUENCY, position).build();

        assertEquals(WifiAccessPointLocated3D.class, result.getClass());
    }

    /**
     * Checks that all getters of both instances return the same values.
     *
     * @param expected instance having the expected values.
     * @param actual   instance to be checked.
     */
    private static void assertSameValues(final WifiAccessPointLocated3D expected,
            final WifiAccessPointLocated3D actual) {
        assertEquals(expected.getBssid(), actual.getBssid());
        assertEquals(expected.getFrequency(), actual.getFrequency(), 0.0);
        assertEquals(expected.getSsid(), actual.getSsid());
        assertEquals(expected.getPosition(), actual.getPosition());
        assertEquals(expected.getPositionCovariance(), actual.getPositionCovariance());
        assertEquals(expected.getType(), actual.getType());
    }
}
