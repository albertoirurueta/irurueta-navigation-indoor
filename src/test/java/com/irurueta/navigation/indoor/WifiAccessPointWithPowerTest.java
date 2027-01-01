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

import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;

import java.io.IOException;
import java.io.ObjectStreamClass;

import static org.junit.jupiter.api.Assertions.*;

class WifiAccessPointWithPowerTest {

    private static final String BSSID = "bssid";
    private static final String SSID = "ssid";
    private static final double FREQUENCY = 2.4e9;
    private static final double TRANSMITTED_POWER = -50.0;
    private static final double TRANSMITTED_POWER_STD = 0.5;
    private static final double PATH_LOSS_STD = 0.1;

    private static final double MIN_PATH_LOSS_EXPONENT = 1.6;
    private static final double MAX_PATH_LOSS_EXPONENT = 2.0;

    @Test
    void constructor_whenValidAndInvalidArguments_setsValuesOrThrows() {
        // test empty constructor
        var ap = new WifiAccessPointWithPower();

        // check default values
        assertNull(ap.getBssid());
        assertNull(ap.getSsid());
        assertEquals(0.0, ap.getTransmittedPower(), 0.0);
        assertNull(ap.getTransmittedPowerStandardDeviation());
        assertEquals(WifiAccessPointWithPower.DEFAULT_PATH_LOSS_EXPONENT, ap.getPathLossExponent(), 0.0);
        assertNull(ap.getPathLossExponentStandardDeviation());
        assertEquals(RadioSourceType.WIFI_ACCESS_POINT, ap.getType());

        // test with bssid, frequency and transmitted power
        ap = new WifiAccessPointWithPower(BSSID, FREQUENCY, TRANSMITTED_POWER);

        // check default values
        assertEquals(BSSID, ap.getBssid());
        assertEquals(FREQUENCY, ap.getFrequency(), 0.0);
        assertNull(ap.getSsid());
        assertEquals(TRANSMITTED_POWER, ap.getTransmittedPower(), 0.0);
        assertNull(ap.getTransmittedPowerStandardDeviation());
        assertEquals(WifiAccessPointWithPower.DEFAULT_PATH_LOSS_EXPONENT, ap.getPathLossExponent(), 0.0);
        assertNull(ap.getPathLossExponentStandardDeviation());
        assertEquals(RadioSourceType.WIFI_ACCESS_POINT, ap.getType());

        // force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> new WifiAccessPointWithPower(null, FREQUENCY,
                TRANSMITTED_POWER));
        assertThrows(IllegalArgumentException.class, () -> new WifiAccessPointWithPower(BSSID, -FREQUENCY,
                TRANSMITTED_POWER));

        // force IllegalArgumentException

        final var randomizer = new UniformRandomizer();
        final var pathLossExponent = randomizer.nextDouble(MIN_PATH_LOSS_EXPONENT, MAX_PATH_LOSS_EXPONENT);

        // test constructor with bssid, frequency, ssid, tx power, tx power std deviation, path loss, path-loss std
        // deviation
        ap = new WifiAccessPointWithPower(BSSID, FREQUENCY, SSID, TRANSMITTED_POWER, TRANSMITTED_POWER_STD,
                pathLossExponent, PATH_LOSS_STD);

        // check
        assertEquals(BSSID, ap.getBssid());
        assertEquals(FREQUENCY, ap.getFrequency(), 0.0);
        assertEquals(SSID, ap.getSsid());
        assertEquals(TRANSMITTED_POWER, ap.getTransmittedPower(), 0.0);
        assertEquals(TRANSMITTED_POWER_STD, ap.getTransmittedPowerStandardDeviation(), 0.0);
        assertEquals(pathLossExponent, ap.getPathLossExponent(), 0.0);
        assertEquals(PATH_LOSS_STD, ap.getPathLossExponentStandardDeviation(), 0.0);
        assertEquals(RadioSourceType.WIFI_ACCESS_POINT, ap.getType());

        // force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> new WifiAccessPointWithPower(null, FREQUENCY, SSID,
                TRANSMITTED_POWER, TRANSMITTED_POWER_STD, pathLossExponent, PATH_LOSS_STD));
        assertThrows(IllegalArgumentException.class, () -> new WifiAccessPointWithPower(BSSID, -FREQUENCY, SSID,
                TRANSMITTED_POWER, TRANSMITTED_POWER_STD, pathLossExponent, PATH_LOSS_STD));
        assertThrows(IllegalArgumentException.class, () -> new WifiAccessPointWithPower(BSSID, FREQUENCY, SSID,
                TRANSMITTED_POWER, -TRANSMITTED_POWER_STD, pathLossExponent, PATH_LOSS_STD));
        assertThrows(IllegalArgumentException.class, () -> new WifiAccessPointWithPower(BSSID, FREQUENCY, SSID,
                TRANSMITTED_POWER, TRANSMITTED_POWER_STD, pathLossExponent, -PATH_LOSS_STD));
    }

    @Test
    void equals_whenSameOrDifferentValues_returnsExpectedResult() {
        final var ap1 = new WifiAccessPointWithPower("bssid1", FREQUENCY, TRANSMITTED_POWER);
        final var ap2 = new WifiAccessPointWithPower("bssid1", FREQUENCY, TRANSMITTED_POWER);
        final var ap3 = new WifiAccessPointWithPower("bssid2", FREQUENCY, TRANSMITTED_POWER);

        // check
        //noinspection EqualsWithItself
        assertEquals(ap1, ap1);
        assertEquals(ap1, ap2);
        assertNotEquals(ap1, ap3);
    }

    @Test
    void hashCode_whenEqualInstances_returnsSameValue() {
        final var ap1 = new WifiAccessPointWithPower("bssid1", FREQUENCY, TRANSMITTED_POWER);
        final var ap2 = new WifiAccessPointWithPower("bssid1", FREQUENCY, TRANSMITTED_POWER);
        final var ap3 = new WifiAccessPointWithPower("bssid2", FREQUENCY, TRANSMITTED_POWER);

        // check
        assertEquals(ap1.hashCode(), ap2.hashCode());
        assertNotEquals(ap1.hashCode(), ap3.hashCode());
    }

    @Test
    void serialization_whenSerializedAndDeserialized_returnsEqualInstance() throws IOException, ClassNotFoundException {
        final var randomizer = new UniformRandomizer();
        final var pathLossExponent = randomizer.nextDouble(MIN_PATH_LOSS_EXPONENT, MAX_PATH_LOSS_EXPONENT);

        final var ap1 = new WifiAccessPointWithPower(BSSID, FREQUENCY, SSID, TRANSMITTED_POWER, TRANSMITTED_POWER_STD,
                pathLossExponent, PATH_LOSS_STD);

        // check
        assertEquals(BSSID, ap1.getBssid());
        assertEquals(FREQUENCY, ap1.getFrequency(), 0.0);
        assertEquals(SSID, ap1.getSsid());
        assertEquals(TRANSMITTED_POWER, ap1.getTransmittedPower(), 0.0);
        assertEquals(TRANSMITTED_POWER_STD, ap1.getTransmittedPowerStandardDeviation(), 0.0);
        assertEquals(pathLossExponent, ap1.getPathLossExponent(), 0.0);
        assertEquals(PATH_LOSS_STD, ap1.getPathLossExponentStandardDeviation(), 0.0);
        assertEquals(RadioSourceType.WIFI_ACCESS_POINT, ap1.getType());

        // serialize and deserialize
        final var bytes = SerializationHelper.serialize(ap1);
        final var ap2 = SerializationHelper.<WifiAccessPointWithPower>deserialize(bytes);

        // check
        assertEquals(ap1, ap2);
        assertNotSame(ap1, ap2);
        assertEquals(ap1.getBssid(), ap2.getBssid());
        assertEquals(ap1.getFrequency(), ap2.getFrequency(), 0.0);
        assertEquals(ap1.getSsid(), ap2.getSsid());
        assertEquals(ap1.getTransmittedPower(), ap2.getTransmittedPower(), 0.0);
        assertEquals(ap1.getTransmittedPowerStandardDeviation(), ap2.getTransmittedPowerStandardDeviation(),
                0.0);
        assertEquals(ap1.getPathLossExponent(), ap2.getPathLossExponent(), 0.0);
        assertEquals(ap1.getPathLossExponentStandardDeviation(), ap2.getPathLossExponentStandardDeviation(),
                0.0);
        assertEquals(ap1.getType(), ap2.getType());
    }

    /**
     * Checks that the serialized form version of {@link WifiAccessPointWithPower} remains the pinned one.
     */
    @Test
    void serialization_whenLookedUp_hasPinnedSerialVersionUid() {
        assertEquals(2022518220215818653L,
                ObjectStreamClass.lookup(WifiAccessPointWithPower.class).getSerialVersionUID());
    }
}
