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
import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;

class BeaconIdentifierTest {

    @Test
    void constructor_whenValidAndInvalidArguments_setsValuesOrThrows() {
        // test empty constructor
        var id = new BeaconIdentifier();

        // check
        assertNotNull(id.toString());
        assertEquals(0, id.toInt());
        assertNull(id.toByteArrayOfSpecifiedEndianness(true));
        assertEquals(0, id.getByteCount());
        assertNull(id.toHexString());
        assertNull(id.toUuid());
        assertNull(id.toByteArray());
        assertEquals(0, id.hashCode());

        // test constructor from byte array
        final var r = new Random();

        // length 2
        var value = new byte[2];
        r.nextBytes(value);

        id = new BeaconIdentifier(value);

        // check
        assertEquals(Integer.toString(id.toInt()), id.toString());
        assertTrue(id.toInt() > 0);
        assertArrayEquals(value, id.toByteArrayOfSpecifiedEndianness(true));
        final var reversedValue = id.toByteArrayOfSpecifiedEndianness(false);
        for (var i = 0; i < value.length; i++) {
            assertEquals(reversedValue[value.length - 1 - i], value[i]);
        }
        assertEquals(value.length, id.getByteCount());

        assertNotNull(id.toHexString());
        var id2 = BeaconIdentifier.parse(id.toHexString());
        assertArrayEquals(id.toByteArray(), id2.toByteArray());
        assertEquals(id, id2);
        assertEquals(id.hashCode(), id2.hashCode());

        assertThrows(UnsupportedOperationException.class, id::toUuid);

        // length 16
        value = new byte[16];
        r.nextBytes(value);
        id = new BeaconIdentifier(value);
        assertNotNull(id.toUuid());
        id2 = BeaconIdentifier.parse(id.toUuid().toString());
        assertArrayEquals(id.toByteArray(), id2.toByteArray());
        assertEquals(id, id2);
        assertEquals(id.hashCode(), id2.hashCode());

        // force NullPointerException
        assertThrows(NullPointerException.class, () -> new BeaconIdentifier(null));
    }

    @Test
    void parse_whenStringOfLongIdentifier_returnsEqualIdentifier() {
        // create identifier
        final var randomizer = new UniformRandomizer();

        final var value = randomizer.nextLong();
        final var id = BeaconIdentifier.fromLong(value, Long.SIZE / Byte.SIZE);

        // force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> BeaconIdentifier.fromLong(value, -1));

        // parse
        final var str = id.toString();
        final var id2 = BeaconIdentifier.parse(str);
        final var id3 = BeaconIdentifier.parse(str, Long.SIZE / Byte.SIZE);

        assertEquals(id, id2);
        assertEquals(id, id3);

        // force NullPointerException
        assertThrows(NullPointerException.class, () -> BeaconIdentifier.parse(null));

        // force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> BeaconIdentifier.parse("hello"));
    }

    @Test
    void parse_whenStringOfIntIdentifier_returnsEqualIdentifier() {
        // create identifier
        final var randomizer = new UniformRandomizer();

        final var value = randomizer.nextInt(0, 65535);
        final var id = BeaconIdentifier.fromInt(value);

        // force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> BeaconIdentifier.fromInt(-1));
        assertThrows(IllegalArgumentException.class, () -> BeaconIdentifier.fromInt(65536));

        // parse
        final var str = id.toString();
        final var id2 = BeaconIdentifier.parse(str);

        assertEquals(id, id2);

        // force NullPointerException
        assertThrows(NullPointerException.class, () -> BeaconIdentifier.parse(null));

        // force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> BeaconIdentifier.parse("hello"));
    }

    @Test
    void fromBytes_whenValidAndInvalidArguments_returnsIdentifierOrThrows() {
        final var randomizer = new UniformRandomizer();
        final var value = randomizer.nextLong();
        final var id = BeaconIdentifier.fromLong(value, Long.SIZE / Byte.SIZE);
        final var bytes = id.toByteArray();

        var id2 = BeaconIdentifier.fromBytes(bytes, 0, bytes.length, false);
        assertEquals(id, id2);
        assertArrayEquals(id.toByteArray(), id2.toByteArray());

        // test with little endian
        id2 = BeaconIdentifier.fromBytes(bytes, 0, bytes.length, true);
        final var bytes2 = id2.toByteArray();
        for (var i = 0; i < bytes.length; i++) {
            assertEquals(bytes[i], bytes2[bytes.length - 1 - i]);
        }

        // force NullPointerException
        assertThrows(NullPointerException.class, () -> BeaconIdentifier.fromBytes(null, 0, 1,
                true));

        // force ArrayIndexOutOfBoundsException
        assertThrows(ArrayIndexOutOfBoundsException.class, () -> BeaconIdentifier.fromBytes(bytes, -1,
                bytes.length, true));
        assertThrows(ArrayIndexOutOfBoundsException.class, () -> BeaconIdentifier.fromBytes(bytes, 0,
                bytes.length + 1, true));

        // force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> BeaconIdentifier.fromBytes(bytes, bytes.length, 0,
                true));
        assertThrows(IllegalArgumentException.class, () -> BeaconIdentifier.parse("hello"));
    }

    @Test
    void fromUuid_whenUuidOfIdentifier_returnsEqualIdentifier() {
        final var value = new byte[16];

        final var r = new Random();
        r.nextBytes(value);
        final var id = new BeaconIdentifier(value);

        final var uuid = id.toUuid();
        final var id2 = BeaconIdentifier.fromUuid(uuid);

        // check
        assertEquals(id, id2);
    }

    @Test
    void toString_whenParsedBack_returnsEqualIdentifier() {
        final var r = new Random();
        final var bytes = new byte[16];
        r.nextBytes(bytes);

        final var id = BeaconIdentifier.fromBytes(bytes, 0, bytes.length, false);

        final var str = id.toString();
        assertEquals("0x" + str.replaceAll("-", ""), id.toHexString());

        final var id2 = BeaconIdentifier.parse(str);
        assertEquals(id, id2);
    }

    @Test
    void parse_whenHexWithoutPrefix_returnsExpectedIdentifier() {
        final var r = new Random();
        final var bytes = new byte[32];
        r.nextBytes(bytes);

        final var id = BeaconIdentifier.fromBytes(bytes, 0, bytes.length, false);

        final var str = id.toHexString().substring(2);

        final var id2 = BeaconIdentifier.parse(str);
        final var id3 = BeaconIdentifier.parse(str, 32);
        assertEquals(id, id2);
        assertEquals(id, id3);

        final var id4 = BeaconIdentifier.parse(str, 33);
        assertEquals(str, id4.toHexString().substring(4));

        final var id5 = BeaconIdentifier.parse(str, 31);
        assertEquals(str.substring(2), id5.toHexString().substring(2));

    }

    @Test
    void parse_whenDecimalAboveTwoBytes_returnsEqualIdentifier() {
        final var value = 65536;
        final var id = BeaconIdentifier.fromLong(value, 4);

        final var id2 = BeaconIdentifier.parse(String.valueOf(value), 4);
        assertEquals(id, id2);
    }

    @Test
    void toInt_whenValueFitsTwoBytesOrNot_returnsValueOrThrows() {
        final var randomizer = new UniformRandomizer();
        var value = randomizer.nextInt(0, 65535);
        var id = BeaconIdentifier.fromInt(value);

        assertEquals(value, id.toInt());

        // force UnsupportedOperationException
        value = 65536;
        id = BeaconIdentifier.fromLong(value, 4);
        assertThrows(UnsupportedOperationException.class, id::toInt);
    }

    @Test
    void compareTo_whenSameOrDifferentIdentifiers_returnsExpectedOrder() {
        final var randomizer = new UniformRandomizer();
        final var value = randomizer.nextInt(2, 65535);
        final var id = BeaconIdentifier.fromInt(value);
        final var id2 = BeaconIdentifier.fromInt(value);
        final var id3 = BeaconIdentifier.fromLong(value, 4);
        final var id4 = BeaconIdentifier.fromLong(value, 5);
        final var id5 = BeaconIdentifier.fromInt(value - 1);

        assertEquals(id, id2);
        assertEquals(0, id.compareTo(id2));

        assertNotEquals(new Object(), id);

        assertEquals(-1, id3.compareTo(id4));
        assertEquals(1, id4.compareTo(id3));

        assertEquals(1, id.compareTo(id5));
        assertEquals(-1, id5.compareTo(id));
    }

    @Test
    void compareTo_whenHighBitSet_treatsBytesAsUnsigned() {
        // values whose bytes are 0x80 or above are negative as signed Java bytes,
        // so they must still compare by their unsigned numeric value
        final int[][] pairs = {
                {0x8000, 0x7FFF},
                {0x0080, 0x007F},
                {0xFFFF, 0x0001},
                {0x8001, 0x8000},
                {0xFF00, 0x00FF}
        };
        for (final var pair : pairs) {
            final var bigger = BeaconIdentifier.fromInt(pair[0]);
            final var smaller = BeaconIdentifier.fromInt(pair[1]);
            assertEquals(1, bigger.compareTo(smaller), "0x" + Integer.toHexString(pair[0]));
            assertEquals(-1, smaller.compareTo(bigger), "0x" + Integer.toHexString(pair[1]));
        }

        final var big = BeaconIdentifier.fromLong(0x80000000L, 4);
        final var small = BeaconIdentifier.fromLong(0x7FFFFFFFL, 4);
        assertEquals(1, big.compareTo(small));
        assertEquals(-1, small.compareTo(big));
    }

    @Test
    void compareTo_whenAnyTwoByteValue_followsNumericOrder() {
        for (var value = 1; value <= 65535; value++) {
            final var id = BeaconIdentifier.fromInt(value);
            final var previous = BeaconIdentifier.fromInt(value - 1);
            assertEquals(1, id.compareTo(previous), "value " + value);
            assertEquals(-1, previous.compareTo(id), "value " + value);
        }
    }

    @Test
    void serialization_whenSerializedAndDeserialized_returnsEqualInstance() throws IOException, ClassNotFoundException {
        final var r = new Random();

        final var value = new byte[2];
        r.nextBytes(value);

        final var id1 = new BeaconIdentifier(value);

        // serialize and deserialize
        final var bytes = SerializationHelper.serialize(id1);
        final var id2 = SerializationHelper.deserialize(bytes);

        // check
        assertEquals(id1, id2);
        assertNotSame(id1, id2);
    }

    /**
     * Checks that the serialized form version of {@link BeaconIdentifier} remains the pinned one.
     */
    @Test
    void serialization_whenLookedUp_hasPinnedSerialVersionUid() {
        assertEquals(-6590209068455108357L, ObjectStreamClass.lookup(BeaconIdentifier.class).getSerialVersionUID());
    }
}
