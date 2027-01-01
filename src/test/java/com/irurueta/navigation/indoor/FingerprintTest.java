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

import org.junit.jupiter.api.Test;

import java.io.IOException;
import java.io.ObjectStreamClass;
import java.util.ArrayList;

import static org.junit.jupiter.api.Assertions.*;

class FingerprintTest {

    @Test
    void constructor_whenValidAndInvalidArguments_setsValuesOrThrows() {
        // empty constructor
        var fingerprint = new Fingerprint<>();

        // check
        assertNotNull(fingerprint.getReadings());
        assertTrue(fingerprint.getReadings().isEmpty());

        // constructor with readings
        final var readings = new ArrayList<Reading<RadioSource>>();
        fingerprint = new Fingerprint<>(readings);

        // check
        assertEquals(readings, fingerprint.getReadings());
        assertNotSame(readings, fingerprint.getReadings());

        // force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> new Fingerprint<>(null));
    }

    @Test
    void setReadings_whenValidAndInvalidValues_updatesOnlyWithValidOnes() {
        final var fingerprint = new Fingerprint<>();

        // check
        assertNotNull(fingerprint.getReadings());
        assertTrue(fingerprint.getReadings().isEmpty());

        // set new value
        final var readings = new ArrayList<Reading<RadioSource>>();
        fingerprint.setReadings(readings);

        // check
        assertEquals(readings, fingerprint.getReadings());
        assertNotSame(readings, fingerprint.getReadings());

        // force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> fingerprint.setReadings(null));
    }

    @Test
    void serialization_whenSerializedAndDeserialized_returnsEqualInstance() throws IOException, ClassNotFoundException {
        final var readings = new ArrayList<Reading<RadioSource>>();
        final var fingerprint1 = new Fingerprint<>(readings);

        assertEquals(readings, fingerprint1.getReadings());
        assertNotSame(readings, fingerprint1.getReadings());

        // serialize and deserialize
        final var bytes = SerializationHelper.serialize(fingerprint1);
        final var fingerprint2 = SerializationHelper.<Fingerprint<RadioSource, Reading<RadioSource>>>deserialize(bytes);

        // check
        assertNotSame(fingerprint1, fingerprint2);
        assertEquals(fingerprint1.getReadings(), fingerprint2.getReadings());
    }

    /**
     * Checks that the serialized form version of {@link Fingerprint} remains the pinned one.
     */
    @Test
    void serialization_whenLookedUp_hasPinnedSerialVersionUid() {
        assertEquals(3585544729463318490L, ObjectStreamClass.lookup(Fingerprint.class).getSerialVersionUID());
    }
}
