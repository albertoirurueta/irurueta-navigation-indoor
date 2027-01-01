/*
 * Copyright (C) 2027 Alberto Irurueta Carro (alberto@irurueta.com)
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

import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.Arguments;
import org.junit.jupiter.params.provider.MethodSource;

import java.io.ObjectStreamClass;
import java.util.stream.Stream;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.params.provider.Arguments.arguments;

/**
 * Checks the pinned serialized form version of the serializable classes that have no test class of their own.
 */
class SerialVersionUidTest {

    /**
     * Checks that the serialized form version of a class remains the pinned one.
     *
     * @param clazz    serializable class to be checked.
     * @param expected pinned serialized form version.
     */
    @ParameterizedTest
    @MethodSource("pinnedVersions")
    void serialization_whenLookedUp_hasPinnedSerialVersionUid(final Class<?> clazz, final long expected) {
        assertEquals(expected, ObjectStreamClass.lookup(clazz).getSerialVersionUID());
    }

    /**
     * Provides the classes to be checked along with their pinned serialized form versions.
     *
     * @return arguments of the parameterized test.
     */
    private static Stream<Arguments> pinnedVersions() {
        return Stream.of(
                arguments(BeaconLocated.class, -5773619582152786317L),
                arguments(BeaconWithPowerAndLocated.class, 6993697332112817476L),
                arguments(RangingAndRssiFingerprintLocated.class, -3017118810437877883L),
                arguments(RangingAndRssiReadingLocated.class, 942851933822841753L),
                arguments(RangingFingerprintLocated.class, 3113143905202886206L),
                arguments(RangingReadingLocated.class, 996881906513917101L),
                arguments(Reading.class, -6424821166230071177L),
                arguments(RssiFingerprintLocated.class, -4005822419519540123L),
                arguments(RssiReadingLocated.class, 4370388316657373680L),
                arguments(WifiAccessPointLocated.class, 7030804238792318060L),
                arguments(WifiAccessPointWithPowerAndLocated.class, 7755203222445779029L));
    }
}
