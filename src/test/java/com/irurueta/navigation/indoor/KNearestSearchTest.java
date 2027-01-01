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

import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNull;

/**
 * Tests for {@link KNearestSearch}.
 */
class KNearestSearchTest {

    /**
     * Number of nearest elements requested in tests.
     */
    private static final int K = 3;

    /**
     * Checks that no element is found in an empty collection.
     */
    @Test
    void findNearest_whenNoCandidates_returnsNull() {
        assertNull(KNearestSearch.findNearest(List.<Double>of(), Double::doubleValue));
    }

    /**
     * Checks that the first element at the smallest distance is found.
     */
    @Test
    void findNearest_whenTie_returnsFirstNearest() {
        final var candidates = List.of("ccc", "a", "b");

        assertEquals("a", KNearestSearch.findNearest(candidates, String::length));
    }

    /**
     * Checks that previous contents are removed and the k nearest elements are returned in order.
     */
    @Test
    void findKNearest_whenMoreCandidatesThanK_returnsNearestOrdered() {
        final var candidates = List.of("dddd", "ccc", "a", "ee", "b");
        final var nearest = new ArrayList<>(List.of("previous"));
        final var distances = new ArrayList<>(List.of(-1.0));

        KNearestSearch.findKNearest(candidates, String::length, K, nearest, distances);

        assertEquals(List.of("a", "b", "ee"), nearest);
        assertEquals(List.of(1.0, 1.0, 2.0), distances);
    }
}
