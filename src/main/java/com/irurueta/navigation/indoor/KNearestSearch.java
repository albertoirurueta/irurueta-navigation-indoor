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

import java.util.Collection;
import java.util.List;
import java.util.function.ToDoubleFunction;

/**
 * Search of the nearest elements of a collection, shared by k-nearest finders, which only differ in how distances are
 * computed.
 */
final class KNearestSearch {

    /**
     * Constructor.
     */
    private KNearestSearch() {
    }

    /**
     * Finds the element at the smallest distance. When several elements are at the same distance, the first one is
     * returned.
     *
     * @param candidates  elements to search.
     * @param sqrDistance computes the squared distance of an element.
     * @param <T>         type of elements.
     * @return nearest element or null if none could be found.
     */
    static <T> T findNearest(
            final Collection<? extends T> candidates, final ToDoubleFunction<? super T> sqrDistance) {
        var bestSqrDist = Double.MAX_VALUE;
        T result = null;
        for (final var candidate : candidates) {
            final var sqrDist = sqrDistance.applyAsDouble(candidate);
            if (sqrDist < bestSqrDist) {
                bestSqrDist = sqrDist;
                result = candidate;
            }
        }

        return result;
    }

    /**
     * Finds the k elements at the smallest distances. When several elements are at the same distance, they keep the
     * order in which they are found.
     *
     * @param candidates          elements to search.
     * @param sqrDistance         computes the squared distance of an element.
     * @param k                   number of nearest elements to find. Must be at least 1.
     * @param nearest             list where found nearest elements will be stored ordered from closest to farthest.
     *                            Its previous contents are removed.
     * @param nearestSqrDistances list where squared distances of found elements will be stored. Its previous contents
     *                            are removed.
     * @param <T>                 type of elements.
     */
    static <T> void findKNearest(
            final Collection<? extends T> candidates, final ToDoubleFunction<? super T> sqrDistance, final int k,
            final List<T> nearest, final List<Double> nearestSqrDistances) {

        nearestSqrDistances.clear();
        nearest.clear();

        var maxSqrDist = Double.MAX_VALUE;
        for (final var candidate : candidates) {
            final var sqrDist = sqrDistance.applyAsDouble(candidate);
            if (sqrDist < maxSqrDist || nearestSqrDistances.size() < k) {

                // find insertion point
                var pos = -1;
                var i = 0;
                for (final var sd : nearestSqrDistances) {
                    if (sqrDist < sd) {
                        // insertion point found
                        pos = i;
                        break;
                    }
                    i++;
                }

                if (pos >= 0) {
                    nearestSqrDistances.add(pos, sqrDist);
                    nearest.add(pos, candidate);
                } else {
                    nearestSqrDistances.add(sqrDist);
                    nearest.add(candidate);
                }

                // remove results exceeding required number of k neighbours to be found
                if (nearest.size() > k) {
                    nearestSqrDistances.remove(k);
                    nearest.remove(k);
                }

                // update maxSqrDist to the largest squared distance value contained in result list distances
                maxSqrDist = nearestSqrDistances.getLast();
            }
        }
    }
}
