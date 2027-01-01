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
package com.irurueta.navigation.indoor.fingerprint;

import com.irurueta.geometry.Point;
import com.irurueta.navigation.indoor.RadioSource;
import com.irurueta.navigation.indoor.RadioSourceKNearestFinder;
import com.irurueta.navigation.indoor.RadioSourceNoMeanKNearestFinder;
import com.irurueta.navigation.indoor.RssiFingerprint;
import com.irurueta.navigation.indoor.RssiFingerprintLocated;
import com.irurueta.navigation.indoor.RssiReading;

import java.util.Collection;
import java.util.List;

/**
 * Searches the located fingerprints nearest to a given one on behalf of fingerprint estimators, using either
 * a finder which removes mean effects from RSSI readings or one which uses them directly.
 *
 * @param <P> a {@link Point} type.
 */
final class NearestFingerprintsFinder<P extends Point<?>> {

    /**
     * Finder removing mean effects, or null if readings are directly used.
     */
    private final RadioSourceNoMeanKNearestFinder<P, RadioSource> noMeanFinder;

    /**
     * Finder directly using readings, or null if mean effects are removed.
     */
    private final RadioSourceKNearestFinder<P, RadioSource> finder;

    /**
     * Constructor.
     *
     * @param locatedFingerprints               located fingerprints to be searched.
     * @param useNoMeanNearestFingerprintFinder true to remove mean effects from readings, false to use them
     *                                          directly.
     * @throws IllegalArgumentException if located fingerprints are null.
     */
    @SuppressWarnings("unchecked")
    NearestFingerprintsFinder(
            final List<? extends RssiFingerprintLocated<? extends RadioSource,
                    ? extends RssiReading<? extends RadioSource>, P>> locatedFingerprints,
            final boolean useNoMeanNearestFingerprintFinder) {
        final var fingerprints = (Collection<RssiFingerprintLocated<RadioSource,
                RssiReading<RadioSource>, P>>) locatedFingerprints;
        if (useNoMeanNearestFingerprintFinder) {
            noMeanFinder = new RadioSourceNoMeanKNearestFinder<>(fingerprints);
            finder = null;
        } else {
            noMeanFinder = null;
            finder = new RadioSourceKNearestFinder<>(fingerprints);
        }
    }

    /**
     * Finds the k located fingerprints nearest to provided one based on their RSSI readings.
     *
     * @param fingerprint fingerprint at an unknown location.
     * @param k           number of nearest fingerprints to find.
     * @return nearest located fingerprints.
     */
    @SuppressWarnings("unchecked")
    List<RssiFingerprintLocated<RadioSource, RssiReading<RadioSource>, P>> findKNearestTo(
            final RssiFingerprint<? extends RadioSource, ? extends RssiReading<? extends RadioSource>> fingerprint,
            final int k) {
        final var target = (RssiFingerprint<RadioSource, RssiReading<RadioSource>>) fingerprint;
        return noMeanFinder != null ? noMeanFinder.findKNearestTo(target, k) : finder.findKNearestTo(target, k);
    }
}
