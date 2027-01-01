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
package com.irurueta.navigation.indoor.fingerprint;

import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.Point3D;
import com.irurueta.navigation.LockedException;
import com.irurueta.navigation.NotReadyException;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Random;
import java.util.function.Consumer;

import static com.irurueta.navigation.indoor.fingerprint.BuilderTestData.*;
import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.verify;

/**
 * Tests of the builder of {@link NonLinearFingerprintPositionAndRadioSourceEstimator3D}.
 */
class NonLinearFingerprintPositionAndRadioSourceEstimator3DBuilderTest {

    /**
     * Seed of the random orderings.
     */
    private static final long SEED = 1L;

    /**
     * Number of random orderings.
     */
    private static final int SHUFFLES = 20;

    /**
     * Path-loss exponent set on the builder.
     */
    private static final double PATH_LOSS_EXPONENT = 1.8;

    /**
     * Fallback RSSI standard deviation set on the builder.
     */
    private static final double FALLBACK_STANDARD_DEVIATION = 0.25;

    /**
     * Minimum number of nearest fingerprints set on the builder.
     */
    private static final int MIN_NEAREST = 2;

    /**
     * Maximum number of nearest fingerprints set on the builder.
     */
    private static final int MAX_NEAREST = 30;

    /**
     * Maximum error of an estimated position expressed in meters.
     */
    private static final double MAX_ERROR = 1e-3;

    /**
     * Checks that a builder without values creates the same estimator as the constructor without
     * arguments.
     */
    @Test
    void build_whenNoParameters_usesDefaultValues() {
        assertSameState(new NonLinearFingerprintPositionAndRadioSourceEstimator3D(),
                NonLinearFingerprintPositionAndRadioSourceEstimator3D.builder().build());
    }

    /**
     * Checks that every builder method reaches its getter.
     */
    @Test
    void build_whenAllParametersSet_estimatorHasThoseValues() {
        final var defaults = new NonLinearFingerprintPositionAndRadioSourceEstimator3D();
        final var locatedFingerprints = locatedFingerprints3D();
        final var fingerprint = fingerprint3D();
        final var sources = sources3D();
        final var initialPosition = new InhomogeneousPoint3D(1.5, 2.5, 0.5);
        final var listener = listener();

        final var estimator = NonLinearFingerprintPositionAndRadioSourceEstimator3D.builder()
                .locatedFingerprints(locatedFingerprints)
                .fingerprint(fingerprint)
                .initialPosition(initialPosition)
                .initialLocatedSources(sources)
                .minMaxNearestFingerprints(MIN_NEAREST, MAX_NEAREST)
                .pathLossExponent(PATH_LOSS_EXPONENT)
                .fallbackRssiStandardDeviation(FALLBACK_STANDARD_DEVIATION)
                .useSourcesPathLossExponentWhenAvailable(!defaults.getUseSourcesPathLossExponentWhenAvailable())
                .useNoMeanNearestFingerprintFinder(!defaults.getUseNoMeanNearestFingerprintFinder())
                .fingerprintRssiStandardDeviationPropagated(!defaults.isFingerprintRssiStandardDeviationPropagated())
                .pathlossExponentStandardDeviationPropagated(!defaults.isPathlossExponentStandardDeviationPropagated())
                .fingerprintPositionCovariancePropagated(!defaults.isFingerprintPositionCovariancePropagated())
                .radioSourcePositionCovariancePropagated(!defaults.isRadioSourcePositionCovariancePropagated())
                .listener(listener)
                .build();

        assertSame(locatedFingerprints, estimator.getLocatedFingerprints());
        assertSame(fingerprint, estimator.getFingerprint());
        assertSame(initialPosition, estimator.getInitialPosition());
        assertSame(sources, estimator.getInitialLocatedSources());
        assertEquals(MIN_NEAREST, estimator.getMinNearestFingerprints());
        assertEquals(MAX_NEAREST, estimator.getMaxNearestFingerprints());
        assertEquals(PATH_LOSS_EXPONENT, estimator.getPathLossExponent(), 0.0);
        assertEquals(FALLBACK_STANDARD_DEVIATION, estimator.getFallbackRssiStandardDeviation(), 0.0);
        assertEquals(!defaults.getUseSourcesPathLossExponentWhenAvailable(),
                estimator.getUseSourcesPathLossExponentWhenAvailable());
        assertEquals(!defaults.getUseNoMeanNearestFingerprintFinder(),
                estimator.getUseNoMeanNearestFingerprintFinder());
        assertEquals(!defaults.isFingerprintRssiStandardDeviationPropagated(),
                estimator.isFingerprintRssiStandardDeviationPropagated());
        assertEquals(!defaults.isPathlossExponentStandardDeviationPropagated(),
                estimator.isPathlossExponentStandardDeviationPropagated());
        assertEquals(!defaults.isFingerprintPositionCovariancePropagated(),
                estimator.isFingerprintPositionCovariancePropagated());
        assertEquals(!defaults.isRadioSourcePositionCovariancePropagated(),
                estimator.isRadioSourcePositionCovariancePropagated());
        assertSame(listener, estimator.getListener());
    }

    /**
     * Checks that the order in which the builder methods are called does not change the result.
     */
    @Test
    void build_whenParametersSetInAnyOrder_createsEquivalentEstimators()
            throws LockedException, NotReadyException, FingerprintEstimationException {
        final var defaults = new NonLinearFingerprintPositionAndRadioSourceEstimator3D();
        final var locatedFingerprints = locatedFingerprints3D();
        final var fingerprint = fingerprint3D();
        final var sources = sources3D();
        final var initialPosition = new InhomogeneousPoint3D(1.5, 2.5, 0.5);
        final var listener = listener();
        final var calls =
                new ArrayList<Consumer<NonLinearFingerprintPositionAndRadioSourceEstimator3D.Builder>>(List.of(
                b -> b.locatedFingerprints(locatedFingerprints),
                b -> b.fingerprint(fingerprint),
                b -> b.initialPosition(initialPosition),
                b -> b.initialLocatedSources(sources),
                b -> b.minMaxNearestFingerprints(MIN_NEAREST, MAX_NEAREST),
                b -> b.pathLossExponent(PATH_LOSS_EXPONENT),
                b -> b.fallbackRssiStandardDeviation(FALLBACK_STANDARD_DEVIATION),
                b -> b.useSourcesPathLossExponentWhenAvailable(!defaults.getUseSourcesPathLossExponentWhenAvailable()),
                b -> b.useNoMeanNearestFingerprintFinder(!defaults.getUseNoMeanNearestFingerprintFinder()),
                b -> b.fingerprintRssiStandardDeviationPropagated(
                        !defaults.isFingerprintRssiStandardDeviationPropagated()),
                b -> b.pathlossExponentStandardDeviationPropagated(
                        !defaults.isPathlossExponentStandardDeviationPropagated()),
                b -> b.fingerprintPositionCovariancePropagated(!defaults.isFingerprintPositionCovariancePropagated()),
                b -> b.radioSourcePositionCovariancePropagated(!defaults.isRadioSourcePositionCovariancePropagated()),
                b -> b.listener(listener)));
        final var expected = builder(calls).build();
        expected.estimate();

        final var random = new Random(SEED);
        for (var i = 0; i < SHUFFLES; i++) {
            Collections.shuffle(calls, random);
            final var actual = builder(calls).build();
            actual.estimate();

            assertSameState(expected, actual);
        }
    }

    /**
     * Checks that each call to build returns a new estimator with the same values.
     */
    @Test
    void build_whenCalledTwice_returnsNewInstances() {
        final var builder = NonLinearFingerprintPositionAndRadioSourceEstimator3D.builder()
                .locatedFingerprints(locatedFingerprints3D())
                .fingerprint(fingerprint3D());

        final var estimator1 = builder.build();
        final var estimator2 = builder.build();

        assertNotSame(estimator1, estimator2);
        assertSameState(estimator1, estimator2);
    }

    /**
     * Checks that the last value provided to a method is used.
     */
    @Test
    void builder_whenParameterSetTwice_usesLastValue() {
        final var estimator = NonLinearFingerprintPositionAndRadioSourceEstimator3D.builder()
                .pathLossExponent(PATH_LOSS_EXPONENT)
                .pathLossExponent(FALLBACK_STANDARD_DEVIATION)
                .build();

        assertEquals(FALLBACK_STANDARD_DEVIATION, estimator.getPathLossExponent(), 0.0);
    }

    /**
     * Checks that null values accepted by the setters are accepted by the builder.
     */
    @Test
    void build_whenOptionalParametersAreNull_estimatorHasNullValues() {
        final var estimator = NonLinearFingerprintPositionAndRadioSourceEstimator3D.builder()
                .initialPosition(null)
                .initialLocatedSources(null)
                .listener(null)
                .build();

        assertNull(estimator.getInitialPosition());
        assertNull(estimator.getInitialLocatedSources());
        assertNull(estimator.getListener());
    }

    /**
     * Checks that null located fingerprints or fingerprint are rejected when building.
     */
    @Test
    void build_whenInvalidInputs_throwsException() {
        final var builder1 = NonLinearFingerprintPositionAndRadioSourceEstimator3D.builder()
                .locatedFingerprints(null);
        assertThrows(IllegalArgumentException.class, builder1::build);
        final var builder2 = NonLinearFingerprintPositionAndRadioSourceEstimator3D.builder()
                .fingerprint(null);
        assertThrows(IllegalArgumentException.class, builder2::build);
    }

    /**
     * Checks that invalid values of validated settings are rejected when building.
     */
    @Test
    void build_whenInvalidSettings_throwsException() {
        final var builder1 = NonLinearFingerprintPositionAndRadioSourceEstimator3D.builder()
                .minMaxNearestFingerprints(0, MAX_NEAREST);
        assertThrows(IllegalArgumentException.class, builder1::build);
        final var builder2 = NonLinearFingerprintPositionAndRadioSourceEstimator3D.builder()
                .minMaxNearestFingerprints(MAX_NEAREST, MIN_NEAREST);
        assertThrows(IllegalArgumentException.class, builder2::build);
        final var builder3 = NonLinearFingerprintPositionAndRadioSourceEstimator3D.builder()
                .minMaxNearestFingerprints(-1, MAX_NEAREST);
        assertThrows(IllegalArgumentException.class, builder3::build);
        final var builder4 = NonLinearFingerprintPositionAndRadioSourceEstimator3D.builder()
                .fallbackRssiStandardDeviation(0.0);
        assertThrows(IllegalArgumentException.class, builder4::build);
    }

    /**
     * Checks that a built estimator estimates the position and the radio sources.
     */
    @Test
    void build_whenEstimatorBuilt_estimatesPositionAndSources()
            throws LockedException, NotReadyException, FingerprintEstimationException {
        final var listener = listener();
        final var estimator = NonLinearFingerprintPositionAndRadioSourceEstimator3D.builder()
                .locatedFingerprints(locatedFingerprints3D())
                .fingerprint(fingerprint3D())
                .initialLocatedSources(sources3D())
                .listener(listener)
                .build();
        assertTrue(estimator.isReady());

        estimator.estimate();

        assertTrue(estimator.getEstimatedPosition().distanceTo(position3D()) < MAX_ERROR);
        final var sources = sources3D();
        final var estimatedSources = estimator.getEstimatedLocatedSources();
        assertEquals(sources.size(), estimatedSources.size());
        for (final var estimatedSource : estimatedSources) {
            final var source = sources.get(sources.indexOf(estimatedSource));
            assertTrue(estimatedSource.getPosition().distanceTo(source.getPosition()) < MAX_ERROR);
        }
        verify(listener).onEstimateStart(estimator);
        verify(listener).onEstimateEnd(estimator);
    }

    /**
     * Checks that two estimators have the same class and the same values in all their getters.
     *
     * @param expected expected estimator.
     * @param actual actual estimator.
     */
    private static void assertSameState(
            final NonLinearFingerprintPositionAndRadioSourceEstimator<Point3D> expected,
            final NonLinearFingerprintPositionAndRadioSourceEstimator<Point3D> actual) {
        assertEquals(expected.getClass(), actual.getClass());
        assertEquals(expected.getLocatedFingerprints(), actual.getLocatedFingerprints());
        assertEquals(expected.getFingerprint(), actual.getFingerprint());
        assertEquals(expected.getInitialPosition(), actual.getInitialPosition());
        assertEquals(expected.getListener(), actual.getListener());
        assertEquals(expected.getEstimatedPosition(), actual.getEstimatedPosition());
        assertEquals(expected.getCovariance(), actual.getCovariance());
        assertEquals(expected.getNearestFingerprints(), actual.getNearestFingerprints());
        assertEquals(expected.getInitialLocatedSources(), actual.getInitialLocatedSources());
        assertEquals(expected.getEstimatedLocatedSources(), actual.getEstimatedLocatedSources());
        assertEquals(expected.getEstimatedPositionCovariance(), actual.getEstimatedPositionCovariance());
        assertEquals(expected.getMinNearestFingerprints(), actual.getMinNearestFingerprints());
        assertEquals(expected.getMaxNearestFingerprints(), actual.getMaxNearestFingerprints());
        assertEquals(expected.getNumberOfDimensions(), actual.getNumberOfDimensions());
        assertEquals(expected.isLocked(), actual.isLocked());
        assertEquals(expected.isReady(), actual.isReady());
        assertEquals(expected.getUseSourcesPathLossExponentWhenAvailable(),
                actual.getUseSourcesPathLossExponentWhenAvailable());
        assertEquals(expected.getUseNoMeanNearestFingerprintFinder(), actual.getUseNoMeanNearestFingerprintFinder());
        assertEquals(expected.isFingerprintRssiStandardDeviationPropagated(),
                actual.isFingerprintRssiStandardDeviationPropagated());
        assertEquals(expected.isPathlossExponentStandardDeviationPropagated(),
                actual.isPathlossExponentStandardDeviationPropagated());
        assertEquals(expected.isFingerprintPositionCovariancePropagated(),
                actual.isFingerprintPositionCovariancePropagated());
        assertEquals(expected.isRadioSourcePositionCovariancePropagated(),
                actual.isRadioSourcePositionCovariancePropagated());
        assertEquals(expected.getPathLossExponent(), actual.getPathLossExponent(), 0.0);
        assertEquals(expected.getFallbackRssiStandardDeviation(), actual.getFallbackRssiStandardDeviation(), 0.0);
        assertEquals(expected.getChiSq(), actual.getChiSq(), 0.0);
    }

    /**
     * Creates a mocked listener.
     *
     * @return listener.
     */
    @SuppressWarnings("unchecked")
    private static FingerprintPositionAndRadioSourceEstimatorListener<Point3D> listener() {
        return mock(FingerprintPositionAndRadioSourceEstimatorListener.class);
    }

    /**
     * Creates a builder and applies provided calls to it.
     *
     * @param calls calls to builder methods.
     * @return builder.
     */
    private static NonLinearFingerprintPositionAndRadioSourceEstimator3D.Builder builder(
            final List<Consumer<NonLinearFingerprintPositionAndRadioSourceEstimator3D.Builder>> calls) {
        final var builder = NonLinearFingerprintPositionAndRadioSourceEstimator3D.builder();
        calls.forEach(call -> call.accept(builder));
        return builder;
    }
}
