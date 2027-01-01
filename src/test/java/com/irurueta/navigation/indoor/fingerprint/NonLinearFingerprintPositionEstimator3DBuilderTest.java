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
import com.irurueta.navigation.indoor.RadioSource;
import com.irurueta.navigation.indoor.RssiFingerprintLocated3D;
import com.irurueta.navigation.indoor.RssiReading;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Random;
import java.util.function.Consumer;

import static com.irurueta.navigation.indoor.fingerprint.BuilderTestData.*;
import static com.irurueta.navigation.indoor.fingerprint.NonLinearFingerprintPositionEstimatorType.*;
import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.verify;

/**
 * Tests of the builder of {@link NonLinearFingerprintPositionEstimator3D}.
 */
class NonLinearFingerprintPositionEstimator3DBuilderTest {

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
    private static final double MAX_ERROR = 0.5;

    /**
     * Checks that a builder without values creates the same estimator as the factory method for every type.
     */
    @Test
    void build_whenNoParameters_usesDefaultValues() {
        for (final var type : NonLinearFingerprintPositionEstimatorType.values()) {
            assertSameState(NonLinearFingerprintPositionEstimator3D.create(type),
                    NonLinearFingerprintPositionEstimator3D.builder(type).build());
        }
    }

    /**
     * Checks that the built estimator has the class and type of the builder.
     */
    @Test
    void build_whenTypeSet_returnsEstimatorOfThatType() {
        final var first = NonLinearFingerprintPositionEstimator3D.builder(FIRST_ORDER).build();
        assertEquals(FirstOrderNonLinearFingerprintPositionEstimator3D.class, first.getClass());
        assertEquals(FIRST_ORDER, first.getType());
        final var second = NonLinearFingerprintPositionEstimator3D.builder(SECOND_ORDER).build();
        assertEquals(SecondOrderNonLinearFingerprintPositionEstimator3D.class, second.getClass());
        assertEquals(SECOND_ORDER, second.getType());
        final var third = NonLinearFingerprintPositionEstimator3D.builder(THIRD_ORDER).build();
        assertEquals(ThirdOrderNonLinearFingerprintPositionEstimator3D.class, third.getClass());
        assertEquals(THIRD_ORDER, third.getType());
    }

    /**
     * Checks that every builder method reaches its getter.
     */
    @Test
    void build_whenAllParametersSet_estimatorHasThoseValues() {
        final var defaults = NonLinearFingerprintPositionEstimator3D.create(THIRD_ORDER);
        final var locatedFingerprints = locatedFingerprints3D();
        final var fingerprint = fingerprint3D();
        final var sources = sources3D();
        final var initialPosition = new InhomogeneousPoint3D(1.5, 2.5, 0.5);
        final var listener = listener();

        final var estimator = NonLinearFingerprintPositionEstimator3D.builder(THIRD_ORDER)
                .locatedFingerprints(locatedFingerprints)
                .fingerprint(fingerprint)
                .initialPosition(initialPosition)
                .sources(sources)
                .minMaxNearestFingerprints(MIN_NEAREST, MAX_NEAREST)
                .pathLossExponent(PATH_LOSS_EXPONENT)
                .fallbackRssiStandardDeviation(FALLBACK_STANDARD_DEVIATION)
                .useSourcesPathLossExponentWhenAvailable(!defaults.getUseSourcesPathLossExponentWhenAvailable())
                .useNoMeanNearestFingerprintFinder(!defaults.getUseNoMeanNearestFingerprintFinder())
                .meansFromFingerprintReadingsRemoved(!defaults.isMeansFromFingerprintReadingsRemoved())
                .fingerprintRssiStandardDeviationPropagated(!defaults.isFingerprintRssiStandardDeviationPropagated())
                .pathlossExponentStandardDeviationPropagated(!defaults.isPathlossExponentStandardDeviationPropagated())
                .fingerprintPositionCovariancePropagated(!defaults.isFingerprintPositionCovariancePropagated())
                .radioSourcePositionCovariancePropagated(!defaults.isRadioSourcePositionCovariancePropagated())
                .listener(listener)
                .build();

        assertSame(locatedFingerprints, estimator.getLocatedFingerprints());
        assertSame(fingerprint, estimator.getFingerprint());
        assertSame(initialPosition, estimator.getInitialPosition());
        assertSame(sources, estimator.getSources());
        assertEquals(MIN_NEAREST, estimator.getMinNearestFingerprints());
        assertEquals(MAX_NEAREST, estimator.getMaxNearestFingerprints());
        assertEquals(PATH_LOSS_EXPONENT, estimator.getPathLossExponent(), 0.0);
        assertEquals(FALLBACK_STANDARD_DEVIATION, estimator.getFallbackRssiStandardDeviation(), 0.0);
        assertEquals(!defaults.getUseSourcesPathLossExponentWhenAvailable(),
                estimator.getUseSourcesPathLossExponentWhenAvailable());
        assertEquals(!defaults.getUseNoMeanNearestFingerprintFinder(),
                estimator.getUseNoMeanNearestFingerprintFinder());
        assertEquals(!defaults.isMeansFromFingerprintReadingsRemoved(),
                estimator.isMeansFromFingerprintReadingsRemoved());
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
        final var defaults = NonLinearFingerprintPositionEstimator3D.create(THIRD_ORDER);
        final var locatedFingerprints = locatedFingerprints3D();
        final var fingerprint = fingerprint3D();
        final var sources = sources3D();
        final var initialPosition = new InhomogeneousPoint3D(1.5, 2.5, 0.5);
        final var listener = listener();
        final var calls = new ArrayList<Consumer<NonLinearFingerprintPositionEstimator3D.Builder>>(List.of(
                b -> b.locatedFingerprints(locatedFingerprints),
                b -> b.fingerprint(fingerprint),
                b -> b.initialPosition(initialPosition),
                b -> b.sources(sources),
                b -> b.minMaxNearestFingerprints(MIN_NEAREST, MAX_NEAREST),
                b -> b.pathLossExponent(PATH_LOSS_EXPONENT),
                b -> b.fallbackRssiStandardDeviation(FALLBACK_STANDARD_DEVIATION),
                b -> b.useSourcesPathLossExponentWhenAvailable(!defaults.getUseSourcesPathLossExponentWhenAvailable()),
                b -> b.useNoMeanNearestFingerprintFinder(!defaults.getUseNoMeanNearestFingerprintFinder()),
                b -> b.meansFromFingerprintReadingsRemoved(!defaults.isMeansFromFingerprintReadingsRemoved()),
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
        final var builder = NonLinearFingerprintPositionEstimator3D.builder(THIRD_ORDER)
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
        final var estimator = NonLinearFingerprintPositionEstimator3D.builder(THIRD_ORDER)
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
        final var estimator = NonLinearFingerprintPositionEstimator3D.builder(THIRD_ORDER)
                .initialPosition(null)
                .listener(null)
                .build();

        assertNull(estimator.getInitialPosition());
        assertNull(estimator.getListener());
    }

    /**
     * Checks that invalid located fingerprints, fingerprint or sources are rejected when building.
     */
    @Test
    void build_whenInvalidInputs_throwsException() {
        final var builder1 = NonLinearFingerprintPositionEstimator3D.builder(THIRD_ORDER)
                .locatedFingerprints(null);
        assertThrows(IllegalArgumentException.class, builder1::build);
        final var builder2 = NonLinearFingerprintPositionEstimator3D.builder(THIRD_ORDER)
                .fingerprint(null);
        assertThrows(IllegalArgumentException.class, builder2::build);
        final var builder3 = NonLinearFingerprintPositionEstimator3D.builder(THIRD_ORDER)
                .locatedFingerprints(Collections.emptyList());
        assertThrows(IllegalArgumentException.class, builder3::build);
        final var builder4 = NonLinearFingerprintPositionEstimator3D.builder(THIRD_ORDER)
                .locatedFingerprints(tooFewFingerprints());
        assertThrows(IllegalArgumentException.class, builder4::build);
        final var builder5 = NonLinearFingerprintPositionEstimator3D.builder(THIRD_ORDER)
                .sources(null);
        assertThrows(IllegalArgumentException.class, builder5::build);
    }

    /**
     * Checks that invalid values of validated settings are rejected when building.
     */
    @Test
    void build_whenInvalidSettings_throwsException() {
        final var builder1 = NonLinearFingerprintPositionEstimator3D.builder(THIRD_ORDER)
                .minMaxNearestFingerprints(0, MAX_NEAREST);
        assertThrows(IllegalArgumentException.class, builder1::build);
        final var builder2 = NonLinearFingerprintPositionEstimator3D.builder(THIRD_ORDER)
                .minMaxNearestFingerprints(MAX_NEAREST, MIN_NEAREST);
        assertThrows(IllegalArgumentException.class, builder2::build);
        final var builder3 = NonLinearFingerprintPositionEstimator3D.builder(THIRD_ORDER)
                .minMaxNearestFingerprints(-1, -1);
        assertThrows(IllegalArgumentException.class, builder3::build);
        final var builder4 = NonLinearFingerprintPositionEstimator3D.builder(THIRD_ORDER)
                .fallbackRssiStandardDeviation(0.0);
        assertThrows(IllegalArgumentException.class, builder4::build);
    }

    /**
     * Checks that a built estimator estimates the position with every type.
     */
    @Test
    void build_whenEstimatorBuilt_estimatesPosition()
            throws LockedException, NotReadyException, FingerprintEstimationException {
        for (final var type : NonLinearFingerprintPositionEstimatorType.values()) {
            final var listener = listener();
            final var estimator = NonLinearFingerprintPositionEstimator3D.builder(type)
                    .locatedFingerprints(locatedFingerprints3D())
                    .fingerprint(fingerprint3D())
                    .sources(sources3D())
                    .minMaxNearestFingerprints(MIN_NEAREST, MAX_NEAREST)
                    .listener(listener)
                    .build();
            assertTrue(estimator.isReady());

            estimator.estimate();

            assertTrue(estimator.getEstimatedPosition().distanceTo(position3D()) < MAX_ERROR);
            verify(listener).onEstimateStart(estimator);
            verify(listener).onEstimateEnd(estimator);
        }
    }

    /**
     * Checks that two estimators have the same class and the same values in all their getters.
     *
     * @param expected expected estimator.
     * @param actual actual estimator.
     */
    private static void assertSameState(
            final NonLinearFingerprintPositionEstimator<Point3D> expected,
            final NonLinearFingerprintPositionEstimator<Point3D> actual) {
        assertEquals(expected.getClass(), actual.getClass());
        assertEquals(expected.getLocatedFingerprints(), actual.getLocatedFingerprints());
        assertEquals(expected.getFingerprint(), actual.getFingerprint());
        assertEquals(expected.getInitialPosition(), actual.getInitialPosition());
        assertEquals(expected.getListener(), actual.getListener());
        assertEquals(expected.getEstimatedPosition(), actual.getEstimatedPosition());
        assertEquals(expected.getCovariance(), actual.getCovariance());
        assertEquals(expected.getNearestFingerprints(), actual.getNearestFingerprints());
        assertEquals(expected.getSources(), actual.getSources());
        assertEquals(expected.getMinNearestFingerprints(), actual.getMinNearestFingerprints());
        assertEquals(expected.getMaxNearestFingerprints(), actual.getMaxNearestFingerprints());
        assertEquals(expected.getNumberOfDimensions(), actual.getNumberOfDimensions());
        assertEquals(expected.isLocked(), actual.isLocked());
        assertEquals(expected.isReady(), actual.isReady());
        assertEquals(expected.getUseSourcesPathLossExponentWhenAvailable(),
                actual.getUseSourcesPathLossExponentWhenAvailable());
        assertEquals(expected.getUseNoMeanNearestFingerprintFinder(), actual.getUseNoMeanNearestFingerprintFinder());
        assertEquals(expected.isMeansFromFingerprintReadingsRemoved(), actual.isMeansFromFingerprintReadingsRemoved());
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
    private static FingerprintPositionEstimatorListener<Point3D> listener() {
        return mock(FingerprintPositionEstimatorListener.class);
    }

    /**
     * Creates a builder and applies provided calls to it.
     *
     * @param calls calls to builder methods.
     * @return builder.
     */
    private static NonLinearFingerprintPositionEstimator3D.Builder builder(
            final List<Consumer<NonLinearFingerprintPositionEstimator3D.Builder>> calls) {
        final var builder = NonLinearFingerprintPositionEstimator3D.builder(THIRD_ORDER);
        calls.forEach(call -> call.accept(builder));
        return builder;
    }

    /**
     * Creates a single located fingerprint without readings, which is not enough to estimate a position.
     *
     * @return located fingerprints.
     */
    private static List<RssiFingerprintLocated3D<RadioSource, RssiReading<RadioSource>>> tooFewFingerprints() {
        return List.of(new RssiFingerprintLocated3D<>(Collections.emptyList(), position3D()));
    }
}
