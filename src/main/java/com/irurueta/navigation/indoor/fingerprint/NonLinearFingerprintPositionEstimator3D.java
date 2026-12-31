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

import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.Point3D;
import com.irurueta.navigation.indoor.RadioSource;
import com.irurueta.navigation.indoor.RadioSourceLocated;
import com.irurueta.navigation.indoor.RssiFingerprint;
import com.irurueta.navigation.indoor.RssiFingerprintLocated;
import com.irurueta.navigation.indoor.RssiReading;

import java.util.List;

/**
 * 3D position estimator based on located fingerprints containing only RSSI readings and
 * having as well prior knowledge of the location of radio sources associated to those
 * readings.
 * This is a base implementation for all implementations using different orders of
 * Taylor approximation to estimate position.
 */
@SuppressWarnings("DuplicatedCode")
public abstract class NonLinearFingerprintPositionEstimator3D extends NonLinearFingerprintPositionEstimator<Point3D> {

    /**
     * Constructor.
     */
    protected NonLinearFingerprintPositionEstimator3D() {
    }

    /**
     * Constructor.
     *
     * @param listener listener in charge of handling events.
     */
    protected NonLinearFingerprintPositionEstimator3D(final FingerprintPositionEstimatorListener<Point3D> listener) {
        super(listener);
    }

    /**
     * Constructor.
     *
     * @param locatedFingerprints located fingerprints containing RSSI readings.
     * @param fingerprint         fingerprint containing readings at an unknown location
     *                            for provided located fingerprints.
     * @param sources             located radio sources.
     * @throws IllegalArgumentException if provided non located fingerprint is null,
     *                                  located fingerprints value is null or there are not enough fingerprints or
     *                                  readings within provided fingerprints (for 3D position estimation 3 located
     *                                  total readings are required among all fingerprints).
     */
    protected NonLinearFingerprintPositionEstimator3D(
            final List<? extends RssiFingerprintLocated<? extends RadioSource,
                    ? extends RssiReading<? extends RadioSource>, Point3D>> locatedFingerprints,
            final RssiFingerprint<? extends RadioSource,
                    ? extends RssiReading<? extends RadioSource>> fingerprint,
            final List<? extends RadioSourceLocated<Point3D>> sources) {
        super(locatedFingerprints, fingerprint, sources);
    }

    /**
     * Constructor.
     *
     * @param locatedFingerprints located fingerprints containing RSSI readings.
     * @param fingerprint         fingerprint containing readings at an unknown location
     *                            for provided located fingerprints.
     * @param sources             located radio sources.
     * @param listener            listener in charge of handling events.
     * @throws IllegalArgumentException if provided non located fingerprint is null,
     *                                  located fingerprints value is null or there are not enough fingerprints or
     *                                  readings within provided fingerprints (for 3D position estimation 3 located
     *                                  total readings are required among all fingerprints).
     */
    protected NonLinearFingerprintPositionEstimator3D(
            final List<? extends RssiFingerprintLocated<? extends RadioSource,
                    ? extends RssiReading<? extends RadioSource>, Point3D>> locatedFingerprints,
            final RssiFingerprint<? extends RadioSource,
                    ? extends RssiReading<? extends RadioSource>> fingerprint,
            final List<? extends RadioSourceLocated<Point3D>> sources,
            final FingerprintPositionEstimatorListener<Point3D> listener) {
        super(locatedFingerprints, fingerprint, sources, listener);
    }

    /**
     * Gets number of dimensions of points.
     *
     * @return number of dimensions of points.
     */
    @Override
    public int getNumberOfDimensions() {
        return Point3D.POINT3D_INHOMOGENEOUS_COORDINATES_LENGTH;
    }

    /**
     * Gets estimated position or null if not available yet.
     *
     * @return estimated position or null.
     */
    @Override
    public Point3D getEstimatedPosition() {
        if (estimatedPositionCoordinates == null) {
            return null;
        }

        final var result = new InhomogeneousPoint3D();
        getEstimatedPosition(result);
        return result;
    }

    /**
     * Creates an instance of a non-linear 3D position estimator using provided type.
     *
     * @param type type to be used.
     * @return a non-linear 3D position estimator.
     */
    public static NonLinearFingerprintPositionEstimator3D create(final NonLinearFingerprintPositionEstimatorType type) {
        return switch (type) {
            case THIRD_ORDER -> new ThirdOrderNonLinearFingerprintPositionEstimator3D();
            case SECOND_ORDER -> new SecondOrderNonLinearFingerprintPositionEstimator3D();
            default -> new FirstOrderNonLinearFingerprintPositionEstimator3D();
        };
    }

    /**
     * Creates an instance of a non-linear 3D position estimator using provided type.
     *
     * @return a non-linear 3D position estimator.
     */
    public static NonLinearFingerprintPositionEstimator3D create() {
        return create(DEFAULT_TYPE);
    }

    /**
     * Creates a builder of {@link NonLinearFingerprintPositionEstimator3D} instances of the provided type.
     *
     * @param type type of the estimators to be built.
     * @return a new builder.
     */
    public static Builder builder(final NonLinearFingerprintPositionEstimatorType type) {
        return new Builder(type);
    }

    /**
     * Builder of {@link NonLinearFingerprintPositionEstimator3D} instances.
     */
    public static final class Builder extends
            NonLinearFingerprintPositionEstimator.Builder<Point3D,
                    NonLinearFingerprintPositionEstimator3D, Builder> {

        /**
         * Type of the estimators to be built.
         */
        private final NonLinearFingerprintPositionEstimatorType type;

        /**
         * Constructor.
         *
         * @param type type of the estimators to be built.
         */
        private Builder(final NonLinearFingerprintPositionEstimatorType type) {
            this.type = type;
        }

        @Override
        Builder self() {
            return this;
        }

        @Override
        NonLinearFingerprintPositionEstimator3D create() {
            return NonLinearFingerprintPositionEstimator3D.create(type);
        }
    }
}
