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
package com.irurueta.navigation.indoor.radiosource;

import com.irurueta.geometry.Point3D;
import com.irurueta.navigation.indoor.*;

import java.util.List;

/**
 * Estimates 3D position, transmitted power and path loss exponent of a
 * radio source (e.g. Wi-Fi access point or bluetooth beacon) assuming
 * that the ranging data is available to obtain position with greater
 * accuracy and that the radio source emits isotropically following the
 * expression below:
 * Pr = Pt*Gt*Gr*lambda^2 / (4*pi*d)^2,
 * where Pr is the received power (expressed in mW),
 * Gt is the Gain of the transmission antenna
 * Gr is the Gain of the receiver antenna
 * d is the distance between emitter and receiver
 * and lambda is the wavelength and is equal to: lambda = c / f,
 * where c is the speed of light
 * and f is the carrier frequency of the radio signal.
 * Because usually information about the antenna of the radio source cannot be
 * retrieved (because many measurements are made on unknown devices where
 * physical access is not possible), this implementation will estimate the
 * equivalent transmitted power as: Pte = Pt * Gt * Gr.
 * If Readings contain RSSI standard deviations, those values will be used,
 * otherwise it will be assumed an RSSI standard deviation of 1 dB.
 * <p>
 * This implementation is like RangingAndRssiRadioSourceEstimator3D but allows mixing
 * different kinds of located radio source readings (ranging, RSSI and ranging+RSSI).
 *
 * @param <S> a {@link RadioSource} type.
 */
public class MixedRadioSourceEstimator3D<S extends RadioSource> extends MixedRadioSourceEstimator<S, Point3D> {

    /**
     * Constructor.
     */
    public MixedRadioSourceEstimator3D() {
        super();
    }

    /**
     * Constructor.
     * Sets radio signal readings belonging to the same radio source.
     *
     * @param readings radio signal readings belonging to the same
     *                 radio sources.
     * @throws IllegalArgumentException if readings are not valid.
     */
    public MixedRadioSourceEstimator3D(final List<? extends ReadingLocated<Point3D>> readings) {
        super(readings);
    }

    /**
     * Constructor.
     *
     * @param listener listener in charge of attending events raised by this instance.
     */
    public MixedRadioSourceEstimator3D(final MixedRadioSourceEstimatorListener<S, Point3D> listener) {
        super(listener);
    }

    /**
     * Constructor.
     * Sets radio signal readings belonging to the same radio source.
     *
     * @param readings radio signal readings belonging to the same radio source.
     * @param listener listener in charge of attending events raised by this instance.
     * @throws IllegalArgumentException if readings are not valid.
     */
    public MixedRadioSourceEstimator3D(
            final List<? extends ReadingLocated<Point3D>> readings,
            final MixedRadioSourceEstimatorListener<S, Point3D> listener) {
        super(readings, listener);
    }

    /**
     * Gets number of dimensions of position points.
     *
     * @return number of dimensions of position points.
     */
    @Override
    public int getNumberOfDimensions() {
        return Point3D.POINT3D_INHOMOGENEOUS_COORDINATES_LENGTH;
    }

    /**
     * Gets estimated located radio source.
     *
     * @return estimated located radio source or null.
     */
    @SuppressWarnings({"unchecked", "DuplicatedCode"})
    @Override
    public RadioSourceLocated<Point3D> getEstimatedRadioSource() {
        final var readings = getReadings();
        if (readings == null || readings.isEmpty()) {
            return null;
        }

        final S source = EstimationHelper.sourceOf(readings.getFirst());
        if (source == null) {
            return null;
        }

        final var estimatedPosition = getEstimatedPosition();
        if (estimatedPosition == null) {
            return null;
        }

        return LocatedRadioSources.mixed3D(source, estimatedPosition, getEstimatedPositionCovariance(),
                new PowerEstimation(getEstimatedTransmittedPowerdBm(), getEstimatedTransmittedPowerVariance(),
                        getEstimatedPathLossExponent(), getEstimatedPathLossExponentVariance()));
    }

    /**
     * Creates a builder of {@link MixedRadioSourceEstimator3D} instances.
     *
     * @param <S> a {@link RadioSource} type.
     * @return a new builder.
     */
    public static <S extends RadioSource> Builder<S> builder() {
        return new Builder<>();
    }

    /**
     * Creates inner estimators if needed.
     */
    @Override
    protected void createInnerEstimatorsIfNeeded() {
        if (rangingInnerEstimator == null) {
            rangingInnerEstimator = new RangingRadioSourceEstimator3D<>();
        }

        if (rssiInnerEstimator == null && (transmittedPowerEstimationEnabled || pathLossEstimationEnabled)) {
            rssiInnerEstimator = new RssiRadioSourceEstimator3D<>();
        }
    }

    /**
     * Builder of {@link MixedRadioSourceEstimator3D} instances.
     *
     * @param <S> a {@link RadioSource} type.
     */
    public static final class Builder<S extends RadioSource>
            extends MixedRadioSourceEstimator.Builder<S, Point3D,
            MixedRadioSourceEstimator3D<S>, Builder<S>> {

        /**
         * Constructor.
         */
        private Builder() {
        }

        @Override
        Builder<S> self() {
            return this;
        }

        @Override
        MixedRadioSourceEstimator3D<S> create() {
            return new MixedRadioSourceEstimator3D<>();
        }
    }
}
