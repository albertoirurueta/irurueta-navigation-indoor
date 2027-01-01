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

import com.irurueta.geometry.Point2D;
import com.irurueta.navigation.LockedException;
import com.irurueta.navigation.indoor.*;

import java.util.List;

/**
 * Robustly estimate 2D position, transmitted power and path-loss exponent of a radio
 * source (e.g. Wi-Fi access point or bluetooth beacon), by discarding
 * outliers and assuming that the ranging data is available to obtain position with
 * greater accuracy and that the radio source emits isotropically following the
 * expression below:
 * Pr = Pt*Gt*Gr*lambda^2 / (4*pi*d)^2,
 * where Pr is the received power (expressed in mW),
 * Gt is the Gain of the transmission antenna
 * Gr is the Gain of the receiver antenna
 * d is the distance between emitter and receiver
 * and lambda is the wavelength and is equal to: lambda = c / f,
 * where c is the speed of light
 * and f is the carrier frequency of the radio signal.
 * <p>
 * Implementations of this class sequentially estimate position and then remaining
 * parameters. First ranging data is used to robustly estimate position and then
 * remaining parameters are robustly estimated using former estimated position as
 * an initial guess.
 * <p>
 * Because usually information about the antenna of the radio source cannot be
 * retrieved (because many measurements are made on unknown devices where
 * physical access is not possible), this implementation will estimate the
 * equivalent transmitted power as: Pte = Pt * Gt * Gr.
 * If Readings contain RSSI standard deviations, those values will be used,
 * otherwise it will be assumed an RSSI standard deviation of 1 dB.
 * <p>
 * This implementation is like SequentialRobustRangingAndRssiRadioSourceEstimator but
 * allows mixing different kinds of located radio source readings (ranging, RSSI
 * and ranging+RSSI).
 *
 * @param <S> a {@link RadioSource} type.
 */
@SuppressWarnings("Duplicates")
public class SequentialRobustMixedRadioSourceEstimator2D<S extends RadioSource> extends
        SequentialRobustMixedRadioSourceEstimator<S, Point2D> {

    /**
     * Constructor.
     */
    public SequentialRobustMixedRadioSourceEstimator2D() {
        rangingPreliminarySubsetSize = rssiPreliminarySubsetSize = getMinReadings();
    }

    /**
     * Constructor.
     *
     * @param listener listener in charge of attending events raised by this instance.
     */
    public SequentialRobustMixedRadioSourceEstimator2D(
            final SequentialRobustMixedRadioSourceEstimatorListener<S, Point2D> listener) {
        super(listener);
        rangingPreliminarySubsetSize = rssiPreliminarySubsetSize = getMinReadings();
    }

    /**
     * Constructor.
     * Sets signal readings belonging to the same radio source.
     *
     * @param qualityScores quality scores corresponding to each provided sample.
     *                      The larger the score value the better the quality of
     *                      the sample.
     * @param readings      signal readings belonging to the same radio source.
     * @throws IllegalArgumentException if readings are not valid, quality scores is
     *                                  null, or length of quality scores is less than required minimum.
     */
    public SequentialRobustMixedRadioSourceEstimator2D(
            final double[] qualityScores, final List<? extends ReadingLocated<Point2D>> readings) {
        super(qualityScores, readings);
        rangingPreliminarySubsetSize = rssiPreliminarySubsetSize = getMinReadings();
    }

    /**
     * Constructor.
     * Sets signal readings belonging to the same radio source.
     *
     * @param qualityScores quality scores corresponding to each provided sample.
     *                      The larger the score value the better the quality of
     *                      the sample.
     * @param readings      signal readings belonging to the same radio source.
     * @param listener      listener in charge of attending events raised by this instance.
     * @throws IllegalArgumentException if readings are not valid, quality scores is
     *                                  null, or length of quality scores is less than required minimum.
     */
    public SequentialRobustMixedRadioSourceEstimator2D(
            final double[] qualityScores, final List<? extends ReadingLocated<Point2D>> readings,
            final SequentialRobustMixedRadioSourceEstimatorListener<S, Point2D> listener) {
        super(qualityScores, readings, listener);
        rangingPreliminarySubsetSize = rssiPreliminarySubsetSize = getMinReadings();
    }

    /**
     * Gets minimum required number of readings to estimate
     * power, position and path-loss exponent.
     * This value depends on the number of parameters to
     * be estimated, but for position only, this is 3
     * readings.
     *
     * @return minimum required number of readings.
     */
    @Override
    public int getMinReadings() {
        var minReadings = Point2D.POINT2D_INHOMOGENEOUS_COORDINATES_LENGTH;
        if (isTransmittedPowerEstimationEnabled()) {
            minReadings++;
        }
        if (isPathLossEstimationEnabled()) {
            minReadings++;
        }
        return ++minReadings;
    }

    /**
     * Gets number of dimensions of position points.
     *
     * @return always returns 2 dimensions.
     */
    @Override
    public int getNumberOfDimensions() {
        return Point2D.POINT2D_INHOMOGENEOUS_COORDINATES_LENGTH;
    }

    /**
     * Gets estimated located radio source with estimated transmitted power.
     *
     * @return estimated located radio source with estimated transmitted power or null.
     */
    @Override
    @SuppressWarnings("unchecked")
    public RadioSourceLocated<Point2D> getEstimatedRadioSource() {
        final var readings = getReadings();
        if (readings == null || readings.isEmpty()) {
            return null;
        }

        final S source;
        final var reading = readings.getFirst();
        if (reading instanceof RangingReadingLocated) {
            source = ((RangingReadingLocated<S, Point2D>) reading).getSource();
        } else if (reading instanceof RssiReadingLocated) {
            source = ((RssiReadingLocated<S, Point2D>) reading).getSource();
        } else if (reading instanceof RangingAndRssiReadingLocated) {
            source = ((RangingAndRssiReadingLocated<S, Point2D>) reading).getSource();
        } else {
            return null;
        }

        final var estimatedPosition = getEstimatedPosition();
        if (estimatedPosition == null) {
            return null;
        }

        final var estimatedPositionCovariance = getEstimatedPositionCovariance();

        final var transmittedPowerdBm = getEstimatedTransmittedPowerdBm();

        final var transmittedPowerVariance = getEstimatedTransmittedPowerVariance();
        final var transmittedPowerStandardDeviation = transmittedPowerVariance != null
                ? Math.sqrt(transmittedPowerVariance) : null;

        final var pathlossExponentVariance = getEstimatedPathLossExponentVariance();
        final var pathlossExponentStandardDeviation = pathlossExponentVariance != null
                ? Math.sqrt(pathlossExponentVariance) : null;

        if (source instanceof WifiAccessPoint accessPoint) {
            if (transmittedPowerdBm != null) {
                return WifiAccessPointWithPowerAndLocated2D.builder(accessPoint.getBssid(), source.getFrequency(),
                                transmittedPowerdBm, estimatedPosition)
                        .ssid(accessPoint.getSsid())
                        .transmittedPowerStandardDeviation(transmittedPowerStandardDeviation)
                        .pathLossExponent(getEstimatedPathLossExponent())
                        .pathLossExponentStandardDeviation(pathlossExponentStandardDeviation)
                        .positionCovariance(estimatedPositionCovariance)
                        .build();
            } else {
                return WifiAccessPointLocated2D.builder(accessPoint.getBssid(), source.getFrequency(),
                                estimatedPosition)
                        .ssid(accessPoint.getSsid())
                        .positionCovariance(estimatedPositionCovariance)
                        .build();
            }
        } else if (source instanceof Beacon beacon) {
            return BeaconWithPowerAndLocated2D.builder(beacon.getIdentifiers(), beacon.getTransmittedPower(),
                            estimatedPosition)
                    .frequency(beacon.getFrequency())
                    .bluetoothAddress(beacon.getBluetoothAddress())
                    .beaconTypeCode(beacon.getBeaconTypeCode())
                    .manufacturer(beacon.getManufacturer())
                    .serviceUuid(beacon.getServiceUuid())
                    .bluetoothName(beacon.getBluetoothName())
                    .pathLossExponent(getEstimatedPathLossExponent())
                    .transmittedPowerStandardDeviation(transmittedPowerStandardDeviation)
                    .pathLossExponentStandardDeviation(pathlossExponentStandardDeviation)
                    .positionCovariance(estimatedPositionCovariance)
                    .build();
        } else {
            return null;
        }
    }

    /**
     * Creates a builder of {@link SequentialRobustMixedRadioSourceEstimator2D} instances.
     *
     * @param <S> a {@link RadioSource} type.
     * @return a new builder.
     */
    public static <S extends RadioSource> Builder<S> builder() {
        return new Builder<>();
    }

    /**
     * Builds ranging estimator.
     */
    @Override
    protected void buildRangingEstimatorIfNeeded() {
        if (rangingEstimator == null || rangingEstimator.getMethod() != rangingRobustMethod) {
            rangingEstimator = RobustRangingRadioSourceEstimator2D.create(rangingRobustMethod);
        }
    }

    /**
     * build RSSI estimator.
     *
     * @throws LockedException if estimator is locked.
     */
    @Override
    protected void buildRssiEstimatorIfNeeded() throws LockedException {
        if (rssiEstimator == null || rssiEstimator.getMethod() != rssiRobustMethod) {
            rssiEstimator = RobustRssiRadioSourceEstimator2D.create(rssiRobustMethod);

            // rssi estimator will never need position estimator, but to
            // ensure it is ready we need to provide an initial position
            rssiEstimator.setPositionEstimationEnabled(false);
            rssiEstimator.setInitialPosition(Point2D.create());
        }
    }

    /**
     * Builder of {@link SequentialRobustMixedRadioSourceEstimator2D} instances.
     *
     * @param <S> a {@link RadioSource} type.
     */
    public static final class Builder<S extends RadioSource>
            extends SequentialRobustMixedRadioSourceEstimator.Builder<S, Point2D,
            SequentialRobustMixedRadioSourceEstimator2D<S>, Builder<S>> {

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
        SequentialRobustMixedRadioSourceEstimator2D<S> create() {
            return new SequentialRobustMixedRadioSourceEstimator2D<>();
        }
    }
}
