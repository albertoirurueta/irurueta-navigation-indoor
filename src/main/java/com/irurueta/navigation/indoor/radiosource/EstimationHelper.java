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
package com.irurueta.navigation.indoor.radiosource;

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.Matrix;
import com.irurueta.geometry.Point;
import com.irurueta.navigation.indoor.RadioSource;
import com.irurueta.navigation.indoor.RangingAndRssiReadingLocated;
import com.irurueta.navigation.indoor.RangingReading;
import com.irurueta.navigation.indoor.RangingReadingLocated;
import com.irurueta.navigation.indoor.ReadingLocated;
import com.irurueta.navigation.indoor.RssiReadingLocated;

import java.util.ArrayList;
import java.util.List;

/**
 * Computations shared by the estimators that combine ranging and RSSI readings.
 */
final class EstimationHelper {

    /**
     * Constructor.
     */
    private EstimationHelper() {
    }

    /**
     * Gets the ranging part of a ranging and RSSI reading.
     *
     * @param <S>     type of radio source.
     * @param <P>     type of point.
     * @param reading ranging and RSSI reading.
     * @return a ranging reading.
     */
    static <S extends RadioSource, P extends Point<P>> RangingReadingLocated<S, P> rangingReadingOf(
            final RangingAndRssiReadingLocated<S, P> reading) {
        return new RangingReadingLocated<>(reading.getSource(), reading.getDistance(), reading.getPosition(),
                reading.getDistanceStandardDeviation(), reading.getPositionCovariance(),
                RangingReading.DEFAULT_NUM_MEASUREMENTS, RangingReading.DEFAULT_NUM_MEASUREMENTS);
    }

    /**
     * Gets the RSSI part of a ranging and RSSI reading.
     *
     * @param <S>     type of radio source.
     * @param <P>     type of point.
     * @param reading ranging and RSSI reading.
     * @return an RSSI reading.
     */
    static <S extends RadioSource, P extends Point<P>> RssiReadingLocated<S, P> rssiReadingOf(
            final RangingAndRssiReadingLocated<S, P> reading) {
        return new RssiReadingLocated<>(reading.getSource(), reading.getRssi(), reading.getPosition(),
                reading.getRssiStandardDeviation(), reading.getPositionCovariance());
    }

    /**
     * Gets the ranging readings contained in a list of mixed readings.
     *
     * @param <S>      type of radio source.
     * @param <P>      type of point.
     * @param readings mixed readings.
     * @return the ranging readings.
     */
    // the sources of the readings of an estimator are of its type of radio source
    @SuppressWarnings("unchecked")
    static <S extends RadioSource, P extends Point<P>> List<RangingReadingLocated<S, P>> rangingReadingsOf(
            final List<? extends ReadingLocated<P>> readings) {
        final var result = new ArrayList<RangingReadingLocated<S, P>>();
        for (final var reading : readings) {
            if (reading instanceof RangingReadingLocated) {
                result.add((RangingReadingLocated<S, P>) reading);
            } else if (reading instanceof RangingAndRssiReadingLocated) {
                result.add(rangingReadingOf((RangingAndRssiReadingLocated<S, P>) reading));
            }
        }
        return result;
    }

    /**
     * Gets the RSSI readings contained in a list of mixed readings.
     *
     * @param <S>      type of radio source.
     * @param <P>      type of point.
     * @param readings mixed readings.
     * @return the RSSI readings.
     */
    // the sources of the readings of an estimator are of its type of radio source
    @SuppressWarnings("unchecked")
    static <S extends RadioSource, P extends Point<P>> List<RssiReadingLocated<S, P>> rssiReadingsOf(
            final List<? extends ReadingLocated<P>> readings) {
        final var result = new ArrayList<RssiReadingLocated<S, P>>();
        for (final var reading : readings) {
            if (reading instanceof RssiReadingLocated) {
                result.add((RssiReadingLocated<S, P>) reading);
            } else if (reading instanceof RangingAndRssiReadingLocated) {
                result.add(rssiReadingOf((RangingAndRssiReadingLocated<S, P>) reading));
            }
        }
        return result;
    }

    /**
     * Computes the difference between a measured RSSI and the one expected at the position of a reading for a solution
     * of a radio source.
     *
     * @param frequency          frequency of the radio source expressed in Hertz.
     * @param pathLossExponent   estimated path loss exponent.
     * @param readingPosition    position where the reading was taken.
     * @param sourcePosition     estimated position of the radio source.
     * @param transmittedPowerdBm estimated transmitted power expressed in dBm.
     * @param rssi               measured RSSI expressed in dBm.
     * @param <P>                a {@link Point} type.
     * @return absolute difference between expected and measured RSSI.
     */
    static <P extends Point<P>> double rssiResidual(
            final double frequency, final double pathLossExponent, final P readingPosition, final P sourcePosition,
            final double transmittedPowerdBm, final double rssi) {
        final var k = RssiRadioSourceEstimator.SPEED_OF_LIGHT / (4.0 * Math.PI * frequency);
        final var kdB = 10.0 * pathLossExponent * Math.log10(k);
        final var sqrDistance = sourcePosition.sqrDistanceTo(readingPosition);
        final var expectedRssi = kdB + transmittedPowerdBm - 5.0 * pathLossExponent * Math.log10(sqrDistance);
        return Math.abs(expectedRssi - rssi);
    }

    /**
     * Gets the quality scores of the mixed readings of a given type, including the ranging and RSSI ones.
     *
     * @param readings      mixed readings.
     * @param qualityScores quality scores of all the readings.
     * @param type          type of the readings being selected.
     * @param count         number of selected readings.
     * @return the quality scores of the selected readings.
     */
    static double[] qualityScoresOf(
            final List<?> readings, final double[] qualityScores, final Class<?> type, final int count) {
        final var numReadings = readings.size();
        final var result = new double[count];
        var pos = 0;
        for (var i = 0; i < numReadings; i++) {
            final var reading = readings.get(i);
            if (type.isInstance(reading) || reading instanceof RangingAndRssiReadingLocated) {
                result[pos] = qualityScores[i];
                pos++;
            }
        }
        return result;
    }

    /**
     * Gets the radio source of a reading of any of the supported types.
     *
     * @param <S>     type of radio source.
     * @param <P>     type of point.
     * @param reading a reading.
     * @return its radio source, or null if the type of reading is not supported.
     */
    // the sources of the readings of an estimator are of its type of radio source
    @SuppressWarnings("unchecked")
    static <S extends RadioSource, P extends Point<P>> S sourceOf(final ReadingLocated<P> reading) {
        if (reading instanceof RangingReadingLocated) {
            return ((RangingReadingLocated<S, P>) reading).getSource();
        } else if (reading instanceof RssiReadingLocated) {
            return ((RssiReadingLocated<S, P>) reading).getSource();
        } else if (reading instanceof RangingAndRssiReadingLocated) {
            return ((RangingAndRssiReadingLocated<S, P>) reading).getSource();
        } else {
            return null;
        }
    }

    /**
     * Builds the covariance of an estimation made from ranging readings, which provide the position, and
     * from RSSI readings, which provide the transmitted power and path-loss exponent.
     *
     * @param positionCovariance                covariance of the position, can be null.
     * @param rssiCovariance                    covariance of the RSSI estimation, can be null.
     * @param dims                              number of dimensions of the position.
     * @param transmittedPowerEstimationEnabled true if transmitted power was estimated.
     * @param pathLossEstimationEnabled         true if path-loss exponent was estimated.
     * @return the combined covariance, or null if any of the covariances is not available.
     * @throws AlgebraException if the covariances do not have the expected sizes.
     */
    static Matrix combineCovariances(
            final Matrix positionCovariance, final Matrix rssiCovariance, final int dims,
            final boolean transmittedPowerEstimationEnabled, final boolean pathLossEstimationEnabled)
            throws AlgebraException {
        if (positionCovariance == null || rssiCovariance == null) {
            return null;
        }

        var n = dims;
        if (transmittedPowerEstimationEnabled) {
            n++;
        }
        if (pathLossEstimationEnabled) {
            n++;
        }

        final var dimsMinus1 = dims - 1;
        final var nMinus1 = n - 1;
        final var result = new Matrix(n, n);
        result.setSubmatrix(0, 0, dimsMinus1, dimsMinus1, positionCovariance);
        result.setSubmatrix(dims, dims, nMinus1, nMinus1, rssiCovariance);
        return result;
    }

    /**
     * Counts the mixed readings of a given type, including the ranging and RSSI ones.
     *
     * @param readings mixed readings.
     * @param type     type of the readings being counted.
     * @return the number of readings.
     */
    static int countReadingsOf(final List<?> readings, final Class<?> type) {
        var result = 0;
        for (final var reading : readings) {
            if (type.isInstance(reading) || reading instanceof RangingAndRssiReadingLocated) {
                result++;
            }
        }
        return result;
    }
}
