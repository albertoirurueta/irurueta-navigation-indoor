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
package com.irurueta.navigation.indoor.position;

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.SingularValueDecomposer;
import com.irurueta.geometry.Point;
import com.irurueta.navigation.LockedException;
import com.irurueta.navigation.NotReadyException;
import com.irurueta.navigation.indoor.*;
import com.irurueta.navigation.indoor.radiosource.RssiRadioSourceEstimator;
import com.irurueta.navigation.lateration.LaterationException;
import com.irurueta.navigation.lateration.LaterationSolver;
import com.irurueta.navigation.lateration.LaterationSolverListener;
import com.irurueta.navigation.lateration.NonLinearLeastSquaresLaterationSolver;
import com.irurueta.navigation.lateration.RobustLaterationSolver;

import java.util.ArrayList;
import java.util.List;
import java.util.function.BiConsumer;
import java.util.function.Supplier;

/**
 * Utility class that converts located radio sources and fingerprints into positions,
 * distances and distance standard deviations that can be used to solve the lateration
 * problem.
 */
public final class PositionEstimatorHelper {

    /**
     * Base of decimal logarithms, used to convert them back into linear values.
     */
    private static final double DECIMAL_LOGARITHM_BASE = 10.0;

    /**
     * Constructor to prevent instantiation.
     */
    private PositionEstimatorHelper() {
    }

    /**
     * Builds positions and distances from provided located radio sources and
     * fingerprint readings.
     * Notice that positions and distances lists might not have the same size
     * as provided sources list or fingerprint readings list if not all radio sources
     * between sources and fingerprint readings match.
     * If no sources, fingerprint readings, positions and distances are provided, this
     * method makes no action.
     *
     * @param sources     located radio sources to obtain positions and other
     *                    parameters.
     * @param fingerprint fingerprint containing ranged RSSI readings.
     * @param positions   list where extracted positions will be stored.
     * @param distances   list where extracted distances will be stored.
     * @param <P>         a {@link Point} type.
     */
    public static <P extends Point<?>> void buildPositionsAndDistances(
            final List<? extends RadioSourceLocated<P>> sources,
            final Fingerprint<? extends RadioSource, ? extends Reading<? extends RadioSource>> fingerprint,
            final List<P> positions, final List<Double> distances) {

        if (sources == null || fingerprint == null || fingerprint.getReadings() == null || positions == null
                || distances == null) {
            return;
        }

        positions.clear();
        distances.clear();

        final var readings = fingerprint.getReadings();
        for (final var reading : readings) {
            //noinspection SuspiciousMethodCalls
            final var index = sources.indexOf(reading.getSource());
            if (index >= 0) {
                final var locatedSource = sources.get(index);
                final var position = locatedSource.getPosition();

                // compute distance
                Double distance1 = null;
                Double distance2 = null;
                switch (reading.getType()) {
                    case RANGING_READING ->
                            distance1 = computeDistanceRanging((RangingReading<? extends RadioSource>) reading);
                    case RSSI_READING ->
                            distance1 = computeDistanceRssi(locatedSource,
                                    (RssiReading<? extends RadioSource>) reading);
                    case RANGING_AND_RSSI_READING -> {
                        // in this case two positions and distance might be added to
                        // the lateration solver
                        distance1 = computeDistanceRanging((RangingAndRssiReading<? extends RadioSource>) reading);
                        distance2 = computeDistanceRssi(locatedSource,
                                (RangingAndRssiReading<? extends RadioSource>) reading);
                    }
                    default -> {
                        // no action needed
                    }
                }

                if (position != null) {
                    if (distance1 != null) {
                        positions.add(position);
                        distances.add(distance1);
                    }
                    if (distance2 != null) {
                        positions.add(position);
                        distances.add(distance2);
                    }
                }
            }
        }
    }

    /**
     * Builds positions, distances and standard deviations from provided located radio
     * sources and fingerprint readings.
     * Notice that positions, distances and standard deviations lists might not have
     * the same size as provided sources list or fingerprint readings list if not all
     * radio sources between sources and fingerprint readings match.
     * If no sources, fingerprint readings, positions, distances and standard deviations
     * are provided, this method makes no action.
     *
     * @param sources                           located radio sources to obtain positions
     *                                          and other parameters.
     * @param fingerprint                       fingerprint containing ranged or RSSI
     *                                          readings.
     * @param useRadioSourcePositionCovariance  true to take into account radio source
     *                                          position covariance, false otherwise.
     * @param fallbackDistanceStandardDeviation distance standard deviation to be
     *                                          assumed when it cannot be determined.
     * @param positions                         list where extracted positions will be
     *                                          stored.
     * @param distances                         list where extracted distances will be
     *                                          stored.
     * @param distanceStandardDeviations        list where extracted standard deviations
     *                                          of distances will be stored.
     * @param <P>                               a {@link Point} type.
     * @throws IllegalArgumentException if provided distance standard deviation fallback
     *                                  is negative.
     */
    public static <P extends Point<?>> void buildPositionsDistancesAndDistanceStandardDeviations(
            final List<? extends RadioSourceLocated<P>> sources,
            final Fingerprint<? extends RadioSource, ? extends Reading<? extends RadioSource>> fingerprint,
            final boolean useRadioSourcePositionCovariance, final double fallbackDistanceStandardDeviation,
            final List<P> positions, final List<Double> distances, final List<Double> distanceStandardDeviations) {
        buildPositionsDistancesDistanceStandardDeviationsAndQualityScores(sources, fingerprint, null,
                null, useRadioSourcePositionCovariance, fallbackDistanceStandardDeviation,
                positions, distances, distanceStandardDeviations, null);
    }

    /**
     * Builds positions, distances and standard deviations from provided located radio
     * sources and fingerprint readings.
     * Notice that positions, distance and standard deviations lists might not have the
     * same size as provided sources list or fingerprint readings list if not all radio
     * sources between sources and fingerprint readings match.
     * If no sources, fingerprint readings, positions, distances and standard deviations
     * are provided, this method makes no action.
     *
     * @param sources                           located radio sources to obtain
     *                                          positions and other parameters.
     * @param fingerprint                       fingerprint containing ranged or RSSI
     *                                          readings.
     * @param sourceQualityScores               quality scores corresponding to each
     *                                          provided located radio source. The larger
     *                                          the score value the better the quality of
     *                                          the sample. If null, no quality scores
     *                                          will be stored.
     * @param fingerprintReadingsQualityScores  quality scores corresponding to each
     *                                          reading within provided fingerprint.
     * @param useRadioSourcePositionCovariance  true to take into account radio source
     *                                          position covariance, false otherwise.
     * @param fallbackDistanceStandardDeviation distance standard deviation to be
     *                                          assumed when it cannot be determined.
     * @param positions                         list where extracted positions will be stored.
     * @param distances                         list where extracted distances will be stored.
     * @param distanceStandardDeviations        list where extracted standard deviations of
     *                                          distances will be stored.
     * @param distanceQualityScores             list where extracted quality scores will
     *                                          be stored. If null, quality scores will
     *                                          be ignored.
     * @param <P>                               a {@link Point} type.
     * @throws IllegalArgumentException if provided distance standard deviation
     *                                  fallback is negative.
     */
    @SuppressWarnings("DuplicatedCode")
    public static <P extends Point<?>> void buildPositionsDistancesDistanceStandardDeviationsAndQualityScores(
            final List<? extends RadioSourceLocated<P>> sources,
            final Fingerprint<? extends RadioSource, ? extends Reading<? extends RadioSource>> fingerprint,
            final double[] sourceQualityScores, final double[] fingerprintReadingsQualityScores,
            final boolean useRadioSourcePositionCovariance, final double fallbackDistanceStandardDeviation,
            final List<P> positions, final List<Double> distances, final List<Double> distanceStandardDeviations,
            final List<Double> distanceQualityScores) {

        if (fallbackDistanceStandardDeviation < 0.0) {
            throw new IllegalArgumentException();
        }

        if (sources == null || fingerprint == null || fingerprint.getReadings() == null || positions == null
                || distances == null || distanceStandardDeviations == null) {
            return;
        }

        positions.clear();
        distances.clear();
        distanceStandardDeviations.clear();

        if ((sourceQualityScores != null || fingerprintReadingsQualityScores != null)
                && distanceQualityScores != null) {
            distanceQualityScores.clear();
        }

        final var result1 = new Double[2];
        final var result2 = new Double[2];

        final var readings = fingerprint.getReadings();
        var readingIndex = 0;
        for (final var reading : readings) {
            //noinspection SuspiciousMethodCalls
            final var sourceIndex = sources.indexOf(reading.getSource());
            final var readingQualityScore = fingerprintReadingsQualityScores != null
                    ? fingerprintReadingsQualityScores[readingIndex] : null;
            Double sourceQualityScore = null;
            Double qualityScore = null;
            if (sourceIndex >= 0) {
                final var locatedSource = sources.get(sourceIndex);
                final var position = locatedSource.getPosition();
                if (sourceQualityScores != null) {
                    sourceQualityScore = sourceQualityScores[sourceIndex];
                }
                readingIndex++;

                if (readingQualityScore != null || sourceQualityScore != null) {
                    qualityScore = 0.0;
                    if (readingQualityScore != null) {
                        qualityScore += readingQualityScore;
                    }
                    if (sourceQualityScore != null) {
                        qualityScore += sourceQualityScore;
                    }
                }

                Matrix positionCovariance = null;
                if (useRadioSourcePositionCovariance) {
                    positionCovariance = locatedSource.getPositionCovariance();
                }

                Double positionStandardDeviation = null;
                if (positionCovariance != null) {
                    try {
                        // compute standard deviation associated to position
                        // uncertainty
                        final var decomposer = new SingularValueDecomposer(positionCovariance);
                        decomposer.decompose();

                        // singular values contain variances on each principal axis
                        final var singularValues = decomposer.getSingularValues();

                        // compute average of singular values as an "average" variance
                        // of position
                        var variance = 0.0;
                        for (final var singularValue : singularValues) {
                            variance += singularValue / singularValues.length;
                        }

                        positionStandardDeviation = Math.sqrt(variance);

                    } catch (final AlgebraException ignore) {
                        // no action needed
                    }
                }

                // compute distance and standard deviation
                result1[0] = result1[1] = result2[0] = result2[1] = null;
                switch (reading.getType()) {
                    case RANGING_READING ->
                            computeDistanceAndStandardDeviationRanging(
                                    (RangingReading<? extends RadioSource>) reading, positionStandardDeviation,
                                    result1);
                    case RSSI_READING ->
                            computeDistanceAndStandardDeviationRssi(locatedSource,
                                    (RssiReading<? extends RadioSource>) reading, positionStandardDeviation, result1);
                    case RANGING_AND_RSSI_READING -> {
                        computeDistanceAndStandardDeviationRanging(
                                (RangingAndRssiReading<? extends RadioSource>) reading, positionStandardDeviation,
                                result1);
                        computeDistanceAndStandardDeviationRssi(locatedSource,
                                (RangingAndRssiReading<? extends RadioSource>) reading, positionStandardDeviation,
                                result2);
                    }
                    default -> {
                        // no action needed
                    }
                }

                if (position != null) {
                    final var distance1 = result1[0];
                    final var distance2 = result2[0];
                    if (distance1 != null) {
                        final var standardDeviation1 = result1[1];

                        positions.add(position);
                        distances.add(distance1);
                        distanceStandardDeviations.add(standardDeviation1 != null ? standardDeviation1
                                : fallbackDistanceStandardDeviation);

                        if (qualityScore != null && distanceQualityScores != null) {
                            distanceQualityScores.add(qualityScore);
                        }
                    }

                    if (distance2 != null) {
                        final var standardDeviation2 = result2[1];

                        positions.add(position);
                        distances.add(distance2);
                        distanceStandardDeviations.add(standardDeviation2 != null ? standardDeviation2
                                : fallbackDistanceStandardDeviation);

                        if (qualityScore != null && distanceQualityScores != null) {
                            distanceQualityScores.add(qualityScore);
                        }
                    }
                }
            }
        }
    }

    /**
     * Determines whether there are enough located radio sources and fingerprint readings to build the data of a
     * lateration problem.
     *
     * @param sources     located radio sources, which can be null.
     * @param fingerprint fingerprint containing readings, which can be null.
     * @param min         minimum required number of sources and readings.
     * @return true if both sources and readings are available and contain at least the required number of elements.
     */
    static boolean hasEnoughData(
            final List<?> sources, final Fingerprint<?, ?> fingerprint, final int min) {
        return sources != null && fingerprint != null && sources.size() >= min && fingerprint.getReadings() != null
                && fingerprint.getReadings().size() >= min;
    }

    /**
     * Checks that located radio sources have been provided and that there are enough of them.
     *
     * @param sources located radio sources.
     * @param min     minimum required number of sources.
     * @throws IllegalArgumentException if sources are null or fewer than required.
     */
    static void checkSources(final List<?> sources, final int min) {
        if (sources == null || sources.size() < min) {
            throw new IllegalArgumentException();
        }
    }

    /**
     * Checks that quality scores have been provided and that there are enough of them.
     *
     * @param qualityScores quality scores.
     * @param min           minimum required number of scores.
     * @throws IllegalArgumentException if quality scores are null or fewer than required.
     */
    static void checkQualityScores(final double[] qualityScores, final int min) {
        if (qualityScores == null || qualityScores.length < min) {
            throw new IllegalArgumentException();
        }
    }

    /**
     * Collects positions and distances of the fingerprint readings whose source is located, and hands them to the
     * provided consumer. Nothing is done if there is not enough data.
     *
     * @param sources     located radio sources.
     * @param fingerprint fingerprint containing readings.
     * @param min         minimum required number of sources and readings.
     * @param consumer    receives positions and distances.
     * @param <P>         a {@link Point} type.
     */
    static <P extends Point<?>> void collectPositionsAndDistances(
            final List<? extends RadioSourceLocated<P>> sources,
            final Fingerprint<? extends RadioSource, ? extends Reading<? extends RadioSource>> fingerprint,
            final int min, final BiConsumer<List<P>, List<Double>> consumer) {
        if (!hasEnoughData(sources, fingerprint, min)) {
            return;
        }

        final var positions = new ArrayList<P>();
        final var distances = new ArrayList<Double>();
        buildPositionsAndDistances(sources, fingerprint, positions, distances);

        consumer.accept(positions, distances);
    }

    /**
     * Collects positions, distances and standard deviations of distances of the fingerprint readings whose source is
     * located, and hands them to the provided consumer. Nothing is done if there is not enough data.
     *
     * @param sources                           located radio sources.
     * @param fingerprint                       fingerprint containing readings.
     * @param min                               minimum required number of sources and readings.
     * @param useRadioSourcePositionCovariance  true to take into account radio source position covariance.
     * @param fallbackDistanceStandardDeviation distance standard deviation used when none can be computed.
     * @param consumer                          receives positions, distances and their standard deviations.
     * @param <P>                               a {@link Point} type.
     */
    static <P extends Point<?>> void collectPositionsDistancesAndStandardDeviations(
            final List<? extends RadioSourceLocated<P>> sources,
            final Fingerprint<? extends RadioSource, ? extends Reading<? extends RadioSource>> fingerprint,
            final int min, final boolean useRadioSourcePositionCovariance,
            final double fallbackDistanceStandardDeviation, final LaterationDataConsumer<P> consumer) {
        if (!hasEnoughData(sources, fingerprint, min)) {
            return;
        }

        final var positions = new ArrayList<P>();
        final var distances = new ArrayList<Double>();
        final var distanceStandardDeviations = new ArrayList<Double>();
        buildPositionsDistancesAndDistanceStandardDeviations(sources, fingerprint, useRadioSourcePositionCovariance,
                fallbackDistanceStandardDeviation, positions, distances, distanceStandardDeviations);

        consumer.accept(positions, distances, distanceStandardDeviations);
    }

    /**
     * Sets positions and distances into both linear lateration solvers.
     *
     * @param homogeneousSolver   homogeneous linear solver.
     * @param inhomogeneousSolver inhomogeneous linear solver.
     * @param positions           positions to be set.
     * @param distances           distances to be set.
     * @param <P>                 a {@link Point} type.
     * @throws IllegalArgumentException if a solver is locked.
     */
    static <P extends Point<P>> void setPositionsAndDistances(
            final LaterationSolver<P> homogeneousSolver, final LaterationSolver<P> inhomogeneousSolver,
            final P[] positions, final List<Double> distances) {
        final var distancesArray = toDoubleArray(distances);

        try {
            homogeneousSolver.setPositionsAndDistances(positions, distancesArray);
            inhomogeneousSolver.setPositionsAndDistances(positions, distancesArray);
        } catch (final LockedException e) {
            throw new IllegalArgumentException(e);
        }
    }

    /**
     * Sets positions, distances and standard deviations of distances into a non-linear lateration solver.
     *
     * @param solver                     non-linear solver.
     * @param positions                  positions to be set.
     * @param distances                  distances to be set.
     * @param distanceStandardDeviations standard deviations of distances to be set.
     * @param <P>                        a {@link Point} type.
     * @throws IllegalArgumentException if the solver is locked.
     */
    static <P extends Point<P>> void setPositionsDistancesAndStandardDeviations(
            final NonLinearLeastSquaresLaterationSolver<P> solver, final P[] positions, final List<Double> distances,
            final List<Double> distanceStandardDeviations) {
        final var distancesArray = toDoubleArray(distances);
        final var distanceStandardDeviationsArray = toDoubleArray(distanceStandardDeviations);

        try {
            solver.setPositionsDistancesAndStandardDeviations(positions, distancesArray,
                    distanceStandardDeviationsArray);
        } catch (final LockedException e) {
            throw new IllegalArgumentException(e);
        }
    }

    /**
     * Converts a list of values into an array.
     *
     * @param values values to be converted.
     * @return array containing the values.
     */
    static double[] toDoubleArray(final List<Double> values) {
        return values.stream().mapToDouble(Double::doubleValue).toArray();
    }

    /**
     * Sets data of a robust lateration problem into provided solver.
     *
     * @param solver                     robust lateration solver.
     * @param positions                  positions of located radio sources.
     * @param distances                  distances to located radio sources.
     * @param distanceStandardDeviations standard deviations of distances.
     * @param distanceQualityScores      quality scores of distances, or null if not available.
     * @param <P>                        a {@link Point} type.
     * @throws IllegalArgumentException if the solver is locked or rejects the data.
     */
    static <P extends Point<?>> void setRobustLaterationData(
            final RobustLaterationSolver<P> solver, final P[] positions, final List<Double> distances,
            final List<Double> distanceStandardDeviations, final List<Double> distanceQualityScores) {
        final var distancesArray = toDoubleArray(distances);
        final var distanceStandardDeviationsArray = toDoubleArray(distanceStandardDeviations);
        final var qualityScoresArray = distanceQualityScores != null ? toDoubleArray(distanceQualityScores) : null;

        try {
            solver.setPositionsDistancesAndStandardDeviations(positions, distancesArray,
                    distanceStandardDeviationsArray);

            if (qualityScoresArray != null) {
                solver.setQualityScores(qualityScoresArray);
            }
        } catch (final LockedException e) {
            throw new IllegalArgumentException(e);
        }
    }

    /**
     * Solves a lateration problem.
     *
     * @param solver lateration solver.
     * @param <P>    a {@link Point} type.
     * @return coordinates of the estimated position.
     * @throws LockedException             if the solver is locked.
     * @throws NotReadyException           if the solver is not ready.
     * @throws PositionEstimationException if the position cannot be estimated.
     */
    static <P extends Point<?>> double[] solve(final LaterationSolver<P> solver)
            throws LockedException, NotReadyException, PositionEstimationException {
        try {
            solver.solve();
            return solver.getEstimatedPositionCoordinates();
        } catch (final LaterationException e) {
            throw new PositionEstimationException(e);
        }
    }

    /**
     * Creates a listener of a lateration solver which forwards the start and end of the resolution to the listener
     * of a position estimator.
     *
     * @param listener  supplier of the listener of the estimator, which is evaluated on each notification and can
     *                  supply null.
     * @param estimator estimator raising the notifications.
     * @param <P>       a {@link Point} type.
     * @param <E>       type of position estimator.
     * @return a new listener.
     */
    static <P extends Point<?>, E extends PositionEstimator<?, ?, ?>> LaterationSolverListener<P>
            forwardingSolverListener(final Supplier<? extends PositionEstimatorListener<E>> listener,
                                     final E estimator) {
        return new LaterationSolverListener<>() {
            @Override
            public void onSolveStart(final LaterationSolver<P> solver) {
                final var target = listener.get();
                if (target != null) {
                    target.onEstimateStart(estimator);
                }
            }

            @Override
            public void onSolveEnd(final LaterationSolver<P> solver) {
                final var target = listener.get();
                if (target != null) {
                    target.onEstimateEnd(estimator);
                }
            }
        };
    }

    /**
     * Obtains distance for a ranging reading.
     *
     * @param reading a ranging reading.
     * @return distance to reading source or null if not available.
     */
    private static Double computeDistanceRanging(final RangingReading<? extends RadioSource> reading) {
        return reading.getDistance();
    }

    /**
     * Obtains distance for a ranging reading.
     *
     * @param reading a ranging reading.
     * @return distance to reading source or null if not available.
     */
    private static Double computeDistanceRanging(final RangingAndRssiReading<? extends RadioSource> reading) {
        return reading.getDistance();
    }

    /**
     * Obtains distance for an RSSI reading.
     *
     * @param locatedSource a located source, that must also have power information.
     * @param reading       an RSSI reading.
     * @param <P>           a {@link Point} type.
     * @return estimated distance or null if not available.
     */
    private static <P extends Point<?>> Double computeDistanceRssi(
            final RadioSourceLocated<P> locatedSource, final RssiReading<? extends RadioSource> reading) {
        return computeDistanceRssi(locatedSource, reading.getRssi());
    }

    /**
     * Obtains distance for a ranging and RSSI reading.
     *
     * @param locatedSource a located source, that must also have power information.
     * @param reading       a ranging and RSSI reading.
     * @param <P>           a {@link Point} type.
     * @return estimated distance or null if not available.
     */
    private static <P extends Point<?>> Double computeDistanceRssi(
            final RadioSourceLocated<P> locatedSource, final RangingAndRssiReading<? extends RadioSource> reading) {
        return computeDistanceRssi(locatedSource, reading.getRssi());
    }

    /**
     * Obtains distance.
     *
     * @param locatedSource a located source, that must also have power information.
     * @param rxPower       ;
     * @param <P>           a {@link Point} type.
     * @return estimated distance or null if not available.
     */
    private static <P extends Point<?>> Double computeDistanceRssi(
            final RadioSourceLocated<P> locatedSource, final double rxPower) {
        if (!(locatedSource instanceof RadioSourceWithPower poweredSource)) {
            return null;
        }

        // source related parameters:

        // transmitted power in dBm's
        final var txPower = poweredSource.getTransmittedPower();

        // path loss exponent
        final var pathLossExponent = poweredSource.getPathLossExponent();

        final var frequency = poweredSource.getFrequency();
        final var k = RssiRadioSourceEstimator.SPEED_OF_LIGHT / (4.0 * Math.PI * frequency);
        final var kdB = 10.0 * Math.log10(k);


        // received power in dBm's follows the equation:
        // rxPower = pathLossExponent * kdB + txPower - 5.0 * pathLossExponent * logSqrDistance

        // hence:
        // 5.0 * pathLossExponent * logSqrDistance = pathLossExponent * kdB + txPower - rxPower

        final var logSqrDistance = (pathLossExponent * kdB + txPower - rxPower) / (5.0 * pathLossExponent);

        // where logSqrDistance = Math.log10(sqrDistance)
        // and sqrDistance = distance * distance, hence
        // logSqrDistance = Math.log10(distance * distance) = 2 * Math.log10(distance)

        return Math.pow(DECIMAL_LOGARITHM_BASE, logSqrDistance / 2.0);
    }

    /**
     * Obtains distance and its standard deviation for a ranging reading.
     *
     * @param reading                   a ranging reading.
     * @param positionStandardDeviation position standard deviation, or null if
     *                                  not available.
     * @param result                    array containing distance and its standard
     *                                  deviation, in such order.
     */
    private static void computeDistanceAndStandardDeviationRanging(
            final RangingReading<? extends RadioSource> reading, final Double positionStandardDeviation,
            final Double[] result) {
        computeDistanceAndStandardDeviationRanging(reading.getDistance(), reading.getDistanceStandardDeviation(),
                positionStandardDeviation, result);
    }

    /**
     * Obtains distance and its standard deviation for a ranging reading.
     *
     * @param reading                   a ranging reading.
     * @param positionStandardDeviation position standard deviation, or null if
     *                                  not available
     * @param result                    array containing distance and its standard
     *                                  deviation, in such order.
     */
    private static void computeDistanceAndStandardDeviationRanging(
            final RangingAndRssiReading<? extends RadioSource> reading, final Double positionStandardDeviation,
            final Double[] result) {
        computeDistanceAndStandardDeviationRanging(reading.getDistance(), reading.getDistanceStandardDeviation(),
                positionStandardDeviation, result);
    }

    /**
     * Obtains distance and its standard deviation.
     *
     * @param distance                  a distance.
     * @param distanceStandardDeviation distance standard deviation.
     * @param positionStandardDeviation position standard deviation.
     * @param result                    array containing distance and its standard
     *                                  deviation, in such order.
     */
    private static void computeDistanceAndStandardDeviationRanging(
            final double distance, final Double distanceStandardDeviation, final Double positionStandardDeviation,
            final Double[] result) {
        result[0] = distance;

        if (positionStandardDeviation != null || distanceStandardDeviation != null) {
            var variance = 0.0;
            if (positionStandardDeviation != null) {
                variance += positionStandardDeviation * positionStandardDeviation;
            }
            if (distanceStandardDeviation != null) {
                variance += distanceStandardDeviation * distanceStandardDeviation;
            }
            result[1] = Math.sqrt(variance);
        } else {
            result[1] = null;
        }
    }

    /**
     * Obtains distance and its standard deviation for an RSSI reading.
     *
     * @param locatedSource             a located source, that must also have power
     *                                  information.
     * @param reading                   an RSSI reading.
     * @param positionStandardDeviation position standard deviation, or null if not
     *                                  available.
     * @param result                    array containing distance and its standard
     *                                  deviation, in such order.
     * @param <P>                       a {@link Point} type.
     */
    private static <P extends Point<?>> void computeDistanceAndStandardDeviationRssi(
            final RadioSourceLocated<P> locatedSource, final RssiReading<? extends RadioSource> reading,
            final Double positionStandardDeviation, final Double[] result) {
        computeDistanceAndStandardDeviationRssi(locatedSource, reading.getRssi(), reading.getRssiStandardDeviation(),
                positionStandardDeviation, result);
    }

    /**
     * Obtains distance and its standard deviation for a ranging and RSSI reading.
     *
     * @param locatedSource             a located source, that must also have power
     *                                  information.
     * @param reading                   a ranging and RSSI reading.
     * @param positionStandardDeviation position standard deviation, or null if not
     *                                  available.
     * @param result                    array containing distance and its standard
     *                                  deviation, in such order.
     * @param <P>                       a {@link Point} type.
     */
    private static <P extends Point<?>> void computeDistanceAndStandardDeviationRssi(
            final RadioSourceLocated<P> locatedSource, final RangingAndRssiReading<? extends RadioSource> reading,
            final Double positionStandardDeviation, final Double[] result) {
        computeDistanceAndStandardDeviationRssi(locatedSource, reading.getRssi(), reading.getRssiStandardDeviation(),
                positionStandardDeviation, result);
    }

    /**
     * Obtains distance and its standard deviation.
     *
     * @param locatedSource             a located source, that must also have power
     *                                  information.
     * @param rxPower                   received power expressed in dBm's.
     * @param rxPowerStandardDeviation  received power standard deviation.
     * @param positionStandardDeviation position standard deviation.
     * @param result                    array containing distance and its standard
     *                                  deviation, in such order.
     * @param <P>                       a {@link Point} type.
     */
    private static <P extends Point<?>> void computeDistanceAndStandardDeviationRssi(
            final RadioSourceLocated<P> locatedSource, final double rxPower, final Double rxPowerStandardDeviation,
            final Double positionStandardDeviation, final Double[] result) {

        if (!(locatedSource instanceof RadioSourceWithPower poweredSource)) {
            return;
        }

        // source related parameters

        // transmitted power in dBm's
        final var txPower = poweredSource.getTransmittedPower();
        final var txPowerStandardDeviation = poweredSource.getTransmittedPowerStandardDeviation();

        // path loss exponent
        final var pathLossExponent = poweredSource.getPathLossExponent();
        final var pathLossExponentStandardDeviation = poweredSource.getPathLossExponentStandardDeviation();

        // WARNING: covariance between tx power and path loss exponent is ignored

        final var frequency = poweredSource.getFrequency();

        final var txPowerVariance = txPowerStandardDeviation != null
                ? txPowerStandardDeviation * txPowerStandardDeviation : 0.0;
        final var rxPowerVariance = rxPowerStandardDeviation != null
                ? rxPowerStandardDeviation * rxPowerStandardDeviation : 0.0;
        final var pathLossVariance = pathLossExponentStandardDeviation != null
                ? pathLossExponentStandardDeviation * pathLossExponentStandardDeviation : 0.0;

        var distanceVariance = 0.0;
        try {
            final var dist = Utils.propagateVariancesToDistanceVariance(txPower, rxPower, pathLossExponent, frequency,
                    txPowerVariance, rxPowerVariance, pathLossVariance);
            // distance
            result[0] = dist.getMean()[0];

            // distance variance
            distanceVariance = dist.getCovariance().getElementAt(0, 0);
        } catch (final IndoorException e) {
            result[0] = computeDistanceRssi(locatedSource, rxPower);
            if (rxPowerStandardDeviation != null) {
                // take into account only received power standard deviation
                distanceVariance = Utils.propagatePowerVarianceToDistanceVariance(txPower, rxPower, pathLossExponent,
                        frequency, rxPowerVariance);
            }
        }

        if (txPowerStandardDeviation == null && rxPowerStandardDeviation == null
                && pathLossExponentStandardDeviation == null && positionStandardDeviation == null) {
            result[1] = null;
        } else {
            if (positionStandardDeviation != null) {
                distanceVariance += positionStandardDeviation * positionStandardDeviation;
            }
            result[1] = Math.sqrt(distanceVariance);
        }
    }

    /**
     * Receives positions, distances and standard deviations of distances to be used for lateration.
     *
     * @param <P> a {@link Point} type.
     */
    @FunctionalInterface
    interface LaterationDataConsumer<P> {

        /**
         * Receives lateration data.
         *
         * @param positions                  positions of located radio sources.
         * @param distances                  distances to the radio sources.
         * @param distanceStandardDeviations standard deviations of the distances.
         */
        void accept(List<P> positions, List<Double> distances, List<Double> distanceStandardDeviations);
    }
}
