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
import com.irurueta.navigation.indoor.RadioSource;
import com.irurueta.navigation.indoor.RadioSourceWithPowerAndLocated;
import com.irurueta.navigation.indoor.RangingAndRssiReadingLocated;
import com.irurueta.numerical.robust.RobustEstimatorMethod;

import java.util.ArrayList;
import java.util.List;

/**
 * This is an abstract class to robustly estimate 2D position, transmitted power and path-loss
 * exponent of a radio source (e.g. Wi-Fi access point or bluetooth beacon), by discarding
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
 * Because usually information about the antenna of the radio source cannot be
 * retrieved (because many measurements are made on unknown devices where
 * physical access is not possible), this implementation will estimate the
 * equivalent transmitted power as: Pte = Pt * Gt * Gr.
 * If Readings contain RSSI standard deviations, those values will be used,
 * otherwise it will be assumed an RSSI standard deviation of 1 dB.
 * <p>
 * Although RobustRssiRadioSourceEstimator can estimate the same parameters of a radio
 * source, when ranging measures are available along with RSSI measurements,
 * implementations of this class should be preferred instead as they can provide
 * greater accuracy.
 *
 * @param <S> a {@link RadioSource} type.
 */
public abstract class RobustRangingAndRssiRadioSourceEstimator2D<S extends RadioSource> extends
        RobustRangingAndRssiRadioSourceEstimator<S, Point2D> {

    /**
     * Radio source estimator used internally.
     */
    protected final RangingAndRssiRadioSourceEstimator2D<S> innerEstimator =
            new RangingAndRssiRadioSourceEstimator2D<>();

    /**
     * Subset of readings used by inner estimator.
     */
    private final List<RangingAndRssiReadingLocated<S, Point2D>> innerReadings = new ArrayList<>();

    /**
     * Constructor.
     */
    protected RobustRangingAndRssiRadioSourceEstimator2D() {
        super();
        preliminarySubsetSize = getMinReadings();
    }

    /**
     * Constructor.
     * Sets signal readings belonging to the same radio source.
     *
     * @param readings signal readings belonging to the same radio source.
     * @throws IllegalArgumentException if readings are not valid.
     */
    protected RobustRangingAndRssiRadioSourceEstimator2D(
            final List<? extends RangingAndRssiReadingLocated<S, Point2D>> readings) {
        super(readings);
        preliminarySubsetSize = getMinReadings();
    }

    /**
     * Constructor.
     *
     * @param listener listener in charge of attending events raised by this instance.
     */
    protected RobustRangingAndRssiRadioSourceEstimator2D(
            final RobustRangingAndRssiRadioSourceEstimatorListener<S, Point2D> listener) {
        super(listener);
        preliminarySubsetSize = getMinReadings();
    }

    /**
     * Constructor.
     * Sets signal readings belonging to the same radio source.
     *
     * @param readings signal readings belonging to the same radio source.
     * @param listener listener in charge of attending events raised by this instance.
     * @throws IllegalArgumentException if readings are not valid.
     */
    protected RobustRangingAndRssiRadioSourceEstimator2D(
            final List<? extends RangingAndRssiReadingLocated<S, Point2D>> readings,
            final RobustRangingAndRssiRadioSourceEstimatorListener<S, Point2D> listener) {
        super(readings, listener);
        preliminarySubsetSize = getMinReadings();
    }

    /**
     * Creates a robust 2D position radio source estimator.
     *
     * @param method robust estimator method.
     * @param <S>    a {@link RadioSource} type.
     * @return a new robust 2D position radio source estimator.
     */
    public static <S extends RadioSource> RobustRangingAndRssiRadioSourceEstimator2D<S> create(
            final RobustEstimatorMethod method) {
        return switch (method) {
            case RANSAC -> new RANSACRobustRangingAndRssiRadioSourceEstimator2D<>();
            case LMEDS -> new LMedSRobustRangingAndRssiRadioSourceEstimator2D<>();
            case MSAC -> new MSACRobustRangingAndRssiRadioSourceEstimator2D<>();
            case PROSAC -> new PROSACRobustRangingAndRssiRadioSourceEstimator2D<>();
            default -> new PROMedSRobustRangingAndRssiRadioSourceEstimator2D<>();
        };
    }

    /**
     * Creates a robust 2D position radio source estimator using
     * default method.
     *
     * @param <S> a {@link RadioSource} type.
     * @return a new robust 2D position radio source estimator.
     */
    public static <S extends RadioSource> RobustRangingAndRssiRadioSourceEstimator2D<S> create() {
        return create(DEFAULT_ROBUST_METHOD);
    }

    /**
     * Indicates whether an homogeneous linear solver is used to estimate an initial
     * position for the internal ranging radio source estimator.
     *
     * @return true if homogeneous linear solver is used, false if an inhomogeneous linear
     * one is used instead.
     */
    @Override
    public boolean isHomogeneousRangingLinearSolverUsed() {
        return innerEstimator.isHomogeneousRangingLinearSolverUsed();
    }

    /**
     * Specifies whether an homogeneous linear solver is used to estimate an initial
     * position for the internal ranging radio source estimator.
     *
     * @param useHomogeneousLinearSolver true if homogeneous linear solver is used, false
     *                                   if an inhomogeneous linear one is used instead.
     * @throws LockedException if estimator is locked.
     */
    @Override
    public void setHomogeneousRangingLinearSolverUsed(final boolean useHomogeneousLinearSolver) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }

        innerEstimator.setHomogeneousRangingLinearSolverUsed(useHomogeneousLinearSolver);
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
        return innerEstimator.getNumberOfDimensions();
    }

    /**
     * Gets estimated located radio source with estimated transmitted power.
     *
     * @return estimated located radio source with estimated transmitted power or null.
     */
    @Override
    public RadioSourceWithPowerAndLocated<Point2D> getEstimatedRadioSource() {
        final var readings = getReadings();
        if (readings == null || readings.isEmpty()) {
            return null;
        }
        final var source = readings.getFirst().getSource();

        final var estimatedPosition = getEstimatedPosition();
        if (estimatedPosition == null) {
            return null;
        }

        return LocatedRadioSources.withPower2D(source, estimatedPosition, getEstimatedPositionCovariance(),
                new PowerEstimation(getEstimatedTransmittedPowerdBm(), getEstimatedTransmittedPowerVariance(),
                        getEstimatedPathLossExponent(), getEstimatedPathLossExponentVariance()),
                false);
    }

    /**
     * Creates a builder of {@link RobustRangingAndRssiRadioSourceEstimator2D} instances using provided robust
     * method.
     *
     * @param <S> a {@link RadioSource} type.
     * @param method robust estimator method.
     * @return a new builder.
     */
    public static <S extends RadioSource> Builder<S> builder(final RobustEstimatorMethod method) {
        return new Builder<>(method);
    }

    /**
     * Solves preliminary solution for a subset of samples.
     *
     * @param samplesIndices indices of subset samples.
     * @param solutions      instance where solution will be stored.
     */
    @Override
    protected void solvePreliminarySolutions(final int[] samplesIndices, final List<Solution<Point2D>> solutions) {
        solveWith(innerEstimator, innerReadings, samplesIndices, solutions);
    }

    /**
     * Attempts to refine estimated position and transmitted power contained in
     * provided solution if refinement is requested.
     * This method sets a refined result and transmitted power or provided input
     * result if refinement is not requested or has failed.
     * If refinement is enabled, and it is requested to keep covariance, this method
     * will also keep covariance of refined result.
     * solution if not requested or refinement failed.
     *
     * @param result result to be refined.
     */
    protected void attemptRefine(final Solution<Point2D> result) {
        refineWith(innerEstimator, innerReadings, result);
    }

    /**
     * Builder of {@link RobustRangingAndRssiRadioSourceEstimator2D} instances.
     *
     * @param <S> a {@link RadioSource} type.
     */
    public static final class Builder<S extends RadioSource>
            extends RobustRangingAndRssiRadioSourceEstimator.Builder<S, Point2D,
            RobustRangingAndRssiRadioSourceEstimator2D<S>, Builder<S>> {

        /**
         * Robust method of the estimators to be built.
         */
        private final RobustEstimatorMethod method;

        /**
         * Constructor.
         *
         * @param method robust estimator method.
         */
        private Builder(final RobustEstimatorMethod method) {
            this.method = method;
        }

        /**
         * Specifies whether a homogeneous linear solver is used with ranging readings.
         *
         * @param homogeneousRangingLinearSolverUsed true to use a homogeneous linear solver.
         * @return this builder.
         */
        public Builder<S> homogeneousRangingLinearSolverUsed(final boolean homogeneousRangingLinearSolverUsed) {
            return set(Setting.HOMOGENEOUS_RANGING_LINEAR_SOLVER_USED,
                    estimator -> estimator.setHomogeneousRangingLinearSolverUsed(homogeneousRangingLinearSolverUsed));
        }

        @Override
        Builder<S> self() {
            return this;
        }

        @Override
        RobustRangingAndRssiRadioSourceEstimator2D<S> create() {
            return RobustRangingAndRssiRadioSourceEstimator2D.create(method);
        }
    }
}
