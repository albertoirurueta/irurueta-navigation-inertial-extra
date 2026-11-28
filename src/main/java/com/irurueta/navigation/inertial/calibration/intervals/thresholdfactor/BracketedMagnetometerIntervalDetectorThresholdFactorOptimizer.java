/*
 * Copyright (C) 2021 Alberto Irurueta Carro (alberto@irurueta.com)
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
package com.irurueta.navigation.inertial.calibration.intervals.thresholdfactor;

import com.irurueta.navigation.LockedException;
import com.irurueta.navigation.NotReadyException;
import com.irurueta.navigation.inertial.BodyKinematicsAndMagneticFluxDensity;
import com.irurueta.navigation.inertial.calibration.StandardDeviationBodyMagneticFluxDensity;
import com.irurueta.navigation.inertial.calibration.magnetometer.MagnetometerCalibratorMeasurementType;
import com.irurueta.navigation.inertial.calibration.magnetometer.MagnetometerNonLinearCalibrator;
import com.irurueta.numerical.optimization.BracketedSingleOptimizer;
import com.irurueta.numerical.optimization.BrentSingleOptimizer;

/**
 * Optimizes the threshold factor for interval detection of magnetometer data based
 * on results of calibration.
 * Only magnetometer calibrators based on unknown orientation are supported, in other terms,
 * calibrators must be {@link MagnetometerNonLinearCalibrator} and must support
 * {@link MagnetometerCalibratorMeasurementType#STANDARD_DEVIATION_BODY_MAGNETIC_FLUX_DENSITY}.
 * This implementation uses a {@link BracketedSingleOptimizer} to find the threshold
 * factor value that minimizes Mean Square Error (MSE) for calibration parameters.
 * <p>
 * The search range is the one defined by the minimum and maximum threshold factors
 * (see {@code setThresholdFactorRange}). The bracket of the underlying optimizer is updated
 * with that range (using its centre as intermediate point) each time an optimizer is set and
 * before each optimization, so changes of the range are always honoured.
 * <p>
 * Notice that the objective function (MSE as a function of the threshold factor) is piecewise
 * constant, since the detected static intervals only change at discrete threshold factor
 * values. Hence, it contains plateaus where gradient-free bracketed methods such as Brent's
 * cannot make progress, and the returned threshold factor is the best one <i>evaluated</i> by
 * the optimizer, which is not necessarily the minimum within the range.
 * For a reliable result, the {@code Exhaustive*} threshold factor optimizers are recommended
 * as the default choice.
 */
public class BracketedMagnetometerIntervalDetectorThresholdFactorOptimizer extends
        MagnetometerIntervalDetectorThresholdFactorOptimizer {

    /**
     * Search of the threshold factor value that minimizes the Mean Square Error (MSE)
     * for calibration parameters by using a bracketed single optimizer.
     */
    private final BracketedThresholdFactorSearch<
            BodyKinematicsAndMagneticFluxDensity,
            MagnetometerIntervalDetectorThresholdFactorOptimizerDataSource> search =
            new BracketedThresholdFactorSearch<>(this);

    /**
     * Constructor.
     */
    public BracketedMagnetometerIntervalDetectorThresholdFactorOptimizer() {
        super();
        search.initMseOptimizer(new BrentSingleOptimizer());
    }

    /**
     * Constructor.
     *
     * @param dataSource instance in charge of retrieving data for this optimizer.
     */
    public BracketedMagnetometerIntervalDetectorThresholdFactorOptimizer(
            final MagnetometerIntervalDetectorThresholdFactorOptimizerDataSource dataSource) {
        super(dataSource);
        search.initMseOptimizer(new BrentSingleOptimizer());
    }

    /**
     * Constructor.
     *
     * @param calibrator a magnetometer calibrator to be used to optimize its
     *                   Mean Square Error (MSE).
     * @throws IllegalArgumentException if magnetometer calibrator does not use
     *                                  {@link StandardDeviationBodyMagneticFluxDensity} measurements.
     */
    public BracketedMagnetometerIntervalDetectorThresholdFactorOptimizer(
            final MagnetometerNonLinearCalibrator calibrator) {
        super(calibrator);
        search.initMseOptimizer(new BrentSingleOptimizer());
    }

    /**
     * Constructor.
     *
     * @param dataSource instance in charge of retrieving data for this optimizer.
     * @param calibrator a magnetometer calibrator to be used to optimize its
     *                   Mean Square Error (MSE).
     * @throws IllegalArgumentException if magnetometer calibrator does not use
     *                                  {@link StandardDeviationBodyMagneticFluxDensity} measurements.
     */
    public BracketedMagnetometerIntervalDetectorThresholdFactorOptimizer(
            final MagnetometerIntervalDetectorThresholdFactorOptimizerDataSource dataSource,
            final MagnetometerNonLinearCalibrator calibrator) {
        super(dataSource, calibrator);
        search.initMseOptimizer(new BrentSingleOptimizer());
    }

    /**
     * Constructor.
     *
     * @param mseOptimizer optimizer to find the threshold factor value that
     *                     minimizes MSE for calibration parameters.
     */
    public BracketedMagnetometerIntervalDetectorThresholdFactorOptimizer(final BracketedSingleOptimizer mseOptimizer) {
        search.initMseOptimizer(mseOptimizer);
    }

    /**
     * Constructor.
     *
     * @param dataSource   instance in charge of retrieving data for this optimizer.
     * @param mseOptimizer optimizer to find the threshold value that minimizes
     *                     MSE for calibration parameters.
     */
    public BracketedMagnetometerIntervalDetectorThresholdFactorOptimizer(
            final MagnetometerIntervalDetectorThresholdFactorOptimizerDataSource dataSource,
            final BracketedSingleOptimizer mseOptimizer) {
        super(dataSource);
        search.initMseOptimizer(mseOptimizer);
    }

    /**
     * Constructor.
     *
     * @param calibrator   a magnetometer calibrator to be used to optimize its
     *                     Mean Square Error (MSE).
     * @param mseOptimizer optimizer to find the threshold value that minimizes
     *                     MSE for calibration parameters.
     * @throws IllegalArgumentException if magnetometer calibrator does not use
     *                                  {@link StandardDeviationBodyMagneticFluxDensity} measurements.
     */
    public BracketedMagnetometerIntervalDetectorThresholdFactorOptimizer(
            final MagnetometerNonLinearCalibrator calibrator,
            final BracketedSingleOptimizer mseOptimizer) {
        super(calibrator);
        search.initMseOptimizer(mseOptimizer);
    }

    /**
     * Constructor.
     *
     * @param dataSource   instance in charge of retrieving data for this mseOptimizer.
     * @param calibrator   a magnetometer calibrator to be used to optimize its
     *                     Mean Square Error (MSE).
     * @param mseOptimizer optimizer to find the threshold value that minimizes
     *                     MSE for calibration parameters.
     * @throws IllegalArgumentException if magnetometer calibrator does not use
     *                                  {@link StandardDeviationBodyMagneticFluxDensity} measurements.
     */
    public BracketedMagnetometerIntervalDetectorThresholdFactorOptimizer(
            final MagnetometerIntervalDetectorThresholdFactorOptimizerDataSource dataSource,
            final MagnetometerNonLinearCalibrator calibrator,
            final BracketedSingleOptimizer mseOptimizer) {
        super(dataSource, calibrator);
        search.initMseOptimizer(mseOptimizer);
    }

    /**
     * Gets the bracketed single optimizer used to find the threshold factor value
     * that minimizes the Mean Square Error (MSE) for calibration parameters.
     *
     * @return optimizer to find the threshold factor value that minimizes the
     * MSE for calibration parameters.
     */
    public BracketedSingleOptimizer getMseOptimizer() {
        return search.getMseOptimizer();
    }

    /**
     * Sets the bracketed single optimizer used to find the threshold factor value
     * that minimizes the Mean Square Error (MSE) for calibration parameters.
     *
     * @param optimizer optimizer to find the threshold factor value that minimizes
     *                  the MSE for calibration parameters.
     * @throws LockedException if optimizer is already running.
     */
    public void setMseOptimizer(final BracketedSingleOptimizer optimizer) throws LockedException {
        search.setMseOptimizer(optimizer);
    }

    /**
     * Indicates whether this optimizer is ready to start optimization.
     *
     * @return true if this optimizer is ready, false otherwise.
     */
    @Override
    public boolean isReady() {
        return super.isReady() && search.isReady();
    }

    /**
     * Optimizes the threshold factor for a static interval detector or measurement
     * generator to minimize MSE (Mean Square Error) of estimated
     * calibration parameters.
     *
     * @return optimized threshold factor.
     * @throws NotReadyException                                 if this optimizer is not ready to start optimization.
     * @throws LockedException                                   if optimizer is already running.
     * @throws IntervalDetectorThresholdFactorOptimizerException if optimization fails for
     *                                                           some reason, or if no threshold
     *                                                           factor produced a valid calibration
     *                                                           result (in which case no result is kept).
     */
    @Override
    public double optimize() throws NotReadyException, LockedException,
            IntervalDetectorThresholdFactorOptimizerException {
        return search.optimize();
    }

}
