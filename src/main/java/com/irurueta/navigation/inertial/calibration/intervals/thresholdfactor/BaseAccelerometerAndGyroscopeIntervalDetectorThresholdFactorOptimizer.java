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
package com.irurueta.navigation.inertial.calibration.intervals.thresholdfactor;

import com.irurueta.algebra.Matrix;
import com.irurueta.navigation.LockedException;
import com.irurueta.navigation.NotReadyException;
import com.irurueta.navigation.inertial.INSLooselyCoupledKalmanInitializerConfig;
import com.irurueta.navigation.inertial.INSTightlyCoupledKalmanInitializerConfig;
import com.irurueta.navigation.inertial.calibration.BodyKinematicsSequence;
import com.irurueta.navigation.inertial.calibration.CalibrationException;
import com.irurueta.navigation.inertial.calibration.GyroscopeNoiseRootPsdSource;
import com.irurueta.navigation.inertial.calibration.StandardDeviationBodyKinematics;
import com.irurueta.navigation.inertial.calibration.StandardDeviationTimedBodyKinematics;
import com.irurueta.navigation.inertial.calibration.accelerometer.AccelerometerCalibratorMeasurementType;
import com.irurueta.navigation.inertial.calibration.accelerometer.AccelerometerNonLinearCalibrator;
import com.irurueta.navigation.inertial.calibration.accelerometer.KnownBiasAccelerometerCalibrator;
import com.irurueta.navigation.inertial.calibration.accelerometer.OrderedStandardDeviationBodyKinematicsAccelerometerCalibrator;
import com.irurueta.navigation.inertial.calibration.accelerometer.QualityScoredAccelerometerCalibrator;
import com.irurueta.navigation.inertial.calibration.accelerometer.UnknownBiasAccelerometerCalibrator;
import com.irurueta.navigation.inertial.calibration.accelerometer.UnorderedStandardDeviationBodyKinematicsAccelerometerCalibrator;
import com.irurueta.navigation.inertial.calibration.gyroscope.AccelerometerDependentGyroscopeCalibrator;
import com.irurueta.navigation.inertial.calibration.gyroscope.EasyGyroscopeCalibrator;
import com.irurueta.navigation.inertial.calibration.gyroscope.GyroscopeCalibratorMeasurementOrSequenceType;
import com.irurueta.navigation.inertial.calibration.gyroscope.GyroscopeNonLinearCalibrator;
import com.irurueta.navigation.inertial.calibration.gyroscope.KnownBiasGyroscopeCalibrator;
import com.irurueta.navigation.inertial.calibration.gyroscope.OrderedBodyKinematicsSequenceGyroscopeCalibrator;
import com.irurueta.navigation.inertial.calibration.gyroscope.QualityScoredGyroscopeCalibrator;
import com.irurueta.navigation.inertial.calibration.gyroscope.RobustEasyGyroscopeCalibrator;
import com.irurueta.navigation.inertial.calibration.gyroscope.UnknownBiasGyroscopeCalibrator;
import com.irurueta.navigation.inertial.calibration.gyroscope.UnknownBiasNonLinearGyroscopeCalibrator;

import java.util.ArrayList;
import java.util.List;

/**
 * Base class of optimizers of the threshold factor for interval detection that calibrate, at least,
 * accelerometer and gyroscope data.
 * This class contains the accelerometer and gyroscope calibration logic shared by
 * {@link AccelerometerAndGyroscopeIntervalDetectorThresholdFactorOptimizer} and
 * {@link AccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer}.
 *
 * @param <T> type of data to be used as input for this optimizer.
 * @param <S> type of data source for this optimizer.
 */
public abstract class BaseAccelerometerAndGyroscopeIntervalDetectorThresholdFactorOptimizer<T,
        S extends IntervalDetectorThresholdFactorOptimizerDataSource<T>> extends
        IntervalDetectorThresholdFactorOptimizer<T, S> implements GyroscopeNoiseRootPsdSource {

    /**
     * Accelerometer calibrator.
     */
    private AccelerometerNonLinearCalibrator accelerometerCalibrator;

    /**
     * Indicates whether the average angular speed of the initial static period is applied as the
     * gyroscope bias of the gyroscope calibrator before calibration.
     */
    private boolean initialGyroscopeBiasUsed = true;

    /**
     * Gyroscope calibrator.
     */
    private GyroscopeNonLinearCalibrator gyroscopeCalibrator;

    /**
     * Generated measurements to be used for accelerometer calibration.
     */
    private final List<StandardDeviationBodyKinematics> measurements = new ArrayList<>();

    /**
     * Generated sequences to be used for gyroscope calibration.
     */
    private final List<BodyKinematicsSequence<StandardDeviationTimedBodyKinematics>> sequences =
            new ArrayList<>();

    /**
     * Mapper to convert {@link StandardDeviationBodyKinematics} measurements into
     * quality scores.
     */
    private QualityScoreMapper<StandardDeviationBodyKinematics> accelerometerQualityScoreMapper =
            new DefaultAccelerometerQualityScoreMapper();

    /**
     * Mapper to convert {@link BodyKinematicsSequence} sequences of {@link StandardDeviationTimedBodyKinematics}
     * into quality scores.
     */
    private QualityScoreMapper<BodyKinematicsSequence<StandardDeviationTimedBodyKinematics>>
            gyroscopeQualityScoreMapper = new DefaultGyroscopeQualityScoreMapper();

    /**
     * Estimated norm of gyroscope noise root PSD (Power Spectral Density)
     * expressed as (rad * s^-0.5).
     */
    private double angularSpeedNoiseRootPsd;

    /**
     * Estimated covariance matrix for estimated accelerometer parameters.
     */
    private Matrix estimatedAccelerometerCovariance;

    /**
     * Estimated accelerometer scale factors and cross-coupling errors.
     * This is the product of matrix Ta containing cross-coupling errors and Ka
     * containing scaling factors.
     * So that:
     * <pre>
     *     Ma = [sx    mxy  mxz] = Ta*Ka
     *          [myx   sy   myz]
     *          [mzx   mzy  sz ]
     * </pre>
     * Where:
     * <pre>
     *     Ka = [sx 0   0 ]
     *          [0  sy  0 ]
     *          [0  0   sz]
     * </pre>
     * and
     * <pre>
     *     Ta = [1          -alphaXy    alphaXz ]
     *          [alphaYx    1           -alphaYz]
     *          [-alphaZx   alphaZy     1       ]
     * </pre>
     * Hence:
     * <pre>
     *     Ma = [sx    mxy  mxz] = Ta*Ka =  [sx             -sy * alphaXy   sz * alphaXz ]
     *          [myx   sy   myz]            [sx * alphaYx   sy              -sz * alphaYz]
     *          [mzx   mzy  sz ]            [-sx * alphaZx  sy * alphaZy    sz           ]
     * </pre>
     * This instance allows any 3x3 matrix. However, typically alphaYx, alphaZx and alphaZy
     * are considered to be zero if the accelerometer z-axis is assumed to be the same
     * as the body z-axis. When this is assumed, myx = mzx = mzy = 0 and the Ma matrix
     * becomes upper diagonal:
     * <pre>
     *     Ma = [sx    mxy  mxz]
     *          [0     sy   myz]
     *          [0     0    sz ]
     * </pre>
     * Values of this matrix are unit-less.
     */
    private Matrix estimatedAccelerometerMa;

    /**
     * Estimated accelerometer biases for each IMU axis expressed in meter per squared
     * second (m/s^2).
     */
    private double[] estimatedAccelerometerBiases;

    /**
     * Estimated covariance matrix for estimated gyroscope parameters.
     */
    private Matrix estimatedGyroscopeCovariance;

    /**
     * Estimated angular rate biases for each IMU axis expressed in radians per
     * second (rad/s).
     */
    private double[] estimatedGyroscopeBiases;

    /**
     * Estimated gyroscope scale factors and cross-coupling errors.
     * This is the product of matrix Tg containing cross-coupling errors and Kg
     * containing scaling factors.
     * So that:
     * <pre>
     *     Mg = [sx    mxy  mxz] = Tg*Kg
     *          [myx   sy   myz]
     *          [mzx   mzy  sz ]
     * </pre>
     * Where:
     * <pre>
     *     Kg = [sx 0   0 ]
     *          [0  sy  0 ]
     *          [0  0   sz]
     * </pre>
     * and
     * <pre>
     *     Tg = [1          -alphaXy    alphaXz ]
     *          [alphaYx    1           -alphaYz]
     *          [-alphaZx   alphaZy     1       ]
     * </pre>
     * Hence:
     * <pre>
     *     Mg = [sx    mxy  mxz] = Tg*Kg =  [sx             -sy * alphaXy   sz * alphaXz ]
     *          [myx   sy   myz]            [sx * alphaYx   sy              -sz * alphaYz]
     *          [mzx   mzy  sz ]            [-sx * alphaZx  sy * alphaZy    sz           ]
     * </pre>
     * This instance allows any 3x3 matrix. However, typically alphaYx, alphaZx and alphaZy
     * are considered to be zero if the gyroscope z-axis is assumed to be the same
     * as the body z-axis. When this is assumed, myx = mzx = mzy = 0 and the Mg matrix
     * becomes upper diagonal:
     * <pre>
     *     Mg = [sx    mxy  mxz]
     *          [0     sy   myz]
     *          [0     0    sz ]
     * </pre>
     * Values of this matrix are unit-less.
     */
    private Matrix estimatedGyroscopeMg;

    /**
     * Estimated G-dependent cross-biases introduced on the gyroscope by the
     * specific forces sensed by the accelerometer.
     * This instance allows any 3x3 matrix.
     */
    private Matrix estimatedGyroscopeGg;

    /**
     * Constructor.
     */
    protected BaseAccelerometerAndGyroscopeIntervalDetectorThresholdFactorOptimizer() {
    }

    /**
     * Constructor.
     *
     * @param dataSource instance in charge of retrieving data for this optimizer.
     */
    protected BaseAccelerometerAndGyroscopeIntervalDetectorThresholdFactorOptimizer(final S dataSource) {
        super(dataSource);
    }

    /**
     * Constructor.
     *
     * @param accelerometerCalibrator an accelerometer calibrator to be used to
     *                                optimize its Mean Square Error (MSE).
     * @param gyroscopeCalibrator     a gyroscope calibrator to be used to optimize
     *                                its Mean Square Error (MSE).
     * @throws IllegalArgumentException if accelerometer calibrator does not use
     *                                  {@link StandardDeviationBodyKinematics} measurements
     *                                  or if gyroscope calibrator does not use
     *                                  {@link BodyKinematicsSequence} sequences of
     *                                  {@link StandardDeviationTimedBodyKinematics}.
     */
    protected BaseAccelerometerAndGyroscopeIntervalDetectorThresholdFactorOptimizer(
            final AccelerometerNonLinearCalibrator accelerometerCalibrator,
            final GyroscopeNonLinearCalibrator gyroscopeCalibrator) {
        initializeCalibrators(accelerometerCalibrator, gyroscopeCalibrator);
    }

    /**
     * Constructor.
     *
     * @param dataSource              instance in charge of retrieving data for this optimizer.
     * @param accelerometerCalibrator an accelerometer calibrator to be used to
     *                                optimize its Mean Square Error (MSE).
     * @param gyroscopeCalibrator     a gyroscope calibrator to be used to optimize
     *                                its Mean Square Error (MSE).
     * @throws IllegalArgumentException if accelerometer calibrator does not use
     *                                  {@link StandardDeviationBodyKinematics} measurements
     *                                  or if gyroscope calibrator does not use
     *                                  {@link BodyKinematicsSequence} sequences of
     *                                  {@link StandardDeviationTimedBodyKinematics}.
     */
    protected BaseAccelerometerAndGyroscopeIntervalDetectorThresholdFactorOptimizer(
            final S dataSource,
            final AccelerometerNonLinearCalibrator accelerometerCalibrator,
            final GyroscopeNonLinearCalibrator gyroscopeCalibrator) {
        super(dataSource);
        initializeCalibrators(accelerometerCalibrator, gyroscopeCalibrator);
    }

    /**
     * Gets provided accelerometer calibrator to be used to optimize its Mean Square Error (MSE).
     *
     * @return accelerometer calibrator to be used to optimize its MSE.
     */
    public AccelerometerNonLinearCalibrator getAccelerometerCalibrator() {
        return accelerometerCalibrator;
    }

    /**
     * Sets accelerometer calibrator to be used to optimize its Mean Square Error (MSE).
     *
     * @param accelerometerCalibrator accelerometer calibrator to be used to optimize its MSE.
     * @throws LockedException          if optimizer is already running.
     * @throws IllegalArgumentException if accelerometer calibrator does not use
     *                                  {@link StandardDeviationBodyKinematics} measurements.
     */
    public void setAccelerometerCalibrator(
            final AccelerometerNonLinearCalibrator accelerometerCalibrator) throws LockedException {
        if (running) {
            throw new LockedException();
        }

        if (accelerometerCalibrator != null && accelerometerCalibrator.getMeasurementType()
                != AccelerometerCalibratorMeasurementType.STANDARD_DEVIATION_BODY_KINEMATICS) {
            throw new IllegalArgumentException();
        }

        this.accelerometerCalibrator = accelerometerCalibrator;
    }

    /**
     * Gets provided gyroscope calibrator to be used to optimize its Mean Square Error (MSE).
     *
     * @return gyroscope calibrator to be used to optimize its MSE.
     */
    public GyroscopeNonLinearCalibrator getGyroscopeCalibrator() {
        return gyroscopeCalibrator;
    }

    /**
     * Sets gyroscope calibrator to be used to optimize its Mean Square Error (MSE).
     *
     * @param gyroscopeCalibrator gyroscope calibrator to be use dto optimize its MSE.
     * @throws LockedException          if optimizer is already running.
     * @throws IllegalArgumentException if gyroscope calibrator does not use
     *                                  {@link BodyKinematicsSequence} sequences of
     *                                  {@link StandardDeviationTimedBodyKinematics}.
     */
    public void setGyroscopeCalibrator(
            final GyroscopeNonLinearCalibrator gyroscopeCalibrator) throws LockedException {
        if (running) {
            throw new LockedException();
        }

        if (gyroscopeCalibrator != null && gyroscopeCalibrator.getMeasurementOrSequenceType()
                != GyroscopeCalibratorMeasurementOrSequenceType.BODY_KINEMATICS_SEQUENCE) {
            throw new IllegalArgumentException();
        }

        this.gyroscopeCalibrator = gyroscopeCalibrator;
    }

    /**
     * Indicates whether the average angular speed measured during the initial static period
     * is used as the gyroscope bias of the gyroscope calibrator (known bias or initial bias),
     * as the reference paper and imu_tk do.
     * When true (default), the bias provided to the calibrator by the caller is replaced before
     * each calibration. When false, it is left untouched.
     *
     * @return true if the initial static period gyroscope bias is applied to the calibrator,
     * false otherwise.
     */
    public boolean isInitialGyroscopeBiasUsed() {
        return initialGyroscopeBiasUsed;
    }

    /**
     * Specifies whether the average angular speed measured during the initial static period
     * is used as the gyroscope bias of the gyroscope calibrator (known bias or initial bias).
     *
     * @param initialGyroscopeBiasUsed true to apply the initial static period gyroscope bias to the
     *                                 calibrator, false to keep the bias provided by the caller.
     * @throws LockedException if optimizer is already running.
     */
    public void setInitialGyroscopeBiasUsed(final boolean initialGyroscopeBiasUsed) throws LockedException {
        if (running) {
            throw new LockedException();
        }

        this.initialGyroscopeBiasUsed = initialGyroscopeBiasUsed;
    }

    /**
     * Gets mapper to convert {@link StandardDeviationBodyKinematics} accelerometer measurements
     * into quality scores.
     *
     * @return mapper to convert accelerometer measurements into quality scores.
     */
    public QualityScoreMapper<StandardDeviationBodyKinematics> getAccelerometerQualityScoreMapper() {
        return accelerometerQualityScoreMapper;
    }

    /**
     * Sets mapper to convert {@link StandardDeviationBodyKinematics} accelerometer measurements
     * into quality scores.
     *
     * @param accelerometerQualityScoreMapper mapper to convert accelerometer measurements
     *                                        into quality scores.
     * @throws LockedException if optimizer is already running.
     */
    public void setAccelerometerQualityScoreMapper(
            final QualityScoreMapper<StandardDeviationBodyKinematics> accelerometerQualityScoreMapper)
            throws LockedException {
        if (running) {
            throw new LockedException();
        }

        this.accelerometerQualityScoreMapper = accelerometerQualityScoreMapper;
    }

    /**
     * Gets mapper to convert {@link BodyKinematicsSequence} gyroscope sequences of
     * {@link StandardDeviationTimedBodyKinematics} into quality scores.
     *
     * @return mapper to convert gyroscope sequences into quality scores.
     */
    public QualityScoreMapper<BodyKinematicsSequence<StandardDeviationTimedBodyKinematics>>
            getGyroscopeQualityScoreMapper() {
        return gyroscopeQualityScoreMapper;
    }

    /**
     * Sets mapper to convert {@link BodyKinematicsSequence} gyroscope sequences of
     * {@link StandardDeviationTimedBodyKinematics} into quality scores.
     *
     * @param gyroscopeQualityScoreMapper mapper to convert gyroscope sequences
     *                                    into quality scores.
     * @throws LockedException if optimizer is already running.
     */
    public void setGyroscopeQualityScoreMapper(
            final QualityScoreMapper<BodyKinematicsSequence<StandardDeviationTimedBodyKinematics>>
                    gyroscopeQualityScoreMapper) throws LockedException {
        if (running) {
            throw new LockedException();
        }

        this.gyroscopeQualityScoreMapper = gyroscopeQualityScoreMapper;
    }

    /**
     * Indicates whether this optimizer is ready to start optimization.
     *
     * @return true if this optimizer is ready, false otherwise.
     */
    @Override
    public boolean isReady() {
        return super.isReady() && accelerometerCalibrator != null
                && gyroscopeCalibrator != null
                && accelerometerQualityScoreMapper != null
                && gyroscopeQualityScoreMapper != null;
    }

    /**
     * Gets gyroscope base noise level PSD (Power Spectral Density)
     * expressed in (rad^2/s).
     *
     * @return gyroscope base noise level PSD.
     */
    public double getGyroscopeBaseNoiseLevelPsd() {
        return angularSpeedNoiseRootPsd * angularSpeedNoiseRootPsd;
    }

    /**
     * Gets gyroscope base noise level root PSD (Power Spectral Density)
     * expressed in (rad * s^-0.5).
     *
     * @return gyroscope base noise level root PSD.
     */
    @Override
    public double getGyroscopeBaseNoiseLevelRootPsd() {
        return angularSpeedNoiseRootPsd;
    }

    /**
     * Gets estimated standard deviation norm of accelerometer bias expressed in
     * meters per squared second (m/s^2).
     * This can be used as the initial accelerometer bias uncertainty for
     * {@link INSLooselyCoupledKalmanInitializerConfig} or {@link INSTightlyCoupledKalmanInitializerConfig}.
     *
     * @return estimated standard deviation norm of accelerometer bias or null
     * if not available.
     */
    public Double getEstimatedAccelerometerBiasStandardDeviationNorm() {
        return estimatedAccelerometerCovariance != null
                ? Math.sqrt(getEstimatedAccelerometerBiasFxVariance()
                + getEstimatedAccelerometerBiasFyVariance()
                + getEstimatedAccelerometerBiasFzVariance())
                : null;
    }

    /**
     * Gets estimated x coordinate variance of accelerometer bias expressed in (m^2/s^4).
     *
     * @return estimated x coordinate variance of accelerometer bias or null if not available.
     */
    public Double getEstimatedAccelerometerBiasFxVariance() {
        return estimatedAccelerometerCovariance != null
                ? estimatedAccelerometerCovariance.getElementAt(0, 0) : null;
    }

    /**
     * Gets estimated y coordinate variance of accelerometer bias expressed in (m^2/s^4).
     *
     * @return estimated y coordinate variance of accelerometer bias or null if not available.
     */
    public Double getEstimatedAccelerometerBiasFyVariance() {
        return estimatedAccelerometerCovariance != null
                ? estimatedAccelerometerCovariance.getElementAt(1, 1) : null;
    }

    /**
     * Gets estimated z coordinate variance of accelerometer bias expressed in (m^2/s^4).
     *
     * @return estimated z coordinate variance of accelerometer bias or null if not available.
     */
    public Double getEstimatedAccelerometerBiasFzVariance() {
        return estimatedAccelerometerCovariance != null
                ? estimatedAccelerometerCovariance.getElementAt(2, 2) : null;
    }

    /**
     * Gets an array containing x,y,z components of estimated accelerometer biases
     * expressed in meters per squared second (m/s^2).
     *
     * @return array containing x,y,z components of estimated accelerometer biases.
     */
    public double[] getEstimatedAccelerometerBiases() {
        return estimatedAccelerometerBiases != null ? estimatedAccelerometerBiases.clone() : null;
    }

    /**
     * Gets estimated accelerometer scale factors and cross-coupling errors.
     * This is the product of matrix Ta containing cross-coupling errors and Ka
     * containing scaling factors.
     * So that:
     * <pre>
     *     Ma = [sx    mxy  mxz] = Ta*Ka
     *          [myx   sy   myz]
     *          [mzx   mzy  sz ]
     * </pre>
     * Where:
     * <pre>
     *     Ka = [sx 0   0 ]
     *          [0  sy  0 ]
     *          [0  0   sz]
     * </pre>
     * and
     * <pre>
     *     Ta = [1          -alphaXy    alphaXz ]
     *          [alphaYx    1           -alphaYz]
     *          [-alphaZx   alphaZy     1       ]
     * </pre>
     * Hence:
     * <pre>
     *     Ma = [sx    mxy  mxz] = Ta*Ka =  [sx             -sy * alphaXy   sz * alphaXz ]
     *          [myx   sy   myz]            [sx * alphaYx   sy              -sz * alphaYz]
     *          [mzx   mzy  sz ]            [-sx * alphaZx  sy * alphaZy    sz           ]
     * </pre>
     * This instance allows any 3x3 matrix. However, typically alphaYx, alphaZx and alphaZy
     * are considered to be zero if the accelerometer z-axis is assumed to be the same
     * as the body z-axis. When this is assumed, myx = mzx = mzy = 0 and the Ma matrix
     * becomes upper diagonal:
     * <pre>
     *     Ma = [sx    mxy  mxz]
     *          [0     sy   myz]
     *          [0     0    sz ]
     * </pre>
     * Values of this matrix are unit-less.
     *
     * @return estimated accelerometer scale factors and cross-coupling errors, or null
     * if not available.
     */
    public Matrix getEstimatedAccelerometerMa() {
        return estimatedAccelerometerMa != null ? new Matrix(estimatedAccelerometerMa) : null;
    }

    /**
     * Gets estimated standard deviation norm of gyroscope bias expressed in
     * radians per second (rad/s).
     * This can be used as the initial gyroscope bias uncertainty for
     * {@link INSLooselyCoupledKalmanInitializerConfig} or {@link INSTightlyCoupledKalmanInitializerConfig}.
     *
     * @return estimated standard deviation norm of gyroscope bias or null
     * if not available.
     */
    public Double getEstimatedGyroscopeBiasStandardDeviationNorm() {
        return estimatedGyroscopeCovariance != null
                ? Math.sqrt(getEstimatedGyroscopeBiasXVariance()
                + getEstimatedGyroscopeBiasYVariance()
                + getEstimatedGyroscopeBiasZVariance())
                : null;
    }

    /**
     * Gets estimated x coordinate variance of gyroscope bias expressed in (rad^2/s^2).
     *
     * @return estimated x coordinate variance of gyroscope bias or null if not available.
     */
    public Double getEstimatedGyroscopeBiasXVariance() {
        return estimatedGyroscopeCovariance != null
                ? estimatedGyroscopeCovariance.getElementAt(0, 0) : null;
    }

    /**
     * Gets estimated y coordinate variance of gyroscope bias expressed in (rad^2/s^2).
     *
     * @return estimated y coordinate variance of gyroscope bias or null if not available.
     */
    public Double getEstimatedGyroscopeBiasYVariance() {
        return estimatedGyroscopeCovariance != null
                ? estimatedGyroscopeCovariance.getElementAt(1, 1) : null;
    }

    /**
     * Gets estimated z coordinate variance of gyroscope bias expressed in (rad^2/s^2).
     *
     * @return estimated z coordinate variance of gyroscope bias or null if not available.
     */
    public Double getEstimatedGyroscopeBiasZVariance() {
        return estimatedGyroscopeCovariance != null
                ? estimatedGyroscopeCovariance.getElementAt(2, 2) : null;
    }

    /**
     * Gets the array containing x,y,z components of estimated gyroscope biases
     * expressed in radians per second (rad/s).
     *
     * @return array containing x,y,z components of estimated gyroscope biases.
     */
    public double[] getEstimatedGyroscopeBiases() {
        return estimatedGyroscopeBiases != null ? estimatedGyroscopeBiases.clone() : null;
    }

    /**
     * Gets estimated gyroscope scale factors and cross-coupling errors.
     * This is the product of matrix Tg containing cross-coupling errors and Kg
     * containing scaling factors.
     * So that:
     * <pre>
     *     Mg = [sx    mxy  mxz] = Tg*Kg
     *          [myx   sy   myz]
     *          [mzx   mzy  sz ]
     * </pre>
     * Where:
     * <pre>
     *     Kg = [sx 0   0 ]
     *          [0  sy  0 ]
     *          [0  0   sz]
     * </pre>
     * and
     * <pre>
     *     Tg = [1          -alphaXy    alphaXz ]
     *          [alphaYx    1           -alphaYz]
     *          [-alphaZx   alphaZy     1       ]
     * </pre>
     * Hence:
     * <pre>
     *     Mg = [sx    mxy  mxz] = Tg*Kg =  [sx             -sy * alphaXy   sz * alphaXz ]
     *          [myx   sy   myz]            [sx * alphaYx   sy              -sz * alphaYz]
     *          [mzx   mzy  sz ]            [-sx * alphaZx  sy * alphaZy    sz           ]
     * </pre>
     * This instance allows any 3x3 matrix. However, typically alphaYx, alphaZx and alphaZy
     * are considered to be zero if the gyroscope z-axis is assumed to be the same
     * as the body z-axis. When this is assumed, myx = mzx = mzy = 0 and the Mg matrix
     * becomes upper diagonal:
     * <pre>
     *     Mg = [sx    mxy  mxz]
     *          [0     sy   myz]
     *          [0     0    sz ]
     * </pre>
     * Values of this matrix are unit-less.
     *
     * @return estimated gyroscope scale factors and cross-coupling errors.
     */
    public Matrix getEstimatedGyroscopeMg() {
        return estimatedGyroscopeMg != null ? new Matrix(estimatedGyroscopeMg) : null;
    }

    /**
     * Gets estimated G-dependent cross-biases introduced on the gyroscope by the
     * specific forces sensed by the accelerometer.
     *
     * @return a 3x3 matrix containing g-dependent cross biases.
     */
    public Matrix getEstimatedGyroscopeGg() {
        return estimatedGyroscopeGg != null ? new Matrix(estimatedGyroscopeGg) : null;
    }

    /**
     * Evaluates calibration Mean Square Error (MSE) for the provided threshold factor.
     *
     * @param thresholdFactor threshold factor to be used for interval detection
     *                        and measurement generation to be used for
     *                        calibration.
     * @return calibration MSE.
     * @throws LockedException                                   if the generator is busy.
     * @throws CalibrationException                              if calibration fails.
     * @throws NotReadyException                                 if the calibrator is not ready.
     * @throws IntervalDetectorThresholdFactorOptimizerException interval detection failed.
     */
    @Override
    protected double evaluateForThresholdFactor(final double thresholdFactor) throws LockedException,
            CalibrationException, NotReadyException, IntervalDetectorThresholdFactorOptimizerException {
        measurements.clear();
        sequences.clear();
        clearAdditionalMeasurements();

        if (!generateMeasurements(thresholdFactor)) {
            // interval detection failed
            return Double.MAX_VALUE;
        }

        // check that enough measurements have been obtained
        if (measurements.size() < accelerometerCalibrator.getMinimumRequiredMeasurements()
                || sequences.size() < gyroscopeCalibrator.getMinimumRequiredMeasurementsOrSequences()
                || !hasEnoughAdditionalMeasurements()) {
            return Double.MAX_VALUE;
        }

        // set calibrator measurements
        switch (accelerometerCalibrator.getMeasurementType()) {
            case STANDARD_DEVIATION_BODY_KINEMATICS:
                if (accelerometerCalibrator.isOrderedMeasurementsRequired()) {
                    final var calibrator =
                            (OrderedStandardDeviationBodyKinematicsAccelerometerCalibrator) accelerometerCalibrator;

                    calibrator.setMeasurements(measurements);

                } else {
                    final var calibrator =
                            (UnorderedStandardDeviationBodyKinematicsAccelerometerCalibrator) accelerometerCalibrator;

                    calibrator.setMeasurements(measurements);
                }

                if (accelerometerCalibrator.isQualityScoresRequired()) {
                    final var calibrator = (QualityScoredAccelerometerCalibrator) accelerometerCalibrator;

                    final var size = measurements.size();
                    final var qualityScores = new double[size];
                    for (var i = 0; i < size; i++) {
                        qualityScores[i] = accelerometerQualityScoreMapper.map(measurements.get(i));
                    }
                    calibrator.setQualityScores(qualityScores);
                }
                break;
            case FRAME_BODY_KINEMATICS, STANDARD_DEVIATION_FRAME_BODY_KINEMATICS:
                // Throw exception. Cannot use frames
            default:
                throw new IntervalDetectorThresholdFactorOptimizerException();
        }

        if (gyroscopeCalibrator.getMeasurementOrSequenceType()
                == GyroscopeCalibratorMeasurementOrSequenceType.BODY_KINEMATICS_SEQUENCE) {
            final var calibrator = (OrderedBodyKinematicsSequenceGyroscopeCalibrator) gyroscopeCalibrator;

            calibrator.setSequences(sequences);
        } else {
            throw new IntervalDetectorThresholdFactorOptimizerException();
        }

        if (gyroscopeCalibrator.isQualityScoresRequired()) {
            final var calibrator = (QualityScoredGyroscopeCalibrator) gyroscopeCalibrator;

            final var size = sequences.size();
            final var qualityScores = new double[size];
            for (var i = 0; i < size; i++) {
                qualityScores[i] = gyroscopeQualityScoreMapper.map(sequences.get(i));
            }
            calibrator.setQualityScores(qualityScores);
        }

        setAdditionalCalibratorMeasurements();

        accelerometerCalibrator.calibrate();

        // once we have accelerometer estimations, we can set known
        // accelerometer bias and cross-coupling errors to the gyroscope calibrator
        if (gyroscopeCalibrator instanceof AccelerometerDependentGyroscopeCalibrator accelGyroCalibrator) {

            final double[] bias;
            if (accelerometerCalibrator instanceof
                    UnknownBiasAccelerometerCalibrator unknownBiasAccelerometerCalibrator) {
                bias = unknownBiasAccelerometerCalibrator.getEstimatedBiases();

            } else if (accelerometerCalibrator instanceof
                    KnownBiasAccelerometerCalibrator knownBiasAccelerometerCalibrator) {
                bias = knownBiasAccelerometerCalibrator.getBias();
            } else {
                bias = null;
            }

            if (bias != null) {
                accelGyroCalibrator.setAccelerometerBias(bias);
                accelGyroCalibrator.setAccelerometerMa(accelerometerCalibrator.getEstimatedMa());
            }
        }

        applyInitialGyroscopeBias();

        gyroscopeCalibrator.calibrate();

        calibrateAdditionalSensors();

        final var accelerometerMse = accelerometerCalibrator.getEstimatedMse();
        final var gyroscopeMse = gyroscopeCalibrator.getEstimatedMse();
        if (!Double.isFinite(accelerometerMse) || !Double.isFinite(gyroscopeMse)) {
            // a calibration without a finite error is not a valid result, whatever the MSE rule is
            return Double.MAX_VALUE;
        }

        // convert the MSE of each sensor to global MSE
        final var mse = evaluateMse(accelerometerMse, gyroscopeMse);
        if (mse < minMse) {
            keepBestResult(mse, thresholdFactor);
        }
        return mse;
    }

    /**
     * Resets any result kept by a previous optimization, so that a failed
     * optimization never exposes stale values.
     */
    @Override
    protected void resetResults() {
        super.resetResults();
        angularSpeedNoiseRootPsd = 0.0;
        estimatedAccelerometerCovariance = null;
        estimatedAccelerometerMa = null;
        estimatedAccelerometerBiases = null;
        estimatedGyroscopeCovariance = null;
        estimatedGyroscopeBiases = null;
        estimatedGyroscopeMg = null;
        estimatedGyroscopeGg = null;
    }

    /**
     * Adds an accelerometer measurement generated by the measurements generator.
     *
     * @param measurement generated accelerometer measurement.
     */
    protected void addAccelerometerMeasurement(final StandardDeviationBodyKinematics measurement) {
        measurements.add(measurement);
    }

    /**
     * Adds a gyroscope sequence generated by the measurements generator.
     *
     * @param sequence generated gyroscope sequence.
     */
    protected void addGyroscopeSequence(final BodyKinematicsSequence<StandardDeviationTimedBodyKinematics> sequence) {
        sequences.add(sequence);
    }

    /**
     * Clears measurements of sensors other than accelerometer and gyroscope before
     * new measurements are generated. By default, there are no additional sensors.
     */
    protected void clearAdditionalMeasurements() {
        // no additional sensors by default
    }

    /**
     * Indicates whether enough measurements have been generated to calibrate sensors
     * other than accelerometer and gyroscope. By default, there are no additional sensors.
     *
     * @return true if enough measurements are available, false otherwise.
     */
    protected boolean hasEnoughAdditionalMeasurements() {
        return true;
    }

    /**
     * Sets generated measurements into calibrators of sensors other than accelerometer
     * and gyroscope. By default, there are no additional sensors.
     *
     * @throws LockedException                                   if a calibrator is busy.
     * @throws IntervalDetectorThresholdFactorOptimizerException if a calibrator uses an
     *                                                           unsupported type of measurements.
     */
    protected void setAdditionalCalibratorMeasurements() throws LockedException,
            IntervalDetectorThresholdFactorOptimizerException {
        // no additional sensors by default
    }

    /**
     * Calibrates sensors other than accelerometer and gyroscope.
     * By default, there are no additional sensors.
     *
     * @throws LockedException      if a calibrator is busy.
     * @throws CalibrationException if calibration fails.
     * @throws NotReadyException    if a calibrator is not ready.
     */
    protected void calibrateAdditionalSensors() throws LockedException, CalibrationException, NotReadyException {
        // no additional sensors by default
    }

    /**
     * Keeps the best calibration solution found so far for sensors other than
     * accelerometer and gyroscope. By default, there are no additional sensors.
     */
    protected void keepAdditionalBestResult() {
        // no additional sensors by default
    }

    /**
     * Converts the Mean Square Error (MSE) of each calibrated sensor into a single global MSE.
     *
     * @param accelerometerMse accelerometer calibration MSE.
     * @param gyroscopeMse     gyroscope calibration MSE.
     * @return global MSE, or {@link Double#MAX_VALUE} if the calibration result is not valid.
     */
    protected abstract double evaluateMse(double accelerometerMse, double gyroscopeMse);

    /**
     * Gets the average angular speed measured by the measurements generator during its
     * initialization, expressed in radians per second (rad/s).
     *
     * @return array containing x, y, z coordinates of the initial average angular speed.
     */
    protected abstract double[] getInitialAvgAngularSpeed();

    /**
     * Gets the gyroscope base noise level root PSD (Power Spectral Density) measured by
     * the measurements generator, expressed in (rad * s^-0.5).
     *
     * @return gyroscope base noise level root PSD.
     */
    protected abstract double getMeasuredGyroscopeBaseNoiseLevelRootPsd();

    /**
     * Applies the average angular speed measured by the generator during the initial static period
     * as the bias of the gyroscope calibrator, if enabled and supported by the calibrator.
     *
     * @throws LockedException if the calibrator is busy.
     */
    private void applyInitialGyroscopeBias() throws LockedException {
        if (!initialGyroscopeBiasUsed) {
            return;
        }

        final var bias = getInitialAvgAngularSpeed();
        if (gyroscopeCalibrator instanceof KnownBiasGyroscopeCalibrator knownBiasCalibrator) {
            knownBiasCalibrator.setBias(bias);
        } else if (gyroscopeCalibrator instanceof EasyGyroscopeCalibrator easyCalibrator) {
            easyCalibrator.setInitialBias(bias);
        } else if (gyroscopeCalibrator instanceof RobustEasyGyroscopeCalibrator robustEasyCalibrator) {
            robustEasyCalibrator.setInitialBias(bias);
        } else if (gyroscopeCalibrator instanceof UnknownBiasNonLinearGyroscopeCalibrator unknownBiasCalibrator) {
            unknownBiasCalibrator.setInitialBias(bias);
        }
    }

    /**
     * Keeps the best calibration solution found so far.
     *
     * @param mse             Estimated Mean Square Error during calibration.
     * @param thresholdFactor threshold factor to be kept.
     */
    private void keepBestResult(final double mse, final double thresholdFactor) {
        keepBestThresholdFactor(mse, thresholdFactor);

        angularSpeedNoiseRootPsd = getMeasuredGyroscopeBaseNoiseLevelRootPsd();

        if (estimatedAccelerometerCovariance == null) {
            estimatedAccelerometerCovariance = new Matrix(accelerometerCalibrator.getEstimatedCovariance());
        } else {
            estimatedAccelerometerCovariance.copyFrom(accelerometerCalibrator.getEstimatedCovariance());
        }
        if (estimatedAccelerometerMa == null) {
            estimatedAccelerometerMa = new Matrix(accelerometerCalibrator.getEstimatedMa());
        } else {
            estimatedAccelerometerMa.copyFrom(accelerometerCalibrator.getEstimatedMa());
        }
        if (accelerometerCalibrator instanceof UnknownBiasAccelerometerCalibrator unknownBiasAccelerometerCalibrator) {
            estimatedAccelerometerBiases = unknownBiasAccelerometerCalibrator.getEstimatedBiases();
        } else if (accelerometerCalibrator instanceof
                KnownBiasAccelerometerCalibrator knownBiasAccelerometerCalibrator) {
            estimatedAccelerometerBiases = knownBiasAccelerometerCalibrator.getBias();
        }

        if (estimatedGyroscopeCovariance == null) {
            estimatedGyroscopeCovariance = new Matrix(gyroscopeCalibrator.getEstimatedCovariance());
        } else {
            estimatedGyroscopeCovariance.copyFrom(gyroscopeCalibrator.getEstimatedCovariance());
        }
        if (estimatedGyroscopeMg == null) {
            estimatedGyroscopeMg = new Matrix(gyroscopeCalibrator.getEstimatedMg());
        } else {
            estimatedGyroscopeMg.copyFrom(gyroscopeCalibrator.getEstimatedMg());
        }
        if (estimatedGyroscopeGg == null) {
            estimatedGyroscopeGg = new Matrix(gyroscopeCalibrator.getEstimatedGg());
        } else {
            estimatedGyroscopeGg.copyFrom(gyroscopeCalibrator.getEstimatedGg());
        }
        if (gyroscopeCalibrator instanceof UnknownBiasGyroscopeCalibrator unknownBiasGyroscopeCalibrator) {
            estimatedGyroscopeBiases = unknownBiasGyroscopeCalibrator.getEstimatedBiases();
        } else if (gyroscopeCalibrator instanceof KnownBiasGyroscopeCalibrator knownBiasGyroscopeCalibrator) {
            estimatedGyroscopeBiases = knownBiasGyroscopeCalibrator.getBias();
        }

        keepAdditionalBestResult();
    }

    /**
     * Sets accelerometer and gyroscope calibrators when this optimizer is being constructed.
     *
     * @param accelerometer an accelerometer calibrator.
     * @param gyroscope     a gyroscope calibrator.
     */
    private void initializeCalibrators(
            final AccelerometerNonLinearCalibrator accelerometer, final GyroscopeNonLinearCalibrator gyroscope) {
        try {
            setAccelerometerCalibrator(accelerometer);
            setGyroscopeCalibrator(gyroscope);
        } catch (final LockedException ignore) {
            // never happens
        }
    }
}
