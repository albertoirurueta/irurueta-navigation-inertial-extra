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

import com.irurueta.algebra.Matrix;
import com.irurueta.navigation.LockedException;
import com.irurueta.navigation.NotReadyException;
import com.irurueta.navigation.inertial.INSLooselyCoupledKalmanInitializerConfig;
import com.irurueta.navigation.inertial.INSTightlyCoupledKalmanInitializerConfig;
import com.irurueta.navigation.inertial.calibration.AccelerometerNoiseRootPsdSource;
import com.irurueta.navigation.inertial.calibration.BodyKinematicsSequence;
import com.irurueta.navigation.inertial.calibration.CalibrationException;
import com.irurueta.navigation.inertial.calibration.GyroscopeBiasUncertaintySource;
import com.irurueta.navigation.inertial.calibration.GyroscopeCalibrationSource;
import com.irurueta.navigation.inertial.calibration.GyroscopeNoiseRootPsdSource;
import com.irurueta.navigation.inertial.calibration.StandardDeviationTimedBodyKinematics;
import com.irurueta.navigation.inertial.calibration.TimedBodyKinematics;
import com.irurueta.navigation.inertial.calibration.generators.GyroscopeMeasurementsGenerator;
import com.irurueta.navigation.inertial.calibration.generators.GyroscopeMeasurementsGeneratorListener;
import com.irurueta.navigation.inertial.calibration.gyroscope.EasyGyroscopeCalibrator;
import com.irurueta.navigation.inertial.calibration.gyroscope.GyroscopeCalibratorMeasurementOrSequenceType;
import com.irurueta.navigation.inertial.calibration.gyroscope.GyroscopeNonLinearCalibrator;
import com.irurueta.navigation.inertial.calibration.gyroscope.KnownBiasGyroscopeCalibrator;
import com.irurueta.navigation.inertial.calibration.gyroscope.OrderedBodyKinematicsSequenceGyroscopeCalibrator;
import com.irurueta.navigation.inertial.calibration.gyroscope.QualityScoredGyroscopeCalibrator;
import com.irurueta.navigation.inertial.calibration.gyroscope.RobustEasyGyroscopeCalibrator;
import com.irurueta.navigation.inertial.calibration.gyroscope.UnknownBiasGyroscopeCalibrator;
import com.irurueta.navigation.inertial.calibration.gyroscope.UnknownBiasNonLinearGyroscopeCalibrator;
import com.irurueta.navigation.inertial.calibration.intervals.TriadStaticIntervalDetector;

import java.util.ArrayList;
import java.util.List;

/**
 * Optimizes the threshold factor for interval detection of gyroscope data based
 * on results of calibration.
 * Implementations of this class will attempt to find the best threshold factor
 * between the provided range of values.
 * Only gyroscope calibrators based on unknown orientation are supported (in other terms,
 * calibrators must be {@link GyroscopeNonLinearCalibrator} and must support
 * {@link GyroscopeCalibratorMeasurementOrSequenceType#BODY_KINEMATICS_SEQUENCE}).
 * By default, and like the reference paper and imu_tk do, the mean angular rate measured during the
 * initial static period (see {@link #getInitialStaticSamples()}) is taken as the gyroscope bias and is
 * applied to the gyroscope calibrator before calibration: it is set as the known bias
 * ({@link KnownBiasGyroscopeCalibrator}) or as the initial bias of the calibrator
 * ({@link EasyGyroscopeCalibrator} or {@link UnknownBiasNonLinearGyroscopeCalibrator}). Calibrators implementing neither interface are left
 * untouched. This behaviour can be disabled with {@link #setInitialGyroscopeBiasUsed(boolean)}, in which
 * case the bias (or initial bias) provided by the caller is kept as is.
 * The threshold factor multiplies the noise level estimated from the initial static period to obtain
 * the threshold used by {@link TriadStaticIntervalDetector}. Since irurueta-navigation-inertial 1.12.1 the
 * statistic compared against that threshold is the variance norm of the window of samples, in the same way
 * as imu_tk, whose {@code th_mult} is swept between 2 and 10. Threshold factors tuned for earlier versions,
 * which used the standard deviation norm statistic, correspond roughly to the square {@code k^2} of the
 * factor {@code k} used with those versions.
 */
public abstract class GyroscopeIntervalDetectorThresholdFactorOptimizer extends
        IntervalDetectorThresholdFactorOptimizer<TimedBodyKinematics,
                GyroscopeIntervalDetectorThresholdFactorOptimizerDataSource>
        implements GyroscopeNoiseRootPsdSource, GyroscopeBiasUncertaintySource,
        GyroscopeCalibrationSource, AccelerometerNoiseRootPsdSource {

    /**
     * Indicates whether the average angular speed of the initial static period is applied as the
     * gyroscope bias of the gyroscope calibrator before calibration.
     */
    private boolean initialGyroscopeBiasUsed = true;

    /**
     * Gyroscope calibrator.
     */
    private GyroscopeNonLinearCalibrator calibrator;

    /**
     * A measurement generator for gyroscope calibrators.
     */
    private GyroscopeMeasurementsGenerator generator;

    /**
     * Generated sequences to be used for gyroscope calibration.
     */
    private List<BodyKinematicsSequence<StandardDeviationTimedBodyKinematics>> sequences;

    /**
     * Mapper to convert {@link BodyKinematicsSequence} sequences of {@link StandardDeviationTimedBodyKinematics}
     * into quality scores.
     */
    private QualityScoreMapper<BodyKinematicsSequence<StandardDeviationTimedBodyKinematics>> qualityScoreMapper =
            new DefaultGyroscopeQualityScoreMapper();

    /**
     * Estimated norm of gyroscope noise root PSD (Power Spectral Density)
     * expressed as (rad * s^-0.5).
     */
    private double angularSpeedNoiseRootPsd;

    /**
     * Estimated covariance matrix for estimated parameters.
     */
    private Matrix estimatedCovariance;

    /**
     * Estimated angular rate biases for each IMU axis expressed in radians per
     * second (rad/s).
     */
    private double[] estimatedBiases;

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
    private Matrix estimatedMg;

    /**
     * Estimated G-dependent cross-biases introduced on the gyroscope by the
     * specific forces sensed by the accelerometer.
     * This instance allows any 3x3 matrix.
     */
    private Matrix estimatedGg;

    /**
     * Constructor.
     */
    protected GyroscopeIntervalDetectorThresholdFactorOptimizer() {
        initialize();
    }

    /**
     * Constructor.
     *
     * @param dataSource instance in charge of retrieving data for this optimizer.
     */
    protected GyroscopeIntervalDetectorThresholdFactorOptimizer(
            final GyroscopeIntervalDetectorThresholdFactorOptimizerDataSource dataSource) {
        super(dataSource);
        initialize();
    }

    /**
     * Constructor.
     *
     * @param calibrator a gyroscope calibrator to be used to optimize its
     *                   Mean Square Error (MSE).
     * @throws IllegalArgumentException if gyroscope calibrator does not use
     *                                  {@link BodyKinematicsSequence} sequences of
     *                                  {@link StandardDeviationTimedBodyKinematics}.
     */
    protected GyroscopeIntervalDetectorThresholdFactorOptimizer(final GyroscopeNonLinearCalibrator calibrator) {
        try {
            setCalibrator(calibrator);
        } catch (final LockedException ignore) {
            // never happens
        }
        initialize();
    }

    /**
     * Constructor.
     *
     * @param dataSource instance in charge of retrieving data for this optimizer.
     * @param calibrator a gyroscope calibrator to be used to optimize its
     *                   Mean Square Error (MSE).
     * @throws IllegalArgumentException if gyroscope calibrator does not use
     *                                  {@link BodyKinematicsSequence} sequences of
     *                                  {@link StandardDeviationTimedBodyKinematics}.
     */
    protected GyroscopeIntervalDetectorThresholdFactorOptimizer(
            final GyroscopeIntervalDetectorThresholdFactorOptimizerDataSource dataSource,
            final GyroscopeNonLinearCalibrator calibrator) {
        super(dataSource);
        try {
            setCalibrator(calibrator);
        } catch (final LockedException ignore) {
            // never happens
        }
        initialize();
    }

    /**
     * Gets provided gyroscope calibrator to be used to optimize its Mean Square Error (MSE).
     *
     * @return gyroscope calibrator to be used to optimize its MSE.
     */
    public GyroscopeNonLinearCalibrator getCalibrator() {
        return calibrator;
    }

    /**
     * Sets gyroscope calibrator to be used to optimize its Mean Square Error (MSE).
     *
     * @param calibrator gyroscope calibrator to be use dto optimize its MSE.
     * @throws LockedException          if optimizer is already running.
     * @throws IllegalArgumentException if gyroscope calibrator does not use
     *                                  {@link BodyKinematicsSequence} sequences of
     *                                  {@link StandardDeviationTimedBodyKinematics}.
     */
    public void setCalibrator(final GyroscopeNonLinearCalibrator calibrator) throws LockedException {
        if (running) {
            throw new LockedException();
        }

        if (calibrator != null && calibrator.getMeasurementOrSequenceType()
                != GyroscopeCalibratorMeasurementOrSequenceType.BODY_KINEMATICS_SEQUENCE) {
            throw new IllegalArgumentException();
        }

        this.calibrator = calibrator;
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
     * Gets mapper to convert {@link BodyKinematicsSequence} sequences of {@link StandardDeviationTimedBodyKinematics}
     * into quality scores.
     *
     * @return mapper to convert sequences into quality scores.
     */
    public QualityScoreMapper<BodyKinematicsSequence<StandardDeviationTimedBodyKinematics>> getQualityScoreMapper() {
        return qualityScoreMapper;
    }

    /**
     * Sets mapper to convert {@link BodyKinematicsSequence} sequences of {@link StandardDeviationTimedBodyKinematics}
     * into quality scores.
     *
     * @param qualityScoreMapper mapper to convert sequences into quality scores.
     * @throws LockedException if optimizer is already running.
     */
    public void setQualityScoreMapper(
            final QualityScoreMapper<BodyKinematicsSequence<StandardDeviationTimedBodyKinematics>> qualityScoreMapper)
            throws LockedException {
        if (running) {
            throw new LockedException();
        }

        this.qualityScoreMapper = qualityScoreMapper;
    }

    /**
     * Indicates whether this optimizer is ready to start optimization.
     *
     * @return true if this optimizer is ready, false otherwise.
     */
    @Override
    public boolean isReady() {
        return super.isReady() && calibrator != null && qualityScoreMapper != null;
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
     * Gets estimated standard deviation norm of gyroscope bias expressed in
     * radians per second (rad/s).
     * This can be used as the initial gyroscope bias uncertainty for
     * {@link INSLooselyCoupledKalmanInitializerConfig} or {@link INSTightlyCoupledKalmanInitializerConfig}.
     *
     * @return estimated standard deviation norm of gyroscope bias or null
     * if not available.
     */
    @Override
    public Double getEstimatedBiasStandardDeviationNorm() {
        return estimatedCovariance != null
                ? Math.sqrt(getEstimatedBiasXVariance() + getEstimatedBiasYVariance() + getEstimatedBiasZVariance())
                : null;
    }

    /**
     * Gets estimated x coordinate variance of gyroscope bias expressed in (rad^2/s^2).
     *
     * @return estimated x coordinate variance of gyroscope bias or null if not available.
     */
    public Double getEstimatedBiasXVariance() {
        return estimatedCovariance != null ? estimatedCovariance.getElementAt(0, 0) : null;
    }

    /**
     * Gets estimated y coordinate variance of gyroscope bias expressed in (rad^2/s^2).
     *
     * @return estimated y coordinate variance of gyroscope bias or null if not available.
     */
    public Double getEstimatedBiasYVariance() {
        return estimatedCovariance != null ? estimatedCovariance.getElementAt(1, 1) : null;
    }

    /**
     * Gets estimated z coordinate variance of gyroscope bias expressed in (rad^2/s^2).
     *
     * @return estimated z coordinate variance of gyroscope bias or null if not available.
     */
    public Double getEstimatedBiasZVariance() {
        return estimatedCovariance != null ? estimatedCovariance.getElementAt(2, 2) : null;
    }

    /**
     * Gets the array containing x,y,z components of estimated gyroscope biases
     * expressed in radians per second (rad/s).
     *
     * @return array containing x,y,z components of estimated gyroscope biases.
     */
    @Override
    public double[] getEstimatedBiases() {
        return estimatedBiases != null ? estimatedBiases.clone() : null;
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
    @Override
    public Matrix getEstimatedMg() {
        return estimatedMg != null ? new Matrix(estimatedMg) : null;
    }

    /**
     * Gets estimated G-dependent cross-biases introduced on the gyroscope by the
     * specific forces sensed by the accelerometer.
     *
     * @return a 3x3 matrix containing g-dependent cross biases.
     */
    @Override
    public Matrix getEstimatedGg() {
        return estimatedGg != null ? new Matrix(estimatedGg) : null;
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
        if (sequences == null) {
            sequences = new ArrayList<>();
        } else {
            sequences.clear();
        }

        if (!generateMeasurements(thresholdFactor)) {
            // interval detection failed
            return Double.MAX_VALUE;
        }

        // check that enough measurements have been obtained
        if (sequences.size() < calibrator.getMinimumRequiredMeasurementsOrSequences()) {
            return Double.MAX_VALUE;
        }

        // set calibrator measurements
        if (calibrator.getMeasurementOrSequenceType()
                == GyroscopeCalibratorMeasurementOrSequenceType.BODY_KINEMATICS_SEQUENCE) {
            final var cal = (OrderedBodyKinematicsSequenceGyroscopeCalibrator) this.calibrator;

            cal.setSequences(sequences);
        } else {
            throw new IntervalDetectorThresholdFactorOptimizerException();
        }

        if (calibrator.isQualityScoresRequired()) {
            final var cal = (QualityScoredGyroscopeCalibrator) this.calibrator;

            final var size = sequences.size();
            final var qualityScores = new double[size];
            for (var i = 0; i < size; i++) {
                qualityScores[i] = qualityScoreMapper.map(sequences.get(i));
            }
            cal.setQualityScores(qualityScores);
        }

        applyInitialGyroscopeBias();

        calibrator.calibrate();

        final var mse = calibrator.getEstimatedMse();
        if (mse < minMse) {
            keepBestResult(mse, thresholdFactor);
        }
        return mse;
    }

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

        final var bias = generator.getInitialAvgAngularSpeedTriad().getValuesAsArray();
        if (calibrator instanceof KnownBiasGyroscopeCalibrator knownBiasCalibrator) {
            knownBiasCalibrator.setBias(bias);
        } else if (calibrator instanceof EasyGyroscopeCalibrator easyCalibrator) {
            easyCalibrator.setInitialBias(bias);
        } else if (calibrator instanceof RobustEasyGyroscopeCalibrator robustEasyCalibrator) {
            robustEasyCalibrator.setInitialBias(bias);
        } else if (calibrator instanceof UnknownBiasNonLinearGyroscopeCalibrator unknownBiasCalibrator) {
            unknownBiasCalibrator.setInitialBias(bias);
        }
    }

    /**
     * Initializes gyroscope measurement generator to convert timed body kinematics
     * measurements after interval detection into measurements used for
     * gyroscope calibration.
     */
    private void initialize() {
        final var generatorListener = new GyroscopeMeasurementsGeneratorListener() {
            @Override
            public void onInitializationStarted(final GyroscopeMeasurementsGenerator measurementsGenerator) {
                // not needed
            }

            @Override
            public void onInitializationCompleted(
                    final GyroscopeMeasurementsGenerator measurementsGenerator,
                    final double noiseLevel) {
                // not needed
            }

            @Override
            public void onError(
                    final GyroscopeMeasurementsGenerator measurementsGenerator,
                    final TriadStaticIntervalDetector.ErrorReason reason) {
                // not needed
            }

            @Override
            public void onStaticIntervalDetected(final GyroscopeMeasurementsGenerator measurementsGenerator) {
                // not needed
            }

            @Override
            public void onDynamicIntervalDetected(final GyroscopeMeasurementsGenerator measurementsGenerator) {
                // not needed
            }

            @Override
            public void onStaticIntervalSkipped(final GyroscopeMeasurementsGenerator measurementsGenerator) {
                // not needed
            }

            @Override
            public void onDynamicIntervalSkipped(final GyroscopeMeasurementsGenerator measurementsGenerator) {
                // not needed
            }

            @Override
            public void onGeneratedMeasurement(
                    final GyroscopeMeasurementsGenerator measurementsGenerator,
                    final BodyKinematicsSequence<StandardDeviationTimedBodyKinematics> sequence) {
                sequences.add(sequence);
            }

            @Override
            public void onReset(final GyroscopeMeasurementsGenerator measurementsGenerator) {
                // not needed
            }
        };

        generator = new GyroscopeMeasurementsGenerator(generatorListener);
        setMeasurementsGeneratorAdapter(new DefaultMeasurementsGeneratorAdapter<>(generator));
    }

    /**
     * Resets any result kept by a previous optimization, so that a failed
     * optimization never exposes stale values.
     */
    @Override
    protected void resetResults() {
        super.resetResults();
        angularSpeedNoiseRootPsd = 0.0;
        estimatedCovariance = null;
        estimatedBiases = null;
        estimatedMg = null;
        estimatedGg = null;
    }

    /**
     * Keeps the best calibration solution found so far.
     *
     * @param mse             Estimated Mean Square Error during calibration.
     * @param thresholdFactor threshold factor to be kept.
     */
    private void keepBestResult(final double mse, final double thresholdFactor) {
        keepBestThresholdFactor(mse, thresholdFactor);

        angularSpeedNoiseRootPsd = generator.getGyroscopeBaseNoiseLevelRootPsd();

        if (estimatedCovariance == null) {
            estimatedCovariance = new Matrix(calibrator.getEstimatedCovariance());
        } else {
            estimatedCovariance.copyFrom(calibrator.getEstimatedCovariance());
        }
        if (estimatedMg == null) {
            estimatedMg = new Matrix(calibrator.getEstimatedMg());
        } else {
            estimatedMg.copyFrom(calibrator.getEstimatedMg());
        }
        if (estimatedGg == null) {
            estimatedGg = new Matrix(calibrator.getEstimatedGg());
        } else {
            estimatedGg.copyFrom(calibrator.getEstimatedGg());
        }
        if (calibrator instanceof UnknownBiasGyroscopeCalibrator unknownBiasGyroscopeCalibrator) {
            estimatedBiases = unknownBiasGyroscopeCalibrator.getEstimatedBiases();
        } else if (calibrator instanceof KnownBiasGyroscopeCalibrator knownBiasGyroscopeCalibrator) {
            estimatedBiases = knownBiasGyroscopeCalibrator.getBias();
        }
    }

}
