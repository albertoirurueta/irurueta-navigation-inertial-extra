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
import com.irurueta.navigation.inertial.calibration.BodyKinematicsSequence;
import com.irurueta.navigation.inertial.calibration.CalibrationException;
import com.irurueta.navigation.inertial.calibration.StandardDeviationBodyKinematics;
import com.irurueta.navigation.inertial.calibration.StandardDeviationBodyMagneticFluxDensity;
import com.irurueta.navigation.inertial.calibration.StandardDeviationTimedBodyKinematics;
import com.irurueta.navigation.inertial.calibration.TimedBodyKinematicsAndMagneticFluxDensity;
import com.irurueta.navigation.inertial.calibration.accelerometer.AccelerometerCalibratorMeasurementType;
import com.irurueta.navigation.inertial.calibration.accelerometer.AccelerometerNonLinearCalibrator;
import com.irurueta.navigation.inertial.calibration.generators.AccelerometerGyroscopeAndMagnetometerMeasurementsGenerator;
import com.irurueta.navigation.inertial.calibration.generators.AccelerometerGyroscopeAndMagnetometerMeasurementsGeneratorListener;
import com.irurueta.navigation.inertial.calibration.gyroscope.EasyGyroscopeCalibrator;
import com.irurueta.navigation.inertial.calibration.gyroscope.GyroscopeCalibratorMeasurementOrSequenceType;
import com.irurueta.navigation.inertial.calibration.gyroscope.GyroscopeNonLinearCalibrator;
import com.irurueta.navigation.inertial.calibration.gyroscope.KnownBiasGyroscopeCalibrator;
import com.irurueta.navigation.inertial.calibration.gyroscope.UnknownBiasNonLinearGyroscopeCalibrator;
import com.irurueta.navigation.inertial.calibration.intervals.TriadStaticIntervalDetector;
import com.irurueta.navigation.inertial.calibration.magnetometer.KnownHardIronMagnetometerCalibrator;
import com.irurueta.navigation.inertial.calibration.magnetometer.MagnetometerCalibratorMeasurementType;
import com.irurueta.navigation.inertial.calibration.magnetometer.MagnetometerNonLinearCalibrator;
import com.irurueta.navigation.inertial.calibration.magnetometer.OrderedStandardDeviationBodyMagneticFluxDensityMagnetometerCalibrator;
import com.irurueta.navigation.inertial.calibration.magnetometer.QualityScoredMagnetometerCalibrator;
import com.irurueta.navigation.inertial.calibration.magnetometer.UnknownHardIronMagnetometerCalibrator;
import com.irurueta.navigation.inertial.calibration.magnetometer.UnorderedStandardDeviationBodyMagneticFluxDensityMagnetometerCalibrator;

import java.util.ArrayList;
import java.util.List;

/**
 * Optimizes the threshold factor for interval detection of accelerometer and gyroscope
 * data based on results of calibration.
 * Implementations of this class will attempt to find the best threshold factor
 * between the provided range of values.
 * Only accelerometer calibrators based on unknown orientation are supported (in other terms,
 * calibrators must be {@link AccelerometerNonLinearCalibrator} and must support
 * {@link AccelerometerCalibratorMeasurementType#STANDARD_DEVIATION_BODY_KINEMATICS}).
 * Only gyroscope calibrators based on unknown orientation are supported (in other terms,
 * calibrators must be {@link GyroscopeNonLinearCalibrator} and must support
 * {@link GyroscopeCalibratorMeasurementOrSequenceType#BODY_KINEMATICS_SEQUENCE}).
 * Only magnetometer calibrators based on unknown orientation are supported, in other terms,
 * calibrators must be {@link MagnetometerNonLinearCalibrator} and must support
 * {@link MagnetometerCalibratorMeasurementType#STANDARD_DEVIATION_BODY_MAGNETIC_FLUX_DENSITY}.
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
public abstract class AccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer extends
        BaseAccelerometerAndGyroscopeIntervalDetectorThresholdFactorOptimizer<
                TimedBodyKinematicsAndMagneticFluxDensity,
                AccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizerDataSource> {

    /**
     * Magnetometer calibrator.
     */
    private MagnetometerNonLinearCalibrator magnetometerCalibrator;

    /**
     * A measurement generator for accelerometer, gyroscope and magnetometer calibrators.
     */
    private AccelerometerGyroscopeAndMagnetometerMeasurementsGenerator generator;

    /**
     * Generated measurements to be used for magnetometer calibration.
     */
    private final List<StandardDeviationBodyMagneticFluxDensity> magnetometerMeasurements =
            new ArrayList<>();

    /**
     * Mapper to convert {@link StandardDeviationBodyMagneticFluxDensity} measurements
     * into quality scores.
     */
    private QualityScoreMapper<StandardDeviationBodyMagneticFluxDensity> magnetometerQualityScoreMapper =
            new DefaultMagnetometerQualityScoreMapper();

    /**
     * Rule to convert accelerometer, gyroscope and magnetometer MSE
     * values into a single global MSE value.
     */
    private AccelerometerGyroscopeAndMagnetometerMseRule mseRule =
            new DefaultAccelerometerGyroscopeAndMagnetometerMseRule();

    /**
     * Estimated covariance matrix for estimated magnetometer parameters.
     */
    private Matrix estimatedMagnetometerCovariance;

    /**
     * Estimated magnetometer soft-iron matrix containing scale factors
     * and cross-coupling errors.
     * This is the product of matrix Tm containing cross-coupling errors and Km
     * containing scaling factors.
     * So that:
     * <pre>
     *     Mm = [sx    mxy  mxz] = Tm*Km
     *          [myx   sy   myz]
     *          [mzx   mzy  sz ]
     * </pre>
     * Where:
     * <pre>
     *     Km = [sx 0   0 ]
     *          [0  sy  0 ]
     *          [0  0   sz]
     * </pre>
     * and
     * <pre>
     *     Tm = [1          -alphaXy    alphaXz ]
     *          [alphaYx    1           -alphaYz]
     *          [-alphaZx   alphaZy     1       ]
     * </pre>
     * Hence:
     * <pre>
     *     Mm = [sx    mxy  mxz] = Tm*Km =  [sx             -sy * alphaXy   sz * alphaXz ]
     *          [myx   sy   myz]            [sx * alphaYx   sy              -sz * alphaYz]
     *          [mzx   mzy  sz ]            [-sx * alphaZx  sy * alphaZy    sz           ]
     * </pre>
     * This instance allows any 3x3 matrix. However, typically alphaYx, alphaZx and alphaZy
     * are considered to be zero if the accelerometer z-axis is assumed to be the same
     * as the body z-axis. When this is assumed, myx = mzx = mzy = 0 and the Mm matrix
     * becomes upper diagonal:
     * <pre>
     *     Mm = [sx    mxy  mxz]
     *          [0     sy   myz]
     *          [0     0    sz ]
     * </pre>
     * Values of this matrix are unit-less.
     */
    private Matrix estimatedMagnetometerMm;

    /**
     * Estimated magnetometer hard-iron biases for each magnetometer axis
     * expressed in Teslas (T).
     */
    private double[] estimatedMagnetometerHardIron;

    /**
     * Constructor.
     */
    protected AccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer() {
        initialize();
    }

    /**
     * Constructor.
     *
     * @param dataSource instance in charge of retrieving data for this optimizer.
     */
    protected AccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer(
            final AccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizerDataSource dataSource) {
        super(dataSource);
        initialize();
    }

    /**
     * Constructor.
     *
     * @param accelerometerCalibrator an accelerometer calibrator to be used to
     *                                optimize its Mean Square Error (MSE).
     * @param gyroscopeCalibrator     a gyroscope calibrator to be used to optimize
     *                                its Mean Square Error (MSE).
     * @param magnetometerCalibrator  a magnetometer calibrator to be used to
     *                                optimize its Mean Square Error (MSE).
     * @throws IllegalArgumentException if accelerometer calibrator does not use
     *                                  {@link StandardDeviationBodyKinematics} measurements,
     *                                  if gyroscope calibrator does not use
     *                                  {@link BodyKinematicsSequence} sequences of
     *                                  {@link StandardDeviationTimedBodyKinematics} or
     *                                  if magnetometer calibrator does not use
     *                                  {@link StandardDeviationBodyMagneticFluxDensity} measurements.
     */
    protected AccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer(
            final AccelerometerNonLinearCalibrator accelerometerCalibrator,
            final GyroscopeNonLinearCalibrator gyroscopeCalibrator,
            final MagnetometerNonLinearCalibrator magnetometerCalibrator) {
        super(accelerometerCalibrator, gyroscopeCalibrator);
        try {
            setMagnetometerCalibrator(magnetometerCalibrator);
        } catch (final LockedException ignore) {
            // never happens
        }
        initialize();
    }

    /**
     * Constructor.
     *
     * @param dataSource              instance in charge of retrieving data for this optimizer.
     * @param accelerometerCalibrator an accelerometer calibrator to be used to
     *                                optimize its Mean Square Error (MSE).
     * @param gyroscopeCalibrator     a gyroscope calibrator to be used to optimize
     *                                its Mean Square Error (MSE).
     * @param magnetometerCalibrator  a magnetometer calibrator to be used to
     *                                optimize its Mean Square Error (MSE).
     * @throws IllegalArgumentException if accelerometer calibrator does not use
     *                                  {@link StandardDeviationBodyKinematics} measurements,
     *                                  if gyroscope calibrator does not use
     *                                  {@link BodyKinematicsSequence} sequences of
     *                                  {@link StandardDeviationTimedBodyKinematics} or
     *                                  if magnetometer calibrator does not use
     *                                  {@link StandardDeviationBodyMagneticFluxDensity} measurements.
     */
    protected AccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer(
            final AccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizerDataSource dataSource,
            final AccelerometerNonLinearCalibrator accelerometerCalibrator,
            final GyroscopeNonLinearCalibrator gyroscopeCalibrator,
            final MagnetometerNonLinearCalibrator magnetometerCalibrator) {
        super(dataSource, accelerometerCalibrator, gyroscopeCalibrator);
        try {
            setMagnetometerCalibrator(magnetometerCalibrator);
        } catch (final LockedException ignore) {
            // never happens
        }
        initialize();
    }

    /**
     * Gets provided magnetometer calibrator to be used to optimize its Mean Square Error (MSE).
     *
     * @return magnetometer calibrator to be used to optimize its MSE.
     */
    public MagnetometerNonLinearCalibrator getMagnetometerCalibrator() {
        return magnetometerCalibrator;
    }

    /**
     * Sets a magnetometer calibrator to be used to optimize its Mean Square Error.
     *
     * @param magnetometerCalibrator magnetometer calibrator to be used to optimize its MSE.
     * @throws LockedException          if optimizer is already running.
     * @throws IllegalArgumentException if magnetometer calibrator does not use
     *                                  {@link StandardDeviationBodyMagneticFluxDensity} measurements.
     */
    public void setMagnetometerCalibrator(final MagnetometerNonLinearCalibrator magnetometerCalibrator)
            throws LockedException {
        if (running) {
            throw new LockedException();
        }

        if (magnetometerCalibrator != null && magnetometerCalibrator.getMeasurementType()
                != MagnetometerCalibratorMeasurementType.STANDARD_DEVIATION_BODY_MAGNETIC_FLUX_DENSITY) {
            throw new IllegalArgumentException();
        }

        this.magnetometerCalibrator = magnetometerCalibrator;
    }

    /**
     * Gets mapper to convert {@link StandardDeviationBodyMagneticFluxDensity} magnetometer
     * measurements into quality scores.
     *
     * @return mapper to convert magnetometer measurements into quality scores.
     */
    public QualityScoreMapper<StandardDeviationBodyMagneticFluxDensity> getMagnetometerQualityScoreMapper() {
        return magnetometerQualityScoreMapper;
    }

    /**
     * Sets mapper to convert {@link StandardDeviationBodyMagneticFluxDensity} magnetometer
     * measurements into quality scores.
     *
     * @param magnetometerQualityScoreMapper mapper to convert magnetometer measurements into
     *                                       quality scores.
     * @throws LockedException if optimizer is already running.
     */
    public void setMagnetometerQualityScoreMapper(
            final QualityScoreMapper<StandardDeviationBodyMagneticFluxDensity> magnetometerQualityScoreMapper)
            throws LockedException {
        if (running) {
            throw new LockedException();
        }

        this.magnetometerQualityScoreMapper = magnetometerQualityScoreMapper;
    }

    /**
     * Gets rule to convert accelerometer, gyroscope and magnetometer
     * MSE values into a single global MSE value.
     *
     * @return rule to convert accelerometer, gyroscope and
     * magnetometer MSE values into a single global MSE value.
     */
    public AccelerometerGyroscopeAndMagnetometerMseRule getMseRule() {
        return mseRule;
    }

    /**
     * Sets rule to convert accelerometer, gyroscope and magnetometer
     * MSE values into a single global MSE value.
     *
     * @param mseRule rule to convert accelerometer, gyroscope and
     *                magnetometer MSE values into a single global
     *                MSE value.
     * @throws LockedException if optimizer is already running.
     */
    public void setMseRule(final AccelerometerGyroscopeAndMagnetometerMseRule mseRule) throws LockedException {
        if (running) {
            throw new LockedException();
        }

        this.mseRule = mseRule;
    }

    /**
     * Indicates whether this optimizer is ready to start optimization.
     *
     * @return true if this optimizer is ready, false otherwise.
     */
    @Override
    public boolean isReady() {
        return super.isReady() && magnetometerCalibrator != null
                && magnetometerQualityScoreMapper != null
                && mseRule != null;
    }

    /**
     * Gets the array containing x,y,z components of estimated magnetometer
     * hard-iron biases expressed in Teslas (T).
     *
     * @return array containing x,y,z components of estimated magnetometer
     * hard-iron biases.
     */
    public double[] getEstimatedMagnetometerHardIron() {
        return estimatedMagnetometerHardIron != null ? estimatedMagnetometerHardIron.clone() : null;
    }

    /**
     * Gets estimated magnetometer soft-iron matrix containing scale factors
     * and cross-coupling errors.
     * This is the product of matrix Tm containing cross-coupling errors and Km
     * containing scaling factors.
     * So that:
     * <pre>
     *     Mm = [sx    mxy  mxz] = Tm*Km
     *          [myx   sy   myz]
     *          [mzx   mzy  sz ]
     * </pre>
     * Where:
     * <pre>
     *     Km = [sx 0   0 ]
     *          [0  sy  0 ]
     *          [0  0   sz]
     * </pre>
     * and
     * <pre>
     *     Tm = [1          -alphaXy    alphaXz ]
     *          [alphaYx    1           -alphaYz]
     *          [-alphaZx   alphaZy     1       ]
     * </pre>
     * Hence:
     * <pre>
     *     Mm = [sx    mxy  mxz] = Tm*Km =  [sx             -sy * alphaXy   sz * alphaXz ]
     *          [myx   sy   myz]            [sx * alphaYx   sy              -sz * alphaYz]
     *          [mzx   mzy  sz ]            [-sx * alphaZx  sy * alphaZy    sz           ]
     * </pre>
     * This instance allows any 3x3 matrix. However, typically alphaYx, alphaZx and alphaZy
     * are considered to be zero if the accelerometer z-axis is assumed to be the same
     * as the body z-axis. When this is assumed, myx = mzx = mzy = 0 and the Mm matrix
     * becomes upper diagonal:
     * <pre>
     *     Mm = [sx    mxy  mxz]
     *          [0     sy   myz]
     *          [0     0    sz ]
     * </pre>
     * Values of this matrix are unit-less.
     *
     * @return estimated magnetometer soft-iron scale factors and cross-coupling errors,
     * or null if not available.
     */
    public Matrix getEstimatedMagnetometerMm() {
        return estimatedMagnetometerMm != null ? new Matrix(estimatedMagnetometerMm) : null;
    }

    @Override
    protected void clearAdditionalMeasurements() {
        magnetometerMeasurements.clear();
    }

    @Override
    protected boolean hasEnoughAdditionalMeasurements() {
        return magnetometerMeasurements.size() >= magnetometerCalibrator.getMinimumRequiredMeasurements();
    }

    @Override
    protected void setAdditionalCalibratorMeasurements() throws LockedException,
            IntervalDetectorThresholdFactorOptimizerException {
        switch (magnetometerCalibrator.getMeasurementType()) {
            case STANDARD_DEVIATION_BODY_MAGNETIC_FLUX_DENSITY:
                if (magnetometerCalibrator.isOrderedMeasurementsRequired()) {
                    final var calibrator = (OrderedStandardDeviationBodyMagneticFluxDensityMagnetometerCalibrator)
                            magnetometerCalibrator;

                    calibrator.setMeasurements(magnetometerMeasurements);
                } else {
                    final var calibrator = (UnorderedStandardDeviationBodyMagneticFluxDensityMagnetometerCalibrator)
                            magnetometerCalibrator;

                    calibrator.setMeasurements(magnetometerMeasurements);
                }

                if (magnetometerCalibrator.isQualityScoresRequired()) {
                    final var calibrator = (QualityScoredMagnetometerCalibrator) magnetometerCalibrator;

                    final var size = magnetometerMeasurements.size();
                    final var qualityScores = new double[size];
                    for (var i = 0; i < size; i++) {
                        qualityScores[i] = magnetometerQualityScoreMapper.map(magnetometerMeasurements.get(i));
                    }
                    calibrator.setQualityScores(qualityScores);
                }
                break;
            case FRAME_BODY_MAGNETIC_FLUX_DENSITY, STANDARD_DEVIATION_FRAME_BODY_MAGNETIC_FLUX_DENSITY:
                // Throw exception. Cannot use frames
            default:
                throw new IntervalDetectorThresholdFactorOptimizerException();
        }
    }

    @Override
    protected void calibrateAdditionalSensors() throws LockedException, CalibrationException, NotReadyException {
        magnetometerCalibrator.calibrate();
    }

    @Override
    protected double evaluateMse(final double accelerometerMse, final double gyroscopeMse) {
        final var magnetometerMse = magnetometerCalibrator.getEstimatedMse();
        if (!Double.isFinite(magnetometerMse)) {
            // a calibration without a finite error is not a valid result, whatever the MSE rule is
            return Double.MAX_VALUE;
        }

        return mseRule.evaluate(accelerometerMse, gyroscopeMse, magnetometerMse);
    }

    @Override
    protected double[] getInitialAvgAngularSpeed() {
        return generator.getInitialAvgAngularSpeedTriad().getValuesAsArray();
    }

    @Override
    protected double getMeasuredGyroscopeBaseNoiseLevelRootPsd() {
        return generator.getGyroscopeBaseNoiseLevelRootPsd();
    }

    @Override
    protected void keepAdditionalBestResult() {
        if (estimatedMagnetometerCovariance == null) {
            estimatedMagnetometerCovariance = new Matrix(magnetometerCalibrator.getEstimatedCovariance());
        } else {
            estimatedMagnetometerCovariance.copyFrom(magnetometerCalibrator.getEstimatedCovariance());
        }
        if (estimatedMagnetometerMm == null) {
            estimatedMagnetometerMm = new Matrix(magnetometerCalibrator.getEstimatedMm());
        } else {
            estimatedMagnetometerMm.copyFrom(magnetometerCalibrator.getEstimatedMm());
        }
        if (magnetometerCalibrator instanceof
                UnknownHardIronMagnetometerCalibrator unknownHardIronMagnetometerCalibrator) {
            estimatedMagnetometerHardIron = unknownHardIronMagnetometerCalibrator.getEstimatedHardIron();
        } else if (magnetometerCalibrator instanceof
                KnownHardIronMagnetometerCalibrator knownHardIronMagnetometerCalibrator) {
            estimatedMagnetometerHardIron = knownHardIronMagnetometerCalibrator.getHardIron();
        }
    }

    /**
     * Initializes accelerometer, gyroscope and magnetometer measurement generator to
     * convert {@link TimedBodyKinematicsAndMagneticFluxDensity} measurements after
     * interval detection into measurements and sequences used for accelerometer,
     * gyroscope and magnetometer calibration.
     */
    private void initialize() {
        final var generatorListener = new AccelerometerGyroscopeAndMagnetometerMeasurementsGeneratorListener() {
            @Override
            public void onInitializationStarted(
                    final AccelerometerGyroscopeAndMagnetometerMeasurementsGenerator measurementsGenerator) {
                // not needed
            }

            @Override
            public void onInitializationCompleted(
                    final AccelerometerGyroscopeAndMagnetometerMeasurementsGenerator measurementsGenerator,
                    final double accelerometerBaseNoiseLevel) {
                // not needed
            }

            @Override
            public void onError(
                    final AccelerometerGyroscopeAndMagnetometerMeasurementsGenerator measurementsGenerator,
                    final TriadStaticIntervalDetector.ErrorReason reason) {
                // not needed
            }

            @Override
            public void onStaticIntervalDetected(
                    final AccelerometerGyroscopeAndMagnetometerMeasurementsGenerator measurementsGenerator) {
                // not needed
            }

            @Override
            public void onDynamicIntervalDetected(
                    final AccelerometerGyroscopeAndMagnetometerMeasurementsGenerator measurementsGenerator) {
                // not needed
            }

            @Override
            public void onStaticIntervalSkipped(
                    final AccelerometerGyroscopeAndMagnetometerMeasurementsGenerator measurementsGenerator) {
                // not needed
            }

            @Override
            public void onDynamicIntervalSkipped(
                    final AccelerometerGyroscopeAndMagnetometerMeasurementsGenerator measurementsGenerator) {
                // not needed
            }

            @Override
            public void onGeneratedAccelerometerMeasurement(
                    final AccelerometerGyroscopeAndMagnetometerMeasurementsGenerator measurementsGenerator,
                    final StandardDeviationBodyKinematics measurement) {
                addAccelerometerMeasurement(measurement);
            }

            @Override
            public void onGeneratedGyroscopeMeasurement(
                    final AccelerometerGyroscopeAndMagnetometerMeasurementsGenerator measurementsGenerator,
                    final BodyKinematicsSequence<StandardDeviationTimedBodyKinematics> sequence) {
                addGyroscopeSequence(sequence);
            }

            @Override
            public void onGeneratedMagnetometerMeasurement(
                    final AccelerometerGyroscopeAndMagnetometerMeasurementsGenerator measurementsGenerator,
                    final StandardDeviationBodyMagneticFluxDensity measurement) {
                magnetometerMeasurements.add(measurement);
            }

            @Override
            public void onReset(
                    final AccelerometerGyroscopeAndMagnetometerMeasurementsGenerator measurementsGenerator) {
                // not needed
            }
        };

        generator = new AccelerometerGyroscopeAndMagnetometerMeasurementsGenerator(generatorListener);
        setMeasurementsGeneratorAdapter(
                new AccelerometerGyroscopeAndMagnetometerMeasurementsGeneratorAdapter(generator));
    }

    /**
     * Resets any result kept by a previous optimization, so that a failed
     * optimization never exposes stale values.
     */
    @Override
    protected void resetResults() {
        super.resetResults();
        estimatedMagnetometerCovariance = null;
        estimatedMagnetometerMm = null;
        estimatedMagnetometerHardIron = null;
    }

}
