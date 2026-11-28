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
import com.irurueta.navigation.inertial.calibration.BodyKinematicsSequence;
import com.irurueta.navigation.inertial.calibration.StandardDeviationBodyKinematics;
import com.irurueta.navigation.inertial.calibration.StandardDeviationTimedBodyKinematics;
import com.irurueta.navigation.inertial.calibration.TimedBodyKinematics;
import com.irurueta.navigation.inertial.calibration.accelerometer.AccelerometerCalibratorMeasurementType;
import com.irurueta.navigation.inertial.calibration.accelerometer.AccelerometerNonLinearCalibrator;
import com.irurueta.navigation.inertial.calibration.generators.AccelerometerAndGyroscopeMeasurementsGenerator;
import com.irurueta.navigation.inertial.calibration.generators.AccelerometerAndGyroscopeMeasurementsGeneratorListener;
import com.irurueta.navigation.inertial.calibration.gyroscope.EasyGyroscopeCalibrator;
import com.irurueta.navigation.inertial.calibration.gyroscope.GyroscopeCalibratorMeasurementOrSequenceType;
import com.irurueta.navigation.inertial.calibration.gyroscope.GyroscopeNonLinearCalibrator;
import com.irurueta.navigation.inertial.calibration.gyroscope.KnownBiasGyroscopeCalibrator;
import com.irurueta.navigation.inertial.calibration.gyroscope.UnknownBiasNonLinearGyroscopeCalibrator;
import com.irurueta.navigation.inertial.calibration.intervals.TriadStaticIntervalDetector;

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
public abstract class AccelerometerAndGyroscopeIntervalDetectorThresholdFactorOptimizer extends
        BaseAccelerometerAndGyroscopeIntervalDetectorThresholdFactorOptimizer<TimedBodyKinematics,
                AccelerometerAndGyroscopeIntervalDetectorThresholdFactorOptimizerDataSource> {

    /**
     * A measurement generator for accelerometer and gyroscope calibrators.
     */
    private AccelerometerAndGyroscopeMeasurementsGenerator generator;

    /**
     * Rule to convert accelerometer and gyroscope MSE values into a single global
     * MSE value.
     */
    private AccelerometerAndGyroscopeMseRule mseRule =
            new DefaultAccelerometerAndGyroscopeMseRule();

    /**
     * Constructor.
     */
    protected AccelerometerAndGyroscopeIntervalDetectorThresholdFactorOptimizer() {
        initialize();
    }

    /**
     * Constructor.
     *
     * @param dataSource instance in charge of retrieving data for this optimizer.
     */
    protected AccelerometerAndGyroscopeIntervalDetectorThresholdFactorOptimizer(
            final AccelerometerAndGyroscopeIntervalDetectorThresholdFactorOptimizerDataSource dataSource) {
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
     * @throws IllegalArgumentException if accelerometer calibrator does not use
     *                                  {@link StandardDeviationBodyKinematics} measurements
     *                                  or if gyroscope calibrator does not use
     *                                  {@link BodyKinematicsSequence} sequences of
     *                                  {@link StandardDeviationTimedBodyKinematics}.
     */
    protected AccelerometerAndGyroscopeIntervalDetectorThresholdFactorOptimizer(
            final AccelerometerNonLinearCalibrator accelerometerCalibrator,
            final GyroscopeNonLinearCalibrator gyroscopeCalibrator) {
        super(accelerometerCalibrator, gyroscopeCalibrator);
        initialize();
    }

    /**
     * Constructor.
     *
     * @param dataSource              instance in charge of retrieving data for this
     *                                optimizer.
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
    protected AccelerometerAndGyroscopeIntervalDetectorThresholdFactorOptimizer(
            final AccelerometerAndGyroscopeIntervalDetectorThresholdFactorOptimizerDataSource dataSource,
            final AccelerometerNonLinearCalibrator accelerometerCalibrator,
            final GyroscopeNonLinearCalibrator gyroscopeCalibrator) {
        super(dataSource, accelerometerCalibrator, gyroscopeCalibrator);
        initialize();
    }

    /**
     * Gets rule to convert accelerometer and gyroscope MSE values into a single
     * global MSE value.
     *
     * @return rule to convert accelerometer and gyroscope MSE values into a
     * single global MSE value.
     */
    public AccelerometerAndGyroscopeMseRule getMseRule() {
        return mseRule;
    }

    /**
     * Sets rule to convert accelerometer and gyroscope MSE values into a single
     * global MSE value.
     *
     * @param mseRule rule to convert accelerometer and gyroscope MSE values into
     *                a single global MSE value.
     * @throws LockedException if optimizer is already running.
     */
    public void setMseRule(final AccelerometerAndGyroscopeMseRule mseRule) throws LockedException {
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
        return super.isReady() && mseRule != null;
    }

    @Override
    protected double evaluateMse(final double accelerometerMse, final double gyroscopeMse) {
        return mseRule.evaluate(accelerometerMse, gyroscopeMse);
    }

    @Override
    protected double[] getInitialAvgAngularSpeed() {
        return generator.getInitialAvgAngularSpeedTriad().getValuesAsArray();
    }

    @Override
    protected double getMeasuredGyroscopeBaseNoiseLevelRootPsd() {
        return generator.getGyroscopeBaseNoiseLevelRootPsd();
    }

    /**
     * Initializes accelerometer + gyroscope measurement generator to convert timed
     * body kinematics measurements after interval detection into measurements and
     * sequences used for accelerometer and gyroscope calibration.
     */
    private void initialize() {
        final var generatorListener = new AccelerometerAndGyroscopeMeasurementsGeneratorListener() {
            @Override
            public void onInitializationStarted(
                    final AccelerometerAndGyroscopeMeasurementsGenerator measurementsGenerator) {
                // not needed
            }

            @Override
            public void onInitializationCompleted(
                    final AccelerometerAndGyroscopeMeasurementsGenerator measurementsGenerator,
                    final double accelerometerBaseNoiseLevel) {
                // not needed
            }

            @Override
            public void onError(
                    final AccelerometerAndGyroscopeMeasurementsGenerator measurementsGenerator,
                    final TriadStaticIntervalDetector.ErrorReason reason) {
                // not needed
            }

            @Override
            public void onStaticIntervalDetected(
                    final AccelerometerAndGyroscopeMeasurementsGenerator measurementsGenerator) {
                // not needed
            }

            @Override
            public void onDynamicIntervalDetected(
                    final AccelerometerAndGyroscopeMeasurementsGenerator measurementsGenerator) {
                // not needed
            }

            @Override
            public void onStaticIntervalSkipped(
                    final AccelerometerAndGyroscopeMeasurementsGenerator measurementsGenerator) {
                // not needed
            }

            @Override
            public void onDynamicIntervalSkipped(
                    final AccelerometerAndGyroscopeMeasurementsGenerator measurementsGenerator) {
                // not needed
            }

            @Override
            public void onGeneratedAccelerometerMeasurement(
                    final AccelerometerAndGyroscopeMeasurementsGenerator measurementsGenerator,
                    final StandardDeviationBodyKinematics measurement) {
                addAccelerometerMeasurement(measurement);
            }

            @Override
            public void onGeneratedGyroscopeMeasurement(
                    final AccelerometerAndGyroscopeMeasurementsGenerator measurementsGenerator,
                    final BodyKinematicsSequence<StandardDeviationTimedBodyKinematics> sequence) {
                addGyroscopeSequence(sequence);
            }

            @Override
            public void onReset(final AccelerometerAndGyroscopeMeasurementsGenerator measurementsGenerator) {
                // not needed
            }
        };

        generator = new AccelerometerAndGyroscopeMeasurementsGenerator(generatorListener);
        setMeasurementsGeneratorAdapter(new AccelerometerAndGyroscopeMeasurementsGeneratorAdapter(generator));
    }

}
