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
import com.irurueta.algebra.WrongSizeException;
import com.irurueta.geometry.InvalidRotationMatrixException;
import com.irurueta.geometry.Quaternion;
import com.irurueta.geometry.RotationException;
import com.irurueta.navigation.LockedException;
import com.irurueta.navigation.NotReadyException;
import com.irurueta.navigation.frames.CoordinateTransformation;
import com.irurueta.navigation.frames.ECEFFrame;
import com.irurueta.navigation.frames.FrameType;
import com.irurueta.navigation.frames.InvalidSourceAndDestinationFrameTypeException;
import com.irurueta.navigation.frames.NEDFrame;
import com.irurueta.navigation.frames.converters.ECEFtoNEDFrameConverter;
import com.irurueta.navigation.frames.converters.NEDtoECEFFrameConverter;
import com.irurueta.navigation.inertial.calibration.gyroscope.QuaternionStepIntegratorType;
import com.irurueta.navigation.inertial.wmm.WMMEarthMagneticFluxDensityEstimator;
import com.irurueta.navigation.inertial.BodyKinematics;
import com.irurueta.navigation.inertial.BodyMagneticFluxDensity;
import com.irurueta.navigation.frames.NEDPosition;
import com.irurueta.navigation.inertial.calibration.*;
import com.irurueta.navigation.inertial.calibration.accelerometer.KnownFrameAccelerometerNonLinearLeastSquaresCalibrator;
import com.irurueta.navigation.inertial.calibration.accelerometer.KnownGravityNormAccelerometerCalibrator;
import com.irurueta.navigation.inertial.calibration.accelerometer.PROMedSRobustKnownGravityNormAccelerometerCalibrator;
import com.irurueta.navigation.inertial.calibration.generators.AccelerometerGyroscopeAndMagnetometerMeasurementsGenerator;
import com.irurueta.navigation.inertial.calibration.generators.AccelerometerGyroscopeAndMagnetometerMeasurementsGeneratorListener;
import com.irurueta.navigation.inertial.calibration.generators.MeasurementsGenerator;
import com.irurueta.navigation.inertial.calibration.gyroscope.EasyGyroscopeCalibrator;
import com.irurueta.navigation.inertial.calibration.gyroscope.KnownBiasEasyGyroscopeCalibrator;
import com.irurueta.navigation.inertial.calibration.gyroscope.KnownFrameGyroscopeNonLinearLeastSquaresCalibrator;
import com.irurueta.navigation.inertial.calibration.gyroscope.PROMedSRobustEasyGyroscopeCalibrator;
import com.irurueta.navigation.inertial.calibration.gyroscope.QuaternionIntegrator;
import com.irurueta.navigation.inertial.calibration.intervals.TriadStaticIntervalDetector;
import com.irurueta.navigation.inertial.calibration.magnetometer.KnownFrameMagnetometerNonLinearLeastSquaresCalibrator;
import com.irurueta.navigation.inertial.calibration.magnetometer.KnownPositionAndInstantMagnetometerCalibrator;
import com.irurueta.navigation.inertial.calibration.magnetometer.PROMedSRobustKnownPositionAndInstantMagnetometerCalibrator;
import com.irurueta.navigation.inertial.calibration.noise.WindowedTriadNoiseEstimator;
import com.irurueta.navigation.inertial.estimators.BodyMagneticFluxDensityEstimator;
import com.irurueta.navigation.inertial.estimators.ECEFGravityEstimator;
import com.irurueta.navigation.inertial.estimators.ECEFKinematicsEstimator;
import com.irurueta.numerical.optimization.BrentSingleOptimizer;
import com.irurueta.statistics.GaussianRandomizer;
import com.irurueta.statistics.UniformRandomizer;
import com.irurueta.units.Acceleration;
import com.irurueta.units.AccelerationUnit;
import com.irurueta.units.Time;
import com.irurueta.units.TimeUnit;
import org.junit.jupiter.api.Test;

import java.io.IOException;
import java.util.*;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.spy;
import static org.mockito.Mockito.verify;

class BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizerTest implements
        IntervalDetectorThresholdFactorOptimizerListener<TimedBodyKinematicsAndMagneticFluxDensity,
                AccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizerDataSource> {

    private static final double TIME_INTERVAL_SECONDS = 0.02;

    private static final double MICRO_G_TO_METERS_PER_SECOND_SQUARED = 9.80665E-6;
    private static final double DEG_TO_RAD = 0.01745329252;

    private static final double MIN_HARD_IRON = -1e-5;
    private static final double MAX_HARD_IRON = 1e-5;

    private static final double MIN_SOFT_IRON = -1e-6;
    private static final double MAX_SOFT_IRON = 1e-6;

    private static final double MIN_ANGLE_DEGREES = -180.0;
    private static final double MAX_ANGLE_DEGREES = 180.0;

    private static final double MIN_LATITUDE_DEGREES = -90.0;
    private static final double MAX_LATITUDE_DEGREES = 90.0;
    private static final double MIN_LONGITUDE_DEGREES = -180.0;
    private static final double MAX_LONGITUDE_DEGREES = 180.0;
    private static final double MIN_HEIGHT = -50.0;
    private static final double MAX_HEIGHT = 50.0;

    private static final double SMALL_MAGNETOMETER_NOISE_STD = 1e-12;
    private static final double MAGNETOMETER_NOISE_STD = 200e-9;

    private static final double MIN_DELTA_POS_METERS = -1e-3;
    private static final double MAX_DELTA_POS_METERS = 1e-3;
    private static final double MIN_DELTA_ANGLE_DEGREES = -2.0;
    private static final double MAX_DELTA_ANGLE_DEGREES = 2.0;

    private static final int TIMES = 100;

    private static final double RANGE_MIN = 3.0;
    private static final double RANGE_MAX = 6.0;

    private static final double FIRST_RANGE_MIN = 20.0;
    private static final double FIRST_RANGE_MAX = 30.0;
    private static final double SECOND_RANGE_MIN = 40.0;
    private static final double SECOND_RANGE_MAX = 50.0;

    /**
     * Relative tolerance of the Brent optimizer that searches the threshold factor. The mean square error only
     * changes when samples switch between static and dynamic, so a finer tolerance than this only adds (expensive)
     * evaluations.
     */
    private static final double MSE_OPTIMIZER_TOLERANCE = 1e-3;

    private static final double ABSOLUTE_ERROR = 5e-4;
    private static final double VERY_LARGE_ABSOLUTE_ERROR = 1e-2;
    private static final double LARGE_ABSOLUTE_ERROR = 5e-3;
    private static final double SMALL_ABSOLUTE_ERROR = 1e-6;

    private static final double SMALL_ROOT_PSD = 1e-15;

    private static final double ABSOLUTE_ERROR_MAGNETOMETER = 1e-9;
    private static final double LARGE_ABSOLUTE_ERROR_MAGNETOMETER = 5e-5;
    private static final double VERY_LARGE_ABSOLUTE_ERROR_MAGNETOMETER = 1e-2;

    private static final int NUM_MEASUREMENTS = 10;

    private static final Calendar START_CALENDAR = Calendar.getInstance();
    private static final Calendar END_CALENDAR = Calendar.getInstance();

    private static final long START_TIMESTAMP_MILLIS;
    private static final long END_TIMESTAMP_MILLIS;

    static {
        START_CALENDAR.set(2020, Calendar.JANUARY, 1, 0, 0, 0);
        END_CALENDAR.set(2025, Calendar.DECEMBER, 31, 23, 59, 59);

        START_TIMESTAMP_MILLIS = START_CALENDAR.getTimeInMillis();
        END_TIMESTAMP_MILLIS = END_CALENDAR.getTimeInMillis();
    }

    private final List<TimedBodyKinematicsAndMagneticFluxDensity> timedBodyKinematicsAndMagneticFluxDensities =
            new ArrayList<>();

    private final AccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizerDataSource dataSource =
            new AccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizerDataSource() {

                @Override
                public int count() {
                    return timedBodyKinematicsAndMagneticFluxDensities.size();
                }

                @Override
                public TimedBodyKinematicsAndMagneticFluxDensity getAt(final int index) {
                    return timedBodyKinematicsAndMagneticFluxDensities.get(index);
                }
            };

    private final AccelerometerGyroscopeAndMagnetometerMeasurementsGeneratorListener generatorListener =
            new AccelerometerGyroscopeAndMagnetometerMeasurementsGeneratorListener() {
                @Override
                public void onInitializationStarted(
                        final AccelerometerGyroscopeAndMagnetometerMeasurementsGenerator generator) {
                    // not used
                }

                @Override
                public void onInitializationCompleted(
                        final AccelerometerGyroscopeAndMagnetometerMeasurementsGenerator generator,
                        final double accelerometerBaseNoiseLevel) {
                    // not used
                }

                @Override
                public void onError(
                        final AccelerometerGyroscopeAndMagnetometerMeasurementsGenerator generator,
                        final TriadStaticIntervalDetector.ErrorReason reason) {
                    // not used
                }

                @Override
                public void onStaticIntervalDetected(
                        final AccelerometerGyroscopeAndMagnetometerMeasurementsGenerator generator) {
                    // not used
                }

                @Override
                public void onDynamicIntervalDetected(
                        final AccelerometerGyroscopeAndMagnetometerMeasurementsGenerator generator) {
                    // not used
                }

                @Override
                public void onStaticIntervalSkipped(
                        final AccelerometerGyroscopeAndMagnetometerMeasurementsGenerator generator) {
                    // not used
                }

                @Override
                public void onDynamicIntervalSkipped(
                        final AccelerometerGyroscopeAndMagnetometerMeasurementsGenerator generator) {
                    // not used
                }

                @Override
                public void onGeneratedAccelerometerMeasurement(
                        final AccelerometerGyroscopeAndMagnetometerMeasurementsGenerator generator,
                        final StandardDeviationBodyKinematics measurement) {
                    accelerometerGeneratorMeasurements.add(measurement);
                }

                @Override
                public void onGeneratedGyroscopeMeasurement(
                        final AccelerometerGyroscopeAndMagnetometerMeasurementsGenerator generator,
                        final BodyKinematicsSequence<StandardDeviationTimedBodyKinematics> sequence) {
                    gyroscopeGeneratorMeasurements.add(sequence);
                }

                @Override
                public void onGeneratedMagnetometerMeasurement(
                        final AccelerometerGyroscopeAndMagnetometerMeasurementsGenerator generator,
                        final StandardDeviationBodyMagneticFluxDensity measurement) {
                    magnetometerGeneratorMeasurements.add(measurement);
                }

                @Override
                public void onReset(final AccelerometerGyroscopeAndMagnetometerMeasurementsGenerator generator) {
                    // not used
                }
            };

    private final List<StandardDeviationBodyKinematics> accelerometerGeneratorMeasurements = new ArrayList<>();

    private final List<BodyKinematicsSequence<StandardDeviationTimedBodyKinematics>> gyroscopeGeneratorMeasurements =
            new ArrayList<>();

    private final List<StandardDeviationBodyMagneticFluxDensity> magnetometerGeneratorMeasurements = new ArrayList<>();

    private int start;

    private int end;

    private float progress;

    @Test
    void testConstructor1() {
        final var optimizer = 
                new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer();

        // check default values
        assertNotNull(optimizer.getMseOptimizer());
        assertNull(optimizer.getAccelerometerCalibrator());
        assertNull(optimizer.getGyroscopeCalibrator());
        assertNull(optimizer.getMagnetometerCalibrator());
        assertNotNull(optimizer.getAccelerometerQualityScoreMapper());
        assertEquals(DefaultAccelerometerQualityScoreMapper.class, 
                optimizer.getAccelerometerQualityScoreMapper().getClass());
        assertNotNull(optimizer.getGyroscopeQualityScoreMapper());
        assertEquals(DefaultGyroscopeQualityScoreMapper.class, optimizer.getGyroscopeQualityScoreMapper().getClass());
        assertNotNull(optimizer.getMagnetometerQualityScoreMapper());
        assertEquals(DefaultMagnetometerQualityScoreMapper.class,
                optimizer.getMagnetometerQualityScoreMapper().getClass());
        assertNotNull(optimizer.getMseRule());
        assertEquals(DefaultAccelerometerGyroscopeAndMagnetometerMseRule.class, optimizer.getMseRule().getClass());
        assertEquals(AccelerometerAndGyroscopeIntervalDetectorThresholdFactorOptimizer.DEFAULT_MIN_THRESHOLD_FACTOR,
                optimizer.getMinThresholdFactor(), 0.0);
        assertEquals(AccelerometerAndGyroscopeIntervalDetectorThresholdFactorOptimizer.DEFAULT_MAX_THRESHOLD_FACTOR,
                optimizer.getMaxThresholdFactor(), 0.0);
        assertFalse(optimizer.isReady());
        assertNull(optimizer.getDataSource());
        assertFalse(optimizer.isRunning());
        assertEquals(WindowedTriadNoiseEstimator.DEFAULT_TIME_INTERVAL_SECONDS, optimizer.getTimeInterval(), 0.0);
        final var timeInterval1 = optimizer.getTimeIntervalAsTime();
        assertEquals(WindowedTriadNoiseEstimator.DEFAULT_TIME_INTERVAL_SECONDS, timeInterval1.getValue().doubleValue(),
                0.0);
        assertEquals(TimeUnit.SECOND, timeInterval1.getUnit());
        final var timeInterval2 = new Time(1.0, TimeUnit.DAY);
        optimizer.getTimeIntervalAsTime(timeInterval2);
        assertEquals(timeInterval1, timeInterval2);
        assertEquals(MeasurementsGenerator.DEFAULT_MIN_STATIC_SAMPLES, optimizer.getMinStaticSamples());
        assertEquals(MeasurementsGenerator.DEFAULT_MAX_DYNAMIC_SAMPLES, optimizer.getMaxDynamicSamples());
        assertEquals(TriadStaticIntervalDetector.DEFAULT_WINDOW_SIZE, optimizer.getWindowSize());
        assertEquals(TriadStaticIntervalDetector.DEFAULT_INITIAL_STATIC_SAMPLES, optimizer.getInitialStaticSamples());
        assertEquals(TriadStaticIntervalDetector.DEFAULT_INSTANTANEOUS_NOISE_LEVEL_FACTOR,
                optimizer.getInstantaneousNoiseLevelFactor(), 0.0);
        assertEquals(TriadStaticIntervalDetector.DEFAULT_BASE_NOISE_LEVEL_ABSOLUTE_THRESHOLD,
                optimizer.getBaseNoiseLevelAbsoluteThreshold(), 0.0);
        final var acceleration1 = optimizer.getBaseNoiseLevelAbsoluteThresholdAsMeasurement();
        assertEquals(Math.sqrt(TriadStaticIntervalDetector.DEFAULT_BASE_NOISE_LEVEL_ABSOLUTE_THRESHOLD),
                acceleration1.getValue().doubleValue(), 0.0);
        assertEquals(AccelerationUnit.METERS_PER_SQUARED_SECOND, acceleration1.getUnit());
        final var acceleration2 = new Acceleration(1.0, AccelerationUnit.FEET_PER_SQUARED_SECOND);
        optimizer.getBaseNoiseLevelAbsoluteThresholdAsMeasurement(acceleration2);
        assertEquals(acceleration1, acceleration2);
        assertEquals(0.0, optimizer.getAccelerometerBaseNoiseLevel(), 0.0);
        final var acceleration3 = optimizer.getAccelerometerBaseNoiseLevelAsMeasurement();
        assertEquals(0.0, acceleration3.getValue().doubleValue(), 0.0);
        assertEquals(AccelerationUnit.METERS_PER_SQUARED_SECOND, acceleration3.getUnit());
        final var acceleration4 = new Acceleration(1.0, AccelerationUnit.FEET_PER_SQUARED_SECOND);
        optimizer.getAccelerometerBaseNoiseLevelAsMeasurement(acceleration4);
        assertEquals(acceleration3, acceleration4);
        assertEquals(0.0, optimizer.getGyroscopeBaseNoiseLevelPsd(), 0.0);
        assertEquals(0.0, optimizer.getGyroscopeBaseNoiseLevelRootPsd(), 0.0);
        assertEquals(0.0, optimizer.getAccelerometerBaseNoiseLevelPsd(), 0.0);
        assertEquals(0.0, optimizer.getAccelerometerBaseNoiseLevelRootPsd(), 0.0);
        assertEquals(0.0, optimizer.getThreshold(), 0.0);
        final var acceleration5 = optimizer.getThresholdAsMeasurement();
        assertEquals(0.0, acceleration5.getValue().doubleValue(), 0.0);
        assertEquals(AccelerationUnit.METERS_PER_SQUARED_SECOND, acceleration5.getUnit());
        final var acceleration6 = new Acceleration(1.0, AccelerationUnit.FEET_PER_SQUARED_SECOND);
        optimizer.getThresholdAsMeasurement(acceleration6);
        assertEquals(acceleration5, acceleration6);
        assertNull(optimizer.getEstimatedAccelerometerBiasStandardDeviationNorm());
        assertNull(optimizer.getEstimatedAccelerometerBiasFxVariance());
        assertNull(optimizer.getEstimatedAccelerometerBiasFyVariance());
        assertNull(optimizer.getEstimatedAccelerometerBiasFzVariance());
        assertNull(optimizer.getEstimatedAccelerometerBiases());
        assertNull(optimizer.getEstimatedAccelerometerMa());
        assertNull(optimizer.getEstimatedGyroscopeBiasStandardDeviationNorm());
        assertNull(optimizer.getEstimatedGyroscopeBiasXVariance());
        assertNull(optimizer.getEstimatedGyroscopeBiasYVariance());
        assertNull(optimizer.getEstimatedGyroscopeBiasZVariance());
        assertNull(optimizer.getEstimatedGyroscopeBiases());
        assertNull(optimizer.getEstimatedGyroscopeMg());
        assertNull(optimizer.getEstimatedGyroscopeGg());
        assertNull(optimizer.getEstimatedMagnetometerHardIron());
        assertNull(optimizer.getEstimatedMagnetometerMm());
        assertEquals(0.0, optimizer.getMinMse(), 0.0);
        assertEquals(0.0, optimizer.getOptimalThresholdFactor(), 0.0);
        assertNull(optimizer.getListener());
        assertEquals(IntervalDetectorThresholdFactorOptimizer.DEFAULT_PROGRESS_DELTA, optimizer.getProgressDelta(),
                0.0);
    }

    @Test
    void testConstructor2() {
        final var ds =
                mock(AccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizerDataSource.class);

        final var optimizer = 
                new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer(ds);

        // check default values
        assertNotNull(optimizer.getMseOptimizer());
        assertNull(optimizer.getAccelerometerCalibrator());
        assertNull(optimizer.getGyroscopeCalibrator());
        assertNull(optimizer.getMagnetometerCalibrator());
        assertNotNull(optimizer.getAccelerometerQualityScoreMapper());
        assertEquals(DefaultAccelerometerQualityScoreMapper.class, 
                optimizer.getAccelerometerQualityScoreMapper().getClass());
        assertNotNull(optimizer.getGyroscopeQualityScoreMapper());
        assertEquals(DefaultGyroscopeQualityScoreMapper.class, optimizer.getGyroscopeQualityScoreMapper().getClass());
        assertNotNull(optimizer.getMagnetometerQualityScoreMapper());
        assertEquals(DefaultMagnetometerQualityScoreMapper.class, 
                optimizer.getMagnetometerQualityScoreMapper().getClass());
        assertNotNull(optimizer.getMseRule());
        assertEquals(DefaultAccelerometerGyroscopeAndMagnetometerMseRule.class, optimizer.getMseRule().getClass());
        assertEquals(AccelerometerAndGyroscopeIntervalDetectorThresholdFactorOptimizer.DEFAULT_MIN_THRESHOLD_FACTOR,
                optimizer.getMinThresholdFactor(), 0.0);
        assertEquals(AccelerometerAndGyroscopeIntervalDetectorThresholdFactorOptimizer.DEFAULT_MAX_THRESHOLD_FACTOR,
                optimizer.getMaxThresholdFactor(), 0.0);
        assertFalse(optimizer.isReady());
        assertSame(ds, optimizer.getDataSource());
        assertFalse(optimizer.isRunning());
        assertEquals(WindowedTriadNoiseEstimator.DEFAULT_TIME_INTERVAL_SECONDS, optimizer.getTimeInterval(), 0.0);
        final var timeInterval1 = optimizer.getTimeIntervalAsTime();
        assertEquals(WindowedTriadNoiseEstimator.DEFAULT_TIME_INTERVAL_SECONDS, timeInterval1.getValue().doubleValue(),
                0.0);
        assertEquals(TimeUnit.SECOND, timeInterval1.getUnit());
        final var timeInterval2 = new Time(1.0, TimeUnit.DAY);
        optimizer.getTimeIntervalAsTime(timeInterval2);
        assertEquals(timeInterval1, timeInterval2);
        assertEquals(MeasurementsGenerator.DEFAULT_MIN_STATIC_SAMPLES, optimizer.getMinStaticSamples());
        assertEquals(MeasurementsGenerator.DEFAULT_MAX_DYNAMIC_SAMPLES, optimizer.getMaxDynamicSamples());
        assertEquals(TriadStaticIntervalDetector.DEFAULT_WINDOW_SIZE, optimizer.getWindowSize());
        assertEquals(TriadStaticIntervalDetector.DEFAULT_INITIAL_STATIC_SAMPLES, optimizer.getInitialStaticSamples());
        assertEquals(TriadStaticIntervalDetector.DEFAULT_INSTANTANEOUS_NOISE_LEVEL_FACTOR,
                optimizer.getInstantaneousNoiseLevelFactor(), 0.0);
        assertEquals(TriadStaticIntervalDetector.DEFAULT_BASE_NOISE_LEVEL_ABSOLUTE_THRESHOLD,
                optimizer.getBaseNoiseLevelAbsoluteThreshold(), 0.0);
        final var acceleration1 = optimizer.getBaseNoiseLevelAbsoluteThresholdAsMeasurement();
        assertEquals(Math.sqrt(TriadStaticIntervalDetector.DEFAULT_BASE_NOISE_LEVEL_ABSOLUTE_THRESHOLD),
                acceleration1.getValue().doubleValue(), 0.0);
        assertEquals(AccelerationUnit.METERS_PER_SQUARED_SECOND, acceleration1.getUnit());
        final var acceleration2 = new Acceleration(1.0, AccelerationUnit.FEET_PER_SQUARED_SECOND);
        optimizer.getBaseNoiseLevelAbsoluteThresholdAsMeasurement(acceleration2);
        assertEquals(acceleration1, acceleration2);
        assertEquals(0.0, optimizer.getAccelerometerBaseNoiseLevel(), 0.0);
        final var acceleration3 = optimizer.getAccelerometerBaseNoiseLevelAsMeasurement();
        assertEquals(0.0, acceleration3.getValue().doubleValue(), 0.0);
        assertEquals(AccelerationUnit.METERS_PER_SQUARED_SECOND, acceleration3.getUnit());
        final var acceleration4 = new Acceleration(1.0, AccelerationUnit.FEET_PER_SQUARED_SECOND);
        optimizer.getAccelerometerBaseNoiseLevelAsMeasurement(acceleration4);
        assertEquals(acceleration3, acceleration4);
        assertEquals(0.0, optimizer.getGyroscopeBaseNoiseLevelPsd(), 0.0);
        assertEquals(0.0, optimizer.getGyroscopeBaseNoiseLevelRootPsd(), 0.0);
        assertEquals(0.0, optimizer.getAccelerometerBaseNoiseLevelPsd(), 0.0);
        assertEquals(0.0, optimizer.getAccelerometerBaseNoiseLevelRootPsd(), 0.0);
        assertEquals(0.0, optimizer.getThreshold(), 0.0);
        final var acceleration5 = optimizer.getThresholdAsMeasurement();
        assertEquals(0.0, acceleration5.getValue().doubleValue(), 0.0);
        assertEquals(AccelerationUnit.METERS_PER_SQUARED_SECOND, acceleration5.getUnit());
        final var acceleration6 = new Acceleration(1.0, AccelerationUnit.FEET_PER_SQUARED_SECOND);
        optimizer.getThresholdAsMeasurement(acceleration6);
        assertEquals(acceleration5, acceleration6);
        assertNull(optimizer.getEstimatedAccelerometerBiasStandardDeviationNorm());
        assertNull(optimizer.getEstimatedAccelerometerBiasFxVariance());
        assertNull(optimizer.getEstimatedAccelerometerBiasFyVariance());
        assertNull(optimizer.getEstimatedAccelerometerBiasFzVariance());
        assertNull(optimizer.getEstimatedAccelerometerBiases());
        assertNull(optimizer.getEstimatedAccelerometerMa());
        assertNull(optimizer.getEstimatedGyroscopeBiasStandardDeviationNorm());
        assertNull(optimizer.getEstimatedGyroscopeBiasXVariance());
        assertNull(optimizer.getEstimatedGyroscopeBiasYVariance());
        assertNull(optimizer.getEstimatedGyroscopeBiasZVariance());
        assertNull(optimizer.getEstimatedGyroscopeBiases());
        assertNull(optimizer.getEstimatedGyroscopeMg());
        assertNull(optimizer.getEstimatedGyroscopeGg());
        assertNull(optimizer.getEstimatedMagnetometerHardIron());
        assertNull(optimizer.getEstimatedMagnetometerMm());
        assertEquals(0.0, optimizer.getMinMse(), 0.0);
        assertEquals(0.0, optimizer.getOptimalThresholdFactor(), 0.0);
        assertNull(optimizer.getListener());
        assertEquals(IntervalDetectorThresholdFactorOptimizer.DEFAULT_PROGRESS_DELTA, optimizer.getProgressDelta(),
                0.0);
    }

    @Test
    void testConstructor3() {
        final var accelerometerCalibrator = new KnownGravityNormAccelerometerCalibrator();
        final var gyroscopeCalibrator = new EasyGyroscopeCalibrator();
        final var magnetometerCalibrator = new KnownPositionAndInstantMagnetometerCalibrator();

        final var optimizer =
                new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer(
                        accelerometerCalibrator, gyroscopeCalibrator, magnetometerCalibrator);

        // check default values
        assertNotNull(optimizer.getMseOptimizer());
        assertSame(accelerometerCalibrator, optimizer.getAccelerometerCalibrator());
        assertSame(gyroscopeCalibrator, optimizer.getGyroscopeCalibrator());
        assertSame(magnetometerCalibrator, optimizer.getMagnetometerCalibrator());
        assertNotNull(optimizer.getAccelerometerQualityScoreMapper());
        assertEquals(DefaultAccelerometerQualityScoreMapper.class,
                optimizer.getAccelerometerQualityScoreMapper().getClass());
        assertNotNull(optimizer.getGyroscopeQualityScoreMapper());
        assertEquals(DefaultGyroscopeQualityScoreMapper.class, optimizer.getGyroscopeQualityScoreMapper().getClass());
        assertNotNull(optimizer.getMagnetometerQualityScoreMapper());
        assertEquals(DefaultMagnetometerQualityScoreMapper.class,
                optimizer.getMagnetometerQualityScoreMapper().getClass());
        assertNotNull(optimizer.getMseRule());
        assertEquals(DefaultAccelerometerGyroscopeAndMagnetometerMseRule.class, optimizer.getMseRule().getClass());
        assertEquals(AccelerometerAndGyroscopeIntervalDetectorThresholdFactorOptimizer.DEFAULT_MIN_THRESHOLD_FACTOR,
                optimizer.getMinThresholdFactor(), 0.0);
        assertEquals(AccelerometerAndGyroscopeIntervalDetectorThresholdFactorOptimizer.DEFAULT_MAX_THRESHOLD_FACTOR,
                optimizer.getMaxThresholdFactor(), 0.0);
        assertFalse(optimizer.isReady());
        assertNull(optimizer.getDataSource());
        assertFalse(optimizer.isRunning());
        assertEquals(WindowedTriadNoiseEstimator.DEFAULT_TIME_INTERVAL_SECONDS, optimizer.getTimeInterval(), 0.0);
        final var timeInterval1 = optimizer.getTimeIntervalAsTime();
        assertEquals(WindowedTriadNoiseEstimator.DEFAULT_TIME_INTERVAL_SECONDS, timeInterval1.getValue().doubleValue(),
                0.0);
        assertEquals(TimeUnit.SECOND, timeInterval1.getUnit());
        final var timeInterval2 = new Time(1.0, TimeUnit.DAY);
        optimizer.getTimeIntervalAsTime(timeInterval2);
        assertEquals(timeInterval1, timeInterval2);
        assertEquals(MeasurementsGenerator.DEFAULT_MIN_STATIC_SAMPLES, optimizer.getMinStaticSamples());
        assertEquals(MeasurementsGenerator.DEFAULT_MAX_DYNAMIC_SAMPLES, optimizer.getMaxDynamicSamples());
        assertEquals(TriadStaticIntervalDetector.DEFAULT_WINDOW_SIZE, optimizer.getWindowSize());
        assertEquals(TriadStaticIntervalDetector.DEFAULT_INITIAL_STATIC_SAMPLES, optimizer.getInitialStaticSamples());
        assertEquals(TriadStaticIntervalDetector.DEFAULT_INSTANTANEOUS_NOISE_LEVEL_FACTOR,
                optimizer.getInstantaneousNoiseLevelFactor(), 0.0);
        assertEquals(TriadStaticIntervalDetector.DEFAULT_BASE_NOISE_LEVEL_ABSOLUTE_THRESHOLD,
                optimizer.getBaseNoiseLevelAbsoluteThreshold(), 0.0);
        final var acceleration1 = optimizer.getBaseNoiseLevelAbsoluteThresholdAsMeasurement();
        assertEquals(Math.sqrt(TriadStaticIntervalDetector.DEFAULT_BASE_NOISE_LEVEL_ABSOLUTE_THRESHOLD),
                acceleration1.getValue().doubleValue(), 0.0);
        assertEquals(AccelerationUnit.METERS_PER_SQUARED_SECOND, acceleration1.getUnit());
        final var acceleration2 = new Acceleration(1.0, AccelerationUnit.FEET_PER_SQUARED_SECOND);
        optimizer.getBaseNoiseLevelAbsoluteThresholdAsMeasurement(acceleration2);
        assertEquals(acceleration1, acceleration2);
        assertEquals(0.0, optimizer.getAccelerometerBaseNoiseLevel(), 0.0);
        final var acceleration3 = optimizer.getAccelerometerBaseNoiseLevelAsMeasurement();
        assertEquals(0.0, acceleration3.getValue().doubleValue(), 0.0);
        assertEquals(AccelerationUnit.METERS_PER_SQUARED_SECOND, acceleration3.getUnit());
        final var acceleration4 = new Acceleration(1.0, AccelerationUnit.FEET_PER_SQUARED_SECOND);
        optimizer.getAccelerometerBaseNoiseLevelAsMeasurement(acceleration4);
        assertEquals(acceleration3, acceleration4);
        assertEquals(0.0, optimizer.getGyroscopeBaseNoiseLevelPsd(), 0.0);
        assertEquals(0.0, optimizer.getGyroscopeBaseNoiseLevelRootPsd(), 0.0);
        assertEquals(0.0, optimizer.getAccelerometerBaseNoiseLevelPsd(), 0.0);
        assertEquals(0.0, optimizer.getAccelerometerBaseNoiseLevelRootPsd(), 0.0);
        assertEquals(0.0, optimizer.getThreshold(), 0.0);
        final var acceleration5 = optimizer.getThresholdAsMeasurement();
        assertEquals(0.0, acceleration5.getValue().doubleValue(), 0.0);
        assertEquals(AccelerationUnit.METERS_PER_SQUARED_SECOND, acceleration5.getUnit());
        final var acceleration6 = new Acceleration(1.0, AccelerationUnit.FEET_PER_SQUARED_SECOND);
        optimizer.getThresholdAsMeasurement(acceleration6);
        assertEquals(acceleration5, acceleration6);
        assertNull(optimizer.getEstimatedAccelerometerBiasStandardDeviationNorm());
        assertNull(optimizer.getEstimatedAccelerometerBiasFxVariance());
        assertNull(optimizer.getEstimatedAccelerometerBiasFyVariance());
        assertNull(optimizer.getEstimatedAccelerometerBiasFzVariance());
        assertNull(optimizer.getEstimatedAccelerometerBiases());
        assertNull(optimizer.getEstimatedAccelerometerMa());
        assertNull(optimizer.getEstimatedGyroscopeBiasStandardDeviationNorm());
        assertNull(optimizer.getEstimatedGyroscopeBiasXVariance());
        assertNull(optimizer.getEstimatedGyroscopeBiasYVariance());
        assertNull(optimizer.getEstimatedGyroscopeBiasZVariance());
        assertNull(optimizer.getEstimatedGyroscopeBiases());
        assertNull(optimizer.getEstimatedGyroscopeMg());
        assertNull(optimizer.getEstimatedGyroscopeGg());
        assertNull(optimizer.getEstimatedMagnetometerHardIron());
        assertNull(optimizer.getEstimatedMagnetometerMm());
        assertEquals(0.0, optimizer.getMinMse(), 0.0);
        assertEquals(0.0, optimizer.getOptimalThresholdFactor(), 0.0);
        assertNull(optimizer.getListener());
        assertEquals(IntervalDetectorThresholdFactorOptimizer.DEFAULT_PROGRESS_DELTA, optimizer.getProgressDelta(),
                0.0);

        // Force IllegalArgumentException
        final var wrongAccelerometerCalibrator = new KnownFrameAccelerometerNonLinearLeastSquaresCalibrator();
        assertThrows(IllegalArgumentException.class,
                () -> new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer(
                        wrongAccelerometerCalibrator, gyroscopeCalibrator, magnetometerCalibrator));
        final var wrongGyroscopeCalibrator = new KnownFrameGyroscopeNonLinearLeastSquaresCalibrator();
        assertThrows(IllegalArgumentException.class,
                () -> new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer(
                        accelerometerCalibrator, wrongGyroscopeCalibrator, magnetometerCalibrator));
        final var wrongMagnetometerCalibrator = new KnownFrameMagnetometerNonLinearLeastSquaresCalibrator();
        assertThrows(IllegalArgumentException.class,
                () -> new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer(
                        accelerometerCalibrator, gyroscopeCalibrator, wrongMagnetometerCalibrator));
    }

    @Test
    void testConstructor4() {
        final var ds =
                mock(AccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizerDataSource.class);

        final var accelerometerCalibrator = new KnownGravityNormAccelerometerCalibrator();
        final var gyroscopeCalibrator = new EasyGyroscopeCalibrator();
        final var magnetometerCalibrator = new KnownPositionAndInstantMagnetometerCalibrator();

        final var optimizer = 
                new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer(ds,
                        accelerometerCalibrator, gyroscopeCalibrator, magnetometerCalibrator);

        // check default values
        assertNotNull(optimizer.getMseOptimizer());
        assertSame(accelerometerCalibrator, optimizer.getAccelerometerCalibrator());
        assertSame(gyroscopeCalibrator, optimizer.getGyroscopeCalibrator());
        assertSame(magnetometerCalibrator, optimizer.getMagnetometerCalibrator());
        assertNotNull(optimizer.getAccelerometerQualityScoreMapper());
        assertEquals(DefaultAccelerometerQualityScoreMapper.class,
                optimizer.getAccelerometerQualityScoreMapper().getClass());
        assertNotNull(optimizer.getGyroscopeQualityScoreMapper());
        assertEquals(DefaultGyroscopeQualityScoreMapper.class, optimizer.getGyroscopeQualityScoreMapper().getClass());
        assertNotNull(optimizer.getMagnetometerQualityScoreMapper());
        assertEquals(DefaultMagnetometerQualityScoreMapper.class,
                optimizer.getMagnetometerQualityScoreMapper().getClass());
        assertNotNull(optimizer.getMseRule());
        assertEquals(DefaultAccelerometerGyroscopeAndMagnetometerMseRule.class, optimizer.getMseRule().getClass());
        assertEquals(AccelerometerAndGyroscopeIntervalDetectorThresholdFactorOptimizer.DEFAULT_MIN_THRESHOLD_FACTOR,
                optimizer.getMinThresholdFactor(), 0.0);
        assertEquals(AccelerometerAndGyroscopeIntervalDetectorThresholdFactorOptimizer.DEFAULT_MAX_THRESHOLD_FACTOR,
                optimizer.getMaxThresholdFactor(), 0.0);
        assertTrue(optimizer.isReady());
        assertSame(ds, optimizer.getDataSource());
        assertFalse(optimizer.isRunning());
        assertEquals(WindowedTriadNoiseEstimator.DEFAULT_TIME_INTERVAL_SECONDS, optimizer.getTimeInterval(), 0.0);
        final var timeInterval1 = optimizer.getTimeIntervalAsTime();
        assertEquals(WindowedTriadNoiseEstimator.DEFAULT_TIME_INTERVAL_SECONDS, timeInterval1.getValue().doubleValue(),
                0.0);
        assertEquals(TimeUnit.SECOND, timeInterval1.getUnit());
        final var timeInterval2 = new Time(1.0, TimeUnit.DAY);
        optimizer.getTimeIntervalAsTime(timeInterval2);
        assertEquals(timeInterval1, timeInterval2);
        assertEquals(MeasurementsGenerator.DEFAULT_MIN_STATIC_SAMPLES, optimizer.getMinStaticSamples());
        assertEquals(MeasurementsGenerator.DEFAULT_MAX_DYNAMIC_SAMPLES, optimizer.getMaxDynamicSamples());
        assertEquals(TriadStaticIntervalDetector.DEFAULT_WINDOW_SIZE, optimizer.getWindowSize());
        assertEquals(TriadStaticIntervalDetector.DEFAULT_INITIAL_STATIC_SAMPLES, optimizer.getInitialStaticSamples());
        assertEquals(TriadStaticIntervalDetector.DEFAULT_INSTANTANEOUS_NOISE_LEVEL_FACTOR,
                optimizer.getInstantaneousNoiseLevelFactor(), 0.0);
        assertEquals(TriadStaticIntervalDetector.DEFAULT_BASE_NOISE_LEVEL_ABSOLUTE_THRESHOLD,
                optimizer.getBaseNoiseLevelAbsoluteThreshold(), 0.0);
        final var acceleration1 = optimizer.getBaseNoiseLevelAbsoluteThresholdAsMeasurement();
        assertEquals(Math.sqrt(TriadStaticIntervalDetector.DEFAULT_BASE_NOISE_LEVEL_ABSOLUTE_THRESHOLD),
                acceleration1.getValue().doubleValue(), 0.0);
        assertEquals(AccelerationUnit.METERS_PER_SQUARED_SECOND, acceleration1.getUnit());
        final var acceleration2 = new Acceleration(1.0, AccelerationUnit.FEET_PER_SQUARED_SECOND);
        optimizer.getBaseNoiseLevelAbsoluteThresholdAsMeasurement(acceleration2);
        assertEquals(acceleration1, acceleration2);
        assertEquals(0.0, optimizer.getAccelerometerBaseNoiseLevel(), 0.0);
        final var acceleration3 = optimizer.getAccelerometerBaseNoiseLevelAsMeasurement();
        assertEquals(0.0, acceleration3.getValue().doubleValue(), 0.0);
        assertEquals(AccelerationUnit.METERS_PER_SQUARED_SECOND, acceleration3.getUnit());
        final var acceleration4 = new Acceleration(1.0, AccelerationUnit.FEET_PER_SQUARED_SECOND);
        optimizer.getAccelerometerBaseNoiseLevelAsMeasurement(acceleration4);
        assertEquals(acceleration3, acceleration4);
        assertEquals(0.0, optimizer.getGyroscopeBaseNoiseLevelPsd(), 0.0);
        assertEquals(0.0, optimizer.getGyroscopeBaseNoiseLevelRootPsd(), 0.0);
        assertEquals(0.0, optimizer.getAccelerometerBaseNoiseLevelPsd(), 0.0);
        assertEquals(0.0, optimizer.getAccelerometerBaseNoiseLevelRootPsd(), 0.0);
        assertEquals(0.0, optimizer.getThreshold(), 0.0);
        final var acceleration5 = optimizer.getThresholdAsMeasurement();
        assertEquals(0.0, acceleration5.getValue().doubleValue(), 0.0);
        assertEquals(AccelerationUnit.METERS_PER_SQUARED_SECOND, acceleration5.getUnit());
        final var acceleration6 = new Acceleration(1.0, AccelerationUnit.FEET_PER_SQUARED_SECOND);
        optimizer.getThresholdAsMeasurement(acceleration6);
        assertEquals(acceleration5, acceleration6);
        assertNull(optimizer.getEstimatedAccelerometerBiasStandardDeviationNorm());
        assertNull(optimizer.getEstimatedAccelerometerBiasFxVariance());
        assertNull(optimizer.getEstimatedAccelerometerBiasFyVariance());
        assertNull(optimizer.getEstimatedAccelerometerBiasFzVariance());
        assertNull(optimizer.getEstimatedAccelerometerBiases());
        assertNull(optimizer.getEstimatedAccelerometerMa());
        assertNull(optimizer.getEstimatedGyroscopeBiasStandardDeviationNorm());
        assertNull(optimizer.getEstimatedGyroscopeBiasXVariance());
        assertNull(optimizer.getEstimatedGyroscopeBiasYVariance());
        assertNull(optimizer.getEstimatedGyroscopeBiasZVariance());
        assertNull(optimizer.getEstimatedGyroscopeBiases());
        assertNull(optimizer.getEstimatedGyroscopeMg());
        assertNull(optimizer.getEstimatedGyroscopeGg());
        assertNull(optimizer.getEstimatedMagnetometerHardIron());
        assertNull(optimizer.getEstimatedMagnetometerMm());
        assertEquals(0.0, optimizer.getMinMse(), 0.0);
        assertEquals(0.0, optimizer.getOptimalThresholdFactor(), 0.0);
        assertNull(optimizer.getListener());
        assertEquals(IntervalDetectorThresholdFactorOptimizer.DEFAULT_PROGRESS_DELTA, optimizer.getProgressDelta(),
                0.0);

        // Force IllegalArgumentException
        final var wrongAccelerometerCalibrator = new KnownFrameAccelerometerNonLinearLeastSquaresCalibrator();
        assertThrows(IllegalArgumentException.class,
                () -> new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer(
                        ds, wrongAccelerometerCalibrator, gyroscopeCalibrator, magnetometerCalibrator));
        final var wrongGyroscopeCalibrator = new KnownFrameGyroscopeNonLinearLeastSquaresCalibrator();
        assertThrows(IllegalArgumentException.class,
                () -> new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer(
                        ds, accelerometerCalibrator, wrongGyroscopeCalibrator, magnetometerCalibrator));
        final var wrongMagnetometerCalibrator = new KnownFrameMagnetometerNonLinearLeastSquaresCalibrator();
        assertThrows(IllegalArgumentException.class,
                () -> new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer(
                        ds, accelerometerCalibrator, gyroscopeCalibrator, wrongMagnetometerCalibrator));
    }

    @Test
    void testConstructor5() {
        final var mseOptimizer = new BrentSingleOptimizer();

        final var optimizer = 
                new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer(
                        mseOptimizer);

        // check default values
        assertSame(mseOptimizer, optimizer.getMseOptimizer());
        assertNull(optimizer.getAccelerometerCalibrator());
        assertNull(optimizer.getGyroscopeCalibrator());
        assertNull(optimizer.getMagnetometerCalibrator());
        assertNotNull(optimizer.getAccelerometerQualityScoreMapper());
        assertEquals(DefaultAccelerometerQualityScoreMapper.class,
                optimizer.getAccelerometerQualityScoreMapper().getClass());
        assertNotNull(optimizer.getGyroscopeQualityScoreMapper());
        assertEquals(DefaultGyroscopeQualityScoreMapper.class, optimizer.getGyroscopeQualityScoreMapper().getClass());
        assertNotNull(optimizer.getMagnetometerQualityScoreMapper());
        assertEquals(DefaultMagnetometerQualityScoreMapper.class,
                optimizer.getMagnetometerQualityScoreMapper().getClass());
        assertNotNull(optimizer.getMseRule());
        assertEquals(DefaultAccelerometerGyroscopeAndMagnetometerMseRule.class, optimizer.getMseRule().getClass());
        assertEquals(AccelerometerAndGyroscopeIntervalDetectorThresholdFactorOptimizer.DEFAULT_MIN_THRESHOLD_FACTOR,
                optimizer.getMinThresholdFactor(), 0.0);
        assertEquals(AccelerometerAndGyroscopeIntervalDetectorThresholdFactorOptimizer.DEFAULT_MAX_THRESHOLD_FACTOR,
                optimizer.getMaxThresholdFactor(), 0.0);
        assertFalse(optimizer.isReady());
        assertNull(optimizer.getDataSource());
        assertFalse(optimizer.isRunning());
        assertEquals(WindowedTriadNoiseEstimator.DEFAULT_TIME_INTERVAL_SECONDS, optimizer.getTimeInterval(), 0.0);
        final var timeInterval1 = optimizer.getTimeIntervalAsTime();
        assertEquals(WindowedTriadNoiseEstimator.DEFAULT_TIME_INTERVAL_SECONDS, timeInterval1.getValue().doubleValue(),
                0.0);
        assertEquals(TimeUnit.SECOND, timeInterval1.getUnit());
        final var timeInterval2 = new Time(1.0, TimeUnit.DAY);
        optimizer.getTimeIntervalAsTime(timeInterval2);
        assertEquals(timeInterval1, timeInterval2);
        assertEquals(MeasurementsGenerator.DEFAULT_MIN_STATIC_SAMPLES, optimizer.getMinStaticSamples());
        assertEquals(MeasurementsGenerator.DEFAULT_MAX_DYNAMIC_SAMPLES, optimizer.getMaxDynamicSamples());
        assertEquals(TriadStaticIntervalDetector.DEFAULT_WINDOW_SIZE, optimizer.getWindowSize());
        assertEquals(TriadStaticIntervalDetector.DEFAULT_INITIAL_STATIC_SAMPLES, optimizer.getInitialStaticSamples());
        assertEquals(TriadStaticIntervalDetector.DEFAULT_INSTANTANEOUS_NOISE_LEVEL_FACTOR,
                optimizer.getInstantaneousNoiseLevelFactor(), 0.0);
        assertEquals(TriadStaticIntervalDetector.DEFAULT_BASE_NOISE_LEVEL_ABSOLUTE_THRESHOLD,
                optimizer.getBaseNoiseLevelAbsoluteThreshold(), 0.0);
        final var acceleration1 = optimizer.getBaseNoiseLevelAbsoluteThresholdAsMeasurement();
        assertEquals(Math.sqrt(TriadStaticIntervalDetector.DEFAULT_BASE_NOISE_LEVEL_ABSOLUTE_THRESHOLD),
                acceleration1.getValue().doubleValue(), 0.0);
        assertEquals(AccelerationUnit.METERS_PER_SQUARED_SECOND, acceleration1.getUnit());
        final var acceleration2 = new Acceleration(1.0, AccelerationUnit.FEET_PER_SQUARED_SECOND);
        optimizer.getBaseNoiseLevelAbsoluteThresholdAsMeasurement(acceleration2);
        assertEquals(acceleration1, acceleration2);
        assertEquals(0.0, optimizer.getAccelerometerBaseNoiseLevel(), 0.0);
        final var acceleration3 = optimizer.getAccelerometerBaseNoiseLevelAsMeasurement();
        assertEquals(0.0, acceleration3.getValue().doubleValue(), 0.0);
        assertEquals(AccelerationUnit.METERS_PER_SQUARED_SECOND, acceleration3.getUnit());
        final var acceleration4 = new Acceleration(1.0, AccelerationUnit.FEET_PER_SQUARED_SECOND);
        optimizer.getAccelerometerBaseNoiseLevelAsMeasurement(acceleration4);
        assertEquals(acceleration3, acceleration4);
        assertEquals(0.0, optimizer.getGyroscopeBaseNoiseLevelPsd(), 0.0);
        assertEquals(0.0, optimizer.getGyroscopeBaseNoiseLevelRootPsd(), 0.0);
        assertEquals(0.0, optimizer.getAccelerometerBaseNoiseLevelPsd(), 0.0);
        assertEquals(0.0, optimizer.getAccelerometerBaseNoiseLevelRootPsd(), 0.0);
        assertEquals(0.0, optimizer.getThreshold(), 0.0);
        final var acceleration5 = optimizer.getThresholdAsMeasurement();
        assertEquals(0.0, acceleration5.getValue().doubleValue(), 0.0);
        assertEquals(AccelerationUnit.METERS_PER_SQUARED_SECOND, acceleration5.getUnit());
        final var acceleration6 = new Acceleration(1.0, AccelerationUnit.FEET_PER_SQUARED_SECOND);
        optimizer.getThresholdAsMeasurement(acceleration6);
        assertEquals(acceleration5, acceleration6);
        assertNull(optimizer.getEstimatedAccelerometerBiasStandardDeviationNorm());
        assertNull(optimizer.getEstimatedAccelerometerBiasFxVariance());
        assertNull(optimizer.getEstimatedAccelerometerBiasFyVariance());
        assertNull(optimizer.getEstimatedAccelerometerBiasFzVariance());
        assertNull(optimizer.getEstimatedAccelerometerBiases());
        assertNull(optimizer.getEstimatedAccelerometerMa());
        assertNull(optimizer.getEstimatedGyroscopeBiasStandardDeviationNorm());
        assertNull(optimizer.getEstimatedGyroscopeBiasXVariance());
        assertNull(optimizer.getEstimatedGyroscopeBiasYVariance());
        assertNull(optimizer.getEstimatedGyroscopeBiasZVariance());
        assertNull(optimizer.getEstimatedGyroscopeBiases());
        assertNull(optimizer.getEstimatedGyroscopeMg());
        assertNull(optimizer.getEstimatedGyroscopeGg());
        assertNull(optimizer.getEstimatedMagnetometerHardIron());
        assertNull(optimizer.getEstimatedMagnetometerMm());
        assertEquals(0.0, optimizer.getMinMse(), 0.0);
        assertEquals(0.0, optimizer.getOptimalThresholdFactor(), 0.0);
        assertNull(optimizer.getListener());
        assertEquals(IntervalDetectorThresholdFactorOptimizer.DEFAULT_PROGRESS_DELTA, optimizer.getProgressDelta(),
                0.0);
    }

    @Test
    void testConstructor6() {
        final var ds =
                mock(AccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizerDataSource.class);
        final var mseOptimizer = new BrentSingleOptimizer();

        final var optimizer = 
                new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer(ds,
                        mseOptimizer);

        // check default values
        assertSame(mseOptimizer, optimizer.getMseOptimizer());
        assertNull(optimizer.getAccelerometerCalibrator());
        assertNull(optimizer.getGyroscopeCalibrator());
        assertNull(optimizer.getMagnetometerCalibrator());
        assertNotNull(optimizer.getAccelerometerQualityScoreMapper());
        assertEquals(DefaultAccelerometerQualityScoreMapper.class,
                optimizer.getAccelerometerQualityScoreMapper().getClass());
        assertNotNull(optimizer.getGyroscopeQualityScoreMapper());
        assertEquals(DefaultGyroscopeQualityScoreMapper.class, optimizer.getGyroscopeQualityScoreMapper().getClass());
        assertNotNull(optimizer.getMagnetometerQualityScoreMapper());
        assertEquals(DefaultMagnetometerQualityScoreMapper.class,
                optimizer.getMagnetometerQualityScoreMapper().getClass());
        assertNotNull(optimizer.getMseRule());
        assertEquals(DefaultAccelerometerGyroscopeAndMagnetometerMseRule.class, optimizer.getMseRule().getClass());
        assertEquals(AccelerometerAndGyroscopeIntervalDetectorThresholdFactorOptimizer.DEFAULT_MIN_THRESHOLD_FACTOR,
                optimizer.getMinThresholdFactor(), 0.0);
        assertEquals(AccelerometerAndGyroscopeIntervalDetectorThresholdFactorOptimizer.DEFAULT_MAX_THRESHOLD_FACTOR,
                optimizer.getMaxThresholdFactor(), 0.0);
        assertFalse(optimizer.isReady());
        assertSame(ds, optimizer.getDataSource());
        assertFalse(optimizer.isRunning());
        assertEquals(WindowedTriadNoiseEstimator.DEFAULT_TIME_INTERVAL_SECONDS, optimizer.getTimeInterval(), 0.0);
        final var timeInterval1 = optimizer.getTimeIntervalAsTime();
        assertEquals(WindowedTriadNoiseEstimator.DEFAULT_TIME_INTERVAL_SECONDS, timeInterval1.getValue().doubleValue(),
                0.0);
        assertEquals(TimeUnit.SECOND, timeInterval1.getUnit());
        final var timeInterval2 = new Time(1.0, TimeUnit.DAY);
        optimizer.getTimeIntervalAsTime(timeInterval2);
        assertEquals(timeInterval1, timeInterval2);
        assertEquals(MeasurementsGenerator.DEFAULT_MIN_STATIC_SAMPLES, optimizer.getMinStaticSamples());
        assertEquals(MeasurementsGenerator.DEFAULT_MAX_DYNAMIC_SAMPLES, optimizer.getMaxDynamicSamples());
        assertEquals(TriadStaticIntervalDetector.DEFAULT_WINDOW_SIZE, optimizer.getWindowSize());
        assertEquals(TriadStaticIntervalDetector.DEFAULT_INITIAL_STATIC_SAMPLES, optimizer.getInitialStaticSamples());
        assertEquals(TriadStaticIntervalDetector.DEFAULT_INSTANTANEOUS_NOISE_LEVEL_FACTOR,
                optimizer.getInstantaneousNoiseLevelFactor(), 0.0);
        assertEquals(TriadStaticIntervalDetector.DEFAULT_BASE_NOISE_LEVEL_ABSOLUTE_THRESHOLD,
                optimizer.getBaseNoiseLevelAbsoluteThreshold(), 0.0);
        final var acceleration1 = optimizer.getBaseNoiseLevelAbsoluteThresholdAsMeasurement();
        assertEquals(Math.sqrt(TriadStaticIntervalDetector.DEFAULT_BASE_NOISE_LEVEL_ABSOLUTE_THRESHOLD),
                acceleration1.getValue().doubleValue(), 0.0);
        assertEquals(AccelerationUnit.METERS_PER_SQUARED_SECOND, acceleration1.getUnit());
        final var acceleration2 = new Acceleration(1.0, AccelerationUnit.FEET_PER_SQUARED_SECOND);
        optimizer.getBaseNoiseLevelAbsoluteThresholdAsMeasurement(acceleration2);
        assertEquals(acceleration1, acceleration2);
        assertEquals(0.0, optimizer.getAccelerometerBaseNoiseLevel(), 0.0);
        final var acceleration3 = optimizer.getAccelerometerBaseNoiseLevelAsMeasurement();
        assertEquals(0.0, acceleration3.getValue().doubleValue(), 0.0);
        assertEquals(AccelerationUnit.METERS_PER_SQUARED_SECOND, acceleration3.getUnit());
        final var acceleration4 = new Acceleration(1.0, AccelerationUnit.FEET_PER_SQUARED_SECOND);
        optimizer.getAccelerometerBaseNoiseLevelAsMeasurement(acceleration4);
        assertEquals(acceleration3, acceleration4);
        assertEquals(0.0, optimizer.getGyroscopeBaseNoiseLevelPsd(), 0.0);
        assertEquals(0.0, optimizer.getGyroscopeBaseNoiseLevelRootPsd(), 0.0);
        assertEquals(0.0, optimizer.getAccelerometerBaseNoiseLevelPsd(), 0.0);
        assertEquals(0.0, optimizer.getAccelerometerBaseNoiseLevelRootPsd(), 0.0);
        assertEquals(0.0, optimizer.getThreshold(), 0.0);
        final var acceleration5 = optimizer.getThresholdAsMeasurement();
        assertEquals(0.0, acceleration5.getValue().doubleValue(), 0.0);
        assertEquals(AccelerationUnit.METERS_PER_SQUARED_SECOND, acceleration5.getUnit());
        final var acceleration6 = new Acceleration(1.0, AccelerationUnit.FEET_PER_SQUARED_SECOND);
        optimizer.getThresholdAsMeasurement(acceleration6);
        assertEquals(acceleration5, acceleration6);
        assertNull(optimizer.getEstimatedAccelerometerBiasStandardDeviationNorm());
        assertNull(optimizer.getEstimatedAccelerometerBiasFxVariance());
        assertNull(optimizer.getEstimatedAccelerometerBiasFyVariance());
        assertNull(optimizer.getEstimatedAccelerometerBiasFzVariance());
        assertNull(optimizer.getEstimatedAccelerometerBiases());
        assertNull(optimizer.getEstimatedAccelerometerMa());
        assertNull(optimizer.getEstimatedGyroscopeBiasStandardDeviationNorm());
        assertNull(optimizer.getEstimatedGyroscopeBiasXVariance());
        assertNull(optimizer.getEstimatedGyroscopeBiasYVariance());
        assertNull(optimizer.getEstimatedGyroscopeBiasZVariance());
        assertNull(optimizer.getEstimatedGyroscopeBiases());
        assertNull(optimizer.getEstimatedGyroscopeMg());
        assertNull(optimizer.getEstimatedGyroscopeGg());
        assertNull(optimizer.getEstimatedMagnetometerHardIron());
        assertNull(optimizer.getEstimatedMagnetometerMm());
        assertEquals(0.0, optimizer.getMinMse(), 0.0);
        assertEquals(0.0, optimizer.getOptimalThresholdFactor(), 0.0);
        assertNull(optimizer.getListener());
        assertEquals(IntervalDetectorThresholdFactorOptimizer.DEFAULT_PROGRESS_DELTA, optimizer.getProgressDelta(),
                0.0);
    }

    @Test
    void testConstructor7() {
        final var accelerometerCalibrator = new KnownGravityNormAccelerometerCalibrator();
        final var gyroscopeCalibrator = new EasyGyroscopeCalibrator();
        final var magnetometerCalibrator = new KnownPositionAndInstantMagnetometerCalibrator();
        final var mseOptimizer = new BrentSingleOptimizer();

        final var optimizer = 
                new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer(
                        accelerometerCalibrator, gyroscopeCalibrator, magnetometerCalibrator, mseOptimizer);

        // check default values
        assertSame(mseOptimizer, optimizer.getMseOptimizer());
        assertSame(accelerometerCalibrator, optimizer.getAccelerometerCalibrator());
        assertSame(gyroscopeCalibrator, optimizer.getGyroscopeCalibrator());
        assertSame(magnetometerCalibrator, optimizer.getMagnetometerCalibrator());
        assertNotNull(optimizer.getAccelerometerQualityScoreMapper());
        assertEquals(DefaultAccelerometerQualityScoreMapper.class,
                optimizer.getAccelerometerQualityScoreMapper().getClass());
        assertNotNull(optimizer.getGyroscopeQualityScoreMapper());
        assertEquals(DefaultGyroscopeQualityScoreMapper.class, optimizer.getGyroscopeQualityScoreMapper().getClass());
        assertNotNull(optimizer.getMagnetometerQualityScoreMapper());
        assertEquals(DefaultMagnetometerQualityScoreMapper.class,
                optimizer.getMagnetometerQualityScoreMapper().getClass());
        assertNotNull(optimizer.getMseRule());
        assertEquals(DefaultAccelerometerGyroscopeAndMagnetometerMseRule.class, optimizer.getMseRule().getClass());
        assertEquals(AccelerometerAndGyroscopeIntervalDetectorThresholdFactorOptimizer.DEFAULT_MIN_THRESHOLD_FACTOR,
                optimizer.getMinThresholdFactor(), 0.0);
        assertEquals(AccelerometerAndGyroscopeIntervalDetectorThresholdFactorOptimizer.DEFAULT_MAX_THRESHOLD_FACTOR,
                optimizer.getMaxThresholdFactor(), 0.0);
        assertFalse(optimizer.isReady());
        assertNull(optimizer.getDataSource());
        assertFalse(optimizer.isRunning());
        assertEquals(WindowedTriadNoiseEstimator.DEFAULT_TIME_INTERVAL_SECONDS, optimizer.getTimeInterval(), 0.0);
        final var timeInterval1 = optimizer.getTimeIntervalAsTime();
        assertEquals(WindowedTriadNoiseEstimator.DEFAULT_TIME_INTERVAL_SECONDS, timeInterval1.getValue().doubleValue(),
                0.0);
        assertEquals(TimeUnit.SECOND, timeInterval1.getUnit());
        final var timeInterval2 = new Time(1.0, TimeUnit.DAY);
        optimizer.getTimeIntervalAsTime(timeInterval2);
        assertEquals(timeInterval1, timeInterval2);
        assertEquals(MeasurementsGenerator.DEFAULT_MIN_STATIC_SAMPLES, optimizer.getMinStaticSamples());
        assertEquals(MeasurementsGenerator.DEFAULT_MAX_DYNAMIC_SAMPLES, optimizer.getMaxDynamicSamples());
        assertEquals(TriadStaticIntervalDetector.DEFAULT_WINDOW_SIZE, optimizer.getWindowSize());
        assertEquals(TriadStaticIntervalDetector.DEFAULT_INITIAL_STATIC_SAMPLES, optimizer.getInitialStaticSamples());
        assertEquals(TriadStaticIntervalDetector.DEFAULT_INSTANTANEOUS_NOISE_LEVEL_FACTOR,
                optimizer.getInstantaneousNoiseLevelFactor(), 0.0);
        assertEquals(TriadStaticIntervalDetector.DEFAULT_BASE_NOISE_LEVEL_ABSOLUTE_THRESHOLD,
                optimizer.getBaseNoiseLevelAbsoluteThreshold(), 0.0);
        final var acceleration1 = optimizer.getBaseNoiseLevelAbsoluteThresholdAsMeasurement();
        assertEquals(Math.sqrt(TriadStaticIntervalDetector.DEFAULT_BASE_NOISE_LEVEL_ABSOLUTE_THRESHOLD),
                acceleration1.getValue().doubleValue(), 0.0);
        assertEquals(AccelerationUnit.METERS_PER_SQUARED_SECOND, acceleration1.getUnit());
        final var acceleration2 = new Acceleration(1.0, AccelerationUnit.FEET_PER_SQUARED_SECOND);
        optimizer.getBaseNoiseLevelAbsoluteThresholdAsMeasurement(acceleration2);
        assertEquals(acceleration1, acceleration2);
        assertEquals(0.0, optimizer.getAccelerometerBaseNoiseLevel(), 0.0);
        final var acceleration3 = optimizer.getAccelerometerBaseNoiseLevelAsMeasurement();
        assertEquals(0.0, acceleration3.getValue().doubleValue(), 0.0);
        assertEquals(AccelerationUnit.METERS_PER_SQUARED_SECOND, acceleration3.getUnit());
        final var acceleration4 = new Acceleration(1.0, AccelerationUnit.FEET_PER_SQUARED_SECOND);
        optimizer.getAccelerometerBaseNoiseLevelAsMeasurement(acceleration4);
        assertEquals(acceleration3, acceleration4);
        assertEquals(0.0, optimizer.getGyroscopeBaseNoiseLevelPsd(), 0.0);
        assertEquals(0.0, optimizer.getGyroscopeBaseNoiseLevelRootPsd(), 0.0);
        assertEquals(0.0, optimizer.getAccelerometerBaseNoiseLevelPsd(), 0.0);
        assertEquals(0.0, optimizer.getAccelerometerBaseNoiseLevelRootPsd(), 0.0);
        assertEquals(0.0, optimizer.getThreshold(), 0.0);
        final var acceleration5 = optimizer.getThresholdAsMeasurement();
        assertEquals(0.0, acceleration5.getValue().doubleValue(), 0.0);
        assertEquals(AccelerationUnit.METERS_PER_SQUARED_SECOND, acceleration5.getUnit());
        final var acceleration6 = new Acceleration(1.0, AccelerationUnit.FEET_PER_SQUARED_SECOND);
        optimizer.getThresholdAsMeasurement(acceleration6);
        assertEquals(acceleration5, acceleration6);
        assertNull(optimizer.getEstimatedAccelerometerBiasStandardDeviationNorm());
        assertNull(optimizer.getEstimatedAccelerometerBiasFxVariance());
        assertNull(optimizer.getEstimatedAccelerometerBiasFyVariance());
        assertNull(optimizer.getEstimatedAccelerometerBiasFzVariance());
        assertNull(optimizer.getEstimatedAccelerometerBiases());
        assertNull(optimizer.getEstimatedAccelerometerMa());
        assertNull(optimizer.getEstimatedGyroscopeBiasStandardDeviationNorm());
        assertNull(optimizer.getEstimatedGyroscopeBiasXVariance());
        assertNull(optimizer.getEstimatedGyroscopeBiasYVariance());
        assertNull(optimizer.getEstimatedGyroscopeBiasZVariance());
        assertNull(optimizer.getEstimatedGyroscopeBiases());
        assertNull(optimizer.getEstimatedGyroscopeMg());
        assertNull(optimizer.getEstimatedGyroscopeGg());
        assertNull(optimizer.getEstimatedMagnetometerHardIron());
        assertNull(optimizer.getEstimatedMagnetometerMm());
        assertEquals(0.0, optimizer.getMinMse(), 0.0);
        assertEquals(0.0, optimizer.getOptimalThresholdFactor(), 0.0);
        assertNull(optimizer.getListener());
        assertEquals(IntervalDetectorThresholdFactorOptimizer.DEFAULT_PROGRESS_DELTA, optimizer.getProgressDelta(),
                0.0);

        // Force IllegalArgumentException
        final var wrongAccelerometerCalibrator = new KnownFrameAccelerometerNonLinearLeastSquaresCalibrator();
        assertThrows(IllegalArgumentException.class,
                () -> new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer(
                        wrongAccelerometerCalibrator, gyroscopeCalibrator, magnetometerCalibrator, mseOptimizer));
        final var wrongGyroscopeCalibrator = new KnownFrameGyroscopeNonLinearLeastSquaresCalibrator();
        assertThrows(IllegalArgumentException.class,
                () -> new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer(
                        accelerometerCalibrator, wrongGyroscopeCalibrator, magnetometerCalibrator, mseOptimizer));
        final var wrongMagnetometerCalibrator = new KnownFrameMagnetometerNonLinearLeastSquaresCalibrator();
        assertThrows(IllegalArgumentException.class,
                () -> new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer(
                        accelerometerCalibrator, gyroscopeCalibrator, wrongMagnetometerCalibrator, mseOptimizer));
    }

    @Test
    void testConstructor8() {
        final var ds =
                mock(AccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizerDataSource.class);

        final var accelerometerCalibrator = new KnownGravityNormAccelerometerCalibrator();
        final var gyroscopeCalibrator = new EasyGyroscopeCalibrator();
        final var magnetometerCalibrator = new KnownPositionAndInstantMagnetometerCalibrator();
        final var mseOptimizer = new BrentSingleOptimizer();

        final var optimizer = 
                new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer(ds,
                        accelerometerCalibrator, gyroscopeCalibrator, magnetometerCalibrator, mseOptimizer);

        // check default values
        assertSame(mseOptimizer, optimizer.getMseOptimizer());
        assertSame(accelerometerCalibrator, optimizer.getAccelerometerCalibrator());
        assertSame(gyroscopeCalibrator, optimizer.getGyroscopeCalibrator());
        assertSame(magnetometerCalibrator, optimizer.getMagnetometerCalibrator());
        assertNotNull(optimizer.getAccelerometerQualityScoreMapper());
        assertEquals(DefaultAccelerometerQualityScoreMapper.class,
                optimizer.getAccelerometerQualityScoreMapper().getClass());
        assertNotNull(optimizer.getGyroscopeQualityScoreMapper());
        assertEquals(DefaultGyroscopeQualityScoreMapper.class, optimizer.getGyroscopeQualityScoreMapper().getClass());
        assertNotNull(optimizer.getMagnetometerQualityScoreMapper());
        assertEquals(DefaultMagnetometerQualityScoreMapper.class,
                optimizer.getMagnetometerQualityScoreMapper().getClass());
        assertNotNull(optimizer.getMseRule());
        assertEquals(DefaultAccelerometerGyroscopeAndMagnetometerMseRule.class, optimizer.getMseRule().getClass());
        assertEquals(AccelerometerAndGyroscopeIntervalDetectorThresholdFactorOptimizer.DEFAULT_MIN_THRESHOLD_FACTOR,
                optimizer.getMinThresholdFactor(), 0.0);
        assertEquals(AccelerometerAndGyroscopeIntervalDetectorThresholdFactorOptimizer.DEFAULT_MAX_THRESHOLD_FACTOR,
                optimizer.getMaxThresholdFactor(), 0.0);
        assertTrue(optimizer.isReady());
        assertSame(ds, optimizer.getDataSource());
        assertFalse(optimizer.isRunning());
        assertEquals(WindowedTriadNoiseEstimator.DEFAULT_TIME_INTERVAL_SECONDS, optimizer.getTimeInterval(), 0.0);
        final var timeInterval1 = optimizer.getTimeIntervalAsTime();
        assertEquals(WindowedTriadNoiseEstimator.DEFAULT_TIME_INTERVAL_SECONDS, timeInterval1.getValue().doubleValue(),
                0.0);
        assertEquals(TimeUnit.SECOND, timeInterval1.getUnit());
        final var timeInterval2 = new Time(1.0, TimeUnit.DAY);
        optimizer.getTimeIntervalAsTime(timeInterval2);
        assertEquals(timeInterval1, timeInterval2);
        assertEquals(MeasurementsGenerator.DEFAULT_MIN_STATIC_SAMPLES, optimizer.getMinStaticSamples());
        assertEquals(MeasurementsGenerator.DEFAULT_MAX_DYNAMIC_SAMPLES, optimizer.getMaxDynamicSamples());
        assertEquals(TriadStaticIntervalDetector.DEFAULT_WINDOW_SIZE, optimizer.getWindowSize());
        assertEquals(TriadStaticIntervalDetector.DEFAULT_INITIAL_STATIC_SAMPLES, optimizer.getInitialStaticSamples());
        assertEquals(TriadStaticIntervalDetector.DEFAULT_INSTANTANEOUS_NOISE_LEVEL_FACTOR,
                optimizer.getInstantaneousNoiseLevelFactor(), 0.0);
        assertEquals(TriadStaticIntervalDetector.DEFAULT_BASE_NOISE_LEVEL_ABSOLUTE_THRESHOLD,
                optimizer.getBaseNoiseLevelAbsoluteThreshold(), 0.0);
        final var acceleration1 = optimizer.getBaseNoiseLevelAbsoluteThresholdAsMeasurement();
        assertEquals(Math.sqrt(TriadStaticIntervalDetector.DEFAULT_BASE_NOISE_LEVEL_ABSOLUTE_THRESHOLD),
                acceleration1.getValue().doubleValue(), 0.0);
        assertEquals(AccelerationUnit.METERS_PER_SQUARED_SECOND, acceleration1.getUnit());
        final var acceleration2 = new Acceleration(1.0, AccelerationUnit.FEET_PER_SQUARED_SECOND);
        optimizer.getBaseNoiseLevelAbsoluteThresholdAsMeasurement(acceleration2);
        assertEquals(acceleration1, acceleration2);
        assertEquals(0.0, optimizer.getAccelerometerBaseNoiseLevel(), 0.0);
        final var acceleration3 = optimizer.getAccelerometerBaseNoiseLevelAsMeasurement();
        assertEquals(0.0, acceleration3.getValue().doubleValue(), 0.0);
        assertEquals(AccelerationUnit.METERS_PER_SQUARED_SECOND, acceleration3.getUnit());
        final var acceleration4 = new Acceleration(1.0, AccelerationUnit.FEET_PER_SQUARED_SECOND);
        optimizer.getAccelerometerBaseNoiseLevelAsMeasurement(acceleration4);
        assertEquals(acceleration3, acceleration4);
        assertEquals(0.0, optimizer.getGyroscopeBaseNoiseLevelPsd(), 0.0);
        assertEquals(0.0, optimizer.getGyroscopeBaseNoiseLevelRootPsd(), 0.0);
        assertEquals(0.0, optimizer.getAccelerometerBaseNoiseLevelPsd(), 0.0);
        assertEquals(0.0, optimizer.getAccelerometerBaseNoiseLevelRootPsd(), 0.0);
        assertEquals(0.0, optimizer.getThreshold(), 0.0);
        final var acceleration5 = optimizer.getThresholdAsMeasurement();
        assertEquals(0.0, acceleration5.getValue().doubleValue(), 0.0);
        assertEquals(AccelerationUnit.METERS_PER_SQUARED_SECOND, acceleration5.getUnit());
        final var acceleration6 = new Acceleration(1.0, AccelerationUnit.FEET_PER_SQUARED_SECOND);
        optimizer.getThresholdAsMeasurement(acceleration6);
        assertEquals(acceleration5, acceleration6);
        assertNull(optimizer.getEstimatedAccelerometerBiasStandardDeviationNorm());
        assertNull(optimizer.getEstimatedAccelerometerBiasFxVariance());
        assertNull(optimizer.getEstimatedAccelerometerBiasFyVariance());
        assertNull(optimizer.getEstimatedAccelerometerBiasFzVariance());
        assertNull(optimizer.getEstimatedAccelerometerBiases());
        assertNull(optimizer.getEstimatedAccelerometerMa());
        assertNull(optimizer.getEstimatedGyroscopeBiasStandardDeviationNorm());
        assertNull(optimizer.getEstimatedGyroscopeBiasXVariance());
        assertNull(optimizer.getEstimatedGyroscopeBiasYVariance());
        assertNull(optimizer.getEstimatedGyroscopeBiasZVariance());
        assertNull(optimizer.getEstimatedGyroscopeBiases());
        assertNull(optimizer.getEstimatedGyroscopeMg());
        assertNull(optimizer.getEstimatedGyroscopeGg());
        assertNull(optimizer.getEstimatedMagnetometerHardIron());
        assertNull(optimizer.getEstimatedMagnetometerMm());
        assertEquals(0.0, optimizer.getMinMse(), 0.0);
        assertEquals(0.0, optimizer.getOptimalThresholdFactor(), 0.0);
        assertNull(optimizer.getListener());
        assertEquals(IntervalDetectorThresholdFactorOptimizer.DEFAULT_PROGRESS_DELTA, optimizer.getProgressDelta(),
                0.0);

        // Force IllegalArgumentException
        final var wrongAccelerometerCalibrator = new KnownFrameAccelerometerNonLinearLeastSquaresCalibrator();
        assertThrows(IllegalArgumentException.class,
                () -> new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer(
                        ds, wrongAccelerometerCalibrator, gyroscopeCalibrator, magnetometerCalibrator, mseOptimizer));
        final var wrongGyroscopeCalibrator = new KnownFrameGyroscopeNonLinearLeastSquaresCalibrator();
        assertThrows(IllegalArgumentException.class,
                () -> new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer(
                        ds, accelerometerCalibrator, wrongGyroscopeCalibrator, magnetometerCalibrator, mseOptimizer));
        final var wrongMagnetometerCalibrator = new KnownFrameMagnetometerNonLinearLeastSquaresCalibrator();
        assertThrows(IllegalArgumentException.class,
                () -> new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer(
                        ds, accelerometerCalibrator, gyroscopeCalibrator, wrongMagnetometerCalibrator, mseOptimizer));
    }

    @Test
    void testGetSetMseOptimizer() throws LockedException {
        final var optimizer =
                new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer();

        // check default value
        assertNotNull(optimizer.getMseOptimizer());

        // set a new value
        final var mseOptimizer = new BrentSingleOptimizer();
        optimizer.setMseOptimizer(mseOptimizer);

        // check
        assertSame(mseOptimizer, optimizer.getMseOptimizer());

        // set null value
        optimizer.setMseOptimizer(null);

        // check
        assertNull(optimizer.getMseOptimizer());
    }

    @Test
    void testGetSetAccelerometerCalibrator() throws LockedException {
        final var optimizer = 
                new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer();

        // check default value
        assertNull(optimizer.getAccelerometerCalibrator());

        // set a new value
        final var calibrator = new KnownGravityNormAccelerometerCalibrator();

        optimizer.setAccelerometerCalibrator(calibrator);

        // check
        assertSame(calibrator, optimizer.getAccelerometerCalibrator());

        // Force IllegalArgumentException
        final var wrongAccelerometerCalibrator = new KnownFrameAccelerometerNonLinearLeastSquaresCalibrator();
        assertThrows(IllegalArgumentException.class, () -> optimizer.setAccelerometerCalibrator(
                wrongAccelerometerCalibrator));
    }

    @Test
    void testGetSetGyroscopeCalibrator() throws LockedException {
        final var optimizer = 
                new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer();

        // check default value
        assertNull(optimizer.getGyroscopeCalibrator());

        // set a new value
        final var calibrator = new EasyGyroscopeCalibrator();

        optimizer.setGyroscopeCalibrator(calibrator);

        // check
        assertSame(calibrator, optimizer.getGyroscopeCalibrator());

        // Force IllegalArgumentException
        final var wrongGyroscopeCalibrator = new KnownFrameGyroscopeNonLinearLeastSquaresCalibrator();
        assertThrows(IllegalArgumentException.class, () -> optimizer.setGyroscopeCalibrator(wrongGyroscopeCalibrator));
    }

    @Test
    void testGetSetMagnetometerCalibrator() throws LockedException {
        final var optimizer = 
                new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer();

        // check default value
        assertNull(optimizer.getMagnetometerCalibrator());

        // set a new value
        final var calibrator = new KnownPositionAndInstantMagnetometerCalibrator();

        optimizer.setMagnetometerCalibrator(calibrator);

        // check
        assertSame(calibrator, optimizer.getMagnetometerCalibrator());

        // Force IllegalArgumentException
        final var wrongMagnetometerCalibrator = new KnownFrameMagnetometerNonLinearLeastSquaresCalibrator();
        assertThrows(IllegalArgumentException.class, () -> optimizer.setMagnetometerCalibrator(
                wrongMagnetometerCalibrator));
    }

    @Test
    void testGetSetAccelerometerQualityScoreMapper() throws LockedException {
        final var optimizer =
                new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer();

        // check default value
        assertNotNull(optimizer.getAccelerometerQualityScoreMapper());
        assertEquals(DefaultAccelerometerQualityScoreMapper.class,
                optimizer.getAccelerometerQualityScoreMapper().getClass());

        // set a new value
        //noinspection unchecked
        final QualityScoreMapper<StandardDeviationBodyKinematics> qualityScoreMapper = mock(QualityScoreMapper.class);
        optimizer.setAccelerometerQualityScoreMapper(qualityScoreMapper);

        // check
        assertSame(qualityScoreMapper, optimizer.getAccelerometerQualityScoreMapper());
    }

    @Test
    void testGetSetGyroscopeQualityScoreMapper() throws LockedException {
        final var optimizer = 
                new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer();

        // check default value
        assertNotNull(optimizer.getGyroscopeQualityScoreMapper());
        assertEquals(DefaultGyroscopeQualityScoreMapper.class, optimizer.getGyroscopeQualityScoreMapper().getClass());

        // set a new value
        //noinspection unchecked
        final QualityScoreMapper<BodyKinematicsSequence<StandardDeviationTimedBodyKinematics>> qualityScoreMapper =
                mock(QualityScoreMapper.class);
        optimizer.setGyroscopeQualityScoreMapper(qualityScoreMapper);

        // check
        assertSame(qualityScoreMapper, optimizer.getGyroscopeQualityScoreMapper());
    }

    @Test
    void testGetSetMagnetometerQualityScoreMapper() throws LockedException {
        final var optimizer =
                new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer();

        // check default value
        assertNotNull(optimizer.getMagnetometerQualityScoreMapper());
        assertEquals(DefaultMagnetometerQualityScoreMapper.class, 
                optimizer.getMagnetometerQualityScoreMapper().getClass());

        // set a new value
        //noinspection unchecked
        final QualityScoreMapper<StandardDeviationBodyMagneticFluxDensity> qualityScoreMapper = 
                mock(QualityScoreMapper.class);
        optimizer.setMagnetometerQualityScoreMapper(qualityScoreMapper);

        // check
        assertSame(qualityScoreMapper, optimizer.getMagnetometerQualityScoreMapper());
    }

    @Test
    void testGetSetMseRule() throws LockedException {
        final var optimizer = 
                new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer();

        // check default value
        assertNotNull(optimizer.getMseRule());
        assertEquals(DefaultAccelerometerGyroscopeAndMagnetometerMseRule.class, optimizer.getMseRule().getClass());

        // set a new value
        final var rule = mock(AccelerometerGyroscopeAndMagnetometerMseRule.class);
        optimizer.setMseRule(rule);

        // check
        assertSame(rule, optimizer.getMseRule());
    }

    @Test
    void testGetSetThresholdFactorRange() throws LockedException {
        final var optimizer =
                new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer();

        // check default values
        assertEquals(BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer
                .DEFAULT_MIN_THRESHOLD_FACTOR, optimizer.getMinThresholdFactor(), 0.0);
        assertEquals(BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer
                .DEFAULT_MAX_THRESHOLD_FACTOR, optimizer.getMaxThresholdFactor(), 0.0);

        // set a new value
        optimizer.setThresholdFactorRange(0.0, 1.0);

        // check
        assertEquals(0.0, optimizer.getMinThresholdFactor(), 0.0);
        assertEquals(1.0, optimizer.getMaxThresholdFactor(), 0.0);

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> optimizer.setThresholdFactorRange(-1.0, 1.0));
        assertThrows(IllegalArgumentException.class, () -> optimizer.setThresholdFactorRange(1.0, -1.0));
        assertThrows(IllegalArgumentException.class, () -> optimizer.setThresholdFactorRange(2.0, 1.0));
    }

    @Test
    void testGetSetDataSource() throws LockedException {
        final var optimizer = 
                new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer();

        // check default values
        assertNull(optimizer.getDataSource());

        // set a new value
        final var ds =
                mock(AccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizerDataSource.class);

        optimizer.setDataSource(ds);

        // check
        assertSame(ds, optimizer.getDataSource());
    }

    @Test
    void testIsReady() throws LockedException {
        final var optimizer = 
                new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer();

        // check default value
        assertFalse(optimizer.isReady());

        // set data source
        final var ds =
                mock(AccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizerDataSource.class);
        optimizer.setDataSource(ds);

        // check
        assertFalse(optimizer.isReady());

        // set accelerometer calibrator
        final var accelerometerCalibrator = new KnownGravityNormAccelerometerCalibrator();
        optimizer.setAccelerometerCalibrator(accelerometerCalibrator);

        // check
        assertFalse(optimizer.isReady());

        // set gyroscope calibrator
        final var gyroscopeCalibrator = new EasyGyroscopeCalibrator();
        optimizer.setGyroscopeCalibrator(gyroscopeCalibrator);

        // check
        assertFalse(optimizer.isReady());

        // set magnetometer calibrator
        final var magnetometerCalibrator = new KnownPositionAndInstantMagnetometerCalibrator();
        optimizer.setMagnetometerCalibrator(magnetometerCalibrator);

        // check
        assertTrue(optimizer.isReady());

        // unset accelerometer quality score mapper
        optimizer.setAccelerometerQualityScoreMapper(null);

        // check
        assertFalse(optimizer.isReady());

        // set quality score mapper
        optimizer.setAccelerometerQualityScoreMapper(new DefaultAccelerometerQualityScoreMapper());

        // check
        assertTrue(optimizer.isReady());

        // unset gyroscope quality score mapper
        optimizer.setGyroscopeQualityScoreMapper(null);

        // check
        assertFalse(optimizer.isReady());

        // set quality score mapper
        optimizer.setGyroscopeQualityScoreMapper(new DefaultGyroscopeQualityScoreMapper());

        // check
        assertTrue(optimizer.isReady());

        // unset magnetometer quality score mapper
        optimizer.setMagnetometerQualityScoreMapper(null);

        // check
        assertFalse(optimizer.isReady());
    }

    @Test
    void testGetSetTimeInterval() throws LockedException {
        final var optimizer = 
                new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer();

        // check default value
        assertEquals(WindowedTriadNoiseEstimator.DEFAULT_TIME_INTERVAL_SECONDS, optimizer.getTimeInterval(), 0.0);

        // set a new value
        final var timeInterval = 0.01;
        optimizer.setTimeInterval(timeInterval);

        // check
        assertEquals(timeInterval, optimizer.getTimeInterval(), 0.0);

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> optimizer.setTimeInterval(-1.0));
    }

    @Test
    void testGetSetTimeIntervalAsTime() throws LockedException {
        final var optimizer = 
                new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer();

        // check default value
        final var timeInterval1 = optimizer.getTimeIntervalAsTime();
        assertEquals(WindowedTriadNoiseEstimator.DEFAULT_TIME_INTERVAL_SECONDS, timeInterval1.getValue().doubleValue(),
                0.0);
        assertEquals(TimeUnit.SECOND, timeInterval1.getUnit());

        // set a new value
        final var timeInterval2 = new Time(0.01, TimeUnit.SECOND);
        optimizer.setTimeInterval(timeInterval2);

        // check
        final var timeInterval3 = optimizer.getTimeIntervalAsTime();
        final var timeInterval4 = new Time(1.0, TimeUnit.DAY);
        optimizer.getTimeIntervalAsTime(timeInterval4);

        assertEquals(timeInterval2, timeInterval3);
        assertEquals(timeInterval2, timeInterval4);

        // Force IllegalArgumentException
        final var wrongTimeInterval = new Time(-1.0, TimeUnit.SECOND);
        assertThrows(IllegalArgumentException.class, () -> optimizer.setTimeInterval(wrongTimeInterval));
    }

    @Test
    void testGetSetMinStaticSamples() throws LockedException {
        final var optimizer = 
                new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer();

        // check default value
        assertEquals(MeasurementsGenerator.DEFAULT_MIN_STATIC_SAMPLES, optimizer.getMinStaticSamples());

        // set a new value
        final var minStaticSamples = 50;
        optimizer.setMinStaticSamples(minStaticSamples);

        // check
        assertEquals(minStaticSamples, optimizer.getMinStaticSamples());

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> optimizer.setMinStaticSamples(1));
    }

    @Test
    void testGetSetMaxDynamicSamples() throws LockedException {
        final var optimizer = 
                new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer();

        // check default value
        assertEquals(MeasurementsGenerator.DEFAULT_MAX_DYNAMIC_SAMPLES, optimizer.getMaxDynamicSamples());

        // set a new value
        final var maxDynamicSamples = 500;
        optimizer.setMaxDynamicSamples(maxDynamicSamples);

        // check
        assertEquals(maxDynamicSamples, optimizer.getMaxDynamicSamples());

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> optimizer.setMaxDynamicSamples(1));
    }

    @Test
    void testGetSetWindowSize() throws LockedException {
        final var optimizer = 
                new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer();

        // check default value
        assertEquals(TriadStaticIntervalDetector.DEFAULT_WINDOW_SIZE, optimizer.getWindowSize());

        // set a new value
        final var windowSize = 51;
        optimizer.setWindowSize(windowSize);

        // check
        assertEquals(windowSize, optimizer.getWindowSize());

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> optimizer.setWindowSize(1));
    }

    @Test
    void testGetSetInitialStaticSamples() throws LockedException {
        final var optimizer = 
                new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer();

        // check default value
        assertEquals(TriadStaticIntervalDetector.DEFAULT_INITIAL_STATIC_SAMPLES, optimizer.getInitialStaticSamples());

        // set a new value
        final var initialStaticSamples = 100;
        optimizer.setInitialStaticSamples(initialStaticSamples);

        // check
        assertEquals(initialStaticSamples, optimizer.getInitialStaticSamples());

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> optimizer.setInitialStaticSamples(1));
    }

    @Test
    void testGetSetInstantaneousNoiseLevelFactor() throws LockedException {
        final var optimizer =
                new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer();

        // check default value
        assertEquals(TriadStaticIntervalDetector.DEFAULT_INSTANTANEOUS_NOISE_LEVEL_FACTOR,
                optimizer.getInstantaneousNoiseLevelFactor(), 0.0);

        // set a new value
        final var instantaneousNoiseLevelFactor = 3.0;
        optimizer.setInstantaneousNoiseLevelFactor(instantaneousNoiseLevelFactor);

        // check
        assertEquals(instantaneousNoiseLevelFactor, optimizer.getInstantaneousNoiseLevelFactor(), 0.0);

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> optimizer.setInstantaneousNoiseLevelFactor(0.0));
    }

    @Test
    void testGetSetBaseNoiseLevelAbsoluteThreshold() throws LockedException {
        final var optimizer = 
                new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer();

        // check default value
        assertEquals(TriadStaticIntervalDetector.DEFAULT_BASE_NOISE_LEVEL_ABSOLUTE_THRESHOLD, 
                optimizer.getBaseNoiseLevelAbsoluteThreshold(), 0.0);

        // set a new value
        final var baseNoiseLevelAbsoluteThreshold = 1e-5;
        optimizer.setBaseNoiseLevelAbsoluteThreshold(baseNoiseLevelAbsoluteThreshold);

        // check
        assertEquals(baseNoiseLevelAbsoluteThreshold, optimizer.getBaseNoiseLevelAbsoluteThreshold(), 0.0);

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> optimizer.setBaseNoiseLevelAbsoluteThreshold(0.0));
    }

    @Test
    void testGetSetBaseNoiseLevelAbsoluteThresholdAsMeasurement() throws LockedException {
        final var optimizer =
                new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer();

        // check default value
        final var acceleration1 = optimizer.getBaseNoiseLevelAbsoluteThresholdAsMeasurement();
        assertEquals(Math.sqrt(TriadStaticIntervalDetector.DEFAULT_BASE_NOISE_LEVEL_ABSOLUTE_THRESHOLD),
                acceleration1.getValue().doubleValue(), 0.0);
        assertEquals(AccelerationUnit.METERS_PER_SQUARED_SECOND, acceleration1.getUnit());

        // set a new value
        final var baseNoiseLevelAbsoluteThreshold = 1e-5;
        final var acceleration2 = new Acceleration(baseNoiseLevelAbsoluteThreshold,
                AccelerationUnit.METERS_PER_SQUARED_SECOND);
        optimizer.setBaseNoiseLevelAbsoluteThreshold(acceleration2);

        // check
        final var acceleration3 = optimizer.getBaseNoiseLevelAbsoluteThresholdAsMeasurement();
        final var acceleration4 = new Acceleration(1.0, AccelerationUnit.FEET_PER_SQUARED_SECOND);
        optimizer.getBaseNoiseLevelAbsoluteThresholdAsMeasurement(acceleration4);

        assertEquals(acceleration2, acceleration3);
        assertEquals(acceleration2, acceleration4);
    }

    @Test
    void testGetSetListener() throws LockedException {
        final var optimizer =
                new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer();

        // check default value
        assertNull(optimizer.getListener());

        // set a new value
        optimizer.setListener(this);
        setMseOptimizerTolerance(optimizer.getMseOptimizer());

        // check
        assertSame(this, optimizer.getListener());
    }

    @Test
    void testGetSetProgressDelta() throws LockedException {
        final var optimizer =
                new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer();

        assertEquals(IntervalDetectorThresholdFactorOptimizer.DEFAULT_PROGRESS_DELTA, optimizer.getProgressDelta(),
                0.0);

        // set a new value
        optimizer.setProgressDelta(0.5f);

        // check
        assertEquals(0.5f, optimizer.getProgressDelta(), 0.0f);

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> optimizer.setProgressDelta(-1.0f));
        assertThrows(IllegalArgumentException.class, () -> optimizer.setProgressDelta(2.0f));
    }

    @Test
    void testOptimizeMaCommonAxisWithNoise() throws WrongSizeException, InvalidSourceAndDestinationFrameTypeException,
            LockedException, NotReadyException, IntervalDetectorThresholdFactorOptimizerException,
            InvalidRotationMatrixException, IOException, RotationException {

        final var ba = generateBa();
        final var bg = generateBg();
        final var ma = generateMaCommonAxis();
        final var mg = generateMg();
        final var gg = new Matrix(3, 3);

        final var accelNoiseRootPSD = getAccelNoiseRootPSD();
        final var gyroNoiseRootPSD = getGyroNoiseRootPSD();

        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            timedBodyKinematicsAndMagneticFluxDensities.clear();
            accelerometerGeneratorMeasurements.clear();
            gyroscopeGeneratorMeasurements.clear();
            magnetometerGeneratorMeasurements.clear();

            // generate measurements
            final var randomizer = new UniformRandomizer();

            final var nedFrame = generateFrame();
            final var ecefFrame = NEDtoECEFFrameConverter.convertNEDtoECEFAndReturnNew(nedFrame);

            final var numSequences = EasyGyroscopeCalibrator.MINIMUM_SEQUENCES_COMMON_Z_AXIS;
            final var numMeasurements = KnownGravityNormAccelerometerCalibrator.MINIMUM_MEASUREMENTS_GENERAL;
            final var hardIron = Matrix.newFromArray(generateHardIron(randomizer));
            final var mm = generateSoftIronCommonAxis();
            assertNotNull(mm);
            final var timestamp = new Date(createTimestamp(randomizer));
            final var nedPosition = createPosition(randomizer);
            generateTimedBodyKinematicsAndMagneticFluxDensity(nedFrame, ecefFrame, false, ma,
                    accelNoiseRootPSD, gyroNoiseRootPSD, numSequences, numMeasurements, hardIron, mm, timestamp,
                    nedPosition, MAGNETOMETER_NOISE_STD);

            final var generator = new AccelerometerGyroscopeAndMagnetometerMeasurementsGenerator(generatorListener);

            for (final var timedBodyKinematics : timedBodyKinematicsAndMagneticFluxDensities) {
                assertTrue(generator.process(timedBodyKinematics));
            }

            // As an initial value for gyroscope bias, we can use the average
            // gyroscope values during initialization. A more accurate initial
            // guess for bias could be obtained by using leveling with magnetometer
            // and accelerometer readings (once both magnetometer and accelerometer
            // are calibrated).
            final var initialAvgAngularSpeed = generator.getInitialAvgAngularSpeedTriad();
            final var initialBg = initialAvgAngularSpeed.getValuesAsMatrix();

            if (generator.getStatus() == TriadStaticIntervalDetector.Status.FAILED) {
                continue;
            }

            final var gravity = ECEFGravityEstimator.estimateGravityAndReturnNew(ecefFrame);

            // configure calibrators and data source
            final var initialBa = new Matrix(3, 1);
            final var initialMa = new Matrix(3, 3);
            final var accelerometerCalibrator = new KnownGravityNormAccelerometerCalibrator(gravity.getNorm(),
                    true, initialBa, initialMa);

            final var initialMg = new Matrix(3, 3);
            final var initialGg = new Matrix(3, 3);
            final var gyroscopeCalibrator = new EasyGyroscopeCalibrator();
            gyroscopeCalibrator.setCommonAxisUsed(true);
            gyroscopeCalibrator.setGDependentCrossBiasesEstimated(false);
            gyroscopeCalibrator.setInitialBias(initialBg);
            gyroscopeCalibrator.setInitialMg(initialMg);
            gyroscopeCalibrator.setInitialGg(initialGg);

            final var magnetometerCalibrator = new KnownPositionAndInstantMagnetometerCalibrator();
            magnetometerCalibrator.setPosition(nedPosition);
            magnetometerCalibrator.setCommonAxisUsed(true);
            magnetometerCalibrator.setTime(timestamp);

            // create optimizer
            final var optimizer =
                    new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer(
                            dataSource, accelerometerCalibrator, gyroscopeCalibrator, magnetometerCalibrator);
            optimizer.setListener(this);
            setMseOptimizerTolerance(optimizer.getMseOptimizer());

            reset();
            assertEquals(0, start);
            assertEquals(0, end);
            assertEquals(0.0f, progress, 0.0f);

            final double thresholdFactor;
            try {
                thresholdFactor = optimizer.optimize();
            } catch (final IntervalDetectorThresholdFactorOptimizerException e) {
                // no threshold factor gave a valid calibration for this random data
                continue;
            }

            // check optimization results
            assertEquals(1, start);
            assertEquals(1, end);
            // completion is always notified when optimization succeeds
            assertEquals(1.0f, progress, 0.0f);
            assertEquals(thresholdFactor, optimizer.getOptimalThresholdFactor(), 0.0);
            assertTrue(optimizer.getAccelerometerBaseNoiseLevel() > 0.0);
            final var accelerometerBaseNoiseLevel1 = optimizer.getAccelerometerBaseNoiseLevelAsMeasurement();
            assertEquals(accelerometerBaseNoiseLevel1.getValue().doubleValue(),
                    Math.sqrt(optimizer.getAccelerometerBaseNoiseLevel()), 0.0);
            assertEquals(AccelerationUnit.METERS_PER_SQUARED_SECOND, accelerometerBaseNoiseLevel1.getUnit());
            final var accelerometerBaseNoiseLevel2 = new Acceleration(1.0,
                    AccelerationUnit.FEET_PER_SQUARED_SECOND);
            optimizer.getAccelerometerBaseNoiseLevelAsMeasurement(accelerometerBaseNoiseLevel2);
            assertEquals(accelerometerBaseNoiseLevel1, accelerometerBaseNoiseLevel2);
            assertTrue(optimizer.getGyroscopeBaseNoiseLevelPsd() > 0.0);
            assertTrue(optimizer.getGyroscopeBaseNoiseLevelRootPsd() > 0.0);
            assertEquals(Math.sqrt(optimizer.getGyroscopeBaseNoiseLevelPsd()),
                    optimizer.getGyroscopeBaseNoiseLevelRootPsd(), SMALL_ABSOLUTE_ERROR);
            assertTrue(optimizer.getAccelerometerBaseNoiseLevelPsd() > 0.0);
            assertEquals(optimizer.getAccelerometerBaseNoiseLevelPsd(),
                    Math.pow(optimizer.getAccelerometerBaseNoiseLevelRootPsd(), 2.0), SMALL_ABSOLUTE_ERROR);
            // base noise level is variance based, whereas the root PSD is derived from the std norm. For isotropic
            // noise the variance norm is V = sqrt(3) * sigma^2 and the std norm is S = sqrt(3) * sigma, so S = 3^(1/4) *
            // sqrt(V)
            final var expectedRootPsd = Math.sqrt(Math.sqrt(3.0) * optimizer.getAccelerometerBaseNoiseLevel())
                    * Math.sqrt(optimizer.getTimeInterval());
            assertEquals(expectedRootPsd, optimizer.getAccelerometerBaseNoiseLevelRootPsd(), 0.25 * expectedRootPsd);
            assertTrue(optimizer.getGyroscopeBaseNoiseLevelRootPsd() > 0.0);
            assertEquals(Math.sqrt(optimizer.getAccelerometerBaseNoiseLevelPsd()),
                    optimizer.getAccelerometerBaseNoiseLevelRootPsd(), SMALL_ABSOLUTE_ERROR);
            assertTrue(optimizer.getThreshold() > 0.0);
            final var threshold1 = optimizer.getThresholdAsMeasurement();
            assertEquals(Math.sqrt(optimizer.getThreshold()), threshold1.getValue().doubleValue(), 0.0);
            assertEquals(AccelerationUnit.METERS_PER_SQUARED_SECOND, threshold1.getUnit());
            final var threshold2 = new Acceleration(1.0, AccelerationUnit.FEET_PER_SQUARED_SECOND);
            optimizer.getThresholdAsMeasurement(threshold2);
            assertEquals(threshold1, threshold2);
            assertTrue(optimizer.getEstimatedAccelerometerBiasStandardDeviationNorm() > 0.0);
            assertTrue(optimizer.getEstimatedAccelerometerBiasFxVariance() > 0.0);
            assertTrue(optimizer.getEstimatedAccelerometerBiasFyVariance() > 0.0);
            assertTrue(optimizer.getEstimatedAccelerometerBiasFzVariance() > 0.0);
            assertNotNull(optimizer.getEstimatedAccelerometerBiases());

            final var optimalBa = Matrix.newFromArray(optimizer.getEstimatedAccelerometerBiases());
            final var optimalMa = optimizer.getEstimatedAccelerometerMa();

            assertNotNull(optimalBa);
            assertNotNull(optimalMa);

            if (!ba.equals(optimalBa, VERY_LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            if (!ma.equals(optimalMa, ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(ba.equals(optimalBa, VERY_LARGE_ABSOLUTE_ERROR));
            assertTrue(ma.equals(optimalMa, ABSOLUTE_ERROR));

            assertTrue(optimizer.getEstimatedGyroscopeBiasStandardDeviationNorm() > 0.0);
            assertTrue(optimizer.getEstimatedGyroscopeBiasXVariance() > 0.0);
            assertTrue(optimizer.getEstimatedGyroscopeBiasYVariance() > 0.0);
            assertTrue(optimizer.getEstimatedGyroscopeBiasZVariance() > 0.0);
            assertNotNull(optimizer.getEstimatedGyroscopeBiases());

            final var optimalBg = Matrix.newFromArray(optimizer.getEstimatedGyroscopeBiases());
            final var optimalMg = optimizer.getEstimatedGyroscopeMg();
            final var optimalGg = optimizer.getEstimatedGyroscopeGg();

            assertNotNull(optimalBg);
            assertNotNull(optimalMg);
            assertNotNull(optimalGg);

            if (!bg.equals(optimalBg, LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            if (!mg.equals(optimalMg, VERY_LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            if (!gg.equals(optimalGg, 0.0)) {
                continue;
            }
            assertTrue(bg.equals(optimalBg, LARGE_ABSOLUTE_ERROR));
            assertTrue(mg.equals(optimalMg, VERY_LARGE_ABSOLUTE_ERROR));
            assertTrue(gg.equals(optimalGg, 0.0));

            final var optimalHardIron = Matrix.newFromArray(optimizer.getEstimatedMagnetometerHardIron());
            final var optimalMm = optimizer.getEstimatedMagnetometerMm();

            assertNotNull(optimalHardIron);
            assertNotNull(optimalMm);

            if (!hardIron.equals(optimalHardIron, LARGE_ABSOLUTE_ERROR_MAGNETOMETER)) {
                continue;
            }
            if (!mm.equals(optimalMm, VERY_LARGE_ABSOLUTE_ERROR_MAGNETOMETER)) {
                continue;
            }
            assertTrue(hardIron.equals(optimalHardIron, LARGE_ABSOLUTE_ERROR_MAGNETOMETER));
            assertTrue(mm.equals(optimalMm, VERY_LARGE_ABSOLUTE_ERROR_MAGNETOMETER));

            // generate measurements for calibrator using the estimated threshold factor
            // on generator that optimizes calibration
            accelerometerGeneratorMeasurements.clear();
            gyroscopeGeneratorMeasurements.clear();
            magnetometerGeneratorMeasurements.clear();
            generator.reset();
            generator.setThresholdFactor(thresholdFactor);

            for (final var timedBodyKinematics : timedBodyKinematicsAndMagneticFluxDensities) {
                assertTrue(generator.process(timedBodyKinematics));
            }

            // use generated measurements from a generator that used the optimal threshold factor
            accelerometerCalibrator.setMeasurements(accelerometerGeneratorMeasurements);
            gyroscopeCalibrator.setSequences(gyroscopeGeneratorMeasurements);
            magnetometerCalibrator.setMeasurements(magnetometerGeneratorMeasurements);

            // calibrate
            try {
                accelerometerCalibrator.calibrate();
                gyroscopeCalibrator.calibrate();
                magnetometerCalibrator.calibrate();
            } catch (final CalibrationException e) {
                continue;
            }

            // check calibration result
            final var estimatedBa = accelerometerCalibrator.getEstimatedBiasesAsMatrix();
            final var estimatedMa = accelerometerCalibrator.getEstimatedMa();

            final var estimatedBg = gyroscopeCalibrator.getEstimatedBiasesAsMatrix();
            final var estimatedMg = gyroscopeCalibrator.getEstimatedMg();
            final var estimatedGg = gyroscopeCalibrator.getEstimatedGg();

            final var estimatedHardIron = magnetometerCalibrator.getEstimatedHardIronAsMatrix();
            final var estimatedMm = magnetometerCalibrator.getEstimatedMm();

            if (!ba.equals(estimatedBa, VERY_LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            if (!ma.equals(estimatedMa, ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(ba.equals(estimatedBa, VERY_LARGE_ABSOLUTE_ERROR));
            assertTrue(ma.equals(estimatedMa, ABSOLUTE_ERROR));

            if (!bg.equals(estimatedBg, LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            if (!mg.equals(estimatedMg, VERY_LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            if (!gg.equals(estimatedGg, 0.0)) {
                continue;
            }
            assertTrue(bg.equals(estimatedBg, LARGE_ABSOLUTE_ERROR));
            assertTrue(mg.equals(estimatedMg, VERY_LARGE_ABSOLUTE_ERROR));
            assertTrue(gg.equals(estimatedGg, 0.0));

            if (!hardIron.equals(estimatedHardIron, LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            if (!mm.equals(estimatedMm, VERY_LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(hardIron.equals(estimatedHardIron, LARGE_ABSOLUTE_ERROR));
            assertTrue(mm.equals(estimatedMm, VERY_LARGE_ABSOLUTE_ERROR));

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    @Test
    void testOptimizeWhenEveryEvaluationFailsCalibrationThrows() throws WrongSizeException, InvalidSourceAndDestinationFrameTypeException,
            LockedException, NotReadyException, IntervalDetectorThresholdFactorOptimizerException,
            InvalidRotationMatrixException, IOException, RotationException {

        final var ba = generateBa();
        final var bg = generateBg();
        final var ma = generateMaCommonAxis();
        final var mg = generateMg();
        final var gg = new Matrix(3, 3);

        final var accelNoiseRootPSD = getAccelNoiseRootPSD();
        final var gyroNoiseRootPSD = getGyroNoiseRootPSD();

        for (var t = 0; t < TIMES; t++) {
            timedBodyKinematicsAndMagneticFluxDensities.clear();
            accelerometerGeneratorMeasurements.clear();
            gyroscopeGeneratorMeasurements.clear();
            magnetometerGeneratorMeasurements.clear();

            // generate measurements
            final var randomizer = new UniformRandomizer();

            final var nedFrame = generateFrame();
            final var ecefFrame = NEDtoECEFFrameConverter.convertNEDtoECEFAndReturnNew(nedFrame);

            final var numSequences = EasyGyroscopeCalibrator.MINIMUM_SEQUENCES_COMMON_Z_AXIS;
            final var numMeasurements = KnownGravityNormAccelerometerCalibrator.MINIMUM_MEASUREMENTS_GENERAL;
            final var hardIron = Matrix.newFromArray(generateHardIron(randomizer));
            final var mm = generateSoftIronCommonAxis();
            assertNotNull(mm);
            final var timestamp = new Date(createTimestamp(randomizer));
            final var nedPosition = createPosition(randomizer);
            generateTimedBodyKinematicsAndMagneticFluxDensity(nedFrame, ecefFrame, false, ma,
                    accelNoiseRootPSD, gyroNoiseRootPSD, numSequences, numMeasurements, hardIron, mm, timestamp,
                    nedPosition, MAGNETOMETER_NOISE_STD);

            final var generator = new AccelerometerGyroscopeAndMagnetometerMeasurementsGenerator(generatorListener);

            for (final var timedBodyKinematics : timedBodyKinematicsAndMagneticFluxDensities) {
                assertTrue(generator.process(timedBodyKinematics));
            }

            // As an initial value for gyroscope bias, we can use the average
            // gyroscope values during initialization. A more accurate initial
            // guess for bias could be obtained by using leveling with magnetometer
            // and accelerometer readings (once both magnetometer and accelerometer
            // are calibrated).
            final var initialAvgAngularSpeed = generator.getInitialAvgAngularSpeedTriad();
            final var initialBg = initialAvgAngularSpeed.getValuesAsMatrix();

            if (generator.getStatus() == TriadStaticIntervalDetector.Status.FAILED) {
                continue;
            }

            final var gravity = ECEFGravityEstimator.estimateGravityAndReturnNew(ecefFrame);

            // configure calibrators and data source
            final var initialBa = new Matrix(3, 1);
            final var initialMa = new Matrix(3, 3);
            final var accelerometerCalibrator = new KnownGravityNormAccelerometerCalibrator(gravity.getNorm(),
                    true, initialBa, initialMa);

            final var initialMg = new Matrix(3, 3);
            final var initialGg = new Matrix(3, 3);
            final var gyroscopeCalibrator = new EasyGyroscopeCalibrator();
            gyroscopeCalibrator.setCommonAxisUsed(true);
            gyroscopeCalibrator.setGDependentCrossBiasesEstimated(false);
            gyroscopeCalibrator.setInitialBias(initialBg);
            gyroscopeCalibrator.setInitialMg(initialMg);
            gyroscopeCalibrator.setInitialGg(initialGg);

            final var magnetometerCalibrator = new KnownPositionAndInstantMagnetometerCalibrator();
            magnetometerCalibrator.setPosition(nedPosition);
            magnetometerCalibrator.setCommonAxisUsed(true);
            magnetometerCalibrator.setTime(timestamp);

            // create optimizer
            final var optimizer = new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer(
                            dataSource, accelerometerCalibrator, gyroscopeCalibrator, magnetometerCalibrator) {
                @Override
                protected double evaluateForThresholdFactor(final double thresholdFactor)
                        throws LockedException, CalibrationException, NotReadyException,
                        IntervalDetectorThresholdFactorOptimizerException {
                    throw new CalibrationException();
                }
            };
            optimizer.setListener(this);
            setMseOptimizerTolerance(optimizer.getMseOptimizer());

            reset();
            assertEquals(0, start);
            assertEquals(0, end);
            assertEquals(0.0f, progress, 0.0f);

            // failed calibrations are not valid threshold factors
            assertThrows(IntervalDetectorThresholdFactorOptimizerException.class, optimizer::optimize);
            assertEquals(0.0, optimizer.getOptimalThresholdFactor(), 0.0);
            assertFalse(optimizer.isRunning());
            return;
        }
    }

    @Test
    void testOptimizeWhenEvaluationNotReadyThrows() throws WrongSizeException, InvalidSourceAndDestinationFrameTypeException,
            LockedException, NotReadyException, IntervalDetectorThresholdFactorOptimizerException,
            InvalidRotationMatrixException, IOException, RotationException {

        final var ba = generateBa();
        final var bg = generateBg();
        final var ma = generateMaCommonAxis();
        final var mg = generateMg();
        final var gg = new Matrix(3, 3);

        final var accelNoiseRootPSD = getAccelNoiseRootPSD();
        final var gyroNoiseRootPSD = getGyroNoiseRootPSD();

        for (var t = 0; t < TIMES; t++) {
            timedBodyKinematicsAndMagneticFluxDensities.clear();
            accelerometerGeneratorMeasurements.clear();
            gyroscopeGeneratorMeasurements.clear();
            magnetometerGeneratorMeasurements.clear();

            // generate measurements
            final var randomizer = new UniformRandomizer();

            final var nedFrame = generateFrame();
            final var ecefFrame = NEDtoECEFFrameConverter.convertNEDtoECEFAndReturnNew(nedFrame);

            final var numSequences = EasyGyroscopeCalibrator.MINIMUM_SEQUENCES_COMMON_Z_AXIS;
            final var numMeasurements = KnownGravityNormAccelerometerCalibrator.MINIMUM_MEASUREMENTS_GENERAL;
            final var hardIron = Matrix.newFromArray(generateHardIron(randomizer));
            final var mm = generateSoftIronCommonAxis();
            assertNotNull(mm);
            final var timestamp = new Date(createTimestamp(randomizer));
            final var nedPosition = createPosition(randomizer);
            generateTimedBodyKinematicsAndMagneticFluxDensity(nedFrame, ecefFrame, false, ma,
                    accelNoiseRootPSD, gyroNoiseRootPSD, numSequences, numMeasurements, hardIron, mm, timestamp,
                    nedPosition, MAGNETOMETER_NOISE_STD);

            final var generator = new AccelerometerGyroscopeAndMagnetometerMeasurementsGenerator(generatorListener);

            for (final var timedBodyKinematics : timedBodyKinematicsAndMagneticFluxDensities) {
                assertTrue(generator.process(timedBodyKinematics));
            }

            // As an initial value for gyroscope bias, we can use the average
            // gyroscope values during initialization. A more accurate initial
            // guess for bias could be obtained by using leveling with magnetometer
            // and accelerometer readings (once both magnetometer and accelerometer
            // are calibrated).
            final var initialAvgAngularSpeed = generator.getInitialAvgAngularSpeedTriad();
            final var initialBg = initialAvgAngularSpeed.getValuesAsMatrix();

            if (generator.getStatus() == TriadStaticIntervalDetector.Status.FAILED) {
                continue;
            }

            final var gravity = ECEFGravityEstimator.estimateGravityAndReturnNew(ecefFrame);

            // configure calibrators and data source
            final var initialBa = new Matrix(3, 1);
            final var initialMa = new Matrix(3, 3);
            final var accelerometerCalibrator = new KnownGravityNormAccelerometerCalibrator(gravity.getNorm(),
                    true, initialBa, initialMa);

            final var initialMg = new Matrix(3, 3);
            final var initialGg = new Matrix(3, 3);
            final var gyroscopeCalibrator = new EasyGyroscopeCalibrator();
            gyroscopeCalibrator.setCommonAxisUsed(true);
            gyroscopeCalibrator.setGDependentCrossBiasesEstimated(false);
            gyroscopeCalibrator.setInitialBias(initialBg);
            gyroscopeCalibrator.setInitialMg(initialMg);
            gyroscopeCalibrator.setInitialGg(initialGg);

            final var magnetometerCalibrator = new KnownPositionAndInstantMagnetometerCalibrator();
            magnetometerCalibrator.setPosition(nedPosition);
            magnetometerCalibrator.setCommonAxisUsed(true);
            magnetometerCalibrator.setTime(timestamp);

            // create optimizer
            final var optimizer = new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer(
                            dataSource, accelerometerCalibrator, gyroscopeCalibrator, magnetometerCalibrator) {
                @Override
                protected double evaluateForThresholdFactor(final double thresholdFactor)
                        throws LockedException, CalibrationException, NotReadyException,
                        IntervalDetectorThresholdFactorOptimizerException {
                    throw new NotReadyException();
                }
            };
            optimizer.setListener(this);
            setMseOptimizerTolerance(optimizer.getMseOptimizer());

            reset();
            assertEquals(0, start);
            assertEquals(0, end);
            assertEquals(0.0f, progress, 0.0f);

            // unexpected evaluation errors are not hidden as valid results
            assertThrows(IntervalDetectorThresholdFactorOptimizerException.class, optimizer::optimize);
            assertEquals(0.0, optimizer.getOptimalThresholdFactor(), 0.0);
            assertFalse(optimizer.isRunning());
            return;
        }
    }

    @Test
    void testOptimizeWhenNoThresholdFactorIsValidThrows() throws WrongSizeException, InvalidSourceAndDestinationFrameTypeException,
            LockedException, NotReadyException, IntervalDetectorThresholdFactorOptimizerException,
            InvalidRotationMatrixException, IOException, RotationException {

        final var ba = generateBa();
        final var bg = generateBg();
        final var ma = generateMaCommonAxis();
        final var mg = generateMg();
        final var gg = new Matrix(3, 3);

        final var accelNoiseRootPSD = getAccelNoiseRootPSD();
        final var gyroNoiseRootPSD = getGyroNoiseRootPSD();

        for (var t = 0; t < TIMES; t++) {
            timedBodyKinematicsAndMagneticFluxDensities.clear();
            accelerometerGeneratorMeasurements.clear();
            gyroscopeGeneratorMeasurements.clear();
            magnetometerGeneratorMeasurements.clear();

            // generate measurements
            final var randomizer = new UniformRandomizer();

            final var nedFrame = generateFrame();
            final var ecefFrame = NEDtoECEFFrameConverter.convertNEDtoECEFAndReturnNew(nedFrame);

            final var numSequences = EasyGyroscopeCalibrator.MINIMUM_SEQUENCES_COMMON_Z_AXIS;
            final var numMeasurements = KnownGravityNormAccelerometerCalibrator.MINIMUM_MEASUREMENTS_GENERAL;
            final var hardIron = Matrix.newFromArray(generateHardIron(randomizer));
            final var mm = generateSoftIronCommonAxis();
            assertNotNull(mm);
            final var timestamp = new Date(createTimestamp(randomizer));
            final var nedPosition = createPosition(randomizer);
            generateTimedBodyKinematicsAndMagneticFluxDensity(nedFrame, ecefFrame, false, ma,
                    accelNoiseRootPSD, gyroNoiseRootPSD, numSequences, numMeasurements, hardIron, mm, timestamp,
                    nedPosition, MAGNETOMETER_NOISE_STD);

            final var generator = new AccelerometerGyroscopeAndMagnetometerMeasurementsGenerator(generatorListener);

            for (final var timedBodyKinematics : timedBodyKinematicsAndMagneticFluxDensities) {
                assertTrue(generator.process(timedBodyKinematics));
            }

            // As an initial value for gyroscope bias, we can use the average
            // gyroscope values during initialization. A more accurate initial
            // guess for bias could be obtained by using leveling with magnetometer
            // and accelerometer readings (once both magnetometer and accelerometer
            // are calibrated).
            final var initialAvgAngularSpeed = generator.getInitialAvgAngularSpeedTriad();
            final var initialBg = initialAvgAngularSpeed.getValuesAsMatrix();

            if (generator.getStatus() == TriadStaticIntervalDetector.Status.FAILED) {
                continue;
            }

            final var gravity = ECEFGravityEstimator.estimateGravityAndReturnNew(ecefFrame);

            // configure calibrators and data source
            final var initialBa = new Matrix(3, 1);
            final var initialMa = new Matrix(3, 3);
            final var accelerometerCalibrator = new KnownGravityNormAccelerometerCalibrator(gravity.getNorm(),
                    true, initialBa, initialMa);

            final var initialMg = new Matrix(3, 3);
            final var initialGg = new Matrix(3, 3);
            final var gyroscopeCalibrator = new EasyGyroscopeCalibrator();
            gyroscopeCalibrator.setCommonAxisUsed(true);
            gyroscopeCalibrator.setGDependentCrossBiasesEstimated(false);
            gyroscopeCalibrator.setInitialBias(initialBg);
            gyroscopeCalibrator.setInitialMg(initialMg);
            gyroscopeCalibrator.setInitialGg(initialGg);

            final var magnetometerCalibrator = new KnownPositionAndInstantMagnetometerCalibrator();
            magnetometerCalibrator.setPosition(nedPosition);
            magnetometerCalibrator.setCommonAxisUsed(true);
            magnetometerCalibrator.setTime(timestamp);

            // create optimizer
            final var optimizer =
                    new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer(
                            dataSource, accelerometerCalibrator, gyroscopeCalibrator, magnetometerCalibrator);
            optimizer.setListener(this);
            setMseOptimizerTolerance(optimizer.getMseOptimizer());

            reset();
            assertEquals(0, start);
            assertEquals(0, end);
            assertEquals(0.0f, progress, 0.0f);

            // too little data makes interval detection fail for every threshold factor
            timedBodyKinematicsAndMagneticFluxDensities.clear();
            assertThrows(IntervalDetectorThresholdFactorOptimizerException.class, optimizer::optimize);
            assertEquals(0.0, optimizer.getOptimalThresholdFactor(), 0.0);
            assertEquals(0.0, optimizer.getThreshold(), 0.0);
            assertFalse(optimizer.isRunning());
            return;
        }
    }

    /**
     * Checks that the bracket of the MSE optimizer always equals the minimum, centre and maximum of
     * the current threshold factor range, even when the range is changed after construction, and that
     * optimization fails when no threshold factor produces a valid result.
     *
     * @throws Exception if any unexpected error occurs.
     */
    @Test
    void optimize_whenRangeChanged_updatesBracketToRange() throws Exception {
        final var mseOptimizer = spy(new BrentSingleOptimizer());
        final var optimizer = new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer(mseOptimizer);
        optimizer.setDataSource(mock(AccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizerDataSource.class));
        optimizer.setAccelerometerCalibrator(new KnownGravityNormAccelerometerCalibrator());
        optimizer.setGyroscopeCalibrator(new EasyGyroscopeCalibrator());
        optimizer.setMagnetometerCalibrator(new KnownPositionAndInstantMagnetometerCalibrator());
        assertTrue(optimizer.isReady());

        // default range
        verify(mseOptimizer).setBracket(optimizer.getMinThresholdFactor(),
                0.5 * (optimizer.getMinThresholdFactor() + optimizer.getMaxThresholdFactor()),
                optimizer.getMaxThresholdFactor());

        // an empty data source produces no valid result for any threshold factor
        optimizer.setThresholdFactorRange(FIRST_RANGE_MIN, FIRST_RANGE_MAX);
        assertThrows(IntervalDetectorThresholdFactorOptimizerException.class, optimizer::optimize);
        verify(mseOptimizer).setBracket(FIRST_RANGE_MIN, 0.5 * (FIRST_RANGE_MIN + FIRST_RANGE_MAX), FIRST_RANGE_MAX);
        assertEquals(0.0, optimizer.getOptimalThresholdFactor(), 0.0);

        // second range change
        optimizer.setThresholdFactorRange(SECOND_RANGE_MIN, SECOND_RANGE_MAX);
        assertThrows(IntervalDetectorThresholdFactorOptimizerException.class, optimizer::optimize);
        verify(mseOptimizer).setBracket(SECOND_RANGE_MIN, 0.5 * (SECOND_RANGE_MIN + SECOND_RANGE_MAX),
                SECOND_RANGE_MAX);
        assertEquals(0.0, optimizer.getOptimalThresholdFactor(), 0.0);
    }

    /**
     * Checks that, when the threshold factor range is changed after construction, the optimized
     * threshold factor is within the new range.
     */
    @Test
    void optimize_whenNonDefaultRange_returnsThresholdFactorInsideRange() throws WrongSizeException, InvalidSourceAndDestinationFrameTypeException,
            LockedException, NotReadyException, IntervalDetectorThresholdFactorOptimizerException,
            InvalidRotationMatrixException, IOException, RotationException {

        final var ba = generateBa();
        final var bg = generateBg();
        final var ma = generateMaCommonAxis();
        final var mg = generateMg();
        final var gg = new Matrix(3, 3);

        final var accelNoiseRootPSD = getAccelNoiseRootPSD();
        final var gyroNoiseRootPSD = getGyroNoiseRootPSD();

        for (var t = 0; t < TIMES; t++) {
            timedBodyKinematicsAndMagneticFluxDensities.clear();
            accelerometerGeneratorMeasurements.clear();
            gyroscopeGeneratorMeasurements.clear();
            magnetometerGeneratorMeasurements.clear();

            // generate measurements
            final var randomizer = new UniformRandomizer();

            final var nedFrame = generateFrame();
            final var ecefFrame = NEDtoECEFFrameConverter.convertNEDtoECEFAndReturnNew(nedFrame);

            final var numSequences = EasyGyroscopeCalibrator.MINIMUM_SEQUENCES_COMMON_Z_AXIS;
            final var numMeasurements = KnownGravityNormAccelerometerCalibrator.MINIMUM_MEASUREMENTS_GENERAL;
            final var hardIron = Matrix.newFromArray(generateHardIron(randomizer));
            final var mm = generateSoftIronCommonAxis();
            assertNotNull(mm);
            final var timestamp = new Date(createTimestamp(randomizer));
            final var nedPosition = createPosition(randomizer);
            generateTimedBodyKinematicsAndMagneticFluxDensity(nedFrame, ecefFrame, false, ma,
                    accelNoiseRootPSD, gyroNoiseRootPSD, numSequences, numMeasurements, hardIron, mm, timestamp,
                    nedPosition, MAGNETOMETER_NOISE_STD);

            final var generator = new AccelerometerGyroscopeAndMagnetometerMeasurementsGenerator(generatorListener);

            for (final var timedBodyKinematics : timedBodyKinematicsAndMagneticFluxDensities) {
                assertTrue(generator.process(timedBodyKinematics));
            }

            // As an initial value for gyroscope bias, we can use the average
            // gyroscope values during initialization. A more accurate initial
            // guess for bias could be obtained by using leveling with magnetometer
            // and accelerometer readings (once both magnetometer and accelerometer
            // are calibrated).
            final var initialAvgAngularSpeed = generator.getInitialAvgAngularSpeedTriad();
            final var initialBg = initialAvgAngularSpeed.getValuesAsMatrix();

            if (generator.getStatus() == TriadStaticIntervalDetector.Status.FAILED) {
                continue;
            }

            final var gravity = ECEFGravityEstimator.estimateGravityAndReturnNew(ecefFrame);

            // configure calibrators and data source
            final var initialBa = new Matrix(3, 1);
            final var initialMa = new Matrix(3, 3);
            final var accelerometerCalibrator = new KnownGravityNormAccelerometerCalibrator(gravity.getNorm(),
                    true, initialBa, initialMa);

            final var initialMg = new Matrix(3, 3);
            final var initialGg = new Matrix(3, 3);
            final var gyroscopeCalibrator = new EasyGyroscopeCalibrator();
            gyroscopeCalibrator.setCommonAxisUsed(true);
            gyroscopeCalibrator.setGDependentCrossBiasesEstimated(false);
            gyroscopeCalibrator.setInitialBias(initialBg);
            gyroscopeCalibrator.setInitialMg(initialMg);
            gyroscopeCalibrator.setInitialGg(initialGg);

            final var magnetometerCalibrator = new KnownPositionAndInstantMagnetometerCalibrator();
            magnetometerCalibrator.setPosition(nedPosition);
            magnetometerCalibrator.setCommonAxisUsed(true);
            magnetometerCalibrator.setTime(timestamp);

            // create optimizer
            final var optimizer =
                    new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer(
                            dataSource, accelerometerCalibrator, gyroscopeCalibrator, magnetometerCalibrator);
            optimizer.setListener(this);
            setMseOptimizerTolerance(optimizer.getMseOptimizer());
            optimizer.setThresholdFactorRange(RANGE_MIN, RANGE_MAX);

            reset();
            assertEquals(0, start);
            assertEquals(0, end);
            assertEquals(0.0f, progress, 0.0f);

            final var thresholdFactor = optimizer.optimize();
            assertTrue(thresholdFactor >= RANGE_MIN && thresholdFactor <= RANGE_MAX,
                    "threshold factor " + thresholdFactor);
            assertEquals(thresholdFactor, optimizer.getOptimalThresholdFactor(), 0.0);
            return;
        }
    }

    @Test
    void testOptimizeAfterSuccessfulRunWithFailingDataThrowsAndResetsResults() throws WrongSizeException, InvalidSourceAndDestinationFrameTypeException,
            LockedException, NotReadyException, IntervalDetectorThresholdFactorOptimizerException,
            InvalidRotationMatrixException, IOException, RotationException {

        final var ba = generateBa();
        final var bg = generateBg();
        final var ma = generateMaCommonAxis();
        final var mg = generateMg();
        final var gg = new Matrix(3, 3);

        final var accelNoiseRootPSD = getAccelNoiseRootPSD();
        final var gyroNoiseRootPSD = getGyroNoiseRootPSD();

        for (var t = 0; t < TIMES; t++) {
            timedBodyKinematicsAndMagneticFluxDensities.clear();
            accelerometerGeneratorMeasurements.clear();
            gyroscopeGeneratorMeasurements.clear();
            magnetometerGeneratorMeasurements.clear();

            // generate measurements
            final var randomizer = new UniformRandomizer();

            final var nedFrame = generateFrame();
            final var ecefFrame = NEDtoECEFFrameConverter.convertNEDtoECEFAndReturnNew(nedFrame);

            final var numSequences = EasyGyroscopeCalibrator.MINIMUM_SEQUENCES_COMMON_Z_AXIS;
            final var numMeasurements = KnownGravityNormAccelerometerCalibrator.MINIMUM_MEASUREMENTS_GENERAL;
            final var hardIron = Matrix.newFromArray(generateHardIron(randomizer));
            final var mm = generateSoftIronCommonAxis();
            assertNotNull(mm);
            final var timestamp = new Date(createTimestamp(randomizer));
            final var nedPosition = createPosition(randomizer);
            generateTimedBodyKinematicsAndMagneticFluxDensity(nedFrame, ecefFrame, false, ma,
                    accelNoiseRootPSD, gyroNoiseRootPSD, numSequences, numMeasurements, hardIron, mm, timestamp,
                    nedPosition, MAGNETOMETER_NOISE_STD);

            final var generator = new AccelerometerGyroscopeAndMagnetometerMeasurementsGenerator(generatorListener);

            for (final var timedBodyKinematics : timedBodyKinematicsAndMagneticFluxDensities) {
                assertTrue(generator.process(timedBodyKinematics));
            }

            // As an initial value for gyroscope bias, we can use the average
            // gyroscope values during initialization. A more accurate initial
            // guess for bias could be obtained by using leveling with magnetometer
            // and accelerometer readings (once both magnetometer and accelerometer
            // are calibrated).
            final var initialAvgAngularSpeed = generator.getInitialAvgAngularSpeedTriad();
            final var initialBg = initialAvgAngularSpeed.getValuesAsMatrix();

            if (generator.getStatus() == TriadStaticIntervalDetector.Status.FAILED) {
                continue;
            }

            final var gravity = ECEFGravityEstimator.estimateGravityAndReturnNew(ecefFrame);

            // configure calibrators and data source
            final var initialBa = new Matrix(3, 1);
            final var initialMa = new Matrix(3, 3);
            final var accelerometerCalibrator = new KnownGravityNormAccelerometerCalibrator(gravity.getNorm(),
                    true, initialBa, initialMa);

            final var initialMg = new Matrix(3, 3);
            final var initialGg = new Matrix(3, 3);
            final var gyroscopeCalibrator = new EasyGyroscopeCalibrator();
            gyroscopeCalibrator.setCommonAxisUsed(true);
            gyroscopeCalibrator.setGDependentCrossBiasesEstimated(false);
            gyroscopeCalibrator.setInitialBias(initialBg);
            gyroscopeCalibrator.setInitialMg(initialMg);
            gyroscopeCalibrator.setInitialGg(initialGg);

            final var magnetometerCalibrator = new KnownPositionAndInstantMagnetometerCalibrator();
            magnetometerCalibrator.setPosition(nedPosition);
            magnetometerCalibrator.setCommonAxisUsed(true);
            magnetometerCalibrator.setTime(timestamp);

            // create optimizer
            final var optimizer =
                    new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer(
                            dataSource, accelerometerCalibrator, gyroscopeCalibrator, magnetometerCalibrator);
            optimizer.setListener(this);
            setMseOptimizerTolerance(optimizer.getMseOptimizer());

            reset();
            assertEquals(0, start);
            assertEquals(0, end);
            assertEquals(0.0f, progress, 0.0f);

            optimizer.optimize();
            assertTrue(optimizer.getThreshold() > 0.0);

            // progress listener of this test only supports a single run
            optimizer.setListener(null);

            // too little data makes interval detection fail for every threshold factor
            timedBodyKinematicsAndMagneticFluxDensities.clear();
            assertThrows(IntervalDetectorThresholdFactorOptimizerException.class, optimizer::optimize);
            assertEquals(0.0, optimizer.getOptimalThresholdFactor(), 0.0);
            assertEquals(0.0, optimizer.getThreshold(), 0.0);
            return;
        }
    }

    @Test
    void testOptimizeKnownBiasGyroscopeCalibratorKeepsCalibratorBias() throws WrongSizeException,
            InvalidSourceAndDestinationFrameTypeException, LockedException, NotReadyException,
            InvalidRotationMatrixException, IOException, RotationException {

        final var ba = generateBa();
        final var bg = generateBg();
        final var ma = generateMaGeneral();
        final var mg = generateMg();
        final var gg = new Matrix(3, 3);

        final var gyroNoiseRootPSD = 0.0;

        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            timedBodyKinematicsAndMagneticFluxDensities.clear();
            accelerometerGeneratorMeasurements.clear();
            gyroscopeGeneratorMeasurements.clear();
            magnetometerGeneratorMeasurements.clear();

            // generate measurements
            final var randomizer = new UniformRandomizer();

            final var nedFrame = generateFrame();
            final var ecefFrame = NEDtoECEFFrameConverter.convertNEDtoECEFAndReturnNew(nedFrame);

            final var numSequences = EasyGyroscopeCalibrator.MINIMUM_SEQUENCES_COMMON_Z_AXIS;
            final var numMeasurements = KnownGravityNormAccelerometerCalibrator.MINIMUM_MEASUREMENTS_GENERAL;
            final var hardIron = Matrix.newFromArray(generateHardIron(randomizer));
            final var mm = generateSoftIronGeneral();
            assertNotNull(mm);
            final var timestamp = new Date(createTimestamp(randomizer));
            NEDPosition nedPosition = createPosition(randomizer);
            generateTimedBodyKinematicsAndMagneticFluxDensity(nedFrame, ecefFrame, false, ma,
                    SMALL_ROOT_PSD, gyroNoiseRootPSD, numSequences, numMeasurements, hardIron, mm, timestamp,
                    nedPosition, SMALL_MAGNETOMETER_NOISE_STD);

            final var generator = new AccelerometerGyroscopeAndMagnetometerMeasurementsGenerator(generatorListener);

            for (final var timedBodyKinematics : timedBodyKinematicsAndMagneticFluxDensities) {
                assertTrue(generator.process(timedBodyKinematics));
            }

            if (generator.getStatus() == TriadStaticIntervalDetector.Status.FAILED) {
                continue;
            }

            final var gravity = ECEFGravityEstimator.estimateGravityAndReturnNew(ecefFrame);

            // configure calibrators and data source
            final var initialBa = new Matrix(3, 1);
            final var initialMa = new Matrix(3, 3);
            final var accelerometerCalibrator = new KnownGravityNormAccelerometerCalibrator(gravity.getNorm(),
                    false, initialBa, initialMa);

            final var initialMg = new Matrix(3, 3);
            final var initialGg = new Matrix(3, 3);
            final var gyroscopeCalibrator = new KnownBiasEasyGyroscopeCalibrator();
            gyroscopeCalibrator.setCommonAxisUsed(true);
            gyroscopeCalibrator.setGDependentCrossBiasesEstimated(false);
            gyroscopeCalibrator.setBias(bg.getBuffer());
            gyroscopeCalibrator.setInitialMg(initialMg);
            gyroscopeCalibrator.setInitialGg(initialGg);

            final var magnetometerCalibrator = new KnownPositionAndInstantMagnetometerCalibrator();
            magnetometerCalibrator.setPosition(nedPosition);
            magnetometerCalibrator.setCommonAxisUsed(false);
            magnetometerCalibrator.setTime(timestamp);

            // create optimizer
            final var optimizer =
                    new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer(
                            dataSource, accelerometerCalibrator, gyroscopeCalibrator, magnetometerCalibrator);
            optimizer.setListener(this);
            optimizer.setInitialGyroscopeBiasUsed(false);
            setMseOptimizerTolerance(optimizer.getMseOptimizer());

            reset();
            assertEquals(0, start);
            assertEquals(0, end);
            assertEquals(0.0f, progress, 0.0f);

            final double thresholdFactor;
            try {
                thresholdFactor = optimizer.optimize();
            } catch (final IntervalDetectorThresholdFactorOptimizerException e) {
                continue;
            }

            final var estimatedBiases = optimizer.getEstimatedGyroscopeBiases();
            assertNotNull(estimatedBiases);
            assertArrayEquals(bg.getBuffer(), estimatedBiases, 0.0);

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    @Test
    void testOptimizeGeneralNoGDependentCrossBiasesWithSmallNoise() throws WrongSizeException,
            InvalidSourceAndDestinationFrameTypeException, LockedException, NotReadyException,
            InvalidRotationMatrixException, IOException, RotationException {

        final var ba = generateBa();
        final var bg = generateBg();
        final var ma = generateMaGeneral();
        final var mg = generateMg();
        final var gg = new Matrix(3, 3);

        final var gyroNoiseRootPSD = 0.0;

        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            timedBodyKinematicsAndMagneticFluxDensities.clear();
            accelerometerGeneratorMeasurements.clear();
            gyroscopeGeneratorMeasurements.clear();
            magnetometerGeneratorMeasurements.clear();

            // generate measurements
            final var randomizer = new UniformRandomizer();

            final var nedFrame = generateFrame();
            final var ecefFrame = NEDtoECEFFrameConverter.convertNEDtoECEFAndReturnNew(nedFrame);

            final var numSequences = EasyGyroscopeCalibrator.MINIMUM_SEQUENCES_COMMON_Z_AXIS;
            final var numMeasurements = KnownGravityNormAccelerometerCalibrator.MINIMUM_MEASUREMENTS_GENERAL;
            final var hardIron = Matrix.newFromArray(generateHardIron(randomizer));
            final var mm = generateSoftIronGeneral();
            assertNotNull(mm);
            final var timestamp = new Date(createTimestamp(randomizer));
            NEDPosition nedPosition = createPosition(randomizer);
            generateTimedBodyKinematicsAndMagneticFluxDensity(nedFrame, ecefFrame, false, ma,
                    SMALL_ROOT_PSD, gyroNoiseRootPSD, numSequences, numMeasurements, hardIron, mm, timestamp,
                    nedPosition, SMALL_MAGNETOMETER_NOISE_STD);

            final var generator = new AccelerometerGyroscopeAndMagnetometerMeasurementsGenerator(generatorListener);

            for (final var timedBodyKinematics : timedBodyKinematicsAndMagneticFluxDensities) {
                assertTrue(generator.process(timedBodyKinematics));
            }

            // As an initial value for gyroscope bias, we can use the average
            // gyroscope values during initialization. A more accurate initial
            // guess for bias could be obtained by using leveling with magnetometer
            // and accelerometer readings (once both magnetometer and accelerometer
            // are calibrated).
            final var initialAvgAngularSpeed = generator.getInitialAvgAngularSpeedTriad();
            final var initialBg = initialAvgAngularSpeed.getValuesAsMatrix();

            if (generator.getStatus() == TriadStaticIntervalDetector.Status.FAILED) {
                continue;
            }

            final var gravity = ECEFGravityEstimator.estimateGravityAndReturnNew(ecefFrame);

            // configure calibrators and data source
            final var initialBa = new Matrix(3, 1);
            final var initialMa = new Matrix(3, 3);
            final var accelerometerCalibrator = new KnownGravityNormAccelerometerCalibrator(gravity.getNorm(),
                    false, initialBa, initialMa);

            final var initialMg = new Matrix(3, 3);
            final var initialGg = new Matrix(3, 3);
            final var gyroscopeCalibrator = new EasyGyroscopeCalibrator();
            gyroscopeCalibrator.setCommonAxisUsed(true);
            gyroscopeCalibrator.setGDependentCrossBiasesEstimated(false);
            gyroscopeCalibrator.setInitialBias(initialBg);
            gyroscopeCalibrator.setInitialMg(initialMg);
            gyroscopeCalibrator.setInitialGg(initialGg);

            final var magnetometerCalibrator = new KnownPositionAndInstantMagnetometerCalibrator();
            magnetometerCalibrator.setPosition(nedPosition);
            magnetometerCalibrator.setCommonAxisUsed(false);
            magnetometerCalibrator.setTime(timestamp);

            // create optimizer
            final var optimizer =
                    new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer(
                            dataSource, accelerometerCalibrator, gyroscopeCalibrator, magnetometerCalibrator);
            optimizer.setListener(this);
            setMseOptimizerTolerance(optimizer.getMseOptimizer());

            reset();
            assertEquals(0, start);
            assertEquals(0, end);
            assertEquals(0.0f, progress, 0.0f);

            final double thresholdFactor;
            try {
                thresholdFactor = optimizer.optimize();
            } catch (final IntervalDetectorThresholdFactorOptimizerException e) {
                continue;
            }

            // check optimization results
            assertEquals(1, start);
            assertEquals(1, end);
            // completion is always notified when optimization succeeds
            assertEquals(1.0f, progress, 0.0f);
            assertEquals(thresholdFactor, optimizer.getOptimalThresholdFactor(), 0.0);
            assertTrue(optimizer.getAccelerometerBaseNoiseLevel() > 0.0);
            final var accelerometerBaseNoiseLevel1 = optimizer.getAccelerometerBaseNoiseLevelAsMeasurement();
            assertEquals(accelerometerBaseNoiseLevel1.getValue().doubleValue(),
                    Math.sqrt(optimizer.getAccelerometerBaseNoiseLevel()), 0.0);
            assertEquals(AccelerationUnit.METERS_PER_SQUARED_SECOND, accelerometerBaseNoiseLevel1.getUnit());
            final var accelerometerBaseNoiseLevel2 = new Acceleration(1.0,
                    AccelerationUnit.FEET_PER_SQUARED_SECOND);
            optimizer.getAccelerometerBaseNoiseLevelAsMeasurement(accelerometerBaseNoiseLevel2);
            assertEquals(accelerometerBaseNoiseLevel1, accelerometerBaseNoiseLevel2);
            assertTrue(optimizer.getGyroscopeBaseNoiseLevelPsd() > 0.0);
            assertTrue(optimizer.getGyroscopeBaseNoiseLevelRootPsd() > 0.0);
            assertEquals(Math.sqrt(optimizer.getGyroscopeBaseNoiseLevelPsd()),
                    optimizer.getGyroscopeBaseNoiseLevelRootPsd(), SMALL_ABSOLUTE_ERROR);
            assertTrue(optimizer.getAccelerometerBaseNoiseLevelPsd() > 0.0);
            assertEquals(optimizer.getAccelerometerBaseNoiseLevelPsd(),
                    Math.pow(optimizer.getAccelerometerBaseNoiseLevelRootPsd(), 2.0), SMALL_ABSOLUTE_ERROR);
            // base noise level is variance based, whereas the root PSD is derived from the std norm. For isotropic
            // noise the variance norm is V = sqrt(3) * sigma^2 and the std norm is S = sqrt(3) * sigma, so S = 3^(1/4) *
            // sqrt(V)
            final var expectedRootPsd = Math.sqrt(Math.sqrt(3.0) * optimizer.getAccelerometerBaseNoiseLevel())
                    * Math.sqrt(optimizer.getTimeInterval());
            assertEquals(expectedRootPsd, optimizer.getAccelerometerBaseNoiseLevelRootPsd(), 0.25 * expectedRootPsd);
            assertTrue(optimizer.getGyroscopeBaseNoiseLevelRootPsd() > 0.0);
            assertEquals(Math.sqrt(optimizer.getAccelerometerBaseNoiseLevelPsd()),
                    optimizer.getAccelerometerBaseNoiseLevelRootPsd(), SMALL_ABSOLUTE_ERROR);
            assertTrue(optimizer.getThreshold() > 0.0);
            final var threshold1 = optimizer.getThresholdAsMeasurement();
            assertEquals(Math.sqrt(optimizer.getThreshold()), threshold1.getValue().doubleValue(), 0.0);
            assertEquals(AccelerationUnit.METERS_PER_SQUARED_SECOND, threshold1.getUnit());
            final var threshold2 = new Acceleration(1.0, AccelerationUnit.FEET_PER_SQUARED_SECOND);
            optimizer.getThresholdAsMeasurement(threshold2);
            assertEquals(threshold1, threshold2);
            assertTrue(optimizer.getEstimatedAccelerometerBiasStandardDeviationNorm() > 0.0);
            assertTrue(optimizer.getEstimatedAccelerometerBiasFxVariance() > 0.0);
            assertTrue(optimizer.getEstimatedAccelerometerBiasFyVariance() > 0.0);
            assertTrue(optimizer.getEstimatedAccelerometerBiasFzVariance() > 0.0);
            assertNotNull(optimizer.getEstimatedAccelerometerBiases());

            final var optimalBa = Matrix.newFromArray(optimizer.getEstimatedAccelerometerBiases());
            final var optimalMa = optimizer.getEstimatedAccelerometerMa();

            assertNotNull(optimalBa);
            assertNotNull(optimalMa);

            if (!ba.equals(optimalBa, VERY_LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            if (!ma.equals(optimalMa, ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(ba.equals(optimalBa, VERY_LARGE_ABSOLUTE_ERROR));
            assertTrue(ma.equals(optimalMa, ABSOLUTE_ERROR));

            assertTrue(optimizer.getEstimatedGyroscopeBiasStandardDeviationNorm() > 0.0);
            assertTrue(optimizer.getEstimatedGyroscopeBiasXVariance() > 0.0);
            assertTrue(optimizer.getEstimatedGyroscopeBiasYVariance() > 0.0);
            assertTrue(optimizer.getEstimatedGyroscopeBiasZVariance() > 0.0);
            assertNotNull(optimizer.getEstimatedGyroscopeBiases());

            final var optimalBg = Matrix.newFromArray(optimizer.getEstimatedGyroscopeBiases());
            final var optimalMg = optimizer.getEstimatedGyroscopeMg();
            final var optimalGg = optimizer.getEstimatedGyroscopeGg();

            assertNotNull(optimalBg);
            assertNotNull(optimalMg);
            assertNotNull(optimalGg);

            if (!bg.equals(optimalBg, LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            if (!mg.equals(optimalMg, VERY_LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            if (!gg.equals(optimalGg, 0.0)) {
                continue;
            }
            assertTrue(bg.equals(optimalBg, LARGE_ABSOLUTE_ERROR));
            assertTrue(mg.equals(optimalMg, VERY_LARGE_ABSOLUTE_ERROR));
            assertTrue(gg.equals(optimalGg, 0.0));

            final var optimalHardIron = Matrix.newFromArray(optimizer.getEstimatedMagnetometerHardIron());
            final var optimalMm = optimizer.getEstimatedMagnetometerMm();

            assertNotNull(optimalHardIron);
            assertNotNull(optimalMm);

            if (!hardIron.equals(optimalHardIron, LARGE_ABSOLUTE_ERROR_MAGNETOMETER)) {
                continue;
            }
            if (!softIronEqualsUpToRotation(mm, optimalMm, VERY_LARGE_ABSOLUTE_ERROR_MAGNETOMETER)) {
                continue;
            }
            assertTrue(hardIron.equals(optimalHardIron, LARGE_ABSOLUTE_ERROR_MAGNETOMETER));
            assertTrue(softIronEqualsUpToRotation(mm, optimalMm, VERY_LARGE_ABSOLUTE_ERROR_MAGNETOMETER));

            // generate measurements for calibrator using the estimated threshold factor
            // on generator that optimizes calibration
            accelerometerGeneratorMeasurements.clear();
            gyroscopeGeneratorMeasurements.clear();
            magnetometerGeneratorMeasurements.clear();
            generator.reset();
            generator.setThresholdFactor(thresholdFactor);

            for (final var timedBodyKinematics : timedBodyKinematicsAndMagneticFluxDensities) {
                assertTrue(generator.process(timedBodyKinematics));
            }

            // use generated measurements from a generator that used the optimal threshold factor
            accelerometerCalibrator.setMeasurements(accelerometerGeneratorMeasurements);
            gyroscopeCalibrator.setSequences(gyroscopeGeneratorMeasurements);
            magnetometerCalibrator.setMeasurements(magnetometerGeneratorMeasurements);

            // calibrate
            try {
                accelerometerCalibrator.calibrate();
                gyroscopeCalibrator.calibrate();
                magnetometerCalibrator.calibrate();
            } catch (final CalibrationException e) {
                continue;
            }

            // check calibration result
            final var estimatedBa = accelerometerCalibrator.getEstimatedBiasesAsMatrix();
            final var estimatedMa = accelerometerCalibrator.getEstimatedMa();

            final var estimatedBg = gyroscopeCalibrator.getEstimatedBiasesAsMatrix();
            final var estimatedMg = gyroscopeCalibrator.getEstimatedMg();
            final var estimatedGg = gyroscopeCalibrator.getEstimatedGg();

            final var estimatedHardIron = magnetometerCalibrator.getEstimatedHardIronAsMatrix();
            final var estimatedMm = magnetometerCalibrator.getEstimatedMm();

            if (!ba.equals(estimatedBa, VERY_LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            if (!ma.equals(estimatedMa, ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(ba.equals(estimatedBa, VERY_LARGE_ABSOLUTE_ERROR));
            assertTrue(ma.equals(estimatedMa, ABSOLUTE_ERROR));

            if (!bg.equals(estimatedBg, LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            if (!mg.equals(estimatedMg, VERY_LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            if (!gg.equals(estimatedGg, 0.0)) {
                continue;
            }
            assertTrue(bg.equals(estimatedBg, LARGE_ABSOLUTE_ERROR));
            assertTrue(mg.equals(estimatedMg, VERY_LARGE_ABSOLUTE_ERROR));
            assertTrue(gg.equals(estimatedGg, 0.0));

            if (!hardIron.equals(estimatedHardIron, ABSOLUTE_ERROR_MAGNETOMETER)) {
                continue;
            }
            if (!softIronEqualsUpToRotation(mm, estimatedMm, LARGE_ABSOLUTE_ERROR_MAGNETOMETER)) {
                continue;
            }
            assertTrue(hardIron.equals(estimatedHardIron, ABSOLUTE_ERROR_MAGNETOMETER));
            assertTrue(softIronEqualsUpToRotation(mm, estimatedMm, LARGE_ABSOLUTE_ERROR_MAGNETOMETER));

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    @Test
    void testOptimizeCommonAxisNoGDependentCrossBiasesWithSmallNoise() throws WrongSizeException,
            InvalidSourceAndDestinationFrameTypeException, LockedException, NotReadyException,
            InvalidRotationMatrixException, IOException, RotationException {

        final var ba = generateBa();
        final var bg = generateBg();
        final var ma = generateMaCommonAxis();
        final var mg = generateMg();
        final var gg = new Matrix(3, 3);

        final var gyroNoiseRootPSD = 0.0;

        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            timedBodyKinematicsAndMagneticFluxDensities.clear();
            accelerometerGeneratorMeasurements.clear();
            gyroscopeGeneratorMeasurements.clear();
            magnetometerGeneratorMeasurements.clear();

            // generate measurements
            final var randomizer = new UniformRandomizer();

            final var nedFrame = generateFrame();
            final var ecefFrame = NEDtoECEFFrameConverter.convertNEDtoECEFAndReturnNew(nedFrame);

            final var numSequences = EasyGyroscopeCalibrator.MINIMUM_SEQUENCES_COMMON_Z_AXIS;
            final var numMeasurements = KnownGravityNormAccelerometerCalibrator.MINIMUM_MEASUREMENTS_GENERAL;
            final var hardIron = Matrix.newFromArray(generateHardIron(randomizer));
            final var mm = generateSoftIronCommonAxis();
            assertNotNull(mm);
            final var timestamp = new Date(createTimestamp(randomizer));
            final var nedPosition = createPosition(randomizer);
            generateTimedBodyKinematicsAndMagneticFluxDensity(nedFrame, ecefFrame, false, ma,
                    SMALL_ROOT_PSD, gyroNoiseRootPSD, numSequences, numMeasurements, hardIron, mm, timestamp,
                    nedPosition, SMALL_MAGNETOMETER_NOISE_STD);

            final var generator = new AccelerometerGyroscopeAndMagnetometerMeasurementsGenerator(generatorListener);

            for (final var timedBodyKinematics : timedBodyKinematicsAndMagneticFluxDensities) {
                assertTrue(generator.process(timedBodyKinematics));
            }

            // As an initial value for gyroscope bias, we can use the average
            // gyroscope values during initialization. A more accurate initial
            // guess for bias could be obtained by using leveling with magnetometer
            // and accelerometer readings (once both magnetometer and accelerometer
            // are calibrated).
            final var initialAvgAngularSpeed = generator.getInitialAvgAngularSpeedTriad();
            final var initialBg = initialAvgAngularSpeed.getValuesAsMatrix();

            if (generator.getStatus() == TriadStaticIntervalDetector.Status.FAILED) {
                continue;
            }

            final var gravity = ECEFGravityEstimator.estimateGravityAndReturnNew(ecefFrame);

            // configure calibrators and data source
            final var initialBa = new Matrix(3, 1);
            final var initialMa = new Matrix(3, 3);
            final var accelerometerCalibrator = new KnownGravityNormAccelerometerCalibrator(gravity.getNorm(),
                    true, initialBa, initialMa);

            final var initialMg = new Matrix(3, 3);
            final var initialGg = new Matrix(3, 3);
            final var gyroscopeCalibrator = new EasyGyroscopeCalibrator();
            gyroscopeCalibrator.setCommonAxisUsed(true);
            gyroscopeCalibrator.setGDependentCrossBiasesEstimated(false);
            gyroscopeCalibrator.setInitialBias(initialBg);
            gyroscopeCalibrator.setInitialMg(initialMg);
            gyroscopeCalibrator.setInitialGg(initialGg);

            final var magnetometerCalibrator = new KnownPositionAndInstantMagnetometerCalibrator();
            magnetometerCalibrator.setPosition(nedPosition);
            magnetometerCalibrator.setCommonAxisUsed(true);
            magnetometerCalibrator.setTime(timestamp);

            // create optimizer
            final var optimizer =
                    new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer(
                            dataSource, accelerometerCalibrator, gyroscopeCalibrator, magnetometerCalibrator);
            optimizer.setListener(this);
            setMseOptimizerTolerance(optimizer.getMseOptimizer());

            reset();
            assertEquals(0, start);
            assertEquals(0, end);
            assertEquals(0.0f, progress, 0.0f);

            double thresholdFactor;
            try {
                thresholdFactor = optimizer.optimize();
            } catch (final IntervalDetectorThresholdFactorOptimizerException e) {
                continue;
            }

            // check optimization results
            assertEquals(1, start);
            assertEquals(1, end);
            // completion is always notified when optimization succeeds
            assertEquals(1.0f, progress, 0.0f);
            assertEquals(thresholdFactor, optimizer.getOptimalThresholdFactor(), 0.0);
            assertTrue(optimizer.getAccelerometerBaseNoiseLevel() > 0.0);
            final var accelerometerBaseNoiseLevel1 = optimizer.getAccelerometerBaseNoiseLevelAsMeasurement();
            assertEquals(accelerometerBaseNoiseLevel1.getValue().doubleValue(),
                    Math.sqrt(optimizer.getAccelerometerBaseNoiseLevel()), 0.0);
            assertEquals(AccelerationUnit.METERS_PER_SQUARED_SECOND, accelerometerBaseNoiseLevel1.getUnit());
            final var accelerometerBaseNoiseLevel2 = new Acceleration(1.0,
                    AccelerationUnit.FEET_PER_SQUARED_SECOND);
            optimizer.getAccelerometerBaseNoiseLevelAsMeasurement(accelerometerBaseNoiseLevel2);
            assertEquals(accelerometerBaseNoiseLevel1, accelerometerBaseNoiseLevel2);
            assertTrue(optimizer.getGyroscopeBaseNoiseLevelPsd() > 0.0);
            assertTrue(optimizer.getGyroscopeBaseNoiseLevelRootPsd() > 0.0);
            assertEquals(Math.sqrt(optimizer.getGyroscopeBaseNoiseLevelPsd()),
                    optimizer.getGyroscopeBaseNoiseLevelRootPsd(), SMALL_ABSOLUTE_ERROR);
            assertTrue(optimizer.getAccelerometerBaseNoiseLevelPsd() > 0.0);
            assertEquals(optimizer.getAccelerometerBaseNoiseLevelPsd(),
                    Math.pow(optimizer.getAccelerometerBaseNoiseLevelRootPsd(), 2.0), SMALL_ABSOLUTE_ERROR);
            // base noise level is variance based, whereas the root PSD is derived from the std norm. For isotropic
            // noise the variance norm is V = sqrt(3) * sigma^2 and the std norm is S = sqrt(3) * sigma, so S = 3^(1/4) *
            // sqrt(V)
            final var expectedRootPsd = Math.sqrt(Math.sqrt(3.0) * optimizer.getAccelerometerBaseNoiseLevel())
                    * Math.sqrt(optimizer.getTimeInterval());
            assertEquals(expectedRootPsd, optimizer.getAccelerometerBaseNoiseLevelRootPsd(), 0.25 * expectedRootPsd);
            assertTrue(optimizer.getGyroscopeBaseNoiseLevelRootPsd() > 0.0);
            assertEquals(Math.sqrt(optimizer.getAccelerometerBaseNoiseLevelPsd()),
                    optimizer.getAccelerometerBaseNoiseLevelRootPsd(), SMALL_ABSOLUTE_ERROR);
            assertTrue(optimizer.getThreshold() > 0.0);
            final var threshold1 = optimizer.getThresholdAsMeasurement();
            assertEquals(Math.sqrt(optimizer.getThreshold()), threshold1.getValue().doubleValue(), 0.0);
            assertEquals(AccelerationUnit.METERS_PER_SQUARED_SECOND, threshold1.getUnit());
            final var threshold2 = new Acceleration(1.0, AccelerationUnit.FEET_PER_SQUARED_SECOND);
            optimizer.getThresholdAsMeasurement(threshold2);
            assertEquals(threshold1, threshold2);
            assertTrue(optimizer.getEstimatedAccelerometerBiasStandardDeviationNorm() > 0.0);
            assertTrue(optimizer.getEstimatedAccelerometerBiasFxVariance() > 0.0);
            assertTrue(optimizer.getEstimatedAccelerometerBiasFyVariance() > 0.0);
            assertTrue(optimizer.getEstimatedAccelerometerBiasFzVariance() > 0.0);
            assertNotNull(optimizer.getEstimatedAccelerometerBiases());

            final var optimalBa = Matrix.newFromArray(optimizer.getEstimatedAccelerometerBiases());
            final var optimalMa = optimizer.getEstimatedAccelerometerMa();

            assertNotNull(optimalBa);
            assertNotNull(optimalMa);

            if (!ba.equals(optimalBa, VERY_LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            if (!ma.equals(optimalMa, ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(ba.equals(optimalBa, VERY_LARGE_ABSOLUTE_ERROR));
            assertTrue(ma.equals(optimalMa, ABSOLUTE_ERROR));

            assertTrue(optimizer.getEstimatedGyroscopeBiasStandardDeviationNorm() > 0.0);
            assertTrue(optimizer.getEstimatedGyroscopeBiasXVariance() > 0.0);
            assertTrue(optimizer.getEstimatedGyroscopeBiasYVariance() > 0.0);
            assertTrue(optimizer.getEstimatedGyroscopeBiasZVariance() > 0.0);
            assertNotNull(optimizer.getEstimatedGyroscopeBiases());

            final var optimalBg = Matrix.newFromArray(optimizer.getEstimatedGyroscopeBiases());
            final var optimalMg = optimizer.getEstimatedGyroscopeMg();
            final var optimalGg = optimizer.getEstimatedGyroscopeGg();

            assertNotNull(optimalBg);
            assertNotNull(optimalMg);
            assertNotNull(optimalGg);

            if (!bg.equals(optimalBg, LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            if (!mg.equals(optimalMg, VERY_LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            if (!gg.equals(optimalGg, 0.0)) {
                continue;
            }
            assertTrue(bg.equals(optimalBg, LARGE_ABSOLUTE_ERROR));
            assertTrue(mg.equals(optimalMg, VERY_LARGE_ABSOLUTE_ERROR));
            assertTrue(gg.equals(optimalGg, 0.0));

            final var optimalHardIron = Matrix.newFromArray(optimizer.getEstimatedMagnetometerHardIron());
            final var optimalMm = optimizer.getEstimatedMagnetometerMm();

            assertNotNull(optimalHardIron);
            assertNotNull(optimalMm);

            if (!hardIron.equals(optimalHardIron, ABSOLUTE_ERROR_MAGNETOMETER)) {
                continue;
            }
            if (!mm.equals(optimalMm, LARGE_ABSOLUTE_ERROR_MAGNETOMETER)) {
                continue;
            }
            assertTrue(hardIron.equals(optimalHardIron, ABSOLUTE_ERROR_MAGNETOMETER));
            assertTrue(mm.equals(optimalMm, LARGE_ABSOLUTE_ERROR_MAGNETOMETER));

            // generate measurements for calibrator using the estimated threshold factor
            // on generator that optimizes calibration
            accelerometerGeneratorMeasurements.clear();
            gyroscopeGeneratorMeasurements.clear();
            magnetometerGeneratorMeasurements.clear();
            generator.reset();
            generator.setThresholdFactor(thresholdFactor);

            for (final var timedBodyKinematics : timedBodyKinematicsAndMagneticFluxDensities) {
                assertTrue(generator.process(timedBodyKinematics));
            }

            // use generated measurements from a generator that used the optimal threshold factor
            accelerometerCalibrator.setMeasurements(accelerometerGeneratorMeasurements);
            gyroscopeCalibrator.setSequences(gyroscopeGeneratorMeasurements);
            magnetometerCalibrator.setMeasurements(magnetometerGeneratorMeasurements);

            // calibrate
            try {
                accelerometerCalibrator.calibrate();
                gyroscopeCalibrator.calibrate();
                magnetometerCalibrator.calibrate();
            } catch (final CalibrationException e) {
                continue;
            }

            // check calibration result
            final var estimatedBa = accelerometerCalibrator.getEstimatedBiasesAsMatrix();
            final var estimatedMa = accelerometerCalibrator.getEstimatedMa();

            final var estimatedBg = gyroscopeCalibrator.getEstimatedBiasesAsMatrix();
            final var estimatedMg = gyroscopeCalibrator.getEstimatedMg();
            final var estimatedGg = gyroscopeCalibrator.getEstimatedGg();

            final var estimatedHardIron = magnetometerCalibrator.getEstimatedHardIronAsMatrix();
            final var estimatedMm = magnetometerCalibrator.getEstimatedMm();

            if (!ba.equals(estimatedBa, VERY_LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            if (!ma.equals(estimatedMa, ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(ba.equals(estimatedBa, VERY_LARGE_ABSOLUTE_ERROR));
            assertTrue(ma.equals(estimatedMa, ABSOLUTE_ERROR));

            if (!bg.equals(estimatedBg, LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            if (!mg.equals(estimatedMg, VERY_LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            if (!gg.equals(estimatedGg, 0.0)) {
                continue;
            }
            assertTrue(bg.equals(estimatedBg, LARGE_ABSOLUTE_ERROR));
            assertTrue(mg.equals(estimatedMg, VERY_LARGE_ABSOLUTE_ERROR));
            assertTrue(gg.equals(estimatedGg, 0.0));

            if (!hardIron.equals(estimatedHardIron, ABSOLUTE_ERROR_MAGNETOMETER)) {
                continue;
            }
            if (!mm.equals(estimatedMm, LARGE_ABSOLUTE_ERROR_MAGNETOMETER)) {
                continue;
            }
            assertTrue(hardIron.equals(estimatedHardIron, ABSOLUTE_ERROR_MAGNETOMETER));
            assertTrue(mm.equals(estimatedMm, LARGE_ABSOLUTE_ERROR_MAGNETOMETER));

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    @Test
    void testOptimizeGeneralGDependentCrossBiasesWithSmallNoise() throws WrongSizeException,
            InvalidSourceAndDestinationFrameTypeException, LockedException, NotReadyException,
            IntervalDetectorThresholdFactorOptimizerException, InvalidRotationMatrixException, IOException,
            RotationException {

        final var ba = generateBa();
        final var bg = generateBg();
        final var ma = generateMaGeneral();
        final var mg = generateMg();
        final var gg = generateGg();

        final double gyroNoiseRootPSD = 0.0;

        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            timedBodyKinematicsAndMagneticFluxDensities.clear();
            accelerometerGeneratorMeasurements.clear();
            gyroscopeGeneratorMeasurements.clear();
            magnetometerGeneratorMeasurements.clear();

            // generate measurements
            final var randomizer = new UniformRandomizer();

            final var nedFrame = generateFrame();
            final var ecefFrame = NEDtoECEFFrameConverter.convertNEDtoECEFAndReturnNew(nedFrame);

            final var numSequences = EasyGyroscopeCalibrator.MINIMUM_SEQUENCES_COMMON_Z_AXIS_AND_CROSS_BIASES;
            final var numMeasurements = KnownGravityNormAccelerometerCalibrator.MINIMUM_MEASUREMENTS_GENERAL;
            final var hardIron = Matrix.newFromArray(generateHardIron(randomizer));
            final var mm = generateSoftIronGeneral();
            assertNotNull(mm);
            final var timestamp = new Date(createTimestamp(randomizer));
            final var nedPosition = createPosition(randomizer);
            generateTimedBodyKinematicsAndMagneticFluxDensity(nedFrame, ecefFrame, false, ma,
                    SMALL_ROOT_PSD, gyroNoiseRootPSD, numSequences, numMeasurements, hardIron, mm, timestamp,
                    nedPosition, SMALL_MAGNETOMETER_NOISE_STD);

            final var generator = new AccelerometerGyroscopeAndMagnetometerMeasurementsGenerator(generatorListener);

            for (final var timedBodyKinematics : timedBodyKinematicsAndMagneticFluxDensities) {
                assertTrue(generator.process(timedBodyKinematics));
            }

            // As an initial value for gyroscope bias, we can use the average
            // gyroscope values during initialization. A more accurate initial
            // guess for bias could be obtained by using leveling with magnetometer
            // and accelerometer readings (once both magnetometer and accelerometer
            // are calibrated).
            final var initialAvgAngularSpeed = generator.getInitialAvgAngularSpeedTriad();
            final var initialBg = initialAvgAngularSpeed.getValuesAsMatrix();

            if (generator.getStatus() == TriadStaticIntervalDetector.Status.FAILED) {
                continue;
            }

            final var gravity = ECEFGravityEstimator.estimateGravityAndReturnNew(ecefFrame);

            // configure calibrators and data source
            final var initialBa = new Matrix(3, 1);
            final var initialMa = new Matrix(3, 3);
            final var accelerometerCalibrator = new KnownGravityNormAccelerometerCalibrator(gravity.getNorm(),
                    false, initialBa, initialMa);

            final var initialMg = new Matrix(3, 3);
            final var initialGg = new Matrix(3, 3);
            final var gyroscopeCalibrator = new EasyGyroscopeCalibrator();
            gyroscopeCalibrator.setCommonAxisUsed(true);
            gyroscopeCalibrator.setGDependentCrossBiasesEstimated(true);
            gyroscopeCalibrator.setInitialBias(initialBg);
            gyroscopeCalibrator.setInitialMg(initialMg);
            gyroscopeCalibrator.setInitialGg(initialGg);

            final var magnetometerCalibrator = new KnownPositionAndInstantMagnetometerCalibrator();
            magnetometerCalibrator.setPosition(nedPosition);
            magnetometerCalibrator.setCommonAxisUsed(false);
            magnetometerCalibrator.setTime(timestamp);

            // create optimizer
            final var optimizer =
                    new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer(
                            dataSource, accelerometerCalibrator, gyroscopeCalibrator, magnetometerCalibrator);
            optimizer.setListener(this);
            setMseOptimizerTolerance(optimizer.getMseOptimizer());

            reset();
            assertEquals(0, start);
            assertEquals(0, end);
            assertEquals(0.0f, progress, 0.0f);

            final double thresholdFactor;
            try {
                thresholdFactor = optimizer.optimize();
            } catch (final IntervalDetectorThresholdFactorOptimizerException e) {
                // no threshold factor gave a valid calibration for this random data
                continue;
            }

            // check optimization results
            assertEquals(1, start);
            assertEquals(1, end);
            // completion is always notified when optimization succeeds
            assertEquals(1.0f, progress, 0.0f);
            assertEquals(thresholdFactor, optimizer.getOptimalThresholdFactor(), 0.0);
            assertTrue(optimizer.getAccelerometerBaseNoiseLevel() > 0.0);
            final var accelerometerBaseNoiseLevel1 = optimizer.getAccelerometerBaseNoiseLevelAsMeasurement();
            assertEquals(accelerometerBaseNoiseLevel1.getValue().doubleValue(),
                    Math.sqrt(optimizer.getAccelerometerBaseNoiseLevel()), 0.0);
            assertEquals(AccelerationUnit.METERS_PER_SQUARED_SECOND, accelerometerBaseNoiseLevel1.getUnit());
            final var accelerometerBaseNoiseLevel2 = new Acceleration(1.0,
                    AccelerationUnit.FEET_PER_SQUARED_SECOND);
            optimizer.getAccelerometerBaseNoiseLevelAsMeasurement(accelerometerBaseNoiseLevel2);
            assertEquals(accelerometerBaseNoiseLevel1, accelerometerBaseNoiseLevel2);
            assertTrue(optimizer.getGyroscopeBaseNoiseLevelPsd() > 0.0);
            assertTrue(optimizer.getGyroscopeBaseNoiseLevelRootPsd() > 0.0);
            assertEquals(Math.sqrt(optimizer.getGyroscopeBaseNoiseLevelPsd()),
                    optimizer.getGyroscopeBaseNoiseLevelRootPsd(), SMALL_ABSOLUTE_ERROR);
            assertTrue(optimizer.getAccelerometerBaseNoiseLevelPsd() > 0.0);
            assertEquals(optimizer.getAccelerometerBaseNoiseLevelPsd(),
                    Math.pow(optimizer.getAccelerometerBaseNoiseLevelRootPsd(), 2.0), SMALL_ABSOLUTE_ERROR);
            // base noise level is variance based, whereas the root PSD is derived from the std norm. For isotropic
            // noise the variance norm is V = sqrt(3) * sigma^2 and the std norm is S = sqrt(3) * sigma, so S = 3^(1/4) *
            // sqrt(V)
            final var expectedRootPsd = Math.sqrt(Math.sqrt(3.0) * optimizer.getAccelerometerBaseNoiseLevel())
                    * Math.sqrt(optimizer.getTimeInterval());
            assertEquals(expectedRootPsd, optimizer.getAccelerometerBaseNoiseLevelRootPsd(), 0.25 * expectedRootPsd);
            assertTrue(optimizer.getGyroscopeBaseNoiseLevelRootPsd() > 0.0);
            assertEquals(Math.sqrt(optimizer.getAccelerometerBaseNoiseLevelPsd()),
                    optimizer.getAccelerometerBaseNoiseLevelRootPsd(), SMALL_ABSOLUTE_ERROR);
            assertTrue(optimizer.getThreshold() > 0.0);
            final var threshold1 = optimizer.getThresholdAsMeasurement();
            assertEquals(Math.sqrt(optimizer.getThreshold()), threshold1.getValue().doubleValue(), 0.0);
            assertEquals(AccelerationUnit.METERS_PER_SQUARED_SECOND, threshold1.getUnit());
            final var threshold2 = new Acceleration(1.0, AccelerationUnit.FEET_PER_SQUARED_SECOND);
            optimizer.getThresholdAsMeasurement(threshold2);
            assertEquals(threshold1, threshold2);
            assertTrue(optimizer.getEstimatedAccelerometerBiasStandardDeviationNorm() > 0.0);
            assertTrue(optimizer.getEstimatedAccelerometerBiasFxVariance() > 0.0);
            assertTrue(optimizer.getEstimatedAccelerometerBiasFyVariance() > 0.0);
            assertTrue(optimizer.getEstimatedAccelerometerBiasFzVariance() > 0.0);
            assertNotNull(optimizer.getEstimatedAccelerometerBiases());

            final var optimalBa = Matrix.newFromArray(optimizer.getEstimatedAccelerometerBiases());
            final var optimalMa = optimizer.getEstimatedAccelerometerMa();

            assertNotNull(optimalBa);
            assertNotNull(optimalMa);

            if (!ba.equals(optimalBa, SMALL_ABSOLUTE_ERROR)) {
                continue;
            }
            if (!ma.equals(optimalMa, ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(ba.equals(optimalBa, SMALL_ABSOLUTE_ERROR));
            assertTrue(ma.equals(optimalMa, ABSOLUTE_ERROR));

            assertTrue(optimizer.getEstimatedGyroscopeBiasStandardDeviationNorm() > 0.0);
            assertTrue(optimizer.getEstimatedGyroscopeBiasXVariance() > 0.0);
            assertTrue(optimizer.getEstimatedGyroscopeBiasYVariance() > 0.0);
            assertTrue(optimizer.getEstimatedGyroscopeBiasZVariance() > 0.0);
            assertNotNull(optimizer.getEstimatedGyroscopeBiases());

            final var optimalBg = Matrix.newFromArray(optimizer.getEstimatedGyroscopeBiases());
            final var optimalMg = optimizer.getEstimatedGyroscopeMg();
            final var optimalGg = optimizer.getEstimatedGyroscopeGg();

            assertNotNull(optimalBg);
            assertNotNull(optimalMg);
            assertNotNull(optimalGg);

            if (!bg.equals(optimalBg, ABSOLUTE_ERROR)) {
                continue;
            }
            if (!mg.equals(optimalMg, ABSOLUTE_ERROR)) {
                continue;
            }
            if (!gg.equals(optimalGg, SMALL_ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(bg.equals(optimalBg, ABSOLUTE_ERROR));
            assertTrue(mg.equals(optimalMg, ABSOLUTE_ERROR));
            assertTrue(gg.equals(optimalGg, SMALL_ABSOLUTE_ERROR));

            final var optimalHardIron = Matrix.newFromArray(optimizer.getEstimatedMagnetometerHardIron());
            final var optimalMm = optimizer.getEstimatedMagnetometerMm();

            assertNotNull(optimalHardIron);
            assertNotNull(optimalMm);

            if (!hardIron.equals(optimalHardIron, LARGE_ABSOLUTE_ERROR_MAGNETOMETER)) {
                continue;
            }
            if (!mm.equals(optimalMm, VERY_LARGE_ABSOLUTE_ERROR_MAGNETOMETER)) {
                continue;
            }
            assertTrue(hardIron.equals(optimalHardIron, LARGE_ABSOLUTE_ERROR_MAGNETOMETER));
            assertTrue(mm.equals(optimalMm, VERY_LARGE_ABSOLUTE_ERROR_MAGNETOMETER));

            // generate measurements for calibrator using the estimated threshold factor
            // on generator that optimizes calibration
            accelerometerGeneratorMeasurements.clear();
            gyroscopeGeneratorMeasurements.clear();
            magnetometerGeneratorMeasurements.clear();
            generator.reset();
            generator.setThresholdFactor(thresholdFactor);

            for (final var timedBodyKinematics : timedBodyKinematicsAndMagneticFluxDensities) {
                assertTrue(generator.process(timedBodyKinematics));
            }

            // use generated measurements from a generator that used the optimal threshold factor
            accelerometerCalibrator.setMeasurements(accelerometerGeneratorMeasurements);
            gyroscopeCalibrator.setSequences(gyroscopeGeneratorMeasurements);
            magnetometerCalibrator.setMeasurements(magnetometerGeneratorMeasurements);

            // calibrate
            try {
                accelerometerCalibrator.calibrate();
                gyroscopeCalibrator.calibrate();
                magnetometerCalibrator.calibrate();
            } catch (final CalibrationException e) {
                continue;
            }

            // check calibration result
            final var estimatedBa = accelerometerCalibrator.getEstimatedBiasesAsMatrix();
            final var estimatedMa = accelerometerCalibrator.getEstimatedMa();

            final var estimatedBg = gyroscopeCalibrator.getEstimatedBiasesAsMatrix();
            final var estimatedMg = gyroscopeCalibrator.getEstimatedMg();
            final var estimatedGg = gyroscopeCalibrator.getEstimatedGg();

            final var estimatedHardIron = magnetometerCalibrator.getEstimatedHardIronAsMatrix();
            final var estimatedMm = magnetometerCalibrator.getEstimatedMm();

            if (!ba.equals(estimatedBa, SMALL_ABSOLUTE_ERROR)) {
                continue;
            }
            if (!ma.equals(estimatedMa, ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(ba.equals(estimatedBa, SMALL_ABSOLUTE_ERROR));
            assertTrue(ma.equals(estimatedMa, ABSOLUTE_ERROR));

            if (!bg.equals(estimatedBg, ABSOLUTE_ERROR)) {
                continue;
            }
            if (!mg.equals(estimatedMg, ABSOLUTE_ERROR)) {
                continue;
            }
            if (!gg.equals(estimatedGg, SMALL_ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(bg.equals(estimatedBg, ABSOLUTE_ERROR));
            assertTrue(mg.equals(estimatedMg, ABSOLUTE_ERROR));
            assertTrue(gg.equals(estimatedGg, SMALL_ABSOLUTE_ERROR));

            if (!hardIron.equals(estimatedHardIron, LARGE_ABSOLUTE_ERROR_MAGNETOMETER)) {
                continue;
            }
            if (!mm.equals(estimatedMm, VERY_LARGE_ABSOLUTE_ERROR_MAGNETOMETER)) {
                continue;
            }
            assertTrue(hardIron.equals(estimatedHardIron, LARGE_ABSOLUTE_ERROR_MAGNETOMETER));
            assertTrue(mm.equals(estimatedMm, VERY_LARGE_ABSOLUTE_ERROR_MAGNETOMETER));

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    @Test
    void testOptimizeCommonAxisGDependentCrossBiasesWithSmallNoise() throws WrongSizeException,
            InvalidSourceAndDestinationFrameTypeException, LockedException, NotReadyException,
            InvalidRotationMatrixException, IOException, RotationException {

        final var ba = generateBa();
        final var bg = generateBg();
        final var ma = generateMaCommonAxis();
        final var mg = generateMg();
        final var gg = generateGg();

        final var gyroNoiseRootPSD = 0.0;

        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            timedBodyKinematicsAndMagneticFluxDensities.clear();
            accelerometerGeneratorMeasurements.clear();
            gyroscopeGeneratorMeasurements.clear();
            magnetometerGeneratorMeasurements.clear();

            // generate measurements
            final var randomizer = new UniformRandomizer();

            final var nedFrame = generateFrame();
            final var ecefFrame = NEDtoECEFFrameConverter.convertNEDtoECEFAndReturnNew(nedFrame);

            final var numSequences = EasyGyroscopeCalibrator.MINIMUM_SEQUENCES_COMMON_Z_AXIS_AND_CROSS_BIASES;
            final var numMeasurements = KnownGravityNormAccelerometerCalibrator.MINIMUM_MEASUREMENTS_GENERAL;
            final var hardIron = Matrix.newFromArray(generateHardIron(randomizer));
            final var mm = generateSoftIronCommonAxis();
            assertNotNull(mm);
            final var timestamp = new Date(createTimestamp(randomizer));
            final var nedPosition = createPosition(randomizer);
            generateTimedBodyKinematicsAndMagneticFluxDensity(nedFrame, ecefFrame, false, ma,
                    SMALL_ROOT_PSD, gyroNoiseRootPSD, numSequences, numMeasurements, hardIron, mm, timestamp,
                    nedPosition, SMALL_MAGNETOMETER_NOISE_STD);

            final var generator = new AccelerometerGyroscopeAndMagnetometerMeasurementsGenerator(generatorListener);

            for (final var timedBodyKinematics : timedBodyKinematicsAndMagneticFluxDensities) {
                assertTrue(generator.process(timedBodyKinematics));
            }

            // As an initial value for gyroscope bias, we can use the average
            // gyroscope values during initialization. A more accurate initial
            // guess for bias could be obtained by using leveling with magnetometer
            // and accelerometer readings (once both magnetometer and accelerometer
            // are calibrated).
            final var initialAvgAngularSpeed = generator.getInitialAvgAngularSpeedTriad();
            final var initialBg = initialAvgAngularSpeed.getValuesAsMatrix();

            if (generator.getStatus() == TriadStaticIntervalDetector.Status.FAILED) {
                continue;
            }

            final var gravity = ECEFGravityEstimator.estimateGravityAndReturnNew(ecefFrame);

            // configure calibrators and data source
            final var initialBa = new Matrix(3, 1);
            final var initialMa = new Matrix(3, 3);
            final var accelerometerCalibrator = new KnownGravityNormAccelerometerCalibrator(gravity.getNorm(),
                    true, initialBa, initialMa);

            final var initialMg = new Matrix(3, 3);
            final var initialGg = new Matrix(3, 3);
            final var gyroscopeCalibrator = new EasyGyroscopeCalibrator();
            gyroscopeCalibrator.setCommonAxisUsed(true);
            gyroscopeCalibrator.setGDependentCrossBiasesEstimated(true);
            gyroscopeCalibrator.setInitialBias(initialBg);
            gyroscopeCalibrator.setInitialMg(initialMg);
            gyroscopeCalibrator.setInitialGg(initialGg);

            final var magnetometerCalibrator = new KnownPositionAndInstantMagnetometerCalibrator();
            magnetometerCalibrator.setPosition(nedPosition);
            magnetometerCalibrator.setCommonAxisUsed(true);
            magnetometerCalibrator.setTime(timestamp);

            // create optimizer
            final var optimizer =
                    new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer(
                            dataSource, accelerometerCalibrator, gyroscopeCalibrator, magnetometerCalibrator);
            optimizer.setListener(this);
            setMseOptimizerTolerance(optimizer.getMseOptimizer());

            reset();
            assertEquals(0, start);
            assertEquals(0, end);
            assertEquals(0.0f, progress, 0.0f);

            final double thresholdFactor;
            try {
                thresholdFactor = optimizer.optimize();
            } catch (final IntervalDetectorThresholdFactorOptimizerException e) {
                continue;
            }

            // check optimization results
            assertEquals(1, start);
            assertEquals(1, end);
            // completion is always notified when optimization succeeds
            assertEquals(1.0f, progress, 0.0f);
            assertEquals(thresholdFactor, optimizer.getOptimalThresholdFactor(), 0.0);
            assertTrue(optimizer.getAccelerometerBaseNoiseLevel() > 0.0);
            final var accelerometerBaseNoiseLevel1 = optimizer.getAccelerometerBaseNoiseLevelAsMeasurement();
            assertEquals(accelerometerBaseNoiseLevel1.getValue().doubleValue(),
                    Math.sqrt(optimizer.getAccelerometerBaseNoiseLevel()), 0.0);
            assertEquals(AccelerationUnit.METERS_PER_SQUARED_SECOND, accelerometerBaseNoiseLevel1.getUnit());
            final var accelerometerBaseNoiseLevel2 = new Acceleration(1.0,
                    AccelerationUnit.FEET_PER_SQUARED_SECOND);
            optimizer.getAccelerometerBaseNoiseLevelAsMeasurement(accelerometerBaseNoiseLevel2);
            assertEquals(accelerometerBaseNoiseLevel1, accelerometerBaseNoiseLevel2);
            assertTrue(optimizer.getGyroscopeBaseNoiseLevelPsd() > 0.0);
            assertTrue(optimizer.getGyroscopeBaseNoiseLevelRootPsd() > 0.0);
            assertEquals(Math.sqrt(optimizer.getGyroscopeBaseNoiseLevelPsd()),
                    optimizer.getGyroscopeBaseNoiseLevelRootPsd(), SMALL_ABSOLUTE_ERROR);
            assertTrue(optimizer.getAccelerometerBaseNoiseLevelPsd() > 0.0);
            assertEquals(optimizer.getAccelerometerBaseNoiseLevelPsd(),
                    Math.pow(optimizer.getAccelerometerBaseNoiseLevelRootPsd(), 2.0), SMALL_ABSOLUTE_ERROR);
            // base noise level is variance based, whereas the root PSD is derived from the std norm. For isotropic
            // noise the variance norm is V = sqrt(3) * sigma^2 and the std norm is S = sqrt(3) * sigma, so S = 3^(1/4) *
            // sqrt(V)
            final var expectedRootPsd = Math.sqrt(Math.sqrt(3.0) * optimizer.getAccelerometerBaseNoiseLevel())
                    * Math.sqrt(optimizer.getTimeInterval());
            assertEquals(expectedRootPsd, optimizer.getAccelerometerBaseNoiseLevelRootPsd(), 0.25 * expectedRootPsd);
            assertTrue(optimizer.getGyroscopeBaseNoiseLevelRootPsd() > 0.0);
            assertEquals(Math.sqrt(optimizer.getAccelerometerBaseNoiseLevelPsd()),
                    optimizer.getAccelerometerBaseNoiseLevelRootPsd(), SMALL_ABSOLUTE_ERROR);
            assertTrue(optimizer.getThreshold() > 0.0);
            final var threshold1 = optimizer.getThresholdAsMeasurement();
            assertEquals(Math.sqrt(optimizer.getThreshold()), threshold1.getValue().doubleValue(), 0.0);
            assertEquals(AccelerationUnit.METERS_PER_SQUARED_SECOND, threshold1.getUnit());
            final var threshold2 = new Acceleration(1.0, AccelerationUnit.FEET_PER_SQUARED_SECOND);
            optimizer.getThresholdAsMeasurement(threshold2);
            assertEquals(threshold1, threshold2);
            assertTrue(optimizer.getEstimatedAccelerometerBiasStandardDeviationNorm() > 0.0);
            assertTrue(optimizer.getEstimatedAccelerometerBiasFxVariance() > 0.0);
            assertTrue(optimizer.getEstimatedAccelerometerBiasFyVariance() > 0.0);
            assertTrue(optimizer.getEstimatedAccelerometerBiasFzVariance() > 0.0);
            assertNotNull(optimizer.getEstimatedAccelerometerBiases());

            final var optimalBa = Matrix.newFromArray(optimizer.getEstimatedAccelerometerBiases());
            final var optimalMa = optimizer.getEstimatedAccelerometerMa();

            assertNotNull(optimalBa);
            assertNotNull(optimalMa);

            if (!ba.equals(optimalBa, SMALL_ABSOLUTE_ERROR)) {
                continue;
            }
            if (!ma.equals(optimalMa, ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(ba.equals(optimalBa, SMALL_ABSOLUTE_ERROR));
            assertTrue(ma.equals(optimalMa, ABSOLUTE_ERROR));

            assertTrue(optimizer.getEstimatedGyroscopeBiasStandardDeviationNorm() > 0.0);
            assertTrue(optimizer.getEstimatedGyroscopeBiasXVariance() > 0.0);
            assertTrue(optimizer.getEstimatedGyroscopeBiasYVariance() > 0.0);
            assertTrue(optimizer.getEstimatedGyroscopeBiasZVariance() > 0.0);
            assertNotNull(optimizer.getEstimatedGyroscopeBiases());

            final var optimalBg = Matrix.newFromArray(optimizer.getEstimatedGyroscopeBiases());
            final var optimalMg = optimizer.getEstimatedGyroscopeMg();
            final var optimalGg = optimizer.getEstimatedGyroscopeGg();

            assertNotNull(optimalBg);
            assertNotNull(optimalMg);
            assertNotNull(optimalGg);

            if (!bg.equals(optimalBg, ABSOLUTE_ERROR)) {
                continue;
            }
            if (!mg.equals(optimalMg, ABSOLUTE_ERROR)) {
                continue;
            }
            if (!gg.equals(optimalGg, SMALL_ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(bg.equals(optimalBg, ABSOLUTE_ERROR));
            assertTrue(mg.equals(optimalMg, ABSOLUTE_ERROR));
            assertTrue(gg.equals(optimalGg, SMALL_ABSOLUTE_ERROR));

            final var optimalHardIron = Matrix.newFromArray(optimizer.getEstimatedMagnetometerHardIron());
            final var optimalMm = optimizer.getEstimatedMagnetometerMm();

            assertNotNull(optimalHardIron);
            assertNotNull(optimalMm);

            if (!hardIron.equals(optimalHardIron, LARGE_ABSOLUTE_ERROR_MAGNETOMETER)) {
                continue;
            }
            if (!mm.equals(optimalMm, VERY_LARGE_ABSOLUTE_ERROR_MAGNETOMETER)) {
                continue;
            }
            assertTrue(hardIron.equals(optimalHardIron, LARGE_ABSOLUTE_ERROR_MAGNETOMETER));
            assertTrue(mm.equals(optimalMm, VERY_LARGE_ABSOLUTE_ERROR_MAGNETOMETER));

            // generate measurements for calibrator using the estimated threshold factor
            // on generator that optimizes calibration
            accelerometerGeneratorMeasurements.clear();
            gyroscopeGeneratorMeasurements.clear();
            magnetometerGeneratorMeasurements.clear();
            generator.reset();
            generator.setThresholdFactor(thresholdFactor);

            for (final var timedBodyKinematics : timedBodyKinematicsAndMagneticFluxDensities) {
                assertTrue(generator.process(timedBodyKinematics));
            }

            // use generated measurements from a generator that used the optimal threshold factor
            accelerometerCalibrator.setMeasurements(accelerometerGeneratorMeasurements);
            gyroscopeCalibrator.setSequences(gyroscopeGeneratorMeasurements);
            magnetometerCalibrator.setMeasurements(magnetometerGeneratorMeasurements);

            // calibrate
            try {
                accelerometerCalibrator.calibrate();
                gyroscopeCalibrator.calibrate();
                magnetometerCalibrator.calibrate();
            } catch (final CalibrationException e) {
                continue;
            }

            // check calibration result
            final var estimatedBa = accelerometerCalibrator.getEstimatedBiasesAsMatrix();
            final var estimatedMa = accelerometerCalibrator.getEstimatedMa();

            final var estimatedBg = gyroscopeCalibrator.getEstimatedBiasesAsMatrix();
            final var estimatedMg = gyroscopeCalibrator.getEstimatedMg();
            final var estimatedGg = gyroscopeCalibrator.getEstimatedGg();

            final var estimatedHardIron = magnetometerCalibrator.getEstimatedHardIronAsMatrix();
            final var estimatedMm = magnetometerCalibrator.getEstimatedMm();

            if (!ba.equals(estimatedBa, SMALL_ABSOLUTE_ERROR)) {
                continue;
            }
            if (!ma.equals(estimatedMa, ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(ba.equals(estimatedBa, SMALL_ABSOLUTE_ERROR));
            assertTrue(ma.equals(estimatedMa, ABSOLUTE_ERROR));

            if (!bg.equals(estimatedBg, ABSOLUTE_ERROR)) {
                continue;
            }
            if (!mg.equals(estimatedMg, ABSOLUTE_ERROR)) {
                continue;
            }
            if (!gg.equals(estimatedGg, SMALL_ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(bg.equals(estimatedBg, ABSOLUTE_ERROR));
            assertTrue(mg.equals(estimatedMg, ABSOLUTE_ERROR));
            assertTrue(gg.equals(estimatedGg, SMALL_ABSOLUTE_ERROR));

            if (!hardIron.equals(estimatedHardIron, LARGE_ABSOLUTE_ERROR_MAGNETOMETER)) {
                continue;
            }
            if (!mm.equals(estimatedMm, VERY_LARGE_ABSOLUTE_ERROR_MAGNETOMETER)) {
                continue;
            }
            assertTrue(hardIron.equals(estimatedHardIron, LARGE_ABSOLUTE_ERROR_MAGNETOMETER));
            assertTrue(mm.equals(estimatedMm, VERY_LARGE_ABSOLUTE_ERROR_MAGNETOMETER));

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    @Test
    void testOptimizeCommonAxisNoGDependentCrossBiasesWithSmallNoiseRotationAndPositionChange()
            throws WrongSizeException, InvalidSourceAndDestinationFrameTypeException, LockedException,
            NotReadyException, InvalidRotationMatrixException, IOException, RotationException {

        final var ba = generateBa();
        final var bg = generateBg();
        final var ma = generateMaCommonAxis();
        final var mg = generateMg();
        final var gg = new Matrix(3, 3);

        final var gyroNoiseRootPSD = 0.0;

        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            timedBodyKinematicsAndMagneticFluxDensities.clear();
            accelerometerGeneratorMeasurements.clear();
            gyroscopeGeneratorMeasurements.clear();
            magnetometerGeneratorMeasurements.clear();

            // generate measurements
            final var randomizer = new UniformRandomizer();

            final var nedFrame = generateFrame();
            final var ecefFrame = NEDtoECEFFrameConverter.convertNEDtoECEFAndReturnNew(nedFrame);

            final var numSequences = EasyGyroscopeCalibrator.MINIMUM_SEQUENCES_COMMON_Z_AXIS;
            final var numMeasurements = KnownGravityNormAccelerometerCalibrator.MINIMUM_MEASUREMENTS_GENERAL;
            final var hardIron = Matrix.newFromArray(generateHardIron(randomizer));
            final var mm = generateSoftIronCommonAxis();
            assertNotNull(mm);
            final var timestamp = new Date(createTimestamp(randomizer));
            NEDPosition nedPosition = createPosition(randomizer);
            generateTimedBodyKinematicsAndMagneticFluxDensity(nedFrame, ecefFrame, true, ma,
                    SMALL_ROOT_PSD, gyroNoiseRootPSD, numSequences, numMeasurements, hardIron, mm, timestamp,
                    nedPosition, SMALL_MAGNETOMETER_NOISE_STD);

            final var generator = new AccelerometerGyroscopeAndMagnetometerMeasurementsGenerator(generatorListener);

            for (final var timedBodyKinematics : timedBodyKinematicsAndMagneticFluxDensities) {
                assertTrue(generator.process(timedBodyKinematics));
            }

            // As an initial value for gyroscope bias, we can use the average
            // gyroscope values during initialization. A more accurate initial
            // guess for bias could be obtained by using leveling with magnetometer
            // and accelerometer readings (once both magnetometer and accelerometer
            // are calibrated).
            final var initialAvgAngularSpeed = generator.getInitialAvgAngularSpeedTriad();
            final var initialBg = initialAvgAngularSpeed.getValuesAsMatrix();

            if (generator.getStatus() == TriadStaticIntervalDetector.Status.FAILED) {
                continue;
            }

            final var gravity = ECEFGravityEstimator.estimateGravityAndReturnNew(ecefFrame);

            // configure calibrators and data source
            final var initialBa = new Matrix(3, 1);
            final var initialMa = new Matrix(3, 3);
            final var accelerometerCalibrator = new KnownGravityNormAccelerometerCalibrator(gravity.getNorm(),
                    true, initialBa, initialMa);

            final var initialMg = new Matrix(3, 3);
            final var initialGg = new Matrix(3, 3);
            final var gyroscopeCalibrator = new EasyGyroscopeCalibrator();
            gyroscopeCalibrator.setCommonAxisUsed(true);
            gyroscopeCalibrator.setGDependentCrossBiasesEstimated(false);
            gyroscopeCalibrator.setInitialBias(initialBg);
            gyroscopeCalibrator.setInitialMg(initialMg);
            gyroscopeCalibrator.setInitialGg(initialGg);

            final var magnetometerCalibrator = new KnownPositionAndInstantMagnetometerCalibrator();
            magnetometerCalibrator.setPosition(nedPosition);
            magnetometerCalibrator.setCommonAxisUsed(true);
            magnetometerCalibrator.setTime(timestamp);

            // create optimizer
            final var optimizer =
                    new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer(
                            dataSource, accelerometerCalibrator, gyroscopeCalibrator, magnetometerCalibrator);
            optimizer.setListener(this);
            setMseOptimizerTolerance(optimizer.getMseOptimizer());

            reset();
            assertEquals(0, start);
            assertEquals(0, end);
            assertEquals(0.0f, progress, 0.0f);

            final double thresholdFactor;
            try {
                thresholdFactor = optimizer.optimize();
            } catch (final IntervalDetectorThresholdFactorOptimizerException e) {
                continue;
            }

            // check optimization results
            assertEquals(1, start);
            assertEquals(1, end);
            // completion is always notified when optimization succeeds
            assertEquals(1.0f, progress, 0.0f);
            assertEquals(thresholdFactor, optimizer.getOptimalThresholdFactor(), 0.0);
            assertTrue(optimizer.getAccelerometerBaseNoiseLevel() > 0.0);
            final var accelerometerBaseNoiseLevel1 = optimizer.getAccelerometerBaseNoiseLevelAsMeasurement();
            assertEquals(accelerometerBaseNoiseLevel1.getValue().doubleValue(),
                    Math.sqrt(optimizer.getAccelerometerBaseNoiseLevel()), 0.0);
            assertEquals(AccelerationUnit.METERS_PER_SQUARED_SECOND, accelerometerBaseNoiseLevel1.getUnit());
            final var accelerometerBaseNoiseLevel2 = new Acceleration(1.0,
                    AccelerationUnit.FEET_PER_SQUARED_SECOND);
            optimizer.getAccelerometerBaseNoiseLevelAsMeasurement(accelerometerBaseNoiseLevel2);
            assertEquals(accelerometerBaseNoiseLevel1, accelerometerBaseNoiseLevel2);
            assertTrue(optimizer.getGyroscopeBaseNoiseLevelPsd() > 0.0);
            assertTrue(optimizer.getGyroscopeBaseNoiseLevelRootPsd() > 0.0);
            assertEquals(Math.sqrt(optimizer.getGyroscopeBaseNoiseLevelPsd()),
                    optimizer.getGyroscopeBaseNoiseLevelRootPsd(), SMALL_ABSOLUTE_ERROR);
            assertTrue(optimizer.getAccelerometerBaseNoiseLevelPsd() > 0.0);
            assertEquals(optimizer.getAccelerometerBaseNoiseLevelPsd(),
                    Math.pow(optimizer.getAccelerometerBaseNoiseLevelRootPsd(), 2.0), SMALL_ABSOLUTE_ERROR);
            // base noise level is variance based, whereas the root PSD is derived from the std norm. For isotropic
            // noise the variance norm is V = sqrt(3) * sigma^2 and the std norm is S = sqrt(3) * sigma, so S = 3^(1/4) *
            // sqrt(V)
            final var expectedRootPsd = Math.sqrt(Math.sqrt(3.0) * optimizer.getAccelerometerBaseNoiseLevel())
                    * Math.sqrt(optimizer.getTimeInterval());
            assertEquals(expectedRootPsd, optimizer.getAccelerometerBaseNoiseLevelRootPsd(), 0.25 * expectedRootPsd);
            assertTrue(optimizer.getGyroscopeBaseNoiseLevelRootPsd() > 0.0);
            assertEquals(Math.sqrt(optimizer.getAccelerometerBaseNoiseLevelPsd()),
                    optimizer.getAccelerometerBaseNoiseLevelRootPsd(), SMALL_ABSOLUTE_ERROR);
            assertTrue(optimizer.getThreshold() > 0.0);
            final var threshold1 = optimizer.getThresholdAsMeasurement();
            assertEquals(Math.sqrt(optimizer.getThreshold()), threshold1.getValue().doubleValue(), 0.0);
            assertEquals(AccelerationUnit.METERS_PER_SQUARED_SECOND, threshold1.getUnit());
            final var threshold2 = new Acceleration(1.0, AccelerationUnit.FEET_PER_SQUARED_SECOND);
            optimizer.getThresholdAsMeasurement(threshold2);
            assertEquals(threshold1, threshold2);
            assertTrue(optimizer.getEstimatedAccelerometerBiasStandardDeviationNorm() > 0.0);
            assertTrue(optimizer.getEstimatedAccelerometerBiasFxVariance() > 0.0);
            assertTrue(optimizer.getEstimatedAccelerometerBiasFyVariance() > 0.0);
            assertTrue(optimizer.getEstimatedAccelerometerBiasFzVariance() > 0.0);
            assertNotNull(optimizer.getEstimatedAccelerometerBiases());

            final var optimalBa = Matrix.newFromArray(optimizer.getEstimatedAccelerometerBiases());
            final var optimalMa = optimizer.getEstimatedAccelerometerMa();

            assertNotNull(optimalBa);
            assertNotNull(optimalMa);

            if (!ba.equals(optimalBa, ABSOLUTE_ERROR)) {
                continue;
            }
            if (!ma.equals(optimalMa, ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(ba.equals(optimalBa, ABSOLUTE_ERROR));
            assertTrue(ma.equals(optimalMa, ABSOLUTE_ERROR));

            assertTrue(optimizer.getEstimatedGyroscopeBiasStandardDeviationNorm() > 0.0);
            assertTrue(optimizer.getEstimatedGyroscopeBiasXVariance() > 0.0);
            assertTrue(optimizer.getEstimatedGyroscopeBiasYVariance() > 0.0);
            assertTrue(optimizer.getEstimatedGyroscopeBiasZVariance() > 0.0);
            assertNotNull(optimizer.getEstimatedGyroscopeBiases());

            final var optimalBg = Matrix.newFromArray(optimizer.getEstimatedGyroscopeBiases());
            final var optimalMg = optimizer.getEstimatedGyroscopeMg();
            final var optimalGg = optimizer.getEstimatedGyroscopeGg();

            assertNotNull(optimalBg);
            assertNotNull(optimalMg);
            assertNotNull(optimalGg);

            if (!bg.equals(optimalBg, ABSOLUTE_ERROR)) {
                continue;
            }
            if (!mg.equals(optimalMg, ABSOLUTE_ERROR)) {
                continue;
            }
            if (!gg.equals(optimalGg, 0.0)) {
                continue;
            }
            assertTrue(bg.equals(optimalBg, ABSOLUTE_ERROR));
            assertTrue(mg.equals(optimalMg, ABSOLUTE_ERROR));
            assertTrue(gg.equals(optimalGg, 0.0));

            final var optimalHardIron = Matrix.newFromArray(optimizer.getEstimatedMagnetometerHardIron());
            final var optimalMm = optimizer.getEstimatedMagnetometerMm();

            assertNotNull(optimalHardIron);
            assertNotNull(optimalMm);

            if (!hardIron.equals(optimalHardIron, ABSOLUTE_ERROR_MAGNETOMETER)) {
                continue;
            }
            if (!mm.equals(optimalMm, LARGE_ABSOLUTE_ERROR_MAGNETOMETER)) {
                continue;
            }
            assertTrue(hardIron.equals(optimalHardIron, ABSOLUTE_ERROR_MAGNETOMETER));
            assertTrue(mm.equals(optimalMm, LARGE_ABSOLUTE_ERROR_MAGNETOMETER));

            // generate measurements for calibrator using the estimated threshold factor
            // on generator that optimizes calibration
            accelerometerGeneratorMeasurements.clear();
            gyroscopeGeneratorMeasurements.clear();
            magnetometerGeneratorMeasurements.clear();
            generator.reset();
            generator.setThresholdFactor(thresholdFactor);

            for (final var timedBodyKinematics : timedBodyKinematicsAndMagneticFluxDensities) {
                assertTrue(generator.process(timedBodyKinematics));
            }

            // use generated measurements from a generator that used the optimal threshold factor
            accelerometerCalibrator.setMeasurements(accelerometerGeneratorMeasurements);
            gyroscopeCalibrator.setSequences(gyroscopeGeneratorMeasurements);
            magnetometerCalibrator.setMeasurements(magnetometerGeneratorMeasurements);

            // calibrate
            try {
                accelerometerCalibrator.calibrate();
                gyroscopeCalibrator.calibrate();
                magnetometerCalibrator.calibrate();
            } catch (final CalibrationException e) {
                continue;
            }

            // check calibration result
            final var estimatedBa = accelerometerCalibrator.getEstimatedBiasesAsMatrix();
            final var estimatedMa = accelerometerCalibrator.getEstimatedMa();

            final var estimatedBg = gyroscopeCalibrator.getEstimatedBiasesAsMatrix();
            final var estimatedMg = gyroscopeCalibrator.getEstimatedMg();
            final var estimatedGg = gyroscopeCalibrator.getEstimatedGg();

            final var estimatedHardIron = magnetometerCalibrator.getEstimatedHardIronAsMatrix();
            final var estimatedMm = magnetometerCalibrator.getEstimatedMm();

            if (!ba.equals(estimatedBa, ABSOLUTE_ERROR)) {
                continue;
            }
            if (!ma.equals(estimatedMa, ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(ba.equals(estimatedBa, ABSOLUTE_ERROR));
            assertTrue(ma.equals(estimatedMa, ABSOLUTE_ERROR));

            if (!bg.equals(estimatedBg, ABSOLUTE_ERROR)) {
                continue;
            }
            if (!mg.equals(estimatedMg, ABSOLUTE_ERROR)) {
                continue;
            }
            if (!gg.equals(estimatedGg, 0.0)) {
                continue;
            }
            assertTrue(bg.equals(estimatedBg, ABSOLUTE_ERROR));
            assertTrue(mg.equals(estimatedMg, ABSOLUTE_ERROR));
            assertTrue(gg.equals(estimatedGg, 0.0));

            if (!hardIron.equals(estimatedHardIron, ABSOLUTE_ERROR_MAGNETOMETER)) {
                continue;
            }
            if (!mm.equals(estimatedMm, LARGE_ABSOLUTE_ERROR_MAGNETOMETER)) {
                continue;
            }
            assertTrue(hardIron.equals(estimatedHardIron, ABSOLUTE_ERROR_MAGNETOMETER));
            assertTrue(mm.equals(estimatedMm, LARGE_ABSOLUTE_ERROR_MAGNETOMETER));

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    @Test
    void testOptimizeRobustCalibrators() throws WrongSizeException, InvalidSourceAndDestinationFrameTypeException,
            LockedException, NotReadyException, IntervalDetectorThresholdFactorOptimizerException,
            InvalidRotationMatrixException, IOException, RotationException {

        final var ba = generateBa();
        final var bg = generateBg();
        final var ma = generateMaCommonAxis();
        final var mg = generateMg();
        final var gg = new Matrix(3, 3);

        final var gyroNoiseRootPSD = 0.0;

        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            timedBodyKinematicsAndMagneticFluxDensities.clear();
            accelerometerGeneratorMeasurements.clear();
            gyroscopeGeneratorMeasurements.clear();
            magnetometerGeneratorMeasurements.clear();

            // generate measurements
            final var randomizer = new UniformRandomizer();

            final var nedFrame = generateFrame();
            final var ecefFrame = NEDtoECEFFrameConverter.convertNEDtoECEFAndReturnNew(nedFrame);

            final var numSequences = 3 * EasyGyroscopeCalibrator.MINIMUM_SEQUENCES_COMMON_Z_AXIS;
            final var numMeasurements = 3 * NUM_MEASUREMENTS;
            final var hardIron = Matrix.newFromArray(generateHardIron(randomizer));
            final var mm = generateSoftIronCommonAxis();
            assertNotNull(mm);
            final var timestamp = new Date(createTimestamp(randomizer));
            final var nedPosition = createPosition(randomizer);
            generateTimedBodyKinematicsAndMagneticFluxDensity(nedFrame, ecefFrame, false, ma,
                    SMALL_ROOT_PSD, gyroNoiseRootPSD, numSequences, numMeasurements, hardIron, mm, timestamp,
                    nedPosition, SMALL_MAGNETOMETER_NOISE_STD);

            final var generator = new AccelerometerGyroscopeAndMagnetometerMeasurementsGenerator(generatorListener);

            for (final var timedBodyKinematics : timedBodyKinematicsAndMagneticFluxDensities) {
                assertTrue(generator.process(timedBodyKinematics));
            }

            // As an initial value for gyroscope bias, we can use the average
            // gyroscope values during initialization. A more accurate initial
            // guess for bias could be obtained by using leveling with magnetometer
            // and accelerometer readings (once both magnetometer and accelerometer
            // are calibrated).
            final var initialAvgAngularSpeed = generator.getInitialAvgAngularSpeedTriad();
            final var initialBg = initialAvgAngularSpeed.getValuesAsMatrix();

            if (generator.getStatus() == TriadStaticIntervalDetector.Status.FAILED) {
                continue;
            }

            final var gravity = ECEFGravityEstimator.estimateGravityAndReturnNew(ecefFrame);

            // configure calibrators and data source
            final var initialBa = new Matrix(3, 1);
            final var initialMa = new Matrix(3, 3);
            final var accelerometerCalibrator = new PROMedSRobustKnownGravityNormAccelerometerCalibrator();
            accelerometerCalibrator.setGroundTruthGravityNorm(gravity.getNorm());
            accelerometerCalibrator.setCommonAxisUsed(true);
            accelerometerCalibrator.setInitialBias(initialBa);
            accelerometerCalibrator.setInitialMa(initialMa);

            final var initialMg = new Matrix(3, 3);
            final var initialGg = new Matrix(3, 3);
            final var gyroscopeCalibrator = new PROMedSRobustEasyGyroscopeCalibrator();
            gyroscopeCalibrator.setCommonAxisUsed(true);
            gyroscopeCalibrator.setGDependentCrossBiasesEstimated(false);
            gyroscopeCalibrator.setInitialBias(initialBg);
            gyroscopeCalibrator.setInitialMg(initialMg);
            gyroscopeCalibrator.setInitialGg(initialGg);

            final var magnetometerCalibrator = new PROMedSRobustKnownPositionAndInstantMagnetometerCalibrator();
            magnetometerCalibrator.setPosition(nedPosition);
            magnetometerCalibrator.setCommonAxisUsed(true);
            magnetometerCalibrator.setTime(timestamp);

            // create optimizer
            final var optimizer =
                    new BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer(
                            dataSource, accelerometerCalibrator, gyroscopeCalibrator, magnetometerCalibrator);
            optimizer.setListener(this);
            setMseOptimizerTolerance(optimizer.getMseOptimizer());

            reset();
            assertEquals(0, start);
            assertEquals(0, end);
            assertEquals(0.0f, progress, 0.0f);

            final double thresholdFactor;
            try {
                thresholdFactor = optimizer.optimize();
            } catch (final IntervalDetectorThresholdFactorOptimizerException e) {
                // no threshold factor gave a valid calibration for this random data
                continue;
            }

            // check optimization results
            assertEquals(1, start);
            assertEquals(1, end);
            // completion is always notified when optimization succeeds
            assertEquals(1.0f, progress, 0.0f);
            assertEquals(thresholdFactor, optimizer.getOptimalThresholdFactor(), 0.0);
            assertTrue(optimizer.getAccelerometerBaseNoiseLevel() > 0.0);
            final var accelerometerBaseNoiseLevel1 = optimizer.getAccelerometerBaseNoiseLevelAsMeasurement();
            assertEquals(accelerometerBaseNoiseLevel1.getValue().doubleValue(),
                    Math.sqrt(optimizer.getAccelerometerBaseNoiseLevel()), 0.0);
            assertEquals(AccelerationUnit.METERS_PER_SQUARED_SECOND, accelerometerBaseNoiseLevel1.getUnit());
            final var accelerometerBaseNoiseLevel2 = new Acceleration(1.0,
                    AccelerationUnit.FEET_PER_SQUARED_SECOND);
            optimizer.getAccelerometerBaseNoiseLevelAsMeasurement(accelerometerBaseNoiseLevel2);
            assertEquals(accelerometerBaseNoiseLevel1, accelerometerBaseNoiseLevel2);
            assertTrue(optimizer.getGyroscopeBaseNoiseLevelPsd() > 0.0);
            assertTrue(optimizer.getGyroscopeBaseNoiseLevelRootPsd() > 0.0);
            assertEquals(Math.sqrt(optimizer.getGyroscopeBaseNoiseLevelPsd()),
                    optimizer.getGyroscopeBaseNoiseLevelRootPsd(), SMALL_ABSOLUTE_ERROR);
            assertTrue(optimizer.getAccelerometerBaseNoiseLevelPsd() > 0.0);
            assertEquals(optimizer.getAccelerometerBaseNoiseLevelPsd(),
                    Math.pow(optimizer.getAccelerometerBaseNoiseLevelRootPsd(), 2.0), SMALL_ABSOLUTE_ERROR);
            // base noise level is variance based, whereas the root PSD is derived from the std norm. For isotropic
            // noise the variance norm is V = sqrt(3) * sigma^2 and the std norm is S = sqrt(3) * sigma, so S = 3^(1/4) *
            // sqrt(V)
            final var expectedRootPsd = Math.sqrt(Math.sqrt(3.0) * optimizer.getAccelerometerBaseNoiseLevel())
                    * Math.sqrt(optimizer.getTimeInterval());
            assertEquals(expectedRootPsd, optimizer.getAccelerometerBaseNoiseLevelRootPsd(), 0.25 * expectedRootPsd);
            assertTrue(optimizer.getGyroscopeBaseNoiseLevelRootPsd() > 0.0);
            assertEquals(Math.sqrt(optimizer.getAccelerometerBaseNoiseLevelPsd()),
                    optimizer.getAccelerometerBaseNoiseLevelRootPsd(), SMALL_ABSOLUTE_ERROR);
            assertTrue(optimizer.getThreshold() > 0.0);
            final var threshold1 = optimizer.getThresholdAsMeasurement();
            assertEquals(Math.sqrt(optimizer.getThreshold()), threshold1.getValue().doubleValue(), 0.0);
            assertEquals(AccelerationUnit.METERS_PER_SQUARED_SECOND, threshold1.getUnit());
            final var threshold2 = new Acceleration(1.0, AccelerationUnit.FEET_PER_SQUARED_SECOND);
            optimizer.getThresholdAsMeasurement(threshold2);
            assertEquals(threshold1, threshold2);
            assertTrue(optimizer.getEstimatedAccelerometerBiasStandardDeviationNorm() > 0.0);
            assertTrue(optimizer.getEstimatedAccelerometerBiasFxVariance() > 0.0);
            assertTrue(optimizer.getEstimatedAccelerometerBiasFyVariance() > 0.0);
            assertTrue(optimizer.getEstimatedAccelerometerBiasFzVariance() > 0.0);
            assertNotNull(optimizer.getEstimatedAccelerometerBiases());

            final var optimalBa = Matrix.newFromArray(optimizer.getEstimatedAccelerometerBiases());
            final var optimalMa = optimizer.getEstimatedAccelerometerMa();

            assertNotNull(optimalBa);
            assertNotNull(optimalMa);

            if (!ba.equals(optimalBa, VERY_LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            if (!ma.equals(optimalMa, ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(ba.equals(optimalBa, VERY_LARGE_ABSOLUTE_ERROR));
            assertTrue(ma.equals(optimalMa, ABSOLUTE_ERROR));

            assertTrue(optimizer.getEstimatedGyroscopeBiasStandardDeviationNorm() > 0.0);
            assertTrue(optimizer.getEstimatedGyroscopeBiasXVariance() > 0.0);
            assertTrue(optimizer.getEstimatedGyroscopeBiasYVariance() > 0.0);
            assertTrue(optimizer.getEstimatedGyroscopeBiasZVariance() > 0.0);
            assertNotNull(optimizer.getEstimatedGyroscopeBiases());

            final var optimalBg = Matrix.newFromArray(optimizer.getEstimatedGyroscopeBiases());
            final var optimalMg = optimizer.getEstimatedGyroscopeMg();
            final var optimalGg = optimizer.getEstimatedGyroscopeGg();

            assertNotNull(optimalBg);
            assertNotNull(optimalMg);
            assertNotNull(optimalGg);

            if (!bg.equals(optimalBg, LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            if (!mg.equals(optimalMg, VERY_LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            if (!gg.equals(optimalGg, 0.0)) {
                continue;
            }
            assertTrue(bg.equals(optimalBg, LARGE_ABSOLUTE_ERROR));
            assertTrue(mg.equals(optimalMg, VERY_LARGE_ABSOLUTE_ERROR));
            assertTrue(gg.equals(optimalGg, 0.0));

            final var optimalHardIron = Matrix.newFromArray(optimizer.getEstimatedMagnetometerHardIron());
            final var optimalMm = optimizer.getEstimatedMagnetometerMm();

            assertNotNull(optimalHardIron);
            assertNotNull(optimalMm);

            if (!hardIron.equals(optimalHardIron, ABSOLUTE_ERROR_MAGNETOMETER)) {
                continue;
            }
            if (!mm.equals(optimalMm, LARGE_ABSOLUTE_ERROR_MAGNETOMETER)) {
                continue;
            }
            assertTrue(hardIron.equals(optimalHardIron, ABSOLUTE_ERROR_MAGNETOMETER));
            assertTrue(mm.equals(optimalMm, LARGE_ABSOLUTE_ERROR_MAGNETOMETER));

            // generate measurements for calibrator using the estimated threshold factor
            // on generator that optimizes calibration
            accelerometerGeneratorMeasurements.clear();
            gyroscopeGeneratorMeasurements.clear();
            magnetometerGeneratorMeasurements.clear();
            generator.reset();
            generator.setThresholdFactor(thresholdFactor);

            for (final var timedBodyKinematics : timedBodyKinematicsAndMagneticFluxDensities) {
                assertTrue(generator.process(timedBodyKinematics));
            }

            // use generated measurements from a generator that used the optimal threshold factor
            accelerometerCalibrator.setMeasurements(accelerometerGeneratorMeasurements);
            // quality scores left by the optimizer belong to the last evaluated threshold factor, not the optimal one
            accelerometerCalibrator.setQualityScores(accelerometerGeneratorMeasurements.stream()
                    .mapToDouble(optimizer.getAccelerometerQualityScoreMapper()::map).toArray());
            gyroscopeCalibrator.setSequences(gyroscopeGeneratorMeasurements);
            // quality scores left by the optimizer belong to the last evaluated threshold factor, not the optimal one
            gyroscopeCalibrator.setQualityScores(gyroscopeGeneratorMeasurements.stream()
                    .mapToDouble(optimizer.getGyroscopeQualityScoreMapper()::map).toArray());
            magnetometerCalibrator.setMeasurements(magnetometerGeneratorMeasurements);
            // quality scores left by the optimizer belong to the last evaluated threshold factor, not the optimal one
            magnetometerCalibrator.setQualityScores(magnetometerGeneratorMeasurements.stream()
                    .mapToDouble(optimizer.getMagnetometerQualityScoreMapper()::map).toArray());

            // calibrate
            try {
                accelerometerCalibrator.calibrate();
                gyroscopeCalibrator.calibrate();
                magnetometerCalibrator.calibrate();
            } catch (final CalibrationException e) {
                continue;
            }

            // check calibration result
            final var estimatedBa = accelerometerCalibrator.getEstimatedBiasesAsMatrix();
            final var estimatedMa = accelerometerCalibrator.getEstimatedMa();

            final var estimatedBg = gyroscopeCalibrator.getEstimatedBiasesAsMatrix();
            final var estimatedMg = gyroscopeCalibrator.getEstimatedMg();
            final var estimatedGg = gyroscopeCalibrator.getEstimatedGg();

            final var estimatedHardIron = magnetometerCalibrator.getEstimatedHardIronAsMatrix();
            final var estimatedMm = magnetometerCalibrator.getEstimatedMm();

            if (!ba.equals(estimatedBa, VERY_LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            if (!ma.equals(estimatedMa, ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(ba.equals(estimatedBa, VERY_LARGE_ABSOLUTE_ERROR));
            assertTrue(ma.equals(estimatedMa, ABSOLUTE_ERROR));

            if (!bg.equals(estimatedBg, LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            if (!mg.equals(estimatedMg, VERY_LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            if (!gg.equals(estimatedGg, 0.0)) {
                continue;
            }
            assertTrue(bg.equals(estimatedBg, LARGE_ABSOLUTE_ERROR));
            assertTrue(mg.equals(estimatedMg, VERY_LARGE_ABSOLUTE_ERROR));
            assertTrue(gg.equals(estimatedGg, 0.0));

            if (!hardIron.equals(estimatedHardIron, ABSOLUTE_ERROR_MAGNETOMETER)) {
                continue;
            }
            if (!mm.equals(estimatedMm, LARGE_ABSOLUTE_ERROR_MAGNETOMETER)) {
                continue;
            }
            assertTrue(hardIron.equals(estimatedHardIron, ABSOLUTE_ERROR_MAGNETOMETER));
            assertTrue(mm.equals(estimatedMm, LARGE_ABSOLUTE_ERROR_MAGNETOMETER));

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    @Override
    public void onOptimizeStart(
            final IntervalDetectorThresholdFactorOptimizer<TimedBodyKinematicsAndMagneticFluxDensity,
                    AccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizerDataSource> optimizer) {
        start++;
        checkLocked((BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer) optimizer);
    }

    @Override
    public void onOptimizeEnd(
            final IntervalDetectorThresholdFactorOptimizer<TimedBodyKinematicsAndMagneticFluxDensity,
                    AccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizerDataSource> optimizer) {
        end++;
        checkLocked((BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer) optimizer);
    }

    @Override
    public void onOptimizeProgressChange(
            final IntervalDetectorThresholdFactorOptimizer<TimedBodyKinematicsAndMagneticFluxDensity,
                    AccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizerDataSource> optimizer,
            final float progress) {
        assertTrue(progress >= 0.0f);
        assertTrue(progress <= 1.0f);
        assertTrue(progress > this.progress);
        if (this.progress == 0.0f) {
            checkLocked((BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer) optimizer);
        }
        this.progress = progress;
    }

    private static void checkLocked(
            final BracketedAccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer optimizer) {
        assertTrue(optimizer.isRunning());
        assertThrows(LockedException.class, () -> optimizer.setDataSource(null));
        assertThrows(LockedException.class, () -> optimizer.setListener(null));
        assertThrows(LockedException.class, () -> optimizer.setAccelerometerCalibrator(null));
        assertThrows(LockedException.class, () -> optimizer.setGyroscopeCalibrator(null));
        assertThrows(LockedException.class, () -> optimizer.setAccelerometerQualityScoreMapper(null));
        assertThrows(LockedException.class, () -> optimizer.setGyroscopeQualityScoreMapper(null));
        assertThrows(LockedException.class, () -> optimizer.setThresholdFactorRange(0.0, 1.0));
        assertThrows(LockedException.class, () -> optimizer.setTimeInterval(0.01));
        assertThrows(LockedException.class, () -> optimizer.setTimeInterval(null));
        assertThrows(LockedException.class, () -> optimizer.setMinStaticSamples(0));
        assertThrows(LockedException.class, () -> optimizer.setMaxDynamicSamples(0));
        assertThrows(LockedException.class, () -> optimizer.setWindowSize(0));
        assertThrows(LockedException.class, () -> optimizer.setInitialStaticSamples(0));
        assertThrows(LockedException.class, () -> optimizer.setInstantaneousNoiseLevelFactor(0.0));
        assertThrows(LockedException.class, () -> optimizer.setBaseNoiseLevelAbsoluteThreshold(0.0));
        assertThrows(LockedException.class, () -> optimizer.setBaseNoiseLevelAbsoluteThreshold(null));
        assertThrows(LockedException.class, () -> optimizer.setMseOptimizer(null));
        assertThrows(LockedException.class, optimizer::optimize);
    }

    @SuppressWarnings("SameParameterValue")
    private void generateTimedBodyKinematicsAndMagneticFluxDensity(
            final NEDFrame nedFrame, final ECEFFrame ecefFrame, final boolean changePosition, final Matrix ma,
            final double accelNoiseRootPSD, final double gyroNoiseRootPSD, final int numSequences,
            final int numMeasurements, final Matrix hardIron, final Matrix mm, final Date timestamp,
            final NEDPosition nedPosition, final double magnetometerNoiseStd) throws WrongSizeException,
            InvalidSourceAndDestinationFrameTypeException, InvalidRotationMatrixException, IOException,
            RotationException {

        final var ba = generateBa();
        final var bg = generateBg();
        final var mg = generateMg();
        final var gg = generateGg();

        final var accelQuantLevel = 0.0;
        final var gyroQuantLevel = 0.0;

        final var errors = new IMUErrors(ba, bg, ma, mg, gg, accelNoiseRootPSD, gyroNoiseRootPSD, accelQuantLevel,
                gyroQuantLevel);

        final var randomizer = new UniformRandomizer();
        final var wmmEstimator = new WMMEarthMagneticFluxDensityEstimator();

        final var noiseRandomizer = new GaussianRandomizer(0.0, magnetometerNoiseStd);

        var nedC = nedFrame.getCoordinateTransformation();
        var cnb = nedC.inverseAndReturnNew();

        // compute ground-truth kinematics that should be generated at provided
        // position, velocity and orientation
        final var trueKinematics = ECEFKinematicsEstimator.estimateKinematicsAndReturnNew(TIME_INTERVAL_SECONDS,
                ecefFrame, ecefFrame);

        // generate initial static samples
        final var initialStaticSamples = TriadStaticIntervalDetector.DEFAULT_INITIAL_STATIC_SAMPLES;
        final var random = new Random();
        generateStaticSamples(initialStaticSamples, trueKinematics, errors, random, 0, hardIron, mm,
                wmmEstimator, timestamp, nedPosition, cnb, noiseRandomizer);

        final var n = Math.max(numSequences + 1, numMeasurements);

        final var staticPeriodLength = 3 * TriadStaticIntervalDetector.DEFAULT_WINDOW_SIZE;
        final var dynamicPeriodLength = TriadStaticIntervalDetector.DEFAULT_WINDOW_SIZE;

        var startSample = initialStaticSamples;
        for (var i = 0; i < n; i++) {
            nedFrame.getPosition(nedPosition);
            nedC = nedFrame.getCoordinateTransformation();
            cnb = nedC.inverseAndReturnNew();

            // generate static samples
            generateStaticSamples(staticPeriodLength, trueKinematics, errors, random, startSample, hardIron, mm, wmmEstimator,
                    timestamp, nedPosition, cnb, noiseRandomizer);
            startSample += staticPeriodLength;

            // generate dynamic samples
            generateDynamicSamples(dynamicPeriodLength, trueKinematics, randomizer, ecefFrame, nedFrame, errors, random,
                    startSample, changePosition, hardIron, mm, wmmEstimator, timestamp, nedPosition, cnb, noiseRandomizer);
            startSample += dynamicPeriodLength;
        }
    }

    private static BodyMagneticFluxDensity generateB(
            final double[] hardIron, final Matrix softIron, final WMMEarthMagneticFluxDensityEstimator wmmEstimator,
            final GaussianRandomizer noiseRandomizer, final Date timestamp, final NEDPosition position,
            final CoordinateTransformation cnb) {

        final var earthB = wmmEstimator.estimate(position, timestamp);

        final var truthMagnetic = BodyMagneticFluxDensityEstimator.estimate(earthB, cnb);
        final var measuredMagnetic = generateMeasuredMagneticFluxDensity(truthMagnetic, hardIron, softIron);

        if (noiseRandomizer != null) {
            measuredMagnetic.setBx(measuredMagnetic.getBx() + noiseRandomizer.nextDouble());
            measuredMagnetic.setBy(measuredMagnetic.getBy() + noiseRandomizer.nextDouble());
            measuredMagnetic.setBz(measuredMagnetic.getBz() + noiseRandomizer.nextDouble());
        }

        return measuredMagnetic;
    }

    private static BodyMagneticFluxDensity generateMeasuredMagneticFluxDensity(
            final BodyMagneticFluxDensity input, final double[] hardIron, final Matrix softIron) {
        return BodyMagneticFluxDensityGenerator.generate(input, hardIron, softIron);
    }

    private static double[] generateHardIron(final UniformRandomizer randomizer) {
        final var result = new double[BodyMagneticFluxDensity.COMPONENTS];
        randomizer.fill(result, MIN_HARD_IRON, MAX_HARD_IRON);
        return result;
    }

    private static Matrix generateSoftIronCommonAxis() {
        final var mm = generateSoftIronGeneral();
        assertNotNull(mm);

        for (var col = 0; col < mm.getColumns(); col++) {
            for (var row = 0; row < mm.getRows(); row++) {
                if (row > col) {
                    mm.setElementAt(row, col, 0.0);
                }
            }
        }
        return mm;
    }

    private static Matrix generateSoftIronGeneral() {
        try {
            return Matrix.createWithUniformRandomValues(BodyMagneticFluxDensity.COMPONENTS,
                    BodyMagneticFluxDensity.COMPONENTS, MIN_SOFT_IRON, MAX_SOFT_IRON);
        } catch (final WrongSizeException ignore) {
            // never happens
            return null;
        }
    }

    private static NEDPosition createPosition(final UniformRandomizer randomizer) {
        final var latitude = Math.toRadians(randomizer.nextDouble(MIN_LATITUDE_DEGREES, MAX_LATITUDE_DEGREES));
        final var longitude = Math.toRadians(randomizer.nextDouble(MIN_LONGITUDE_DEGREES, MAX_LONGITUDE_DEGREES));
        final var height = randomizer.nextDouble(MIN_HEIGHT, MAX_HEIGHT);

        return new NEDPosition(latitude, longitude, height);
    }

    private static long createTimestamp(final UniformRandomizer randomizer) {
        return randomizer.nextLong(START_TIMESTAMP_MILLIS, END_TIMESTAMP_MILLIS);
    }

    private static NEDFrame generateFrame() throws InvalidSourceAndDestinationFrameTypeException {
        final var randomizer = new UniformRandomizer();
        final var latitude = Math.toRadians(randomizer.nextDouble(MIN_LATITUDE_DEGREES, MAX_LATITUDE_DEGREES));
        final var longitude = Math.toRadians(randomizer.nextDouble(MIN_LONGITUDE_DEGREES, MAX_LONGITUDE_DEGREES));
        final var height = randomizer.nextDouble(MIN_HEIGHT, MAX_HEIGHT);
        final var nedPosition = new NEDPosition(latitude, longitude, height);

        final var roll = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var pitch = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var yaw = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var nedC = new CoordinateTransformation(roll, pitch, yaw, FrameType.BODY_FRAME,
                FrameType.LOCAL_NAVIGATION_FRAME);

        return new NEDFrame(nedPosition, nedC);
    }

    private static Matrix generateBa() {
        return Matrix.newFromArray(new double[]{
                900 * MICRO_G_TO_METERS_PER_SECOND_SQUARED,
                -1300 * MICRO_G_TO_METERS_PER_SECOND_SQUARED,
                800 * MICRO_G_TO_METERS_PER_SECOND_SQUARED});
    }

    private static Matrix generateBg() {
        return Matrix.newFromArray(new double[]{
                -9 * DEG_TO_RAD / 3600.0,
                13 * DEG_TO_RAD / 3600.0,
                -8 * DEG_TO_RAD / 3600.0});
    }

    private static Matrix generateMaCommonAxis() throws WrongSizeException {
        final var result = new Matrix(3, 3);
        result.fromArray(new double[]{
                500e-6, -300e-6, 200e-6,
                0.0, -600e-6, 250e-6,
                0.0, 0.0, 450e-6
        }, false);

        return result;
    }

    private static Matrix generateMaGeneral() throws WrongSizeException {
        final var result = new Matrix(3, 3);
        result.fromArray(new double[]{
                500e-6, -300e-6, 200e-6,
                -150e-6, -600e-6, 250e-6,
                -250e-6, 100e-6, 450e-6
        }, false);

        return result;
    }

    private static Matrix generateMg() throws WrongSizeException {
        final var result = new Matrix(3, 3);
        result.fromArray(new double[]{
                400e-6, -300e-6, 250e-6,
                0.0, -300e-6, -150e-6,
                0.0, 0.0, -350e-6
        }, false);

        return result;
    }

    private static Matrix generateGg() throws WrongSizeException {
        final var result = new Matrix(3, 3);
        final var tmp = DEG_TO_RAD / (3600 * 9.80665);
        result.fromArray(new double[]{
                0.9 * tmp, -1.1 * tmp, -0.6 * tmp,
                -0.5 * tmp, 1.9 * tmp, -1.6 * tmp,
                0.3 * tmp, 1.1 * tmp, -1.3 * tmp
        }, false);

        return result;
    }

    private static double getAccelNoiseRootPSD() {
        return 100.0 * MICRO_G_TO_METERS_PER_SECOND_SQUARED;
    }

    private static double getGyroNoiseRootPSD() {
        return 0.01 * DEG_TO_RAD / 60.0;
    }

    private void generateStaticSamples(
            final int numSamples, final BodyKinematics trueKinematics, final IMUErrors errors, final Random random,
            final int startSample, final Matrix hardIron, final Matrix mm,
            final WMMEarthMagneticFluxDensityEstimator wmmEstimator, final Date timestamp,
            final NEDPosition nedPosition, final CoordinateTransformation cnb,
            final GaussianRandomizer noiseRandomizer) {

        for (int i = 0, j = startSample; i < numSamples; i++, j++) {

            final var measuredKinematics = BodyKinematicsGenerator.generate(TIME_INTERVAL_SECONDS, trueKinematics,
                    errors, random);

            final var b = generateB(hardIron.getBuffer(), mm, wmmEstimator, noiseRandomizer, timestamp, nedPosition,
                    cnb);

            final var tkb = new TimedBodyKinematicsAndMagneticFluxDensity();
            tkb.setKinematics(measuredKinematics);
            tkb.setMagneticFluxDensity(b);
            tkb.setTimestampSeconds(j * TIME_INTERVAL_SECONDS);

            timedBodyKinematicsAndMagneticFluxDensities.add(tkb);
        }
    }

    @SuppressWarnings("SameParameterValue")
    private void generateDynamicSamples(
            final int numSamples, final BodyKinematics trueKinematics, final UniformRandomizer randomizer,
            final ECEFFrame ecefFrame, final NEDFrame nedFrame, final IMUErrors errors, final Random random,
            final int startSample, final boolean changePosition, final Matrix hardIron, final Matrix mm,
            final WMMEarthMagneticFluxDensityEstimator wmmEstimator, final Date timestamp,
            final NEDPosition nedPosition, final CoordinateTransformation cnb, final GaussianRandomizer noiseRandomizer)
            throws InvalidSourceAndDestinationFrameTypeException, InvalidRotationMatrixException, RotationException {

        final var sqrtTimeInterval = Math.sqrt(TIME_INTERVAL_SECONDS);
        final var specificForceStandardDeviation = getAccelNoiseRootPSD() / sqrtTimeInterval;
        final var angularRateStandardDeviation = getGyroNoiseRootPSD() / sqrtTimeInterval;

        final var deltaX = changePosition ? randomizer.nextDouble(MIN_DELTA_POS_METERS, MAX_DELTA_POS_METERS) : 0.0;
        final var deltaY = changePosition ? randomizer.nextDouble(MIN_DELTA_POS_METERS, MAX_DELTA_POS_METERS) : 0.0;
        final var deltaZ = changePosition ? randomizer.nextDouble(MIN_DELTA_POS_METERS, MAX_DELTA_POS_METERS) : 0.0;

        final var deltaRoll = Math.toRadians(randomizer.nextDouble(MIN_DELTA_ANGLE_DEGREES, MAX_DELTA_ANGLE_DEGREES));
        final var deltaPitch = Math.toRadians(randomizer.nextDouble(MIN_DELTA_ANGLE_DEGREES, MAX_DELTA_ANGLE_DEGREES));
        final var deltaYaw = Math.toRadians(randomizer.nextDouble(MIN_DELTA_ANGLE_DEGREES, MAX_DELTA_ANGLE_DEGREES));

        final var ecefX = ecefFrame.getX();
        final var ecefY = ecefFrame.getY();
        final var ecefZ = ecefFrame.getZ();

        final var nedC = nedFrame.getCoordinateTransformation();

        final var roll = nedC.getRollEulerAngle();
        final var pitch = nedC.getPitchEulerAngle();
        final var yaw = nedC.getYawEulerAngle();

        final var beforeQ = new Quaternion();
        nedC.asRotation(beforeQ);

        final var oldNedFrame = new NEDFrame(nedFrame);
        final var newNedFrame = new NEDFrame();
        final var oldEcefFrame = new ECEFFrame(ecefFrame);
        final var newEcefFrame = new ECEFFrame();

        // dynamic period starts at the current static position and orientation (no sudden jump), otherwise
        // sequences that include static samples next to the motion would be inconsistent with the gravity vectors
        var oldEcefX = ecefX;
        var oldEcefY = ecefY;
        var oldEcefZ = ecefZ;
        var oldRoll = roll;
        var oldPitch = pitch;
        var oldYaw = yaw;

        final var measuredBeforeGravityKinematics = BodyKinematicsGenerator.generate(TIME_INTERVAL_SECONDS,
                trueKinematics, errors, random);
        final var beforeMeanFx = measuredBeforeGravityKinematics.getFx();
        final var beforeMeanFy = measuredBeforeGravityKinematics.getFy();
        final var beforeMeanFz = measuredBeforeGravityKinematics.getFz();

        final var sequence = new BodyKinematicsSequence<StandardDeviationTimedBodyKinematics>();
        sequence.setBeforeMeanSpecificForceCoordinates(beforeMeanFx, beforeMeanFy, beforeMeanFz);

        final var trueSequence = new BodyKinematicsSequence<StandardDeviationTimedBodyKinematics>();
        final var trueTimedKinematicsList = new ArrayList<StandardDeviationTimedBodyKinematics>();

        for (int i = 0, j = startSample; i < numSamples; i++, j++) {
            final var sampleProgress = (double) i / (double) numSamples;

            final var newRoll = oldRoll + interpolate(deltaRoll, sampleProgress);
            final var newPitch = oldPitch + interpolate(deltaPitch, sampleProgress);
            final var newYaw = oldYaw + interpolate(deltaYaw, sampleProgress);
            final var newNedC = new CoordinateTransformation(newRoll, newPitch, newYaw, FrameType.BODY_FRAME,
                    FrameType.LOCAL_NAVIGATION_FRAME);
            final var newNedPosition = oldNedFrame.getPosition();

            newNedFrame.setPosition(newNedPosition);
            newNedFrame.setCoordinateTransformation(newNedC);

            NEDtoECEFFrameConverter.convertNEDtoECEF(newNedFrame, newEcefFrame);

            final var newEcefX = oldEcefX + interpolate(deltaX, sampleProgress);
            final var newEcefY = oldEcefY + interpolate(deltaY, sampleProgress);
            final var newEcefZ = oldEcefZ + interpolate(deltaZ, sampleProgress);

            newEcefFrame.setCoordinates(newEcefX, newEcefY, newEcefZ);

            ECEFtoNEDFrameConverter.convertECEFtoNED(newEcefFrame, newNedFrame);

            final var timestampSeconds = j * TIME_INTERVAL_SECONDS;

            // update true kinematics using new position and rotation
            ECEFKinematicsEstimator.estimateKinematics(TIME_INTERVAL_SECONDS, newEcefFrame, oldEcefFrame,
                    trueKinematics);

            // add error to true kinematics
            final var measuredKinematics = BodyKinematicsGenerator.generate(TIME_INTERVAL_SECONDS, trueKinematics,
                    errors, random);

            final var b = generateB(hardIron.getBuffer(), mm, wmmEstimator, noiseRandomizer, timestamp, nedPosition,
                    cnb);

            final var tkb = new TimedBodyKinematicsAndMagneticFluxDensity();
            tkb.setKinematics(measuredKinematics);
            tkb.setMagneticFluxDensity(b);
            tkb.setTimestampSeconds(timestampSeconds);

            timedBodyKinematicsAndMagneticFluxDensities.add(tkb);

            final var trueTimedKinematics = new StandardDeviationTimedBodyKinematics(new BodyKinematics(trueKinematics),
                    timestampSeconds, specificForceStandardDeviation, angularRateStandardDeviation);
            trueTimedKinematicsList.add(trueTimedKinematics);

            oldNedFrame.copyFrom(newNedFrame);
            oldEcefFrame.copyFrom(newEcefFrame);
            oldRoll = newRoll;
            oldPitch = newPitch;
            oldYaw = newYaw;
            oldEcefX = newEcefX;
            oldEcefY = newEcefY;
            oldEcefZ = newEcefZ;
        }

        trueSequence.setItems(trueTimedKinematicsList);

        final var afterQ = new Quaternion();
        QuaternionIntegrator.integrateGyroSequence(trueSequence, beforeQ, QuaternionStepIntegratorType.RUNGE_KUTTA,
                afterQ);

        final var newNedC = new CoordinateTransformation(afterQ.asInhomogeneousMatrix(), FrameType.BODY_FRAME,
                FrameType.LOCAL_NAVIGATION_FRAME);
        newNedFrame.setCoordinateTransformation(newNedC);

        NEDtoECEFFrameConverter.convertNEDtoECEF(newNedFrame, newEcefFrame);

        // update current ECEF and NED frames
        ecefFrame.copyFrom(newEcefFrame);
        nedFrame.copyFrom(newNedFrame);

        // after the dynamic sequence finishes, update true kinematics for a
        // static sequence at the current frame
        ECEFKinematicsEstimator.estimateKinematics(TIME_INTERVAL_SECONDS, newEcefFrame, newEcefFrame, trueKinematics);
    }

    // This is required to simulate a smooth transition of values during
    // a dynamic period, to avoid a sudden rotation or translation and simulate
    // a more natural behavior.
    private static double interpolate(final double value, final double progress) {
        return -2.0 * (Math.abs(progress - 0.5) - 0.5) * value;
    }

    private void reset() {
        start = 0;
        end = 0;
        progress = 0.0f;
    }

    /**
     * Indicates whether two soft-iron matrices are equivalent up to a rotation.
     * In the general (non common-axis) case, norm-based magnetometer calibrators only determine the soft-iron
     * matrix up to a rotation: if the true field is rotated (t -> R * t), the estimated matrix becomes
     * (I + Mm) * R^T. The product (I + Mm) * (I + Mm)^T does not depend on that rotation, so it is compared instead.
     *
     * @param expected  expected soft-iron matrix.
     * @param estimated estimated soft-iron matrix.
     * @param threshold allowed absolute error.
     * @return true if both matrices are equivalent up to a rotation, false otherwise.
     * @throws WrongSizeException never happens.
     */
    private static boolean softIronEqualsUpToRotation(final Matrix expected, final Matrix estimated,
                                                      final double threshold) throws WrongSizeException {
        final var identity = Matrix.identity(3, 3);
        final var k1 = identity.addAndReturnNew(expected);
        final var k2 = identity.addAndReturnNew(estimated);
        final var g1 = k1.multiplyAndReturnNew(k1.transposeAndReturnNew());
        final var g2 = k2.multiplyAndReturnNew(k2.transposeAndReturnNew());
        return g1.equals(g2, threshold);
    }

    /**
     * Sets the tolerance of the Brent optimizer used to search the threshold factor.
     *
     * @param mseOptimizer optimizer to be configured.
     */
    private static void setMseOptimizerTolerance(
            final com.irurueta.numerical.optimization.BracketedSingleOptimizer mseOptimizer) {
        try {
            ((BrentSingleOptimizer) mseOptimizer).setTolerance(MSE_OPTIMIZER_TOLERANCE);
        } catch (final com.irurueta.numerical.LockedException e) {
            throw new IllegalStateException(e);
        }
    }
}
