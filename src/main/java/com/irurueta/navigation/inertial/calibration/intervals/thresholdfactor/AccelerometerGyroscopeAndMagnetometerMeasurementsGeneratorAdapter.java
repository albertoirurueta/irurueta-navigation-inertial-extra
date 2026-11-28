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

import com.irurueta.navigation.LockedException;
import com.irurueta.navigation.inertial.calibration.TimedBodyKinematicsAndMagneticFluxDensity;
import com.irurueta.navigation.inertial.calibration.generators.AccelerometerGyroscopeAndMagnetometerMeasurementsGenerator;
import com.irurueta.navigation.inertial.calibration.intervals.TriadStaticIntervalDetector;
import com.irurueta.units.Acceleration;
import com.irurueta.units.Time;

/**
 * Adapter for measurement generators of accelerometer, gyroscope and magnetometer sensors.
 */
final class AccelerometerGyroscopeAndMagnetometerMeasurementsGeneratorAdapter
        implements MeasurementsGeneratorAdapter<TimedBodyKinematicsAndMagneticFluxDensity> {

    /**
     * Wrapped measurements generator.
     */
    private final AccelerometerGyroscopeAndMagnetometerMeasurementsGenerator generator;

    /**
     * Constructor.
     *
     * @param generator measurements generator to be wrapped.
     */
    AccelerometerGyroscopeAndMagnetometerMeasurementsGeneratorAdapter(
            final AccelerometerGyroscopeAndMagnetometerMeasurementsGenerator generator) {
        this.generator = generator;
    }

    // CPD-OFF: combined measurement generators share no common type, so each one needs its own delegates

    @Override
    public double getTimeInterval() {
        return generator.getTimeInterval();
    }

    @Override
    public void setTimeInterval(final double timeInterval) throws LockedException {
        generator.setTimeInterval(timeInterval);
    }

    @Override
    public Time getTimeIntervalAsTime() {
        return generator.getTimeIntervalAsTime();
    }

    @Override
    public void getTimeIntervalAsTime(final Time result) {
        generator.getTimeIntervalAsTime(result);
    }

    @Override
    public void setTimeInterval(final Time timeInterval) throws LockedException {
        generator.setTimeInterval(timeInterval);
    }

    @Override
    public int getMinStaticSamples() {
        return generator.getMinStaticSamples();
    }

    @Override
    public void setMinStaticSamples(final int minStaticSamples) throws LockedException {
        generator.setMinStaticSamples(minStaticSamples);
    }

    @Override
    public int getMaxDynamicSamples() {
        return generator.getMaxDynamicSamples();
    }

    @Override
    public void setMaxDynamicSamples(final int maxDynamicSamples) throws LockedException {
        generator.setMaxDynamicSamples(maxDynamicSamples);
    }

    @Override
    public int getWindowSize() {
        return generator.getWindowSize();
    }

    @Override
    public void setWindowSize(final int windowSize) throws LockedException {
        generator.setWindowSize(windowSize);
    }

    @Override
    public int getInitialStaticSamples() {
        return generator.getInitialStaticSamples();
    }

    @Override
    public void setInitialStaticSamples(final int initialStaticSamples) throws LockedException {
        generator.setInitialStaticSamples(initialStaticSamples);
    }

    @Override
    public double getInstantaneousNoiseLevelFactor() {
        return generator.getInstantaneousNoiseLevelFactor();
    }

    @Override
    public void setInstantaneousNoiseLevelFactor(final double instantaneousNoiseLevelFactor) throws LockedException {
        generator.setInstantaneousNoiseLevelFactor(instantaneousNoiseLevelFactor);
    }

    @Override
    public double getBaseNoiseLevelAbsoluteThreshold() {
        return generator.getBaseNoiseLevelAbsoluteThreshold();
    }

    @Override
    public void setBaseNoiseLevelAbsoluteThreshold(final double baseNoiseLevelAbsoluteThreshold)
            throws LockedException {
        generator.setBaseNoiseLevelAbsoluteThreshold(baseNoiseLevelAbsoluteThreshold);
    }

    @Override
    public Acceleration getBaseNoiseLevelAbsoluteThresholdAsMeasurement() {
        return generator.getBaseNoiseLevelAbsoluteThresholdAsMeasurement();
    }

    @Override
    public void getBaseNoiseLevelAbsoluteThresholdAsMeasurement(final Acceleration result) {
        generator.getBaseNoiseLevelAbsoluteThresholdAsMeasurement(result);
    }

    @Override
    public void setBaseNoiseLevelAbsoluteThreshold(final Acceleration baseNoiseLevelAbsoluteThreshold)
            throws LockedException {
        generator.setBaseNoiseLevelAbsoluteThreshold(baseNoiseLevelAbsoluteThreshold);
    }

    @Override
    public double getAccelerometerBaseNoiseLevel() {
        return generator.getAccelerometerBaseNoiseLevel();
    }

    @Override
    public double getAccelerometerBaseNoiseLevelRootPsd() {
        return generator.getAccelerometerBaseNoiseLevelRootPsd();
    }

    @Override
    public double getThreshold() {
        return generator.getThreshold();
    }

    @Override
    public void setThresholdFactor(final double thresholdFactor) throws LockedException {
        generator.setThresholdFactor(thresholdFactor);
    }

    @Override
    public TriadStaticIntervalDetector.Status getStatus() {
        return generator.getStatus();
    }

    @Override
    public boolean process(final TimedBodyKinematicsAndMagneticFluxDensity sample) throws LockedException {
        return generator.process(sample);
    }

    @Override
    public void reset() throws LockedException {
        generator.reset();
    }
    // CPD-ON
}
