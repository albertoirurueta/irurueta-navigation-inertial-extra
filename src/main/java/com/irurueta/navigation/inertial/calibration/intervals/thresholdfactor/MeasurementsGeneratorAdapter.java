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
import com.irurueta.navigation.inertial.calibration.intervals.TriadStaticIntervalDetector;
import com.irurueta.units.Acceleration;
import com.irurueta.units.Time;

/**
 * Gives uniform access to the configuration and initialization results of the measurement generators used by
 * threshold factor optimizers, regardless of the kind of sensors they generate measurements for.
 *
 * @param <T> type of data processed by the measurements generator.
 */
public interface MeasurementsGeneratorAdapter<T> {

    /**
     * Gets the time interval between input measurements expressed in seconds (s).
     *
     * @return time interval between input measurements expressed in seconds (s).
     */
    double getTimeInterval();

    /**
     * Sets the time interval between input measurements expressed in seconds (s).
     *
     * @param timeInterval value to be set.
     * @throws LockedException if the generator is busy.
     */
    void setTimeInterval(double timeInterval) throws LockedException;

    /**
     * Gets the time interval between input measurements.
     *
     * @return time interval between input measurements.
     */
    Time getTimeIntervalAsTime();

    /**
     * Gets the time interval between input measurements.
     *
     * @param result instance where the result will be stored.
     */
    void getTimeIntervalAsTime(Time result);

    /**
     * Sets the time interval between input measurements.
     *
     * @param timeInterval value to be set.
     * @throws LockedException if the generator is busy.
     */
    void setTimeInterval(Time timeInterval) throws LockedException;

    /**
     * Gets the minimum number of samples required in a static interval to be taken into account.
     *
     * @return minimum number of samples required in a static interval to be taken into account.
     */
    int getMinStaticSamples();

    /**
     * Sets the minimum number of samples required in a static interval to be taken into account.
     *
     * @param minStaticSamples value to be set.
     * @throws LockedException if the generator is busy.
     */
    void setMinStaticSamples(int minStaticSamples) throws LockedException;

    /**
     * Gets the maximum number of samples allowed in dynamic intervals.
     *
     * @return maximum number of samples allowed in dynamic intervals.
     */
    int getMaxDynamicSamples();

    /**
     * Sets the maximum number of samples allowed in dynamic intervals.
     *
     * @param maxDynamicSamples value to be set.
     * @throws LockedException if the generator is busy.
     */
    void setMaxDynamicSamples(int maxDynamicSamples) throws LockedException;

    /**
     * Gets the length of the number of samples to keep within the window being processed.
     *
     * @return length of the number of samples to keep within the window being processed.
     */
    int getWindowSize();

    /**
     * Sets the length of the number of samples to keep within the window being processed.
     *
     * @param windowSize value to be set.
     * @throws LockedException if the generator is busy.
     */
    void setWindowSize(int windowSize) throws LockedException;

    /**
     * Gets the number of samples to be processed initially while keeping the sensor static.
     *
     * @return number of samples to be processed initially while keeping the sensor static.
     */
    int getInitialStaticSamples();

    /**
     * Sets the number of samples to be processed initially while keeping the sensor static.
     *
     * @param initialStaticSamples value to be set.
     * @throws LockedException if the generator is busy.
     */
    void setInitialStaticSamples(int initialStaticSamples) throws LockedException;

    /**
     * Gets the factor to determine that a sudden movement has occurred during initialization.
     *
     * @return factor to determine that a sudden movement has occurred during initialization.
     */
    double getInstantaneousNoiseLevelFactor();

    /**
     * Sets the factor to determine that a sudden movement has occurred during initialization.
     *
     * @param instantaneousNoiseLevelFactor value to be set.
     * @throws LockedException if the generator is busy.
     */
    void setInstantaneousNoiseLevelFactor(double instantaneousNoiseLevelFactor) throws LockedException;

    /**
     * Gets the overall absolute threshold to determine whether there has been excessive motion during
     * initialization.
     *
     * @return overall absolute threshold to determine whether there has been excessive motion during initialization.
     */
    double getBaseNoiseLevelAbsoluteThreshold();

    /**
     * Sets the overall absolute threshold to determine whether there has been excessive motion during
     * initialization.
     *
     * @param baseNoiseLevelAbsoluteThreshold value to be set.
     * @throws LockedException if the generator is busy.
     */
    void setBaseNoiseLevelAbsoluteThreshold(double baseNoiseLevelAbsoluteThreshold) throws LockedException;

    /**
     * Gets the overall absolute threshold to determine whether there has been excessive motion during
     * initialization.
     *
     * @return overall absolute threshold to determine whether there has been excessive motion during initialization.
     */
    Acceleration getBaseNoiseLevelAbsoluteThresholdAsMeasurement();

    /**
     * Gets the overall absolute threshold to determine whether there has been excessive motion during
     * initialization.
     *
     * @param result instance where the result will be stored.
     */
    void getBaseNoiseLevelAbsoluteThresholdAsMeasurement(Acceleration result);

    /**
     * Sets the overall absolute threshold to determine whether there has been excessive motion during
     * initialization.
     *
     * @param baseNoiseLevelAbsoluteThreshold value to be set.
     * @throws LockedException if the generator is busy.
     */
    void setBaseNoiseLevelAbsoluteThreshold(Acceleration baseNoiseLevelAbsoluteThreshold) throws LockedException;

    /**
     * Gets the accelerometer base noise level detected during initialization.
     *
     * @return accelerometer base noise level detected during initialization.
     */
    double getAccelerometerBaseNoiseLevel();

    /**
     * Gets the accelerometer base noise level root PSD (Power Spectral Density) expressed in (m * s^-1.5).
     *
     * @return accelerometer base noise level root PSD (Power Spectral Density) expressed in (m * s^-1.5).
     */
    double getAccelerometerBaseNoiseLevelRootPsd();

    /**
     * Gets the threshold to determine static/dynamic period changes.
     *
     * @return threshold to determine static/dynamic period changes.
     */
    double getThreshold();

    /**
     * Sets the factor to be applied to the detected base noise level to determine the threshold
     * for static/dynamic period changes.
     *
     * @param thresholdFactor value to be set.
     * @throws LockedException if the generator is busy.
     */
    void setThresholdFactor(double thresholdFactor) throws LockedException;

    /**
     * Gets the status of the interval detector of the generator.
     *
     * @return status of the interval detector of the generator.
     */
    TriadStaticIntervalDetector.Status getStatus();

    /**
     * Processes a sample of data to generate measurements.
     *
     * @param sample sample of data to be processed.
     * @return true if the sample was properly processed, false otherwise.
     * @throws LockedException if the generator is busy.
     */
    boolean process(T sample) throws LockedException;

    /**
     * Resets the generator.
     *
     * @throws LockedException if the generator is busy.
     */
    void reset() throws LockedException;
}
