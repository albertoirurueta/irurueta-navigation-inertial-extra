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
import com.irurueta.navigation.NavigationException;
import com.irurueta.navigation.NotReadyException;
import com.irurueta.navigation.inertial.calibration.CalibrationException;
import com.irurueta.numerical.EvaluationException;
import com.irurueta.numerical.InvalidBracketRangeException;
import com.irurueta.numerical.NumericalException;
import com.irurueta.numerical.SingleDimensionFunctionEvaluatorListener;
import com.irurueta.numerical.optimization.BracketedSingleOptimizer;
import com.irurueta.numerical.optimization.OnIterationCompletedListener;

/**
 * Searches the threshold factor that minimizes the calibration Mean Square Error (MSE) of a threshold factor
 * optimizer by using a {@link BracketedSingleOptimizer}.
 * This class contains the logic shared by all bracketed threshold factor optimizers.
 *
 * @param <T> type of data to be used as input for the optimizer.
 * @param <S> type of data source for the optimizer.
 */
final class BracketedThresholdFactorSearch<T, S extends IntervalDetectorThresholdFactorOptimizerDataSource<T>> {

    /**
     * Large finite value returned as the objective function value for threshold factors that
     * are not valid (detection or calibration failed). A finite value is used instead of
     * {@link Double#MAX_VALUE} to avoid numerical overflow within the bracketed optimizer.
     */
    private static final double INVALID_MSE_PENALTY = 1e30;

    /**
     * Threshold factor optimizer using this search.
     */
    private final IntervalDetectorThresholdFactorOptimizer<T, S> owner;

    /**
     * Listener for optimizer.
     */
    private final SingleDimensionFunctionEvaluatorListener optimizerListener;

    /**
     * Iteration listener for {@link BracketedSingleOptimizer}.
     */
    private final OnIterationCompletedListener iterationCompletedListener;

    /**
     * A bracketed single optimizer to find the threshold factor value that
     * minimizes the Mean Square Error (MSE) for calibration parameters.
     */
    private BracketedSingleOptimizer mseOptimizer;

    /**
     * Constructor.
     *
     * @param owner threshold factor optimizer using this search.
     */
    BracketedThresholdFactorSearch(final IntervalDetectorThresholdFactorOptimizer<T, S> owner) {
        this.owner = owner;

        optimizerListener = point -> {
            try {
                final var mse = owner.evaluateForThresholdFactor(point);
                // invalid evaluations (MAX_VALUE) and non-finite values are mapped to a finite penalty
                return Double.isFinite(mse) && mse < INVALID_MSE_PENALTY ? mse : INVALID_MSE_PENALTY;
            } catch (final CalibrationException | IntervalDetectorThresholdFactorOptimizerException ignore) {
                // detection or calibration failed for this threshold factor, so it is not valid
                return INVALID_MSE_PENALTY;
            } catch (final NavigationException e) {
                throw new EvaluationException(e);
            }
        };

        iterationCompletedListener = (optimizer, iteration, maxIterations) -> {
            if (maxIterations == null) {
                return;
            }

            owner.progress = (float) iteration / (float) maxIterations;
            owner.checkAndNotifyProgress();
        };
    }

    /**
     * Gets the bracketed single optimizer used to find the threshold factor value
     * that minimizes the Mean Square Error (MSE) for calibration parameters.
     *
     * @return optimizer to find the threshold factor value that minimizes the
     * MSE for calibration parameters.
     */
    BracketedSingleOptimizer getMseOptimizer() {
        return mseOptimizer;
    }

    /**
     * Sets the bracketed single optimizer used to find the threshold factor value
     * that minimizes the Mean Square Error (MSE) for calibration parameters.
     *
     * @param optimizer optimizer to find the threshold factor value that minimizes
     *                  the MSE for calibration parameters.
     * @throws LockedException if optimizer is already running.
     */
    void setMseOptimizer(final BracketedSingleOptimizer optimizer) throws LockedException {
        if (owner.running) {
            throw new LockedException();
        }

        try {
            if (optimizer != null) {
                optimizer.setListener(optimizerListener);
                optimizer.setOnIterationCompletedListener(iterationCompletedListener);
            }
            mseOptimizer = optimizer;
            if (optimizer != null) {
                updateBracket();
            }
        } catch (final com.irurueta.numerical.LockedException e) {
            throw new LockedException(e);
        }
    }

    /**
     * Sets the bracketed single optimizer when the threshold factor optimizer is being constructed.
     *
     * @param optimizer optimizer to find the threshold factor value that minimizes
     *                  the MSE for calibration parameters.
     */
    void initMseOptimizer(final BracketedSingleOptimizer optimizer) {
        try {
            setMseOptimizer(optimizer);
        } catch (final LockedException ignore) {
            // never happens
        }
    }

    /**
     * Indicates whether an optimizer has been provided.
     *
     * @return true if an optimizer is available, false otherwise.
     */
    boolean isReady() {
        return mseOptimizer != null;
    }

    /**
     * Optimizes the threshold factor for a static interval detector or measurement
     * generator to minimize MSE (Mean Square Error) of estimated
     * calibration parameters.
     *
     * @return optimized threshold factor.
     * @throws NotReadyException                                 if the optimizer is not ready to start optimization.
     * @throws LockedException                                   if optimizer is already running.
     * @throws IntervalDetectorThresholdFactorOptimizerException if optimization fails for
     *                                                           some reason, or if no threshold
     *                                                           factor produced a valid calibration
     *                                                           result (in which case no result is kept).
     */
    double optimize() throws NotReadyException, LockedException, IntervalDetectorThresholdFactorOptimizerException {
        if (owner.running) {
            throw new LockedException();
        }

        if (!owner.isReady()) {
            throw new NotReadyException();
        }

        try {
            owner.running = true;

            owner.initProgress();

            if (owner.listener != null) {
                owner.listener.onOptimizeStart(owner);
            }

            owner.resetResults();
            updateBracket();
            mseOptimizer.minimize();

            if (owner.minMse >= INVALID_MSE_PENALTY) {
                // no threshold factor produced a valid calibration result
                throw new IntervalDetectorThresholdFactorOptimizerException();
            }

            if (owner.listener != null) {
                // the bracketed optimizer can converge in so few iterations that no progress change is
                // ever notified, so completion is always notified
                owner.notifyProgressCompleted();
                owner.listener.onOptimizeEnd(owner);
            }

            return owner.optimalThresholdFactor;
        } catch (final com.irurueta.numerical.LockedException e) {
            throw new LockedException(e);
        } catch (final NumericalException e) {
            throw new IntervalDetectorThresholdFactorOptimizerException(e);
        } finally {
            owner.running = false;
        }
    }

    /**
     * Updates the bracket of the MSE optimizer so that it spans the current threshold factor
     * range, using the centre of the range as intermediate point.
     *
     * @throws com.irurueta.numerical.LockedException if the MSE optimizer is locked.
     */
    private void updateBracket() throws com.irurueta.numerical.LockedException {
        final var centre = 0.5 * (owner.minThresholdFactor + owner.maxThresholdFactor);
        try {
            mseOptimizer.setBracket(owner.minThresholdFactor, centre, owner.maxThresholdFactor);
        } catch (final InvalidBracketRangeException ignore) {
            // never happens because the threshold factor range is validated when set
        }
    }
}
