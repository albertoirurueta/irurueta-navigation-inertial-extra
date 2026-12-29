# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to
[Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Fixed

- `DriftEstimator` and `KalmanDriftEstimator` now apply a new NED orientation to an existing reference frame.
  This also keeps the bias and drift estimators in sync after `RandomWalkEstimator.setNedC` (#46).

## [1.9.1] - 2026-11-29

### Fixed

- The jar no longer contains `com/irurueta/navigation/inertial/calibration/package-info.class`, which clashed with
  `irurueta-navigation-inertial` and broke Android `checkDebugDuplicateClasses`. A build check now fails the `verify`
  phase when the jar shares any class or resource with any of its compile or runtime dependencies.
- `build-info.properties` is generated again next to `BuildInfo` (`com/irurueta/navigation/inertial/calibration`), so
  `BuildInfo` reports the data of the current build instead of a stale file, and the jar no longer ships a
  `com/irurueta/navigation/inertial/build-info.properties` that duplicated the one in `irurueta-navigation-inertial`.

## [1.9.0] - 2026-11-28

### Changed

- Updated dependency versions: `irurueta-numerical` to 1.7.1, `irurueta-geometry` to 1.6.2, `irurueta-navigation` to
  1.8.3, and `irurueta-navigation-inertial` to 1.12.1. Since `irurueta-navigation-inertial` 1.12.0 the static interval
  detector uses a variance-based statistic, so the base noise level and threshold reported by the threshold factor
  optimizers (`getAccelerometerBaseNoiseLevel()`, `getThreshold()`) are now expressed in squared sensor units (e.g.
  (m/s^2)^2), and their measurement-typed getters (`getAccelerometerBaseNoiseLevelAsMeasurement()`,
  `getThresholdAsMeasurement()`, `getBaseNoiseLevelAbsoluteThresholdAsMeasurement()`) return the square root of that
  value so they stay in sensor units.
- The initial gyroscope bias is now applied by default when calibrating gyroscopes in the threshold factor
  optimizers. A new `isInitialGyroscopeBiasUsed()` / `setInitialGyroscopeBiasUsed(boolean)` option (default `true`)
  allows opting out.
- The default combined MSE rules (`DefaultAccelerometerAndGyroscopeMseRule` and
  `DefaultAccelerometerGyroscopeAndMagnetometerMseRule`) now use the accelerometer MSE only.
- `DefaultGyroscopeQualityScoreMapper` now scores sequences depending on their duration (`1 / (1 + duration)`).
- The default threshold factor range `[2, 10]` is kept. With `irurueta-navigation-inertial` 1.12.1 the threshold factor
  refers to the variance-norm statistic (roughly the square of the factor used by previous versions).
- Bracketed threshold factor optimizers now penalise invalid factors with `1e30` instead of `Double.MAX_VALUE`, start
  from the centre of the configured range, and document the limitation of Brent's method on the piecewise-constant
  objective (the exhaustive optimizers are recommended).
- Behaviour changes in `RandomWalkEstimator` and `KalmanDriftEstimator`: the number of drift periods, the reported
  variance values (now population variances) and the Kalman drift values differ from previous releases.
- Getters of estimated calibration results in the threshold factor optimizers (`getEstimatedBiases()`,
  `getEstimatedMa()`, `getEstimatedGg()`, `getEstimatedMg()`, `getEstimatedMm()`, `getEstimatedHardIron()` and their
  accelerometer/gyroscope/magnetometer prefixed variants) and `RandomWalkEstimator.getFixedKinematics()` now return
  copies instead of internal instances.
- Checkstyle, PMD (including CPD) and SpotBugs now use the project configuration (`checkstyle.xml`,
  `pmd-ruleset.xml`, `spotbugs-exclude.xml`) both in the build and in the site reports, and their `check` goals run
  during `verify`.
- Code shared by the threshold factor optimizers has been moved up to remove duplication: threshold factor range,
  measurements generator settings and interval detection results are now implemented by
  `IntervalDetectorThresholdFactorOptimizer`, and the new `BaseAccelerometerAndGyroscopeIntervalDetectorThresholdFactorOptimizer`
  is the parent of `AccelerometerAndGyroscopeIntervalDetectorThresholdFactorOptimizer` and
  `AccelerometerGyroscopeAndMagnetometerIntervalDetectorThresholdFactorOptimizer`. Public methods and constants of the
  existing optimizers are unchanged. `IntervalDetectorThresholdFactorOptimizer` now declares the abstract method
  `evaluateForThresholdFactor(double)`, which custom subclasses must implement.
- `INSLooselyCoupledKalmanConfigCreator.sstGyroscopeNoiseRootPsdSource(...)` has been renamed to
  `setGyroscopeNoiseRootPsdSource(...)` to fix a typo in its name.

### Fixed

- Gyroscope biases are no longer lost when using gyroscope calibrators with known biases.
- `Bracketed*` threshold factor optimizers now always notify a final 100% progress change when optimization
  succeeds. Previously no progress was notified at all when the optimizer converged in very few iterations.
- Threshold factor optimizers no longer report success or stale results: results are reset before each run, and
  `optimize()` throws `IntervalDetectorThresholdFactorOptimizerException` when no threshold factor yields a valid
  calibration.
- `getAccelerometerBaseNoiseLevelPsd()` and `getAccelerometerBaseNoiseLevelRootPsd()` of every threshold factor
  optimizer now return the PSD computed by the measurements generator from the standard deviation of the
  initialization period, instead of deriving it from the base noise level. With `irurueta-navigation-inertial` 1.12.0
  or later that base noise level is variance-based, so the derived PSD had wrong units and gave a wrong accelerometer
  noise PSD to `INSLooselyCoupledKalmanConfigCreator`.
- Bracketed optimizers now set the bracket from the current threshold factor range at the start of `optimize()`, with
  a centre start, instead of ignoring the configured range.
- `RandomWalkEstimator` closes a drift period when `(n + 1) % period == 0`, fixing an off-by-one in period counting.
- `RandomWalkEstimator` computes variances with the Welford recursion (population variance) instead of an
  unstable formula.
- `RandomWalkEstimator.reset()` now also resets its internal drift estimator.
- `KalmanDriftEstimator` feeds static fixes (position and velocity of the reference frame, zero velocity for a static
  body) every epoch interval, rounded up to a whole number of samples so the filter never rejects them, and integrates
  the first sample over one `timeInterval`.
- Exhaustive optimizers iterate by index and always evaluate the maximum threshold factor, also when the range is
  not a multiple of the step. `optimize()` throws `IntervalDetectorThresholdFactorOptimizerException` when the step is
  too small for the range.
- Javadoc corrections in the estimators and optimizers.

## [1.8.1] - 2026-11-17

### Changed

- Updated dependency versions: `irurueta-numerical` to 1.6.1, `irurueta-geometry` to 1.6.1, `irurueta-units` to
  1.4.1, `irurueta-algebra` to 1.4.1, `irurueta-navigation` to 1.8.2, and `irurueta-navigation-inertial` to
  1.10.2. No changes to this library's own source code.

## [1.8.0] - 2026-07-28

### Changed

- Raised the minimum/target Java version from 17 to 21; consumers must build/run against JDK 21 or later.
- Updated internal dependency versions. No changes to this library's own source code in this release.

## [1.7.0] - 2026-03-05

### Changed

- Updated dependency versions: `irurueta-numerical` to 1.5.0, `irurueta-geometry` to 1.5.0, `irurueta-navigation`
  to 1.7.1, and `irurueta-navigation-inertial` to 1.9.0. No changes to this library's own source code in this
  release.

## [1.6.0] - 2026-02-04

### Changed

- Updated the `irurueta-navigation-inertial` dependency to 1.8.0. No changes to this library's own source in
  this release.

## [1.5.0] - 2025-12-27

### Changed

- Updated internal `irurueta-*` dependency versions (`irurueta-numerical`, `irurueta-geometry`,
  `irurueta-navigation`, `irurueta-navigation-inertial`). No changes to this library's own source in this
  release.

## [1.4.2] - 2025-09-23

### Changed

- Updated internal `irurueta-*` dependencies (`irurueta-numerical`, `irurueta-geometry`, `irurueta-algebra`,
  `irurueta-navigation`, `irurueta-navigation-inertial`) to their latest patch versions.

## [1.4.1] - 2025-09-21

### Changed

- Updated compile-scope dependency versions used by consumers: `irurueta-navigation`, `irurueta-navigation-inertial`,
  `irurueta-numerical`, `irurueta-geometry`, `irurueta-units`, and `irurueta-algebra`.

## [1.4.0] - 2025-05-11

### Changed

- Updated transitive dependencies: `irurueta-navigation`, `irurueta-navigation-inertial`, `irurueta-numerical`,
  `irurueta-geometry`, `irurueta-units`, and `irurueta-algebra`.
- Internal code cleanup across the calibration package (naming conventions, type inference); the public API is
  unchanged.

## [1.3.2] - 2024-10-11

No user-facing changes — this release consists solely of a CI workflow configuration fix and the version bump.

## [1.3.1] - 2024-10-11

No user-facing changes — re-released as 1.3.1 with no functional changes (version/metadata only).

## [1.3.0] - 2024-10-11

### Fixed

- `RandomWalkEstimator`: corrected the position-drift variance calculation, which was incorrectly combining
  position and attitude drift terms instead of using the position drift term twice, causing inaccurate position
  drift statistics/variance estimates.

### Changed

- Raised the minimum supported Java version to 17 (previously Java 7); consumers must upgrade their JDK to use
  this version.
- Updated transitive dependencies: `irurueta-navigation`, `irurueta-navigation-inertial`, `irurueta-numerical`,
  `irurueta-geometry`, `irurueta-units`, and `irurueta-algebra`.

## [1.2.0] - 2022-08-01

No user-facing changes — this release consists of test-suite improvements and documentation updates only; no
files under the library's source or resources were modified.

## [1.1.1] - 2022-01-27

### Changed

- Updated the `irurueta-navigation-inertial` dependency to version 1.1.1.

## [1.1.0] - 2021-12-12

### Changed

- Updated compile-scope dependencies on sibling `irurueta-*` libraries (`irurueta-numerical`, `irurueta-geometry`,
  `irurueta-units`, `irurueta-algebra`, `irurueta-navigation`, `irurueta-navigation-inertial`) from 1.0.0 to
  1.1.0.

## [1.0.0] - 2021-12-10

Initial release. This library provides additional GNSS/INS calibration estimators as a companion to
`irurueta-navigation` and `irurueta-navigation-inertial`.

### Added

- `DriftEstimator` / `KalmanDriftEstimator`: estimate accumulated drift in body orientation, position, and
  velocity per unit of time from an already-calibrated IMU.
- `RandomWalkEstimator`: estimates random walk (bias drift) of accelerometer/gyroscope while the device remains
  static.
- `AccelerometerBiasRandomWalkSource` / `GyroscopeBiasRandomWalkSource` interfaces exposing estimated random-walk
  PSD values for accelerometer and gyroscope bias.
- `PositionUncertaintySource`, `VelocityUncertaintySource`, `AttitudeUncertaintySource`,
  `PositionNoiseStandardDeviationSource`, `VelocityNoiseStandardDeviationSource` interfaces exposing
  uncertainty/noise standard deviations from drift/random-walk estimators.
- `IntervalDetectorThresholdFactorOptimizer` framework (accelerometer, gyroscope, magnetometer, and combined
  variants) to find the optimal static-interval-detection threshold factor that minimizes calibration error.
- `Exhaustive*` and `Bracketed*` optimizer implementations (exhaustive grid search and bracketed search) for
  accelerometer, gyroscope, magnetometer, and combined calibration.
- Default quality-score mappers and MSE rules providing ready-to-use scoring strategies for the optimizers.
- `INSLooselyCoupledKalmanConfigCreator` / `INSLooselyCoupledKalmanInitializerConfigCreator` helpers to build INS
  Loosely Coupled Kalman filter/initializer configuration from estimated noise characteristics.
- `DriftEstimationException` and `RandomWalkEstimationException` exception types.
- Listener interfaces (`DriftEstimatorListener`, `RandomWalkEstimatorListener`,
  `IntervalDetectorThresholdFactorOptimizerListener`) for progress/result callbacks.

[Unreleased]: https://github.com/albertoirurueta/irurueta-navigation-inertial-extra/compare/1.9.1...HEAD
[1.9.1]: https://github.com/albertoirurueta/irurueta-navigation-inertial-extra/compare/1.9.0...1.9.1
[1.9.0]: https://github.com/albertoirurueta/irurueta-navigation-inertial-extra/compare/1.8.1...1.9.0
[1.8.1]: https://github.com/albertoirurueta/irurueta-navigation-inertial-extra/compare/1.8.0...1.8.1
[1.8.0]: https://github.com/albertoirurueta/irurueta-navigation-inertial-extra/compare/1.7.0...1.8.0
[1.7.0]: https://github.com/albertoirurueta/irurueta-navigation-inertial-extra/compare/1.6.0...1.7.0
[1.6.0]: https://github.com/albertoirurueta/irurueta-navigation-inertial-extra/compare/1.5.0...1.6.0
[1.5.0]: https://github.com/albertoirurueta/irurueta-navigation-inertial-extra/compare/1.4.2...1.5.0
[1.4.2]: https://github.com/albertoirurueta/irurueta-navigation-inertial-extra/compare/1.4.1...1.4.2
[1.4.1]: https://github.com/albertoirurueta/irurueta-navigation-inertial-extra/compare/1.4.0...1.4.1
[1.4.0]: https://github.com/albertoirurueta/irurueta-navigation-inertial-extra/compare/1.3.2...1.4.0
[1.3.2]: https://github.com/albertoirurueta/irurueta-navigation-inertial-extra/compare/1.3.1...1.3.2
[1.3.1]: https://github.com/albertoirurueta/irurueta-navigation-inertial-extra/compare/1.3.0...1.3.1
[1.3.0]: https://github.com/albertoirurueta/irurueta-navigation-inertial-extra/compare/1.2.0...1.3.0
[1.2.0]: https://github.com/albertoirurueta/irurueta-navigation-inertial-extra/compare/1.1.1...1.2.0
[1.1.1]: https://github.com/albertoirurueta/irurueta-navigation-inertial-extra/compare/1.1.0...1.1.1
[1.1.0]: https://github.com/albertoirurueta/irurueta-navigation-inertial-extra/compare/1.0.0...1.1.0
[1.0.0]: https://github.com/albertoirurueta/irurueta-navigation-inertial-extra/releases/tag/1.0.0
