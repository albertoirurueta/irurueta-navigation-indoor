# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to
[Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Changed

- The protected field `mInitialLocatedSources` of `NonLinearFingerprintPositionAndRadioSourceEstimator` is now
  `initialLocatedSources`.
- Upgraded internal dependencies to snapshot versions: `irurueta-numerical` from 1.7.1 to 1.9.0-SNAPSHOT,
  `irurueta-geometry` from 1.6.2 to 1.7.0-SNAPSHOT, `irurueta-units` from 1.4.1 to 1.5.0-SNAPSHOT,
  `irurueta-algebra` from 1.4.1 to 1.8.0-SNAPSHOT, and `irurueta-navigation` from 1.8.3 to 1.9.0-SNAPSHOT.
- Declared the Central Portal snapshots repository (`https://central.sonatype.com/repository/maven-snapshots/`) in
  `pom.xml` to resolve these snapshot dependencies.
- `getChiSq()` of `RssiRadioSourceEstimator`, `NonLinearFingerprintPositionEstimator`, and
  `NonLinearFingerprintPositionAndRadioSourceEstimator` now returns the sum of the squared residuals divided by their
  variances, which is no longer divided by the degrees of freedom. The previous value is the new one divided by the
  degrees of freedom (number of samples used in the fit minus number of estimated parameters). No method returns that
  number, so it has to be computed:
  - `RssiRadioSourceEstimator`: the samples are `getReadings().size()`. The parameters are the number of position
    dimensions (2 or 3) if position estimation is enabled, plus one if transmitted power estimation is enabled, plus
    one if path loss exponent estimation is enabled.
  - `NonLinearFingerprintPositionEstimator`: there is one sample for each pair made of a reading of
    `getNearestFingerprints()` whose source is in `getSources()` and a reading of `getFingerprint()` for the same
    source. The parameters are the number of position dimensions.
  - `NonLinearFingerprintPositionAndRadioSourceEstimator`: there is one sample for each pair made of a reading of
    `getNearestFingerprints()` and a reading of `getFingerprint()` for the same source, skipping sources having fewer
    readings in `getNearestFingerprints()` than the number of position dimensions. The parameters are the number of
    position dimensions multiplied by one plus `getEstimatedLocatedSources().size()`.
- Serializable classes, exceptions included, now declare an explicit `serialVersionUID` equal to the default value they
  had before, so their serialized form does not change.
- `Utils`, `AltBeaconUtils`, `BuildInfo` and `PositionEstimatorHelper` are now `final`. They only have private
  constructors, so they could not be subclassed before either.

### Added

- The build now fails at `mvn verify` on Checkstyle, PMD, CPD or SpotBugs violations. `-Dquality.skip=true` skips all
  these checks.

- Release builds now fail if any dependency is a SNAPSHOT version (`maven-enforcer-plugin`). Development
  (`-SNAPSHOT`) builds are not affected.
- Builders, obtained with a static `builder(...)` method and finished with `build()`, for:
  - Beacons and access points: `Beacon`, `BeaconWithPower`, `BeaconLocated{2D,3D}`,
    `BeaconWithPowerAndLocated{2D,3D}`, `WifiAccessPoint`, `WifiAccessPointWithPower`,
    `WifiAccessPointLocated{2D,3D}` and `WifiAccessPointWithPowerAndLocated{2D,3D}`.
  - Readings: `RssiReadingLocated{2D,3D}`, `RangingReading`, `RangingReadingLocated{2D,3D}`,
    `RangingAndRssiReading` and `RangingAndRssiReadingLocated{2D,3D}`.
  - Position estimators: `{Linear,NonLinear}{Rssi,Ranging,RangingAndRssi,Mixed}PositionEstimator{2D,3D}`,
    `Robust{Rssi,Ranging,RangingAndRssi,Mixed}PositionEstimator{2D,3D}` (with `builder(RobustEstimatorMethod)`) and
    `SequentialRobust{RangingAndRssi,Mixed}PositionEstimator{2D,3D}`.
  - Radio source estimators: `{Rssi,Ranging,RangingAndRssi,Mixed}RadioSourceEstimator{2D,3D}`,
    `Robust{Rssi,Ranging,RangingAndRssi}RadioSourceEstimator{2D,3D}` (with `builder(RobustEstimatorMethod)`) and
    `SequentialRobust{RangingAndRssi,Mixed}RadioSourceEstimator{2D,3D}`.
  - Fingerprint estimators: `NonLinearFingerprintPositionEstimator{2D,3D}` (with
    `builder(NonLinearFingerprintPositionEstimatorType)`) and
    `NonLinearFingerprintPositionAndRadioSourceEstimator{2D,3D}`.

  Beacon, access point and reading builders take the required values in `builder(...)`, keep the constructor defaults
  for the rest and validate in `build()`. Estimator builders take no values in `builder()` and name their methods after
  the setters without `set` (`computeAndKeepInliers` and `computeAndKeepResiduals` for the two "enabled" setters).
  `build()` calls the setters in an order that does not depend on the order of the builder calls. A robust method
  ignores, without validating them, the settings it does not support, and when `preliminarySubsetSize` is not given to
  a robust or sequential radio source builder, it is the minimum number of readings required by the estimation flags.

  Java inherits static methods, so a subclass name also reaches the `builder(...)` of its parent when the parameters
  only match the parent's. The result is then the parent's type: `BeaconLocated2D.builder(identifiers, power)` builds
  a plain `Beacon`, `RangingReadingLocated2D.builder(source, distance)` builds a reading without position, and
  `RANSACRobustRssiPositionEstimator2D.builder(RobustEstimatorMethod.PROSAC)` builds a PROSAC estimator. Call
  `builder(...)` on the class named in the list above, with all of its required values.

### Removed

**Breaking:** 1,783 public and protected constructors and 602 `create(...)` overloads have been removed, without a
deprecation period. No other public or protected member has been removed. Every removed value can still be given,
either to a builder or to its setter (value classes have no setters, so use their builder or the all-fields
constructor).

In the lists below, _all constructors except_ means that the listed ones are the only ones left.

#### Beacons, access points and readings

All constructors except the protected `()`, the shortest public one and the all-fields one have been removed from:

| Classes | Shortest constructor kept | Replacement for the removed ones |
|---|---|---|
| `BeaconWithPower` | `(identifiers, transmittedPower)` | `builder(identifiers, transmittedPower)` |
| `BeaconLocated`, `BeaconLocated{2D,3D}` | `(identifiers, transmittedPower, position)` | `builder(identifiers, transmittedPower, position)` of the 2D and 3D classes |
| `BeaconWithPowerAndLocated`, `BeaconWithPowerAndLocated{2D,3D}` | `(identifiers, transmittedPower, position)` | `builder(identifiers, transmittedPower, position)` of the 2D and 3D classes |
| `WifiAccessPointWithPower` | `(bssid, frequency, transmittedPower)` | `builder(bssid, frequency, transmittedPower)` |
| `WifiAccessPointWithPowerAndLocated`, `WifiAccessPointWithPowerAndLocated{2D,3D}` | `(bssid, frequency, transmittedPower, position)` | `builder(bssid, frequency, transmittedPower, position)` of the 2D and 3D classes |
| `RangingReadingLocated`, `RangingReadingLocated{2D,3D}` | `(source, distance, position)` | `builder(source, distance, position)` of the 2D and 3D classes |
| `RangingAndRssiReadingLocated`, `RangingAndRssiReadingLocated{2D,3D}` | `(source, distance, rssi, position)` | `builder(source, distance, rssi, position)` of the 2D and 3D classes |

Each optional parameter of a removed constructor is the builder method of the same name (`frequency`,
`bluetoothAddress`, `beaconTypeCode`, `manufacturer`, `serviceUuid`, `bluetoothName`, `ssid`, `pathLossExponent`,
`transmittedPowerStandardDeviation`, `pathLossExponentStandardDeviation`, `distanceStandardDeviation`,
`rssiStandardDeviation`, `numAttemptedMeasurements`, `numSuccessfulMeasurements` and `positionCovariance`).
`Beacon`, `BeaconIdentifier`, `WifiAccessPoint`, `WifiAccessPointLocated{,2D,3D}`, `RssiReadingLocated{,2D,3D}`,
`RangingReading` and `RangingAndRssiReading` keep all their constructors.

```java
// before
new BeaconWithPower(identifiers, transmittedPower, frequency, pathLossExponent, null, null);
// after
BeaconWithPower.builder(identifiers, transmittedPower)
        .frequency(frequency)
        .pathLossExponent(pathLossExponent)
        .build();
```

#### Position estimators

| Classes | Constructors and factories left | Replacement for the removed ones |
|---|---|---|
| `{Linear,NonLinear}{Rssi,Ranging,RangingAndRssi,Mixed}PositionEstimator{2D,3D}` | `()`, `(listener)`, `(sources, fingerprint)`, `(sources, fingerprint, listener)` | `builder()`, or a kept constructor plus setters |
| `NonLinear{Rssi,Ranging,RangingAndRssi,Mixed}PositionEstimator` (abstract, protected) | `()`, `(listener)` | `setInitialPosition` replaces the removed `(initialPosition)` and `(initialPosition, listener)` |
| `{RANSAC,MSAC,LMedS}Robust{Rssi,Ranging,RangingAndRssi,Mixed}PositionEstimator{2D,3D}` | the same four | `builder(method)` of the `Robust...PositionEstimator{2D,3D}` class, or a kept constructor plus setters |
| `{PROSAC,PROMedS}Robust{Rssi,Ranging,RangingAndRssi,Mixed}PositionEstimator{2D,3D}` | `()`, `(listener)`, `(sourceQualityScores, fingerprintReadingsQualityScores, sources, fingerprint)` and the same with `listener` | as above; use `sourceQualityScores` and `fingerprintReadingsQualityScores` |
| `SequentialRobust{RangingAndRssi,Mixed}PositionEstimator` and their `2D`, `3D` classes | `()`, `(listener)`, `(sourceQualityScores, fingerprintReadingsQualityScores, sources, fingerprint)` and the same with `listener` (protected in the abstract classes) | `builder()` of the 2D and 3D classes, or a kept constructor plus setters |
| `Robust{Rssi,Ranging,RangingAndRssi,Mixed}PositionEstimator{2D,3D}` (factories) | `create()`, `create(method)` | `builder(method)`, or `create(method)` plus setters |

The inputs are the builder methods `sources`, `fingerprint`, `initialPosition`, `sourceQualityScores`,
`fingerprintReadingsQualityScores` and `listener`.

When using setters instead of a builder, the order matters in two cases, which builders handle themselves:

* `NonLinear...PositionEstimator`: `setRadioSourcePositionCovarianceUsed` and `setFallbackDistanceStandardDeviation`
  must be called before `setSources` and `setFingerprint`, so use `()` or `(listener)` if they are needed.
* Robust position estimators: `setEvenlyDistributeReadings(false)` must be called before the quality score setters,
  because while it is enabled (the default) those overwrite the given arrays.

#### Radio source estimators

| Classes | Constructors and factories left | Replacement for the removed ones |
|---|---|---|
| `{Rssi,Ranging,RangingAndRssi,Mixed}RadioSourceEstimator` and their `2D`, `3D` classes | `()`, `(listener)`, `(readings)`, `(readings, listener)` (protected in the abstract classes) | `builder()` of the 2D and 3D classes, or a kept constructor plus setters |
| `{RANSAC,MSAC,LMedS}Robust{Rssi,Ranging,RangingAndRssi}RadioSourceEstimator{2D,3D}` | the same four | `builder(method)` of the `Robust...RadioSourceEstimator{2D,3D}` class |
| `{PROSAC,PROMedS}Robust{Rssi,Ranging,RangingAndRssi}RadioSourceEstimator{2D,3D}` | `()`, `(listener)`, `(qualityScores, readings)`, `(qualityScores, readings, listener)` | `builder(method)`, using `qualityScores` |
| `SequentialRobust{RangingAndRssi,Mixed}RadioSourceEstimator` and their `2D`, `3D` classes | the same four as PROSAC (protected in the abstract classes) | `builder()` of the 2D and 3D classes |
| `Robust{Rssi,Ranging,RangingAndRssi}RadioSourceEstimator` and their `2D`, `3D` classes | protected `()`, `(listener)`, `(readings)`, `(readings, listener)` | `builder(method)` of the 2D and 3D classes |
| `Robust{Rssi,RangingAndRssi}RadioSourceEstimator{2D,3D}` (factories) | `create()`, `create(method)` | `builder(method)` |
| `RobustRangingRadioSourceEstimator{2D,3D}` (factories) | `create(method)` | `builder(method)` |

Builder methods, where the class has the setting: `readings`, `qualityScores`, `initialPosition`,
`initialTransmittedPowerdBm` (the `initialTransmittedPowerdBm` parameter of the removed constructors),
`initialTransmittedPower` (the same value in mW), `initialPathLossExponent` and `listener`.

The kept constructors and `create` overloads of robust estimators set the preliminary subset size from the default
estimation flags. When the flags are changed afterwards with setters, set the preliminary subset size too, or use the
builder, which does it.

```java
// before
RobustRssiRadioSourceEstimator2D.create(qualityScores, readings, initialPosition, listener,
        RobustEstimatorMethod.PROSAC);
// after
RobustRssiRadioSourceEstimator2D.<WifiAccessPoint>builder(RobustEstimatorMethod.PROSAC)
        .qualityScores(qualityScores)
        .readings(readings)
        .initialPosition(initialPosition)
        .listener(listener)
        .build();
```

#### Fingerprint estimators

| Classes | Constructors and factories left | Replacement for the removed ones |
|---|---|---|
| `{First,Second,Third}OrderNonLinearFingerprintPositionEstimator{2D,3D}`, and `NonLinearFingerprintPositionEstimator` with its `2D`, `3D` classes (protected) | `()`, `(listener)`, `(locatedFingerprints, fingerprint, sources)` and the same with `listener` | `builder(type)` of `NonLinearFingerprintPositionEstimator{2D,3D}`, or a kept constructor plus `setInitialPosition` |
| `NonLinearFingerprintPositionEstimator{2D,3D}` (factories) | `create()`, `create(type)` | `builder(type)`, or `create(type)` plus setters |
| `NonLinearFingerprintPositionAndRadioSourceEstimator` (protected) and its `2D`, `3D` classes | `()`, `(listener)`, `(locatedFingerprints, fingerprint)` and the same with `listener` | `builder()` of the 2D and 3D classes, or a kept constructor plus `setInitialPosition` and `setInitialLocatedSources` |

The linear fingerprint estimators keep all their constructors.

## [1.6.2] - 2026-11-25

### Changed

- Upgraded internal dependencies: `irurueta-numerical` to 1.7.1, `irurueta-geometry` to 1.6.2, and
  `irurueta-navigation` to 1.8.3.

## [1.6.1] - 2026-11-16

### Changed

- Upgraded internal dependencies: `irurueta-navigation` to 1.8.2, `irurueta-numerical` to 1.6.1,
  `irurueta-geometry` to 1.6.1, `irurueta-units` to 1.4.1, and `irurueta-algebra` to 1.4.1.

### Fixed

- `BeaconIdentifier.compareTo` now compares same-length identifiers byte by byte as unsigned values, so bytes of
  `0x80` and above sort correctly.

## [1.6.0] - 2026-07-26

### Changed

- Raised the minimum Java version required to build and use this library from Java 17 to Java 21.
- Upgraded internal dependencies: `irurueta-navigation` to 1.8.1, `irurueta-numerical` to 1.6.0,
  `irurueta-geometry` to 1.6.0, `irurueta-units` to 1.4.0, and `irurueta-algebra` to 1.4.0.

### Added

- Documentation covering the RSSI-based, ranging-based, combined, fingerprint-based, and radio source estimator
  hierarchies, including algorithm explanations, equations, and overview diagrams.

## [1.5.0] - 2026-03-04

No user-facing changes in this release; it consists solely of an internal dependency version bump in `pom.xml`
and a minor test-only fix.

## [1.4.0] - 2025-12-18

No user-facing changes in this release; it consists solely of an internal dependency version bump in `pom.xml`
and a minor test-only fix.

## [1.3.2] - 2025-09-23

No user-facing changes in this release; it consists solely of a dependency version bump in `pom.xml` and a
version reference update in `README.md`.

## [1.3.1] - 2025-09-20

No user-facing changes in this release; it consists solely of CI workflow, `README.md`, and Maven build/plugin
tooling updates.

## [1.3.0] - 2025-03-12

### Changed

- Updated internal dependencies `irurueta-numerical`, `irurueta-geometry`, `irurueta-units`, and
  `irurueta-algebra` to 1.3.0, and `irurueta-navigation` to 1.5.0.

## [1.2.0] - 2024-02-09

### Changed

- Raised the minimum Java version required to build and use this library from Java 7 to Java 17.
- Upgraded internal dependencies: `irurueta-numerical` to 1.2.1, `irurueta-navigation` to 1.4.1, and
  `irurueta-geometry`, `irurueta-units`, and `irurueta-algebra` to 1.2.0.
- Renamed the `RobustEstimatorMethod` constants used by the position/radio-source estimator factory methods from
  `LMedS`/`PROMedS` to `LMEDS`/`PROMEDS` as a consequence of the `irurueta-numerical` upgrade — code referencing
  the old constant names will need to be updated (breaking change).

## [1.1.0] - 2021-12-11

### Changed

- Updated internal dependencies `irurueta-numerical`, `irurueta-geometry`, and `irurueta-units` to 1.1.0.
- Updated test dependencies: JUnit to 4.13.2, Hamcrest to 2.2, and Mockito to 4.1.0.

## [1.0.2] - 2021-12-10

No user-facing changes in this release; it consists solely of a CI workflow fix, a `README.md` update, and a
version bump in `pom.xml`.

## [1.0.1] - 2021-12-10

No user-facing changes in this release; it consists solely of a `README.md` update and a version bump in
`pom.xml`.

## [1.0.0] - 2021-12-10

### Added

- Initial release of the indoor positioning library, providing:
  - Core indoor-navigation data model types — readings, fingerprints, and radio sources — in
    `com.irurueta.navigation.indoor`.
  - Fingerprint-based indoor position estimators (`com.irurueta.navigation.indoor.fingerprint`) using RSSI and/or
    ranging readings.
  - Position estimators built on fingerprint and ranging/RSSI data (`com.irurueta.navigation.indoor.position`).
  - Radio source (e.g., WiFi access point) position and path-loss exponent estimators, including robust
    estimators (`com.irurueta.navigation.indoor.radiosource`).

[Unreleased]: https://github.com/albertoirurueta/irurueta-navigation-indoor/compare/1.6.2...HEAD
[1.6.2]: https://github.com/albertoirurueta/irurueta-navigation-indoor/compare/1.6.1...1.6.2
[1.6.1]: https://github.com/albertoirurueta/irurueta-navigation-indoor/compare/1.6.0...1.6.1
[1.6.0]: https://github.com/albertoirurueta/irurueta-navigation-indoor/compare/1.5.0...1.6.0
[1.5.0]: https://github.com/albertoirurueta/irurueta-navigation-indoor/compare/1.4.0...1.5.0
[1.4.0]: https://github.com/albertoirurueta/irurueta-navigation-indoor/compare/1.3.2...1.4.0
[1.3.2]: https://github.com/albertoirurueta/irurueta-navigation-indoor/compare/1.3.1...1.3.2
[1.3.1]: https://github.com/albertoirurueta/irurueta-navigation-indoor/compare/1.3.0...1.3.1
[1.3.0]: https://github.com/albertoirurueta/irurueta-navigation-indoor/compare/1.2.0...1.3.0
[1.2.0]: https://github.com/albertoirurueta/irurueta-navigation-indoor/compare/1.1.0...1.2.0
[1.1.0]: https://github.com/albertoirurueta/irurueta-navigation-indoor/compare/1.0.2...1.1.0
[1.0.2]: https://github.com/albertoirurueta/irurueta-navigation-indoor/compare/1.0.1...1.0.2
[1.0.1]: https://github.com/albertoirurueta/irurueta-navigation-indoor/compare/1.0.0...1.0.1
[1.0.0]: https://github.com/albertoirurueta/irurueta-navigation-indoor/releases/tag/1.0.0
