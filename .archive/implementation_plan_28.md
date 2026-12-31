# Implementation Plan: Replace redundant constructors by builders

## Task summary

Source: GitHub issue #28
Base branch: develop
Evidence: text; target: pr

Add builders to beacons, access points, readings and estimators, keep a small set of constructors and remove the rest:
constructors in `src/main/java` go from 2,579 to 796 and `create(...)` overloads from 632 to 30. Breaking changes are accepted
and there is no deprecation period. The whole issue is done in one branch and one pull request (decided by the user).

The builder methods (sections 1 and 2), kept constructors (section 3) and per-class counts (section 4) are in the body of the
issue: **read it before each task** (`gh issue view 28`).

Choices made without asking, open to challenge in review:

- **Same shape as `irurueta-navigation`** (its issue #50, already implemented): methods of estimator builders store a deferred call
  to the setter, and `build()` runs the stored calls in a fixed order on an instance made with the no-argument constructor.
  Overloads and alternatives of one input (`initialTransmittedPower` and `initialTransmittedPowerdBm`) write the same field, so
  the last call wins. An explicit `null` reaches the setter, which accepts or rejects it as today.
- **Deviations from the order in the issue:** the builders of `NonLinear...PositionEstimator` apply
  `radioSourcePositionCovarianceUsed` and `fallbackDistanceStandardDeviation` before the inputs. Their setters do not rebuild the
  internal data, which is computed when the sources and the fingerprint are set, so applied later they would have no effect. The builders of robust position estimators apply `evenlyDistributeReadings`
  first, not in step 5. With that flag on (the default), `setSourceQualityScores` and `setFingerprintReadingsQualityScores`
  rebuild the internal data and overwrite the arrays given by the caller, so applying `false` afterwards would be too late.
  The builders of `Linear...` estimators also apply `homogeneousLinearSolverUsed` first, because `getMinRequiredSources()`
  depends on it.
- **Settings that a robust method does not support** reach package-private setters in the robust base classes that do nothing,
  overridden by the public setters of the classes that support them. No new public API and no `instanceof` chains.
- **`Beacon.builder(...)` and `BeaconWithPower.builder(...)` return `Builder<?, ?>`.** Both take `(identifiers, transmittedPower)`,
  so the second hides the first and Java requires a compatible return type. A prototype compiles and chains correctly.
- **Constructors of the value classes are removed last.** The tests of the other packages use them, and most of those tests
  disappear with the estimator constructors.
- **The dependency on `irurueta-navigation` stays at 1.9.0-SNAPSHOT.** It already contains the builders of its issue #50, but
  there is no release yet. The enforcer rule in `pom.xml` prevents releasing this library until there is one.
- **The project version is not changed.** The release process decides the major version. `whats-new.adoc` is only updated on
  releases.

Open clarifications: none

## Acceptance criteria coverage

The issue lists tasks instead of acceptance criteria, so they are quoted or derived from it.

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "Beacons, access points and readings: builders, removals, tests." | unit tests `{Beacon,WifiAccessPoint,...Reading}...BuilderTest`; constructor count | Task 2, Task 3, Task 19, Task 20 | text |
| 2 | "Position estimators: builders, removals, tests." | unit tests `*PositionEstimator{2D,3D}BuilderTest`; constructor count | Task 4, Task 5, Task 6, Task 11, Task 12, Task 13 | text |
| 3 | "Radio source estimators: builders, removals, tests." | unit tests `*RadioSourceEstimator{2D,3D}BuilderTest`; constructor count | Task 7, Task 8, Task 9, Task 14, Task 15, Task 16, Task 17 | text |
| 4 | "Fingerprint estimators: builders, removals, tests." | unit tests `NonLinearFingerprint*BuilderTest`; constructor count | Task 10, Task 18 | text |
| 5 | "an empty estimator builder equals `()`; every method reaches its getter; invalid values are rejected; the call order does not change the result [...]; each robust method returns its class" | the unit tests above | Task 4, Task 5, Task 6, Task 7, Task 8, Task 9, Task 10 | text |
| 6 | "For immutable classes, a builder with only the required values equals the shortest constructor." | the unit tests above | Task 2, Task 3 | text |
| 7 | "Before deleting a block that checks `IllegalArgumentException`, make sure a setter, kept constructor or builder test covers the same rule." | unit tests; the rule-to-test list in the progress note of each removal task | Task 11, Task 12, Task 13, Task 14, Task 15, Task 16, Task 17, Task 18, Task 19, Task 20 | text |
| 8 | "Replace internal uses of removed constructors." | main sources compile; full unit test suite | Task 19, Task 20 | text |
| 9 | "Wait for the irurueta-navigation release [...] and update the dependency." | manual: `pom.xml` uses 1.9.0-SNAPSHOT, which has the builders; the release version is set when it exists | Task 1 | none |
| 10 | "Update the examples in `README.md`, `fingerprint-position.adoc`, `position-combined.adoc`, `position-ranging.adoc`, `position-rssi.adoc` and `radiosource-estimation.adoc`." | search for removed signatures, examples compile, Antora build | Task 22 | none |
| 11 | "Changelog: list the removed constructors and what replaces them." | manual: read `CHANGELOG.md` | Task 21 | none |
| 12 | derived: 796 constructors and 30 `create` remain, and no other public or protected member disappears | counting script and `javap -protected` diff with the baseline | Task 1, Task 23 | text |
| 13 | derived: all tests pass, and coverage and static analysis do not regress | full suite, JaCoCo, Checkstyle, PMD and SpotBugs compared with the baseline | Task 1, Task 23 | text |

## Current code state

- Single-module Maven library (Java 21, JUnit 5, Mockito, no wrapper), version 1.7.0-SNAPSHOT. Main code in
  `src/main/java/com/irurueta/navigation/indoor/{.,position,radiosource,fingerprint}`, tests mirrored in `src/test/java`
  (3,815 `@Test`, about 405,000 lines). Checkstyle, PMD and SpotBugs are reports, they do not fail the build. There is no
  `CLAUDE.md`.
- Counts reproduced at 9b8c588 with
  `python3 -I /private/tmp/claude-501/s/249998965119/scratchpad/issue28/count.py` (run at the repository root): 2,579
  constructors and 632 `create`, the figures of the issue. The script ignores constructors of nested builders.
- **Values** (`indoor`), immutable, no setters:
  - `Beacon` ← `BeaconWithPower` ← `BeaconWithPowerAndLocated` ← 2D, 3D; `Beacon` ← `BeaconLocated` ← 2D, 3D.
  - `WifiAccessPoint` with the same four branches.
  - `RssiReading` ← `RssiReadingLocated`, `RangingReading` ← `RangingReadingLocated`, `RangingAndRssiReading` ←
    `RangingAndRssiReadingLocated`, each ← 2D, 3D.
  - Their all-fields constructors chain to constructors that will be removed.
- **Position** (`indoor/position`):
  - `PositionEstimator` ← `{Rssi,Ranging,RangingAndRssi,Mixed}PositionEstimator` ← `Linear...` and `NonLinear...` ← 2D, 3D.
    The settings of the non-linear ones are declared separately in each of the four `NonLinear...` bases.
  - `RobustPositionEstimator` ← `Robust{Rssi,Ranging,RangingAndRssi,Mixed}PositionEstimator` ← 2D, 3D ← RANSAC, LMedS, MSAC,
    PROSAC, PROMedS. Most setters delegate to a `RobustLaterationSolver`. Quality score setters do nothing in the base.
  - `SequentialRobust{Mixed,RangingAndRssi}PositionEstimator` ← 2D, 3D; no common base with the others.
- **Radio source** (`indoor/radiosource`):
  - `RadioSourceEstimator` ← `{Rssi,Ranging,RangingAndRssi,Mixed}RadioSourceEstimator` ← 2D, 3D.
  - `RobustRadioSourceEstimator` ← `Robust{Rssi,Ranging,RangingAndRssi}RadioSourceEstimator` ← 2D, 3D ← the five methods.
  - `SequentialRobust{Mixed,RangingAndRssi}RadioSourceEstimator` ← 2D, 3D.
  - `getMinReadings()` depends on the estimation flags. `positionEstimationEnabled` only exists in the RSSI ones. The preliminary
    subset sizes are computed only in the constructors.
- **Fingerprint** (`indoor/fingerprint`): `BaseFingerprintPositionEstimator` ← `FingerprintPositionEstimator` ←
  `NonLinearFingerprintPositionEstimator` ← 2D, 3D ← First, Second and Third order;
  `BaseFingerprintPositionAndRadioSourceEstimator` ← `FingerprintPositionAndRadioSourceEstimator` ←
  `NonLinearFingerprintPositionAndRadioSourceEstimator` ← 2D, 3D.
- `setThreshold` is in RANSAC, MSAC and PROSAC; `setStopThreshold` in LMedS and PROMedS; `setComputeAndKeepInliersEnabled` and
  `setComputeAndKeepResidualsEnabled` in RANSAC and PROSAC; quality scores in PROSAC and PROMedS.
- Main code uses located value constructors when creating estimated sources (`radiosource`,
  `NonLinearFingerprintPositionAndRadioSourceEstimator`) and inner readings (Mixed, RangingAndRssi and Sequential estimators).
  Estimators are created internally only with `()` and `create(method)`, which are kept.
- Precedent: `../irurueta-navigation/.archive/implementation_plan_50.md` and the builders of `LaterationSolver`,
  `RobustLaterationSolver` (settings in an `EnumMap` whose enum order is the fixed order) and `RobustLateration2DSolver`.

### Shape of the estimator builders

```java
// package-private, one in each of position, radiosource and fingerprint
@FunctionalInterface
interface BuilderSetting<E> {
    void applyTo(E estimator) throws LockedException;
}

// nested in the abstract base; public so that its methods are visible, package-private constructor
public abstract static class Builder<..., E extends PositionEstimator<...>, B extends Builder<..., E, B>> {
    private BuilderSetting<E> sources;

    Builder() { }

    public B sources(final List<? extends RadioSourceLocated<P>> sources) {
        this.sources = estimator -> estimator.setSources(sources);
        return self();
    }

    public E build() { ... }      // create(), then the stored settings in the fixed order

    abstract B self();
    abstract E create();
}

// in each concrete class (or abstract robust 2D/3D class, with builder(RobustEstimatorMethod))
public static Builder builder() { return new Builder(); }
public static final class Builder extends ... { ... }
```

- Method names are the setter names without `set`. Exceptions, as in `irurueta-navigation`: `computeAndKeepInliers` and
  `computeAndKeepResiduals`.
- `build()` does not declare `LockedException` (it is caught, `// never happens`), can be called more than once and returns a new
  instance each time. Its Javadoc lists the exceptions of the setters.
- Value builders hold values in fields that start at the current defaults, and `build()` calls the all-fields constructor.

### Rules for every task

- Complete Javadoc on every new public and protected member, and the license header on every new file. Follow the style of the
  surrounding code (`final`, `var`, 120 columns). New test names follow the existing `testXxx` style.
- Do not change the behavior of setters or kept constructors, and do not add setters to the value classes.
- Tests of builders go in a new class `<Class>BuilderTest`. Estimators have no `equals`: compare them through all their getters.
- Removals: keep only the constructors in section 3 of the issue, check each class with `count.py` or `javap`, and remove
  unused imports and private helpers. In the tests, delete the blocks of the removed overloads and keep the others. Before
  deleting a block that checks `IllegalArgumentException`, find the setter, kept constructor or builder test that covers the same
  rule, or add it, and list each rule with its test in the progress note. Rewrite the setup of other tests with a kept
  constructor, setters or the builder. Never delete a test that does not test a removed overload.
- If a script is used for bulk edits, review its diff by class family before continuing.
- Do not commit, and do not touch the untracked `.DS_Store` files or `.secrets.baseline`.
- Run tests and gates through the `iru-gate-runner` agent.

## Implementation steps

### Group 1 — Baseline (Parallelizable: yes)

- [x] Task 1. Record the baseline before any change, without changing sources
  - [x] Task 1.1. Check that `mvn dependency:tree` resolves `irurueta-navigation` 1.9.0-SNAPSHOT and that its jar has
    `RobustLateration2DSolver$Builder`
  - [x] Task 1.2. Run the full unit test suite, coverage and Checkstyle, PMD and SpotBugs through `iru-gate-runner`, and record the
    number of tests, issues, and line and branch coverage of the four packages in the progress note
  - [x] Task 1.3. Save outside the repository the sorted `javap -protected` output of all main classes and the output of `count.py`
    (2,579 and 632). Task 23 repeats both

  Progress note (baseline at 9b8c588):
  - `irurueta-navigation` 1.9.0-SNAPSHOT resolves (build 20261231.151213-34) and has `RobustLateration2DSolver$Builder`.
  - Tests: 3,815 run, 0 failures, 0 errors, 0 skipped.
  - Coverage line / branch: `indoor` 98.47% / 86.59%, `position` 97.96% / 88.63%, `radiosource` 96.06% / 92.35%,
    `fingerprint` 95.83% / 83.61%, total 96.98% (19040/19632) / 89.78% (5876/6545).
  - Static analysis: Checkstyle 26,188, PMD 46 (the XML report; a summary first said 0), SpotBugs 804.
  - Security: 18 untriaged findings already present (workflows and `.claude` skill references), none new.
  - Counts: 2,579 constructors, 632 `create`. `javap -protected` output (5,548 lines), counts, coverage CSV and analysis XML
    reports are in `/private/tmp/claude-501/s/249998965119/scratchpad/issue28/` (`api.py` regenerates the API listing).

### Group 2 — Builders of beacons, access points and readings (Parallelizable: yes — disjoint files)

- [x] Task 2. Builders of beacons and access points _(java)_ — 16 classes, 12 `...BuilderTest` (72 tests); 100% line coverage on new lines; no new PMD issues.
  - [x] Task 2.1. `Beacon.Builder<T extends Beacon, B extends Builder<T, B>>` with `frequency`, `bluetoothAddress`,
    `beaconTypeCode`, `manufacturer`, `serviceUuid` and `bluetoothName`; `BeaconWithPower.Builder<T, B>` extends it with
    `pathLossExponent`, `transmittedPowerStandardDeviation` and `pathLossExponentStandardDeviation`. `Beacon.builder(identifiers,
    transmittedPower)` and `BeaconWithPower.builder(identifiers, transmittedPower)` return `Builder<?, ?>` of their class, made with
    a private nested implementation. Defaults: `DEFAULT_FREQUENCY`, `serviceUuid = -1`, `DEFAULT_PATH_LOSS_EXPONENT`
  - [x] Task 2.2. Builders of `BeaconLocated{2D,3D}` and `BeaconWithPowerAndLocated{2D,3D}`, with
    `builder(identifiers, transmittedPower, position)` and `positionCovariance`. Share what is common through abstract builders in
    `BeaconLocated` and `BeaconWithPowerAndLocated`
  - [x] Task 2.3. The same for `WifiAccessPoint` (`builder(bssid, frequency)`, `ssid`), `WifiAccessPointWithPower`
    (`builder(bssid, frequency, transmittedPower)`), `WifiAccessPointLocated{2D,3D}` (`builder(bssid, frequency, position)`) and
    `WifiAccessPointWithPowerAndLocated{2D,3D}` (`builder(bssid, frequency, transmittedPower, position)`)
  - [x] Task 2.4. Add a `...BuilderTest` for each of the 12 concrete classes: only required values equals the shortest constructor
    (all getters, and `equals` where it exists); every method reaches its getter; each invalid value rejected by the constructor
    is rejected in `build()`; call order does not matter; two `build()` calls return different instances; `build()` returns the
    exact class
- [x] Task 3. Builders of readings _(java)_ — 11 classes, 8 `...BuilderTest` (56 tests); 100% line coverage on new lines; no new PMD issues.
  - [x] Task 3.1. `RangingReading.builder(source, distance)` and `RangingAndRssiReading.builder(source, distance, rssi)`, with
    `distanceStandardDeviation`, `rssiStandardDeviation` where it applies, `numAttemptedMeasurements` and
    `numSuccessfulMeasurements` (default `DEFAULT_NUM_MEASUREMENTS`)
  - [x] Task 3.2. `RangingReadingLocated{2D,3D}.builder(source, distance, position)`,
    `RangingAndRssiReadingLocated{2D,3D}.builder(source, distance, rssi, position)` and
    `RssiReadingLocated{2D,3D}.builder(source, rssi, position)`, adding `positionCovariance`
  - [x] Task 3.3. The Javadoc says that code running once per measurement should use the shortest constructor
  - [x] Task 3.4. Add a `...BuilderTest` for each of the 8 concrete classes, with the cases of Task 2.4

  Progress note (Group 2 validated):
  - Tests: 3,943 run, 0 failures, 0 errors, 0 skipped. New lines: 289/289 covered (no branch points). Javadoc builds, no
    warnings on new lines; license headers compliant. Counts still 2,579 constructors and 632 `create`.
  - Accepted new issues: Checkstyle 355 (308 lines over 80 columns, the project uses 120; 47 `HiddenField` in builder
    methods and constructors, the usual style here). SpotBugs 7 `EI_EXPOSE_REP2` (builders keep the caller's position
    covariance `Matrix` or similar without copying, as the constructors do). Checkstyle total 26,543, SpotBugs 811.
  - Builder fields are private, read through package-private accessors. Abstract builders are public
    (`AbstractBuilder` / `AbstractLocatedBuilder` in the readings).
  - Known side effect of static inheritance: a subclass name also reaches the parent's factory, e.g.
    `BeaconLocated2D.builder(identifiers, power)` builds a plain `Beacon`.

### Group 3 — Builders of position estimators (Parallelizable: no — Tasks 5 and 6 use the `BuilderSetting` and shape of Task 4)

- [x] Task 4. Builders of linear and non-linear position estimators _(java)_ — implemented, 16 `...BuilderTest` (112 tests) passing; new lines covered, no new PMD or SpotBugs issues.
  - [x] Task 4.1. Add `position/BuilderSetting.java` and the abstract `PositionEstimator.Builder` with `sources`, `fingerprint`,
    `listener` and `build()`, with a hook to apply settings before the inputs
  - [x] Task 4.2. `Linear{Rssi,Ranging,RangingAndRssi,Mixed}PositionEstimator.Builder` with `homogeneousLinearSolverUsed`, applied
    before the inputs, and the `builder()` of their 2D and 3D classes
  - [x] Task 4.3. `NonLinear{Rssi,Ranging,RangingAndRssi,Mixed}PositionEstimator.Builder` with `initialPosition`,
    `radioSourcePositionCovarianceUsed` and `fallbackDistanceStandardDeviation`, and the `builder()` of their 2D and 3D classes.
    These settings are read when the inputs are set, so apply them before `sources` and `fingerprint`
  - [x] Task 4.4. Add the 16 `...BuilderTest`: empty builder equals `()`; every method reaches its getter; `null` or too few sources and
    `null` fingerprint are rejected in `build()`; every call order gives the same positions, distances and standard deviations; two
    `build()` calls return different instances; a built estimator estimates
- [x] Task 5. Builders of robust position estimators _(java)_ — implemented (`@Override` added to 72 setters in the 40 subclasses), 8 `...BuilderTest` (104 tests) passing; new lines covered, no new PMD or SpotBugs issues.
  - [x] Task 5.1. In `RobustPositionEstimator`, add package-private setters that do nothing: `setThreshold(double)`,
    `setStopThreshold(double)`, `setComputeAndKeepInliersEnabled(boolean)` and `setComputeAndKeepResidualsEnabled(boolean)`,
    declaring `LockedException`. Add `@Override` to the public ones of the 40 subclasses
  - [x] Task 5.2. Add the abstract `RobustPositionEstimator.Builder`. Fixed order: `evenlyDistributeReadings`, `sources`,
    `fingerprint`, `initialPosition`, `sourceQualityScores`, `fingerprintReadingsQualityScores`, `preliminarySubsetSize`,
    `radioSourcePositionCovarianceUsed`, `fallbackDistanceStandardDeviation`, `progressDelta`, `confidence`, `maxIterations`,
    `resultRefined`, `covarianceKept`, `linearSolverUsed`, `homogeneousLinearSolverUsed`, `preliminarySolutionRefined`, `threshold`,
    `stopThreshold`, `computeAndKeepInliers`, `computeAndKeepResiduals`, `listener`. The Javadoc of each specific setting names the
    methods that use it and says that the others ignore it. The Javadoc of the quality score methods says that the arrays are not
    copied and are overwritten while `evenlyDistributeReadings` is enabled, as with the setters
  - [x] Task 5.3. Add `builder(RobustEstimatorMethod)` and `Builder` to `Robust{Rssi,Ranging,RangingAndRssi,Mixed}PositionEstimator{2D,3D}`,
    creating the instance with `create(method)`
  - [x] Task 5.4. Add the 8 `...BuilderTest`. For each of the five methods: returned class and `getMethod()`; empty builder equals
    `create(method)`; every common setting reaches its getter; its specific settings reach their getters and the others are ignored,
    even with invalid values. Also: scores keep their values when `evenlyDistributeReadings(false)` is called before or after them;
    invalid values of every validated setting; call order; a built estimator estimates
- [x] Task 6. Builders of sequential position estimators _(java)_ — implemented, 4 `...BuilderTest` (24 tests) passing; new lines covered, no new PMD or SpotBugs issues.
  - [x] Task 6.1. Add `Builder` to `SequentialRobustMixedPositionEstimator` and `SequentialRobustRangingAndRssiPositionEstimator` with
    one method per setter (`rangingRobustMethod`, `rssiRobustMethod`, `rangingPreliminarySubsetSize`...), and `builder()` to their
    2D and 3D classes. Fixed order: robust methods, sources, fingerprint, initial position, quality scores, subset sizes, rest,
    listener
  - [x] Task 6.2. Add the 4 `...BuilderTest` with the cases of Task 4.4 and invalid values of every validated setting

  Progress note (Group 3 validated):
  - Tests: 4,183 run, 0 failures, 0 errors, 0 skipped (28 new `...BuilderTest`, 240 tests). Coverage total
    19777/20344 line, 5986/6585 branch; new lines in `position` 480/485 (the 5 uncovered are the
    `// never happens` catch blocks), branches 40/40. Javadoc builds, license headers compliant.
    Counts still 2,579 constructors and 632 `create`.
  - Static analysis: Checkstyle 26,955 (new ones are 80-column and `HiddenField`; the two `SequentialRobust...`
    base classes go past the 2,000-line `FileLength` limit until Group 6 removes their constructors), PMD 0,
    SpotBugs 811 (no new ones).
  - `build()` of the robust and sequential builders keeps the settings in an `EnumMap` whose enum order is the
    fixed order. `PROSACRobustRangingPositionEstimator{2D,3D}` names its getter
    `isComputeAndKeepResidualsEnabled`, unlike the others (existing API, left as is).

### Group 4 — Builders of radio source estimators (Parallelizable: no — Tasks 8 and 9 use the `BuilderSetting` and shape of Task 7)

- [x] Task 7. Builders of non-robust radio source estimators _(java)_ — implemented, 8 `...BuilderTest` (60 tests) passing; new lines covered (only `// never happens` catch blocks are not), no new PMD or SpotBugs issues.
  - [x] Task 7.1. Add `radiosource/BuilderSetting.java` and the abstract `RadioSourceEstimator.Builder` with `readings`, `listener`,
    `build()` and a hook for the flags that go before the readings
  - [x] Task 7.2. Builders of `{Rssi,Ranging,RangingAndRssi,Mixed}RadioSourceEstimator` and the `builder()` of their 2D and 3D classes, with
    one method per setter of each class. Order: `transmittedPowerEstimationEnabled`, `positionEstimationEnabled` (only RSSI),
    `pathLossEstimationEnabled`; readings and initial values; the rest; listener. `initialTransmittedPower` and
    `initialTransmittedPowerdBm` write the same field
  - [x] Task 7.3. Add the 8 `...BuilderTest`: the cases of Task 4.4, plus flags before and after readings, with a number of readings that
    is only valid with the given flags; last call wins between both powers; negative power rejected
- [x] Task 8. Builders of robust radio source estimators _(java)_ — implemented (`@Override` added to 54 setters in the 30 subclasses), 6 `...BuilderTest` (86 tests) passing; new lines covered (only `// never happens` catch blocks are not), no new PMD or SpotBugs issues.
  - [x] Task 8.1. In `RobustRadioSourceEstimator`, add the same package-private setters as in Task 5.1, and `@Override` in the 30 subclasses
  - [x] Task 8.2. Add `RobustRadioSourceEstimator.Builder` with `readings`, `qualityScores`, `preliminarySubsetSize`, `progressDelta`,
    `confidence`, `maxIterations`, `resultRefined`, `covarianceKept`, `threshold`, `stopThreshold`, `computeAndKeepInliers`,
    `computeAndKeepResiduals` and `listener`. Order: flags, readings and initial values, quality scores, subset size, rest,
    listener. When the subset size is not given, set it to `getMinReadings()` after the flags
  - [x] Task 8.3. Extend it in `Robust{Rssi,Ranging,RangingAndRssi}RadioSourceEstimator` with their own setters, and add
    `<S extends RadioSource> builder(RobustEstimatorMethod)` to their 2D and 3D classes
  - [x] Task 8.4. Add the 6 `...BuilderTest`: the cases of Tasks 5.4 (without the evenly distributed ones) and 7.3, plus quality scores and
    subset size before and after the flags, and default subset size equal to `getMinReadings()` for every combination of flags
- [x] Task 9. Builders of sequential radio source estimators _(java)_ — implemented, 4 `...BuilderTest` (36 tests) passing; new lines covered (only `// never happens` catch blocks are not), no new PMD or SpotBugs issues.
  - [x] Task 9.1. Add `Builder` to `SequentialRobustMixedRadioSourceEstimator` and `SequentialRobustRangingAndRssiRadioSourceEstimator`,
    with one method per setter and the order of Task 8.2, and `builder()` to their 2D and 3D classes. When a subset size is not
    given, set it to `getMinReadings()` after the flags, ranging and RSSI separately
  - [x] Task 9.2. Add the 4 `...BuilderTest` with the cases of Task 8.4 that apply

  Progress note (Group 4 validated):
  - Tests: 4,365 run, 0 failures, 0 errors, 0 skipped (18 new `...BuilderTest` in `radiosource`, 182 tests, sharing
    `BuilderTestData`). Coverage total 20268/20816 line, 6015/6593 branch; new lines in `radiosource` 406/410 (the 4
    uncovered are the `// never happens` catch blocks), branches 8/8. Javadoc builds, no warnings on new lines; license
    headers present. Counts still 2,579 constructors and 632 `create`.
  - Static analysis: Checkstyle 27,324 (+369, all 80-column or `HiddenField`, none over 120 columns), PMD 0, SpotBugs 811
    (no new ones).
  - The robust builders keep the default subset size in `build()` with `putIfAbsent`, so it is applied after the flags.
    The sequential estimators' default robust method is PROMedS, so they need quality scores to be ready, as with the
    constructors.

### Group 5 — Builders of fingerprint estimators (Parallelizable: yes)

- [x] Task 10. Builders of the non-linear fingerprint estimators _(java)_ — implemented, 4 `...BuilderTest` (38 tests) passing; new lines covered (only `// never happens` catch blocks are not), no new PMD or SpotBugs issues.
  - [x] Task 10.1. Add `fingerprint/BuilderSetting.java` and `NonLinearFingerprintPositionEstimator.Builder` with `locatedFingerprints`,
    `fingerprint`, `sources`, `initialPosition`, `minMaxNearestFingerprints(int, int)`, one method per remaining setter (inherited
    ones included) and `listener`
  - [x] Task 10.2. Add `builder(NonLinearFingerprintPositionEstimatorType)` to `NonLinearFingerprintPositionEstimator{2D,3D}`, creating the
    instance with `create(type)`
  - [x] Task 10.3. Add `NonLinearFingerprintPositionAndRadioSourceEstimator.Builder` with `locatedFingerprints`, `fingerprint`,
    `initialPosition`, `initialLocatedSources`, one method per remaining setter and `listener`, and `builder()` to its 2D and 3D
    classes
  - [x] Task 10.4. Add the 4 `...BuilderTest`: the cases of Task 4.4, the class returned for each type, and invalid values of every
    validated setting

  Progress note (Group 5 validated):
  - Tests: 4,403 run, 0 failures, 0 errors, 0 skipped (4 new `...BuilderTest` in `fingerprint`, 38 tests, sharing
    `BuilderTestData`). Coverage total 20328/20874 line, 6028/6597 branch; new lines in `fingerprint` 118/120 (the 2
    uncovered are the `// never happens` catch blocks), branches 4/4. Javadoc builds, no warnings on changed files; license
    headers present. Counts still 2,579 constructors and 632 `create` (nothing removed).
  - Static analysis: Checkstyle 27,448 (+124: 122 80-column, 2 `HiddenField`, none over 120 columns), PMD 0, SpotBugs 811
    (no new ones).
  - No setter of these estimators rebuilds internal data from other settings (it is computed in `estimate()`), so
    `build()` follows the issue order (inputs and initial values, the rest, listener) with no deviation.

### Group 6 — Remove constructors of position estimators (Parallelizable: no — all tasks compile the same module, which does not build while one is half done)

- [x] Task 11. Linear and non-linear estimators _(java)_ — implemented and validated (see the Group 6 note).
  - [x] Task 11.1. Keep 4 constructors in the `Linear...` and `NonLinear...` classes and in their abstract bases, as counted in section 4
  - [x] Task 11.2. Clean up their 16 test classes

  Progress note (Task 11):
  - 16 main classes, 128 constructors removed (2,579 to 2,451); the abstract bases already match section 4 and are unchanged.
  - 16 test classes: only removed-constructor blocks deleted; 14 `...WithInitialPosition` estimate tests now use the kept
    constructor and `setInitialPosition`. `@Test` 284 before and after, no method deleted.
  - Exception rules of the deleted blocks (all `IllegalArgumentException`): null sources, too few sources and null
    fingerprint. Each is covered in every class by `testGetSetSources` (`setSources`) and `testGetSetFingerprint`
    (`setFingerprint`), besides the blocks of the kept `(sources, fingerprint[, listener])` constructors. No test added.
- [x] Task 12. Robust estimators _(java)_ — implemented and validated (see the Group 6 note).
  - [x] Task 12.1. For each of Rssi, Ranging, RangingAndRssi and Mixed: keep `create()` and `create(RobustEstimatorMethod)` in the 2D and 3D
    factories, then keep 4 constructors in the 10 method classes
  - [x] Task 12.2. Clean up the 40 test classes of the methods, and reduce the `create` tests of the 8 factories to the default method and
    each explicit one

  Progress note (Task 12):
  - 48 main classes: 288 constructors (2,451 to 2,163) and 240 `create` overloads (632 to 392) removed. The kept PROSAC and
    PROMedS constructors with quality scores called removed ones through `this(...)`; those bodies are now inlined in the same
    order (`super`, `init`, sources, fingerprint, scores, readings scores).
  - 48 test classes (40 method classes, 8 factories): only removed-overload blocks deleted. `@Test` 1,336 before and after,
    no method deleted. The factory tests keep `create()` and each explicit method.
  - Exception rules of the deleted blocks (all `IllegalArgumentException`): null sources, too few sources and null
    fingerprint in the 40 method classes; null and too short `sourceQualityScores` and `fingerprintReadingsQualityScores`
    also in the 16 PROSAC and PROMedS ones. Covered in every class by `testGetSetSources`, `testGetSetFingerprint`,
    `testGetSetSourceQualityScores` and `testGetSetFingerprintReadingsQualityScores`, besides the blocks of the kept
    constructors. No test added.
- [x] Task 13. Sequential estimators _(java)_ — implemented and validated (see the Group 6 note).
  - [x] Task 13.1. Keep 4 constructors in the 2 abstract and 4 concrete `SequentialRobust...PositionEstimator` classes
  - [x] Task 13.2. Clean up their 4 test classes

  Progress note (Task 13):
  - 6 main classes: 72 constructors removed (2,163 to 2,091). In the 2 abstract classes the kept
    `(scores, readingScores, sources, fingerprint)` constructor now calls `internalSetSources` and `internalSetFingerprint`
    instead of the removed `this(sources, fingerprint)`. Subset sizes are still computed in the concrete constructors.
  - 4 test classes: only removed-constructor blocks deleted. `@Test` 274 before and after, no method deleted.
  - Exception rules of the deleted blocks (all `IllegalArgumentException`): null sources, too few sources, null
    fingerprint, and null and too short `sourceQualityScores` and `fingerprintReadingsQualityScores`. Each is checked in
    every class by the `assertThrows` blocks of the two kept constructors with quality scores; sources and short scores also
    by the setter tests. No test added.

  Progress note (Group 6 validated):
  - Tests: 4,403 run, 0 failures, 0 errors, 0 skipped. A first run had one failure,
    `LinearRangingAndRssiPositionEstimator3DTest.testEstimateNoErrorHomogeneous` (random data, 1e-6 tolerance, method not
    changed); six reruns of the class and a second full run passed.
  - Counts: 2,091 constructors and 392 `create` (488 constructors and 240 `create` removed).
  - Coverage line / branch: total 17,705/18,276 (96.88%) / 5,428/5,997 (90.51%), `position` 4,434/4,573 (96.96%) /
    1,115/1,261 (88.42%), no class under 80%. The drop comes from deleted covered code and from the protected
    `(initialPosition[, listener])` constructors of the 4 abstract `NonLinear...` bases, which section 4 keeps but no class
    of the library calls any more (6 uncovered lines each).
  - Static analysis: Checkstyle 27,448 to 23,110, SpotBugs 811 to 691, PMD 56 before and after; no new issues. Javadoc
    builds, no warnings in `position`. No new files, so no license headers to add.

### Group 7 — Remove constructors of radio source estimators (Parallelizable: no — the reason of Group 6)

- [x] Task 14. Non-robust estimators _(java)_ — implemented and validated (see the Group 7 note).
  - [x] Task 14.1. Keep 4 constructors in the 4 abstract and 8 concrete `{Rssi,Ranging,RangingAndRssi,Mixed}RadioSourceEstimator` classes
  - [x] Task 14.2. Clean up their 8 test classes

  Progress note (Task 14):
  - 12 main classes, 156 constructors removed (2,091 to 1,935).
  - 8 test classes: removed-constructor blocks deleted; 6 estimate tests per class now use the kept constructor and
    setters. `@Test` 289 before and after, no method deleted.
  - Exception rules of the deleted blocks (all `IllegalArgumentException`), in the 8 classes: null readings, covered by
    `testGetSetReadings` (`setReadings`) and the kept `(readings[, listener])` constructor blocks; wrong (empty) readings,
    covered by the kept constructor blocks of `testConstructor`. No test added.
- [x] Task 15. Robust RSSI estimators _(java)_ — implemented and validated (see the Group 7 note).
  - [x] Task 15.1. Keep `create()` and `create(RobustEstimatorMethod)` in `RobustRssiRadioSourceEstimator{2D,3D}`, then 4 constructors in the
    10 method classes, the 2 factories and the abstract base, in that order
  - [x] Task 15.2. Clean up their 12 test classes

  Progress note (Task 15):
  - 13 main classes, 288 constructors and 156 `create` removed. Kept constructors did not need rewiring.
  - 12 test classes: only removed-overload blocks deleted. `@Test` 458 before and after, no method deleted.
  - Exception rules of the deleted blocks (all `IllegalArgumentException`): null and wrong readings (10 classes), covered
    by `testGetSetReadings` and the kept constructor blocks; null and too short quality scores (4 PROSAC and PROMedS
    classes), covered by `testGetSetQualityScores` and the kept constructor blocks. No test added.
- [x] Task 16. Robust ranging and RSSI, and robust ranging estimators _(java)_ — implemented and validated (see the Group 7 note).
  - [x] Task 16.1. The same as Task 15.1 for `RobustRangingAndRssiRadioSourceEstimator`
  - [x] Task 16.2. The same for `RobustRangingRadioSourceEstimator`, which only keeps `create(RobustEstimatorMethod)`
  - [x] Task 16.3. Clean up their 24 test classes

  Progress note (Task 16):
  - 26 main classes, 372 constructors and 186 `create` removed. Kept constructors did not need rewiring.
  - 24 test classes: removed-overload blocks deleted; one estimate test in each of the 10 robust ranging
    method classes rewritten with a kept constructor and setters. `@Test` 686 before and after, no method
    deleted.
  - Exception rules of the deleted blocks (all `IllegalArgumentException`): null and wrong readings (20 classes) and one
    empty list, covered by `testGetSetReadings` and the kept constructor blocks; null (4 classes) and too short
    (8 classes) quality scores, covered by `testGetSetQualityScores` and the kept constructor blocks. No test added.
- [x] Task 17. Sequential estimators _(java)_ — implemented and validated (see the Group 7 note).
  - [x] Task 17.1. Keep 4 constructors in the 2 abstract and 4 concrete `SequentialRobust...RadioSourceEstimator` classes
  - [x] Task 17.2. Clean up their 4 test classes

  Progress note (Task 17):
  - 6 main classes, 216 constructors removed. In the 2 abstract classes the kept `(qualityScores, readings[, listener])`
    constructors now call `internalSetReadings` instead of the removed `this(readings[, listener])`, keeping the order.
    Subset sizes are still computed in the concrete constructors.
  - 4 test classes: only removed-constructor blocks deleted and one estimate test per Mixed class rewritten with setters.
    `@Test` 198 before and after, no method deleted.
  - Exception rules of the deleted blocks (all `IllegalArgumentException`): null and wrong readings (4 classes), covered
    by `testGetSetReadings` and the kept constructor blocks. No test added for them.
  - Added `testEstimateWithEveryRobustMethod` to the builder tests of `SequentialRobustRangingAndRssi...{2D,3D}`: the
    threshold branches of those classes were already uncovered and, once the covered constructors were gone, left them
    at 71% and 70% line coverage (now 96% and 97%).

  Progress note (Group 7 validated):
  - Tests: 4,405 run, 0 failures, 0 errors, 0 skipped (4,403 plus the 2 added ones).
  - Counts: 1,059 constructors and 50 `create` (1,032 constructors and 342 `create` removed). No other public or protected
    member of `radiosource` disappeared (`javap -protected`).
  - Coverage line / branch: total 13,855/14,373 (96.40%) / 4,524/5,067 (89.28%), `radiosource` 5,367/5,655 (94.91%) /
    2,102/2,306 (91.15%). The percentages drop because covered code was deleted; uncovered lines go from 571 to 518. No
    top-level `radiosource` class is under 80%.
  - Static analysis: Checkstyle 23,110 to 14,821, SpotBugs 691 to 476, PMD 56 before and after; no new issues. Javadoc
    builds; its 4 warnings in `radiosource` are in class comments not touched here. No new files.

### Group 8 — Remove constructors of fingerprint estimators (Parallelizable: yes)

- [x] Task 18. Non-linear fingerprint estimators _(java)_ — implemented and validated (see the Group 8 note).
  - [x] Task 18.1. Keep `create()` and `create(NonLinearFingerprintPositionEstimatorType)` in `NonLinearFingerprintPositionEstimator{2D,3D}`,
    then 4 constructors in the First, Second and Third order classes, the factories and the abstract base
  - [x] Task 18.2. Keep 4 constructors in `NonLinearFingerprintPositionAndRadioSourceEstimator` and its 2D and 3D classes
  - [x] Task 18.3. Clean up their 10 test classes

  Progress note (Task 18):
  - 12 main classes, 36 constructors and 20 `create` removed. Kept constructors did not need rewiring.
  - 10 test classes: only removed-overload blocks deleted, including the now unused setup at the end of the two factory
    `testCreate`. Estimate tests now use a kept constructor and `setInitialPosition` / `setInitialLocatedSources`, and the
    two `testEstimateOrderComparison` use the kept constructors of each order. `@Test` unchanged in every class, no method
    deleted.
  - Exception rules of the deleted blocks (all `IllegalArgumentException`):
    - null located fingerprints and null fingerprint (6 First/Second/Third order classes): `testGetSetLocatedFingerprints`
      and `testGetSetFingerprint` (setters), and the kept constructor blocks of `testConstructor`.
    - empty located fingerprints (same 6 classes): `testGetSetLocatedFingerprints` and the kept constructor blocks.
    - null sources (same 6 classes): `testGetSetSources` and the kept constructor blocks.
    - null located fingerprints and null fingerprint (2 position and radio source classes): the kept
      `(locatedFingerprints, fingerprint[, listener])` blocks of `testConstructor`.
    No test added.

  Progress note (Group 8 validated):
  - Tests: 4,405 run, 0 failures, 0 errors, 0 skipped.
  - Counts: 1,023 constructors and 30 `create` (36 constructors and 20 `create` removed). No other public or protected
    member of `fingerprint` disappeared (`javap -protected`).
  - Coverage line / branch: total 13,725/14,243 / 4,495/5,037; no `fingerprint` class under 80%. Uncovered lines stay at
    518.
  - Static analysis: Checkstyle 14,821 to 14,318, PMD 56 to 55, SpotBugs 476; no new issues. Javadoc builds, no warnings
    in `fingerprint`. No new files.

### Group 9 — Remove constructors of beacons, access points and readings (Parallelizable: no — both tasks edit the same tests and main classes)

Each listed class keeps the protected `()`, the shortest public constructor and the all-fields one. The all-fields constructors must
not depend on removed ones and must keep all their validations. `Beacon`, `BeaconIdentifier`, `WifiAccessPoint`,
`WifiAccessPointLocated...`, `RssiReadingLocated...`, `RangingReading` and `RangingAndRssiReading` keep all of theirs.

- [x] Task 19. Beacons and access points _(java)_ — implemented and validated (see the Group 9 note).
  - [x] Task 19.1. Replace the internal uses in `radiosource` and in `NonLinearFingerprintPositionAndRadioSourceEstimator`, which create an
    estimated source once per call, by the builders
  - [x] Task 19.2. Remove the constructors of `BeaconWithPower`, `BeaconLocated`, `BeaconWithPowerAndLocated`, `WifiAccessPointWithPower`,
    `WifiAccessPointWithPowerAndLocated` and their 2D and 3D classes
  - [x] Task 19.3. Clean up their tests and rewrite the setup of the tests of the four packages that use them

  Progress note (Task 19):
  - 11 main classes of `indoor`, 191 constructors removed. The all-fields constructors of `BeaconLocated`,
    `BeaconWithPowerAndLocated`, `WifiAccessPointWithPower` and `WifiAccessPointWithPowerAndLocated` had removed ones
    in their `this(...)` chain; they now call `super(...)` and keep the validations and assignments in the same order.
  - 44 internal creations of estimated sources (radio source estimators and
    `NonLinearFingerprintPositionAndRadioSourceEstimator`) use the builders. None of them called a removed constructor.
  - 8 test classes: only removed-constructor blocks of `testConstructor` deleted, with the locals they alone used. Setup
    of other tests rewritten with builders. `@Test` 4,405 before and after, no method deleted.
  - Exception rules of the deleted blocks (all `IllegalArgumentException`), per class, with their covering tests
    (kept = the kept constructor blocks of `<Class>Test.testConstructor`; builder =
    `<Class>BuilderTest.testBuildWithInvalidValues`):
    - null identifiers (beacons), null BSSID (access points): kept and builder.
    - negative frequency: builder; also kept, except in `BeaconWithPower`.
    - null position (located classes): kept and builder.
    - position covariance of wrong size (located classes): builder; also kept in `BeaconLocated...` and
      `WifiAccessPointWithPowerAndLocated...`.
    - negative transmitted power or path loss exponent standard deviation (classes with power): kept and builder.
    - No test added.
- [x] Task 20. Readings _(java)_ — implemented and validated (see the Group 9 note).
  - [x] Task 20.1. Replace the internal uses in the Mixed, RangingAndRssi and Sequential estimators, which create one reading per measurement,
    by the all-fields constructor
  - [x] Task 20.2. Remove the constructors of `RangingReadingLocated`, `RangingAndRssiReadingLocated` and their 2D and 3D classes
  - [x] Task 20.3. Clean up their tests and rewrite the setup of the others

  Progress note (Task 20):
  - 6 main classes, 36 constructors removed. The all-fields constructor of `RangingAndRssiReadingLocated` now calls
    `super(...)` instead of the removed `this(...)`, keeping the order of validations.
  - 4 internal uses (the only calls to a removed constructor in main code) pass
    `RangingReading.DEFAULT_NUM_MEASUREMENTS` twice, the value the removed constructor used.
  - 4 test classes: only removed-constructor blocks deleted. `@Test` unchanged.
  - Exception rules of the deleted blocks (all `IllegalArgumentException`): null source, negative distance, null position,
    position covariance of wrong size, distance standard deviation not positive, RSSI standard deviation not positive
    (ranging and RSSI), attempted measurements below 1 and negative successful measurements. Each is covered in the 4
    classes by the kept constructor blocks of `testConstructor` and by `testBuildWhenInvalidRequiredValues` or
    `testBuildWhenInvalidOptionalValues` of the builder tests. No test added.

  Progress note (Group 9 validated):
  - Tests: 4,405 run, 0 failures, 0 errors, 0 skipped.
  - Counts: 796 constructors and 30 `create` (227 constructors removed). No other public or protected member of the 17
    value classes disappeared (`javap -protected`).
  - Coverage line / branch: total 13,228/13,743 (96.25%) / 4,218/4,715 (89.46%), `indoor` 1,860/1,893 (98.26%) /
    611/692 (88.29%), no top-level class under 80%. Uncovered lines go from 518 to 515.
  - Static analysis: Checkstyle 14,318 to 11,854, PMD 55 before and after, SpotBugs 476 to 327. The new Checkstyle
    entries are lines over 80 columns (the project uses 120) and two `FileLength` warnings that already existed and
    changed by 2 lines. Javadoc builds; its 5 warnings are in code not touched here. No new files.

### Group 10 — Documentation (Parallelizable: yes — disjoint files)

- [x] Task 21. `CHANGELOG.md`
  - [x] Task 21.1. In `[Unreleased]`, list the builders under `Added`, and add a `Removed` section marked as breaking with, for each class
    family, the removed constructors and `create` overloads and what replaces them (builder, setter or kept constructor). Check it
    against the `javap -protected` diff with the baseline
- [x] Task 22. `README.md` and the Antora pages, running `/iru-update-docs`
  - [x] Task 22.1. `README.md`: check its example against the kept constructors and add a short builder example
  - [x] Task 22.2. `fingerprint-position.adoc`, `position-combined.adoc`, `position-ranging.adoc`, `position-rssi.adoc` and
    `radiosource-estimation.adoc`: replace what uses or describes removed signatures, including the text about the static
    `create(...)` factories, and describe `builder(...)`, with one example per page and the settings that some methods ignore
  - [x] Task 22.3. Check that the Java examples compile against `target/classes`, that no page uses a removed signature, and build the site

  Progress note (Group 10):
  - `CHANGELOG.md`: builders under `Added`, breaking `Removed` section by family. Checked against the `javap -protected`
    diff compared as sets: 1,783 constructors and 602 `create` removed, no other member (the 3 extra `diff` lines are
    reordering).
  - `README.md` (builder example) and the 5 Antora pages ("Creating estimators" sections). The Java examples compile
    against `target/classes` (README one also runs); pages use no removed signature; Antora and Pagefind build. No
    diagram changed. `whats-new.adoc` and the project version are unchanged.

### Group 11 — Final validation (Parallelizable: yes)

- [x] Task 23. Validate the whole change
  - [x] Task 23.1. Repeat Task 1.3: 796 constructors and 30 `create`. Compare each class with sections 3 and 4 of the issue, and check that
    the `javap -protected` diff removes nothing else
  - [x] Task 23.2. Run the full suite, coverage and static analysis through `iru-gate-runner`, and compare them with Task 1.2. Explain any
    drop
  - [x] Task 23.3. Check that the Javadoc builds with no new warnings and that `git status` shows no unexpected files

  Progress note (final validation):
  - Counts: 796 constructors, 30 `create`. All 156 classes of section 4 match, and the kept signatures match section 3 (the four
    abstract `NonLinear...PositionEstimator` also keep the protected `(initialPosition[, listener])`, counted in the 796).
    The `javap -protected` diff removes only 1,783 constructors and 602 `create`.
  - `mvn clean verify javadoc:jar source:jar` passes; 4,405 tests (3,815 + 590), 0 failures, errors or skipped.
  - Coverage line / branch: 96.24% (13226/13743) / 89.44% (4217/4715), from 96.98% / 89.78%. The small drop comes from the
    deleted, fully covered code; uncovered lines fell from 592 to 517.
  - Static analysis against Task 1: Checkstyle 26,188 to 11,854, PMD 46 to 45 (10 `EmptyCatchBlock` of the builders fixed by
    naming the exception `ignored`), SpotBugs 804 to 327 (7 new `EI_EXPOSE_REP2` in the located builders, which keep the
    caller's objects as the constructors do).
  - Javadoc: the same 5 warnings as at 9b8c588. Security: no new findings (18 untriaged ones predate this work).
  - `LinearRangingAndRssiPositionEstimator3DTest.testEstimateNoErrorHomogeneous` (random data) failed once during Group 6 and
    passed in every later run.

