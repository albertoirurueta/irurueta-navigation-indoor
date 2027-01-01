# Implementation Plan: Code best practices

## Task summary

Source: GitHub issue #31
Base branch: develop
Evidence: none

Apply the Java conventions of the coding skill (`.claude/skills/iru-java-code-one-task/reference/`) to the existing code:
member ordering by visibility, no Hungarian notation, type inference, test method names and a few small deviations. Then
enforce them with Checkstyle and document them in `CLAUDE.md`, as done in irurueta-navigation#41. The exact findings are in
the body of the issue: **read it before each task** (`gh issue view 31`).

Choices made without asking, open to challenge in review:

- **Ordering is strictly by visibility, and overloads are contiguous.** Checked: no overload group mixes visibilities, in
  main or test, so both rules hold everywhere and both can be enforced.
- **Tests are only renamed.** Bodies are not split, merged or changed, except for `final` / `var` in local declarations,
  `getFirst()` / `getLast()`, arrow `switch` and the position of listener callbacks.
- **The conventions fail the build and the rest of Checkstyle only warns**, because the other 1,798 findings of
  `checkstyle.xml` in main belong to #33. This is what the issue asks for.
- **No Javadoc is added to tests.** It is out of scope in the issue, which prevails over the skill's general rule.
- **`CHANGELOG.md` gets one line**, for the renamed protected field. No Antora changes: no page mentions these conventions.
- **Test tasks are split by class family**, because 4,405 renames are too many for one task and the files are disjoint.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "Methods, constructors, fields and nested types are ordered by visibility in main and test code, and overloads are together." | Checkstyle ordering checks in `mvn verify` | Task 2, Task 3, Task 4, Task 5, Task 6, Task 7, Task 8, Task 9, Task 10, Task 11, Task 12, Task 13, Task 14, Task 15 | text |
| 2 | "No field uses Hungarian notation." | Checkstyle `MemberName` in `mvn verify` | Task 2, Task 3, Task 5, Task 16 | text |
| 3 | "Every local variable uses type inference except for the exceptions listed above." | review of the remaining explicitly typed locals | Task 3, Task 4, Task 5, Task 6, Task 7, Task 8, Task 9, Task 10, Task 11, Task 12, Task 13, Task 14, Task 15, Task 18 | text |
| 4 | "Every test method follows `methodBeingTested_whenCondition_expectedResult`." | Checkstyle `TestMethodName` in `mvn verify` | Task 6, Task 7, Task 8, Task 9, Task 10, Task 11, Task 12, Task 13, Task 14, Task 15, Task 16 | text |
| 5 | "The deviations listed in section 5 are fixed." | review of the diff against the issue | Task 2, Task 3, Task 4, Task 5, Task 6, Task 7, Task 8, Task 9, Task 10, Task 11, Task 12, Task 13, Task 14, Task 15, Task 18 | text |
| 6 | "Checkstyle fails the build when member ordering, overload grouping, field naming, `final` parameters or test names are not respected." | temporary violations make `mvn verify` fail, then they are reverted | Task 16 | text |
| 7 | "`CLAUDE.md` documents the conventions." | manual: read `CLAUDE.md` | Task 17 | none |
| 8 | "The public API is unchanged, except for the renamed protected field." | sorted `javap -protected` output compared with the baseline | Task 1, Task 18 | text |
| 9 | "The number of tests is unchanged (4,405), coverage does not drop, and `mvn clean install` passes." | `mvn clean install`, Surefire test count and JaCoCo coverage compared with the baseline | Task 1, Task 18 | text |

## Current code state

- Single-module Maven library (Java 21, JUnit 5, Mockito), no wrapper. Main code in
  `src/main/java/com/irurueta/navigation/indoor`: root (62 files), `fingerprint` (27), `position` (105) and `radiosource`
  (73). Tests mirror it in `src/test/java`: 243 test classes with 4,405 test methods, and 3 helper files
  (`SerializationHelper` and the `BuilderTestData` of `fingerprint` and `radiosource`).
- Checkstyle, PMD, CPD and SpotBugs are only site reports (`<reporting>` in `pom.xml`): none of them runs at `verify`. CI
  runs `mvn clean ... install`, so a check bound to `verify` also applies there.
- `checkstyle.xml` already has `DeclarationOrder` and `InnerTypeLast`. It has nothing for method, constructor and nested type
  visibility, overloads, method names, member names or `final` parameters. There is no `checkstyle-test.xml`.
- The 2D and 3D versions of a class, and the RANSAC, LMedS, MSAC, PROSAC and PROMedS variants, are nearly identical. The same
  applies to their tests: the 4,405 methods only have 443 distinct names.
- None of the 15 `m`-prefixed fields is used outside its own file.
- Reference configuration in the sibling checkout: `../irurueta-navigation/checkstyle.xml`, `checkstyle-test.xml`, the
  `quality-checkstyle` and `quality-checkstyle-test` executions and the `quality.skip` property of its `pom.xml`, and the
  "Coding conventions" section of its `CLAUDE.md`. Its archived plan is `.archive/implementation_plan_41.md`.

Rules for every task:

- No changes in names, signatures or visibility of public and protected members, except `mInitialLocatedSources`, nor in
  behavior. Keep Javadoc, annotations and comments attached to the member they belong to when moving it.
- Do not fix other Checkstyle, PMD, CPD or SpotBugs findings: they belong to #33. Quality gates compare with the baseline, and
  only new findings count. Missing Javadoc in tests is not a finding here.
- Keep the explicit type in the exceptions listed in section 3 of the issue. Never use `var` where it would infer a raw type.
- `getFirst()` and `getLast()` only replace `get(0)` and `get(size() - 1)` where the list is known not to be empty, e.g.
  after `isReady()` or a size check. Otherwise leave the call as it is and note it in the task line.
- Edits that repeat over many files can be scripted, but keep the scripts outside the repository. Names must still come from
  reading what each test does.
- Each Maven run regenerates `src/main/resources/com/irurueta/navigation/indoor/build-info.properties`: never commit it. Never
  commit `.DS_Store` files.
- Run tests, coverage and quality tools through the `iru-gate-runner` agent, never inline. The suite is long: run it in full
  once per group, not once per task.

## Implementation steps

### Group 1 — Baseline (Parallelizable: yes)

- [x] Task 1. Record the baseline before any change — measurement only, no source changes.
  - [x] Task 1.1. Run `mvn clean install` through `iru-gate-runner` and note in this line the number of tests, failures, errors
    and skipped, and the JaCoCo line and branch coverage. Result: BUILD SUCCESS; 4,405 tests, 0 failures, 0 errors,
    0 skipped; JaCoCo line 96.42% (13228/13719), branch 89.46% (4218/4715).
  - [x] Task 1.2. Save outside the repository the `javap -protected` output of every class in `target/classes`, with the lines
    of each class sorted so that later reordering does not show up as a difference. Note the paths of the output and of the
    script in this line, because Task 18 repeats it. Result: 484 classes. Output:
    `/private/tmp/claude-501/s/336744455303/scratchpad/api/api-baseline.txt`. Script (takes the output file as argument,
    run after compiling): `/private/tmp/claude-501/s/336744455303/scratchpad/api/api-snapshot.sh`.
  - [x] Task 1.3. Note the number of Checkstyle, PMD, CPD and SpotBugs findings, as the reference for the quality gates.
    Result: Checkstyle (main) 1798, PMD 45, CPD 271 duplications (1042 per-file occurrences), SpotBugs 327. Full list:
    `/private/tmp/claude-501/s/336744455303/scratchpad/quality-baseline.txt`.

### Group 2 — Main code (Parallelizable: yes — disjoint packages)

Expected result of the group: the full suite passes without changes in tests, and there are no new quality findings.

- [x] Task 2. Root package _(java)_ — implemented (`RadioSourceKNearestFinder`, `RadioSourceNoMeanKNearestFinder`,
  `BeaconIdentifier`, `Beacon`, `BeaconLocated`, `RssiReadingLocated`, `RangingAndRssiFingerprintLocated2D`, `Utils`). 1
  new `HiddenField` (constructor parameter `fingerprints`), kept by convention. Group validation: 4,405 tests, 0 failures;
  JaCoCo line 96.40% (13186/13678, lower only because covered lines were removed), branch 89.44% (4217/4715, same as a run
  of HEAD).
  - [x] Task 2.1. `RadioSourceKNearestFinder` and `RadioSourceNoMeanKNearestFinder`: place together the overloads of
    `findNearestTo` and of `findKNearestTo`, and use `nearestSqrDistances.getLast()`.
  - [x] Task 2.2. `RadioSourceNoMeanKNearestFinder`: rename `mFingerprints` to `fingerprints`. Use `this.` only where a
    parameter shadows it.
  - [x] Task 2.3. Add `final` to the parameter of `BeaconIdentifier.fromLong`, to the parameter `position` of the 2
    constructors of `RangingAndRssiFingerprintLocated2D`, and to the locals `value` (`BeaconIdentifier`), `dims`
    (`BeaconLocated`, `RssiReadingLocated`) and `sqrDist` (`RadioSourceNoMeanKNearestFinder`). `fromLong` reassigned its
    parameter, so the loop now shifts a local `remaining`.
  - [x] Task 2.4. `Beacon`: use `identifiers.getFirst()`. `Utils`: add the missing class Javadoc. Keep
    `int i = 0, j = 2` in `BeaconIdentifier` and the 2 anonymous `MultiVariateFunctionEvaluatorListener` in `Utils`.
- [x] Task 3. `fingerprint` _(java)_ — implemented in `fingerprint` and `CHANGELOG.md`, no test changes. New `HiddenField`
  on setter and constructor parameters named as the renamed fields, kept by convention; the local that shadowed
  `initialPosition` is now `startPosition`. Group validation passed (see Task 2).
  - [x] Task 3.1. `NonLinearFingerprintPositionEstimator`: remove the `m` prefix of its 9 fields (`initialPosition`,
    `fallbackRssiStandardDeviation`, `propagateFingerprintRssiStandardDeviation`,
    `propagatePathlossExponentStandardDeviation`, `propagateFingerprintPositionCovariance`,
    `propagateRadioSourcePositionCovariance`, `fitter`, `covariance`, `chiSq`). Check that no local or parameter shadows a new
    name by accident: the compiler does not report it.
  - [x] Task 3.2. `NonLinearFingerprintPositionAndRadioSourceEstimator`: rename the protected `mInitialLocatedSources` to
    `initialLocatedSources`, move `useSourcesPathLossExponentWhenAvailable` to its visibility band, and use an arrow `switch`
    for `source.getType()`.
  - [x] Task 3.3. `NonLinearFingerprintPositionAndRadioSourceEstimator2D` and `3D`: move the public `getNumberOfDimensions` and
    `builder()` above the less visible methods. `BaseFingerprintPositionEstimator`: place together the overloads of
    `getEstimatedPosition`.
  - [x] Task 3.4. `NonLinearFingerprintPositionEstimator`: review the locals `max` and `k`, and use `var` only if the type stays
    evident.
  - [x] Task 3.5. Add to `CHANGELOG.md`, in `[Unreleased]` / `Changed`, that the protected field `mInitialLocatedSources` of
    `NonLinearFingerprintPositionAndRadioSourceEstimator` is now `initialLocatedSources`.
- [x] Task 4. `position` _(java)_ — implemented in the `position` package (18 files), javac only. No new findings. Group
  validation passed (see Task 2).
  - [x] Task 4.1. `RobustPositionEstimator`: move the protected fields `listener`, `laterationSolver`,
    `trilaterationSolverListener` and `preliminarySubsetSize` above the private ones, and the package-private
    `setThreshold`, `setStopThreshold`, `setComputeAndKeepInliersEnabled` and `setComputeAndKeepResidualsEnabled` below the
    public and protected methods. Use `final var sortedReading`.
  - [x] Task 4.2. Place overloads together: `getEstimatedPosition` in `PositionEstimator`, and `create` in
    `RobustMixedPositionEstimator`, `RobustRangingAndRssiPositionEstimator`, `RobustRangingPositionEstimator` and
    `RobustRssiPositionEstimator` (`2D` and `3D`).
  - [x] Task 4.3. Add `final` to the parameter `distances` of `setPositionsDistancesAndDistanceStandardDeviations` in
    `NonLinearMixedPositionEstimator3D` and of `setPositionsDistancesDistanceStandardDeviationsAndQualityScores` in the 7
    classes listed in section 5 of the issue.
  - [x] Task 4.4. Use `var` for the loop counter of `PositionEstimator`, and review the local `min` in
    `LinearRangingAndRssiPositionEstimator` and `NonLinearRangingAndRssiPositionEstimator`. Keep the
    `Point2D[]` / `Point3D[] positionsArray` declarations and the 2 generic arrays of `ReadingSorter`.
  - [x] Task 4.5. `SequentialRobustMixedPositionEstimator`: remove the 4 redundant `this.fingerprintReadingsQualityScores`.
    `ReadingSorter`: add the missing Javadoc of `readingsWithQualityScores`.
  - [x] Task 4.6. Use arrow `switch` statements or expressions in `PositionEstimatorHelper` (2), `ReadingSorter` (1) and
    `SequentialRobustMixedPositionEstimator2D` and `3D` (2 each). Keep the same result for every constant, `default` and fall
    through.
  - [x] Task 4.7. Review the `instanceof` chain of `SequentialRobustMixedPositionEstimator` (line 1858): use a pattern matching
    `switch` only if it reads better and behaves the same, `null` included. Reviewed: kept the `if` chain (a pattern
    `switch` would need unused pattern variables and a `case null, default` branch).
- [x] Task 5. `radiosource` _(java)_ — implemented in 27 files of `radiosource`, no test changes. 4 new `HiddenField` on
  the `Solution` constructor parameters, kept by convention. Group validation passed (see Task 2).
  - [x] Task 5.1. Move the public static `builder()` above the less visible methods in the 16 classes listed in section 1 of the
    issue, and `internalSetReadings` of `RobustRadioSourceEstimator` to its visibility band.
  - [x] Task 5.2. `RobustRangingRadioSourceEstimator`, `RobustRssiRadioSourceEstimator` and
    `RobustRangingAndRssiRadioSourceEstimator`: declare the public `Builder` before the protected `Solution`.
    `RadioSourceEstimator`: place together the overloads of `getEstimatedPosition`.
  - [x] Task 5.3. Remove the `m` prefix of the fields of `Solution` in `RobustRangingRadioSourceEstimator` (1) and
    `RobustRssiRadioSourceEstimator` (3).
  - [x] Task 5.4. Add `final` to the parameters of `computeResidual` in `PROMedSRobustRssiRadioSourceEstimator2D`,
    `setComputeAndKeepInliersEnabled` in `PROSACRobustRssiRadioSourceEstimator2D` and `setUseReadingPositionCovariances` in
    `RobustRangingRadioSourceEstimator`.
  - [x] Task 5.5. Use `readings.getFirst()` in the 25 `readings.get(0)` of the 19 classes that have them. Check in each one
    that the list cannot be empty at that point.
  - [x] Task 5.6. Use `var` for the loop counter of `RadioSourceEstimator`, and review the locals `rssi` in
    `RobustRssiRadioSourceEstimator` and `n` in `RangingAndRssiRadioSourceEstimator`.
  - [x] Task 5.7. Use arrow `switch` in `SequentialRobustRangingAndRssiRadioSourceEstimator2D` and `3D` (2 each).
  - [x] Task 5.8. Review the 7 `instanceof` chains of 3 branches, as in Task 4.7: `MixedRadioSourceEstimator` (2), its `2D` and
    `3D` (1 each), and `SequentialRobustMixedRadioSourceEstimator` and its `2D` and `3D` (1 each). Leave the chain of 6 branches
    of `RssiRadioSourceEstimator` as it is. Reviewed: kept the `if` chains (a pattern `switch` would need a
    `case null, default` branch and unchecked casts or unused pattern variables).

### Group 3 — Tests (Parallelizable: yes — disjoint test files)

Each task applies the following to its files:

- Rename every test method to `methodBeingTested_whenCondition_expectedResult`, each part in `lowerCamelCase`. Read the body
  first, so that the name describes what it checks:
  - The first part is the production method exercised: `constructor` for constructors, `constants` for constant checks, and the
    setter for getter and setter tests (`testGetSetThreshold` → `setThreshold_whenValid_getThresholdReturnsSameValue`).
    Placeholders such as `setters_whenValid_...` are not valid: it must be a real method.
  - The second part starts with `when`, and the third one starts in lower case.
  - Names are unique within the class by adding a distinguishing condition, never a numeric suffix.
  - Equivalent tests have the same name in every class of the family (2D and 3D, and the five robust methods) when they check
    the same, e.g. `testEstimateWithInlierError` → `estimate_whenInlierError_estimatesPosition...`.
- Move the `public` listener callbacks above the package-private methods, `setUp` included.
- Use `final var` for the inferable locals and add `final` to the locals never reassigned. Counts per class are in the issue;
  the exact places can be found again with a syntax tree audit. With a diamond, move the type arguments to the right-hand side.
- Update comments that quote an old test name.

Expected result of the group: the number of tests and the coverage are the ones of Task 1.

- [x] Task 6. Tests of the root package _(java)_
  Renamed 325 tests; callbacks, `final`, `getFirst()` and locals applied.
  - [x] Task 6.1. Rename the 325 tests of the 60 classes, including `testGetCoefficient1` and `testGetCoefficient2` of
    `AltBeaconUtilsTest`.
  - [x] Task 6.2. `WeightedKNearestNeighboursPositionSolver2DTest` and `3DTest`: move the callbacks `onSolveStart` and
    `onSolveEnd`, and add `final` to the 3 parameters without it in `2DTest`. Keep the type of the generic arrays.
  - [x] Task 6.3. Use `getFirst()` in `RadioSourceKNearestFinderTest` and `RadioSourceNoMeanKNearestFinderTest` (14 each), and fix
    the locals of `WifiAccessPointTest`, `RssiFingerprintTest`, `BeaconIdentifierTest`,
    `WifiAccessPointWithPowerAndLocated2DTest` and `RadioSourceNoMeanKNearestFinderTest`.
- [x] Task 7. Tests of `fingerprint` _(java)_
  Renamed 327 tests; callbacks, 96 arrow `switch` cases, `getLast()` and locals applied.
  - [x] Task 7.1. Rename the 327 tests of the 17 classes, and move the callbacks in the 12 classes that have them.
  - [x] Task 7.2. Use arrow `switch` in the 8 `*FingerprintPositionEstimator2DTest` and `3DTest` classes (96 in total: 14 in each
    of the first, second and third order ones and 6 in each linear one).
  - [x] Task 7.3. Use `getLast()` in `NonLinearFingerprintPositionAndRadioSourceEstimator2DTest` and `3DTest`, and fix the
    locals. Keep the ones initialized to `null`.
- [x] Task 8. Tests of `position`: linear and non-linear estimators, `PositionEstimatorHelperTest`, `ReadingSorterTest` and
  `PositionEstimationExceptionTest` _(java)_
  Renamed 327 tests; `getFirst()` applied. The 16 literal locals of `PositionEstimatorHelperTest` are in multi-variable
  `for` declarations, which `var` does not allow: kept explicit.
  - [x] Task 8.1. Rename the 327 tests of the 35 classes, and move the callbacks.
  - [x] Task 8.2. Fix the locals (16 literals in `PositionEstimatorHelperTest`) and use `getFirst()` in `ReadingSorterTest` (9).
- [x] Task 9. Tests of `position`: `LMedSRobust*`, `MSACRobust*` and `RANSACRobust*` _(java)_
  Renamed 712 tests.
  - [x] Task 9.1. Rename the 712 tests of the 24 classes, and move the callbacks.
  - [x] Task 9.2. Fix the locals. Keep the `double` declarations without initializer.
- [x] Task 10. Tests of `position`: `PROSACRobust*` and `PROMedSRobust*` _(java)_
  Renamed 512 tests.
  - [x] Task 10.1. Rename the 512 tests of the 16 classes, and move the callbacks.
  - [x] Task 10.2. Fix the locals. Keep the `double` declarations without initializer.
- [x] Task 11. Tests of `position`: `Robust*` and `SequentialRobust*`, with their `*BuilderTest` classes _(java)_
  Renamed 386 tests.
  - [x] Task 11.1. Rename the 386 tests of the 24 classes, and move the callbacks.
  - [x] Task 11.2. Fix the locals. Keep the `double` declarations without initializer.
- [x] Task 12. Tests of `radiosource`: `Mixed*`, `Ranging*`, `RangingAndRssi*` and `Rssi*` estimators, and
  `RadioSourceEstimationExceptionTest` _(java)_
  Renamed 350 tests; `BuilderTestData` reordered.
  - [x] Task 12.1. Rename the 350 tests of the 17 classes, and move the callbacks.
  - [x] Task 12.2. Fix the locals, including the `calls` lists of the `*BuilderTest` classes.
  - [x] Task 12.3. `BuilderTestData`: order the 10 package-private helpers declared after private ones.
- [x] Task 13. Tests of `radiosource`: `LMedSRobust*`, `MSACRobust*` and `RANSACRobust*` _(java)_
  Renamed 678 tests.
  - [x] Task 13.1. Rename the 678 tests of the 18 classes, and move the callbacks.
  - [x] Task 13.2. Fix the locals. Keep the several variables of one declaration in
    `RANSACRobustRssiRadioSourceEstimator2DTest`.
- [x] Task 14. Tests of `radiosource`: `PROSACRobust*` and `PROMedSRobust*` _(java)_
  Renamed 460 tests. Note: a test of `PROSACRobustRangingAndRssiRadioSourceEstimator3DTest` builds the 2D
  estimator (pre-existing, not changed).
  - [x] Task 14.1. Rename the 460 tests of the 12 classes, and move the callbacks.
  - [x] Task 14.2. Fix the locals.
- [x] Task 15. Tests of `radiosource`: `Robust*` and `SequentialRobust*`, with their `*BuilderTest` classes _(java)_
  Renamed 328 tests.
  - [x] Task 15.1. Rename the 328 tests of the 20 classes, and move the callbacks.
  - [x] Task 15.2. Fix the locals, including the `calls` lists of the `*BuilderTest` classes.

Group 3 validation: `mvn clean install` passes, 4,405 tests, 0 failures; JaCoCo line 96.41% (13187/13678), branch
89.40% (4215/4715). The 2 branches less than in Group 2 are in LMedS listeners of 2 `radiosource` estimators, reached
only by some random runs.

### Group 4 — Enforcement (Parallelizable: yes)

- [x] Task 16. Enforce the conventions with Checkstyle _(java)_
  - [x] Task 16.1. `checkstyle.xml`: set `<property name="severity" value="warning"/>` in the `Checker` module, with a comment
    saying that #33 removes it. Add, with `<property name="severity" value="error"/>`, `MethodName`, `MemberName` (format
    `^(?!m[A-Z])[a-z][a-zA-Z0-9]*$`), `FinalParameters`, `OverloadMethodsDeclarationOrder`, `MethodVisibilityOrder`,
    `ConstructorVisibilityOrder` and `NestedTypeVisibilityOrder`, copied from `../irurueta-navigation/checkstyle.xml` where
    they exist there. Set the same severity in the existing `DeclarationOrder` and `InnerTypeLast`.
  - [x] Task 16.2. Create `checkstyle-test.xml` as a copy of the one of irurueta-navigation, plus `FinalParameters`.
  - [x] Task 16.3. `pom.xml`: add the property `quality.skip` (`false`) and `maven-checkstyle-plugin` 3.6.0 to
    `<build><plugins>`, with the executions `quality-checkstyle` (`checkstyle.xml`, main sources) and
    `quality-checkstyle-test` (`checkstyle-test.xml`, test sources, its own `outputFile`), both with the `check` goal at
    `verify`, as in irurueta-navigation. There is no `suppressions.xml` here, so leave out the suppression parameters.
    Keep the report of the site working.
  - [x] Task 16.4. Prove that each rule fails the build: introduce temporarily a public method after a private one, a public
    constructor after a private one, a public nested type after a private one, a split overload, a field `mFoo`, a method
    `Foo`, a parameter without `final`, a `testFoo` test and a public test method. Check that `mvn verify` reports each of
    them, and revert them. Then check that it passes, and that `-Dquality.skip=true` skips both executions.

  Done: `checkstyle.xml`, `pom.xml` and the new `checkstyle-test.xml`; no source or test change was needed. All nine temporary
  violations were reported by `mvn verify` (main and test ones in separate runs, since a failing main execution stops the
  build) and reverted. Clean tree: `mvn clean install` passes, 4,405 tests, 0 failures; JaCoCo line 96.40% (13185/13678),
  branch 89.44% (4217/4715); 0 Checkstyle errors. `-Dquality.skip=true` skips both executions.

### Group 5 — Documentation (Parallelizable: yes)

- [x] Task 17. Add a `## Coding conventions` section to `CLAUDE.md`, before `## irurueta dependencies`, with lines of at most 120
  characters
  - [x] Task 17.1. Start from the section of `../irurueta-navigation/CLAUDE.md` and cover: member ordering by visibility and
    contiguous overloads, in main and test code; `final var` and its exceptions; `final` parameters and locals; no Hungarian
    notation; test method names with the `constructor` and `constants` cases and one example of this library; builders for
    new optional inputs; `getFirst()` / `getLast()`; and arrow `switch`.
  - [x] Task 17.2. State which ones Checkstyle enforces and in which file, matching what Task 16 configured. Here
    `FinalParameters` is enforced, the other rules of `checkstyle.xml` only warn, and PMD, CPD and SpotBugs do not run at
    `verify`. Say that `-Dquality.skip=true` skips the checks.

  Done: section added to `CLAUDE.md` (documentation only, no tests or build run).

### Group 6 — Final validation (Parallelizable: yes)

- [x] Task 18. Validate the whole change — validation only, no source or test changes; no leftover finding needed a fix.
  - Result 18.1: BUILD SUCCESS; 4,405 tests, 0 failures, 0 errors, 0 skipped; 0 Checkstyle errors; Javadoc jar built.
    JaCoCo line 96.40% (13185/13678), 0.02 points below the baseline: 41 fewer covered lines removed by the change, and 1
    line of `RobustRangingRadioSourceEstimator2D` (a `catch` of a solver error) that random data did not reach in this run.
    Branch 89.48% (4219/4715), not below the baseline.
  - Result 18.2: only difference is `mInitialLocatedSources` renamed to `initialLocatedSources`.
  - Result 18.3: source and bytecode comparison against HEAD show only the expected changes; explicit locals are all
    exceptions. PMD 45, CPD 271 and SpotBugs 327 as in the baseline; Checkstyle 1,803 (+12 `HiddenField` from the renamed
    fields, -7 fixed). Open to review: 32 `serialize_whenDeserialized_returnsEqualInstance` tests start with a name that is
    not a production method (kept, same name as in irurueta-navigation and irurueta-geometry).
  - Result 18.4: nothing is staged and `build-info.properties` is unchanged. The `.DS_Store` files are untracked.
  - [x] Task 18.1. Run `mvn clean install` through `iru-gate-runner`: everything passes, and the number of tests and the coverage
    are not below the baseline of Task 1.
  - [x] Task 18.2. Repeat Task 1.2 and compare: the only difference must be `mInitialLocatedSources` renamed to
    `initialLocatedSources`.
  - [x] Task 18.3. Review the diff of `src/main/java`: only moved members, renamed fields, `final`, `var`, removed `this.`,
    Javadoc, `getFirst()` / `getLast()` and `switch`. Check that the remaining explicitly typed locals in main and test code
    are covered by the exceptions, and that no finding of section 5 of the issue is left.
  - [x] Task 18.4. Check that neither `build-info.properties` nor any `.DS_Store` file is staged.
