# Implementation Plan

## Task summary

Source: GitHub issue #33
Base branch: develop
Evidence: none

Run Checkstyle, SpotBugs, PMD and CPD on `src/main/java`, fix all findings (or suppress them with a written reason), and
make the build fail on new ones. The issue asks for the same treatment as
[irurueta-navigation#43](https://github.com/albertoirurueta/irurueta-navigation/issues/43), whose delivered configuration
and decisions are the precedent here.

Choices made on the user's behalf (all follow irurueta-navigation#43):

- **Tune the configuration for findings accepted by design, fix the rest in code.** `HiddenField` is disabled;
  `CT_CONSTRUCTOR_THROW` and `EI_EXPOSE_REP(2)` are excluded. Every exclusion carries its reason in a comment.
- **CPD refactors are included, limited to executable code** that can be shared without breaking the public API. What
  remains (public constructors, accessors and their Javadoc) is listed with its reason in `cpd-exclusions.txt`.
- **Enforcement is included**: Checkstyle, PMD, CPD and SpotBugs checks bound to `verify`, skippable with
  `-Dquality.skip=true`.
- **No public or protected API changes** (names, signatures, exceptions, visibility), and no new abstract methods in public
  abstract classes. Accepted differences: classes with only private constructors becoming `final`, and new
  package-private types.
- **Serialized form is preserved.** No class declares `serialVersionUID`, so the current default UIDs are pinned first.
- **`equals` stays inherited** in `BeaconLocated`, `BeaconWithPower` and similar: radio sources are identified by their
  identifiers, not by power or position. `EQ_DOESNT_OVERRIDE_EQUALS` is excluded for those five classes only.

Out of scope, to report to the user: `ReadingSorter.sort()` does not advance `readingPosition` when it skips a reading, so
later readings seem to get the wrong quality score and position. Do not change that behaviour here.

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "Run checkstyle, spotbugs, PMD and CPD reports" | the four reports run with the configuration of `pom.xml` and no extra options | Task 1, Task 2, Task 3 | text |
| 2 | "fix all findings" | `checkstyle:check`, `pmd:check`, `pmd:cpd-check` and `spotbugs:check` pass in `mvn verify`; every suppression has a reason | Task 1, Task 2, Task 3, Task 5, Task 6, Task 7, Task 8, Task 9, Task 10, Task 11, Task 12, Task 13, Task 14 | text |
| 3 | derived: CPD blocks drop below the baseline of 271 and the remaining ones are excluded with a reason | `pmd:cpd`, `pmd:cpd-check` | Task 9, Task 10, Task 11, Task 12, Task 13 | text |
| 4 | derived: no public API or serialized form changes, all tests pass and line coverage does not decrease | full unit suite, JaCoCo and `javap -protected` against the Task 1.1 baseline, UID tests | Task 1, Task 4, Task 13, Task 14 | text |
| 5 | derived: a new violation of any tool fails `mvn verify` | a temporary violation fails the build, then is reverted | Task 14 | text |

## Current code state

- Single-module Maven library (Java 21, JUnit 5, Mockito; no wrapper): 267 main and 246 test files. Packages under
  `src/main/java/com/irurueta/navigation/indoor` (`B` below): root, `fingerprint`, `position`, `radiosource`.
- `pom.xml` `<build>`: `maven-checkstyle-plugin` 3.6.0 already runs two `check` executions at `verify` (`quality-checkstyle`,
  `quality-checkstyle-test`) with `quality.skip`; `spotbugs-maven-plugin` 4.9.6.0 has no execution; `maven-pmd-plugin`
  3.27.0 is only in `<reporting>`.
- `checkstyle.xml` sets `severity=warning` globally, and `error` only on the CLAUDE.md conventions. Its comment says issue
  #33 removes that.
- Baseline on `develop` (`fa0a9fd1`), and remaining findings with the irurueta-navigation configuration, both measured:

  | Tool | Now | With tuned configuration |
  |---|---|---|
  | Checkstyle | 1,803 | 778 |
  | PMD | 45 (default rules) | 117 |
  | CPD | 271 blocks | 271 blocks |
  | SpotBugs | 327 | 14 |

- Checkstyle left (778): `LineLength` 459 (`Utils` 333, `ThirdOrderNonLinearFingerprintPositionEstimator3D` 50,
  `NonLinearFingerprintPositionEstimator` 21, `ThirdOrder…2D` 16, `NonLinearFingerprintPositionAndRadioSourceEstimator` 13,
  `LinearFingerprintPositionEstimator` 12, 14 in others), `MagicNumber` 158 (`Utils` 119, `RssiRadioSourceEstimator` 15,
  `BeaconIdentifier` 11, `{First,Second,Third}OrderNonLinear…{2D,3D}` 12, `PositionEstimatorHelper` 1), `RedundantModifier` 92,
  `Indentation` 37 (`Utils` 33), `JavadocStyle` 12, `VisibilityModifier` 7 (`ReadingSorter`), `NewlineAtEndOfFile` 5,
  `JavadocType` 4, and one each of `FileTabCharacter`, `UnusedImports`, `ImportOrder`, `MultipleStringLiterals`.
- PMD left (117): `FinalParameterInAbstractMethod` 49, `UselessParentheses` 27, `MissingOverride` 26,
  `ClassWithOnlyPrivateConstructorsShouldBeFinal` 6, `LooseCoupling` 2, `SimplifyBooleanReturns` 2, and one each of
  `UseLocaleWithCaseConversions`, `UnnecessaryModifier`, `SingletonClassReturningNewInstance`, `AssignmentInOperand`,
  `UnnecessaryImport`.
- SpotBugs left (14): `REC_CATCH_EXCEPTION` 6 (`attemptRefine` of `radiosource/Robust{Ranging,Rssi,RangingAndRssi}RadioSourceEstimator{2D,3D}`),
  `EQ_DOESNT_OVERRIDE_EQUALS` 5, `SE_COMPARATOR_SHOULD_BE_SERIALIZABLE` 2 and `URF_UNREAD_FIELD` 1 (`position/ReadingSorter`).
- Main duplication: in `radiosource`, each `{RANSAC,LMedS,MSAC,PROSAC,PROMedS}Robust{Ranging,Rssi,RangingAndRssi}RadioSourceEstimator{2D,3D}.estimate()`
  repeats the same anonymous listener and the same estimate/refine/exception-mapping block. `SequentialRobustMixed*` and
  `SequentialRobustRangingAndRssi*` (about 2,000 lines each, in `position` and `radiosource`) are near copies of each other.
  The `position` robust variants mostly delegate to an inner lateration solver, so their duplication is largely accessors.

Working rules for every task:

- **Reference configuration**: files of irurueta-navigation, branch `develop`, e.g.
  `gh api "repos/albertoirurueta/irurueta-navigation/contents/suppressions.xml?ref=develop" -H 'Accept: application/vnd.github.raw'`.
- **Build info**: every Maven lifecycle run regenerates
  `src/main/resources/com/irurueta/navigation/indoor/build-info.properties` (git-ignored). Never commit it, `.DS_Store` or
  `.secrets.baseline`.
- **Fast validation, same coverage**: run the full suite with parallel test JVMs (`-DforkCount=5 -DreuseForks=true`; the
  machine has 10 cores and 32 GB; the suite takes about 140 s in a single JVM). After one `mvn -P '!build-extras' test-compile`, run the
  report goals (`checkstyle:checkstyle`, `pmd:pmd`, `pmd:cpd`, `spotbugs:spotbugs`) as separate processes at the same time.
  Do not run two lifecycle builds in this checkout at once. Re-run a failing test alone before calling it flaky, and
  report it either way.
- **Delegation**: run tests, coverage and quality through the `iru-gate-runner` agent (`iru-java-test`, `iru-java-coverage`,
  `iru-java-code-quality`), never inline.
- Follow CLAUDE.md: member order, `final` parameters, `final var`, test names, and reuse of irurueta dependencies.

Approach: configuration first so that only real findings are fixed, then pin the serialized form, then clean up each package,
then share duplicated code per package, then enforce.

## Implementation steps

### Group 1 — Tool configuration (Parallelizable: no — Tasks 1, 2 and 3 all edit `pom.xml`)

- [x] Task 1. Tune the Checkstyle configuration _(java)_
  - [x] Task 1.1. Before any change, record the baseline outside the repository (scratchpad): number of tests, JaCoCo line and
    branch coverage, and `javap -protected` of every class in `target/classes`. Write the numbers and the folder in this line
    — Baseline: 4405 tests (0 failures, 0 errors, 0 skipped); JaCoCo line 13186/13678 (96.40%), branch 4218/4715 (89.46%).
    Folder `/private/tmp/claude-501/s/653695822984/scratchpad/baseline33/`: `jacoco.csv`, `javap-protected.txt`,
    `classlist.txt` and `classes/` (unmodified `target/classes`)
  - [x] Task 1.2. In `checkstyle.xml`: remove the global `severity=warning`, its comment and the now redundant
    `severity=error` overrides; remove `HiddenField` leaving a comment with the reason; set `MagicNumber`
    (`ignoreNumbers=-1, 0, 1, 2, 3, 4, 0.5`, `ignoreHashCodeMethod`, `ignoreFieldDeclaration`, `ignoreAnnotation`),
    `ImportOrder` (`groups=com,java,javax`, `separated=true`, `ordered=true`, `option=top`), `ParameterNumber` `max=14` and
    `ThrowsCount` `max=3`; add `SuppressionFilter` with `file=${checkstyle.suppressions.file}`. Keep the custom ordering and
    naming rules
  - [x] Task 1.3. Create `suppressions.xml`, one commented entry per reason: `MagicNumber` in `Utils`, in
    `{First,Second,Third}OrderNonLinearFingerprintPositionEstimator{2D,3D}` (covariance and Jacobian indices, and
    coefficients of the Taylor expansion). Add others only if a reason is written
  - [x] Task 1.4. In `pom.xml`, `<build>` and `<reporting>`: `suppressionsLocation=suppressions.xml` and
    `suppressionsFileExpression=checkstyle.suppressions.file`. The `quality-checkstyle-test` execution must keep working
    with `checkstyle-test.xml`. While findings remain, set `<failOnViolation>false</failOnViolation>` on
    `quality-checkstyle` only, with a comment naming Task 14, which restores it
  - [x] Task 1.5. Run `mvn checkstyle:checkstyle` and record the remaining count here (expected: 778 minus the suppressed
    `MagicNumber`, i.e. about 647)
    — Measured: 647 (LineLength 459, RedundantModifier 92, Indentation 37, MagicNumber 27, JavadocStyle 12,
    VisibilityModifier 7, NewlineAtEndOfFile 5, JavadocType 4, FileTabCharacter, UnusedImports, ImportOrder,
    MultipleStringLiterals 1 each). Files: `checkstyle.xml`, `suppressions.xml`, `pom.xml`; group validated: `mvn verify` succeeds, 4405 tests pass, line coverage unchanged; no Java source
    changed.
- [x] Task 2. Add the SpotBugs exclude filter _(java)_
  - [x] Task 2.1. Create `spotbugs-exclude.xml` excluding `CT_CONSTRUCTOR_THROW`, `EI_EXPOSE_REP` and `EI_EXPOSE_REP2`, and
    `EQ_DOESNT_OVERRIDE_EQUALS` only for `BeaconLocated`, `BeaconWithPower`, `BeaconWithPowerAndLocated`,
    `WifiAccessPointWithPower` and `WifiAccessPointWithPowerAndLocated`, each with its reason
  - [x] Task 2.2. Wire `<excludeFilterFile>` in `<build>` and `<reporting>`; check that exactly 9 bugs remain
    (6 `REC_CATCH_EXCEPTION`, 2 `SE_COMPARATOR_SHOULD_BE_SERIALIZABLE`, 1 `URF_UNREAD_FIELD`)
    — Measured: exactly those 9. Files: `spotbugs-exclude.xml`, `pom.xml`; group validated: `mvn verify` succeeds, 4405 tests pass, line coverage unchanged; no Java source
    changed.
- [x] Task 3. Add the PMD ruleset and CPD configuration _(java)_
  - [x] Task 3.1. Create `pmd-ruleset.xml` from irurueta-navigation's, renamed `irurueta-navigation-indoor`, dropping the
    exclusions that do not apply here (such as the `clone()` ones)
  - [x] Task 3.2. Declare `maven-pmd-plugin` 3.27.0 in `<build>` and update `<reporting>`: ruleset, `minimumTokens=100`,
    `ignoreIdentifiers=false`. Do not add `excludeFromFailureFile` yet (Task 13)
  - [x] Task 3.3. Run `pmd:pmd` and `pmd:cpd` and record the counts here (expected: PMD 117, CPD 271)
    — Measured: PMD 117, CPD 271. Files: `pmd-ruleset.xml`, `pom.xml`. The `clone()` and `equals(..., threshold)`
    exclusions do not apply here, so `CloneMethodMustBePublic` and `SuspiciousEqualsMethodName` are enabled (no findings);
    group validated: `mvn verify` succeeds, 4405 tests pass, line coverage unchanged; no Java source
    changed.

### Group 2 — Serialized form (Parallelizable: yes — single task)

- [x] Task 4. Pin the serialized form _(java)_ — validated: 4452 tests pass (baseline + 47), coverage unchanged, no new quality issues.
  - [x] Task 4.1. With classes compiled from unmodified main sources, list every class implementing `Serializable` (directly
    or not): hierarchies of `Beacon`, `BeaconIdentifier`, `WifiAccessPoint`, `Reading` and `Fingerprint`, and any other one
    found with reflection. Get each UID with `serialver -classpath target/classes:<dependencies> <class>`
  - [x] Task 4.2. Add to each one, abstract classes included, with Javadoc,
    `private static final long serialVersionUID = <value>L;` using exactly the printed value. Skip exceptions that already
    declare it or inherit from a library exception only if their UID cannot change in this plan, and say so here
  - [x] Task 4.3. Test every pinned class with
    `assertEquals(<value>L, ObjectStreamClass.lookup(X.class).getSerialVersionUID())` in its existing test class, or in one
    parameterized test when a class is abstract or has none
  - Result: 47 classes pinned (43 model classes and the 4 exceptions: `IndoorException`,
    `FingerprintEstimationException`, `PositionEstimationException`, `RadioSourceEstimationException`); 36 tested in
    their own test class and 11 in the new parameterized `SerialVersionUidTest`. No class skipped: the exceptions are
    pinned because their default UID depends on their own shape, which this plan could change. Not applicable: enums
    and `Serializable` interfaces (they take no UID). The comparators nested in `position/ReadingSorter`
    (`ReadingComparator`, `RadioSourceComparator`) do not implement `Serializable`, so replacing them later does not
    affect any serialized form. Reflection on the recompiled classes gives the same UIDs as the baseline.
    Group validation: 4452 tests, 0 failures; JaCoCo line 13185/13678 (one line of noise), branch 4218/4715; each of the
    47 modified classes keeps its coverage (all at least 92% line). Checkstyle 647, PMD 117, CPD 271, SpotBugs 9, as
    before; test sources have no Checkstyle violation; `javadoc:jar` passes; license headers compliant.

### Group 3 — Cleanup per package (Parallelizable: yes — each task edits only its own package and tests)

- [x] Task 5. Root package _(java)_ — root package cleaned; `Utils` bytecode differs from the baseline only by `final`. Suppressions with reasons: `PMD.UselessParentheses` on 3 `Utils` methods (parentheses fix the floating point order), `PMD.LooseCoupling` on `Beacon.identifiers` and `Fingerprint.readings`, `PMD.SingletonClassReturningNewInstance` on `BuildInfo.getInstance()`.
  - [x] Task 5.1. `Utils`: wrap the 333 long lines, most of them comments with formula derivations. Wrap comments at operators,
    keeping the formulas unchanged. Fix `Indentation` (33), `UselessParentheses` and the class `final`
  - [x] Task 5.2. Prove that wrapping changed no code: `javap -c -p` of `Utils` (without line numbers) is the same before and
    after the wrapping, except for what the parentheses and `final` changes explain. The order of floating point operations
    must not change
  - [x] Task 5.3. `BeaconIdentifier`: named constants for the radix, byte masks and bit sizes (11), `MultipleStringLiterals`,
    `UseLocaleWithCaseConversions` (452, `Locale.ROOT`), `SimplifyBooleanReturns` (398), `UselessParentheses` (195),
    `Indentation` (63), `LineLength`. Also `SimplifyBooleanReturns` in `WifiAccessPoint` (138)
  - [x] Task 5.4. `LooseCoupling` in `Beacon` (52) and `Fingerprint` (34): the `ArrayList` type is part of the serialized form,
    and of the protected API in `Fingerprint`. Suppress each one with its reason
  - [x] Task 5.5. `BuildInfo`: `UnnecessaryModifier` (130), `AssignmentInOperand` (156), class `final`, and
    `SingletonClassReturningNewInstance` (154), suppressed with a reason unless it is a real defect. `AltBeaconUtils`: `final`
  - [x] Task 5.6. The rest in the root package: `MissingOverride`, `RedundantModifier`, `FinalParameterInAbstractMethod`,
    `UselessParentheses`, `Indentation` and `LineLength` in the two K-nearest finders, `NewlineAtEndOfFile` in
    `package-info.java`
- [x] Task 6. Package `fingerprint` _(java)_ — `fingerprint` cleaned; bytecode identical to HEAD sources. One suppression: `PMD.UselessParentheses` on `ThirdOrderNonLinearFingerprintPositionEstimator3D.evaluate` (floating point order).
  - [x] Task 6.1. Wrap the long derivation comments, with the same bytecode check as Task 5.2:
    `ThirdOrderNonLinearFingerprintPositionEstimator{2D,3D}`, `NonLinearFingerprintPositionEstimator`,
    `NonLinearFingerprintPositionAndRadioSourceEstimator`, `LinearFingerprintPositionEstimator`
  - [x] Task 6.2. `RedundantModifier`, `FinalParameterInAbstractMethod`, `UselessParentheses`, `FileTabCharacter`
    (`NonLinearFingerprintPositionEstimator:725`), `NewlineAtEndOfFile`, and `MagicNumber` left after Task 1.3, if any
- [x] Task 7. Package `position` _(java)_ — `position` cleaned, no suppressions; `position` field of `ReadingSorter` holders kept (read by `RobustPositionEstimator`), one test added in `ReadingSorterTest`.
  - [x] Task 7.1. `ReadingSorter`: encapsulate the fields of `ReadingWithQualityScore` and
    `RadioSourceSourceWithQualityScore` (private with package-private accessors, or records), update
    `RobustPositionEstimator` and `ReadingSorterTest`, remove the unread `position` field unless a test needs it, and replace
    the two comparator classes by static comparators or make them serializable. Keep the sort order and the current
    `readingPosition` behaviour
  - [x] Task 7.2. `PositionEstimatorHelper`: unused import (24), named constant (413), class `final`.
    `NonLinearRssiPositionEstimator`: `ImportOrder` (30)
  - [x] Task 7.3. `JavadocStyle` (`MSACRobust*`), `LineLength`, `RedundantModifier`, `FinalParameterInAbstractMethod`,
    `MissingOverride`, `NewlineAtEndOfFile` (`LMedSRobustRangingPositionEstimator3D`, `package-info.java`)
- [x] Task 8. Package `radiosource` _(java)_ — `radiosource` cleaned, no suppressions; 6 `attemptRefine` fallback tests added.
  - [x] Task 8.1. `attemptRefine` of the six `Robust{Ranging,Rssi,RangingAndRssi}RadioSourceEstimator{2D,3D}`: replace
    `catch (Exception)` by `NavigationException` and the unchecked exceptions that the setters really throw, such as
    `IllegalArgumentException` with too few inliers. Keep the fallback to the input solution, and test it when refinement fails
  - [x] Task 8.2. `RssiRadioSourceEstimator`: named constants for the 15 magic numbers (`-10.0`, `5.0` and the parameter
    counts), without changing the order of operations
  - [x] Task 8.3. `JavadocType` (`RangingRadioSourceEstimator`, `SequentialRobustMixedRadioSourceEstimatorListener`),
    `RedundantModifier`, `FinalParameterInAbstractMethod`, `MissingOverride`, `JavadocStyle`, `LineLength`,
    `NewlineAtEndOfFile`
  - Group validation: 4458 tests pass in the full run, plus 1 `ReadingSorterTest` added afterwards and run on its own (26/26 in
    that class); line 13231/13679, branch 4222/4717. Checkstyle 0 (test sources too), PMD 0, SpotBugs 0, CPD 273 (was 271,
    left for Groups 4 and 5). Javadoc build passes with 0 warnings; license headers compliant.

### Group 4 — Share duplicated code per package (Parallelizable: yes — each task edits only its own package and tests)

- [x] Task 9. Package `radiosource` _(java)_ — `radiosource`: new package-private `RobustListener`, `RobustEstimationProblem`, `InnerRobustEstimator`, `LocatedRadioSources`, `PowerEstimation`, `EstimationHelper`, `ProgressListeners`; test `LocatedRadioSourcesTest`. CPD 171 -> 82. No class of the refactor under 80% (`LocatedRadioSources` 100% line).
  - [x] Task 9.1. Robust variants: add a package-private abstract listener with the members common to all robust methods
    (`getTotalSamples`, `getSubsetSize`, `estimatePreliminarSolutions`, `computeResidual`, `isReady`, `onEstimate*`), so that
    each variant only adds its threshold, stop threshold or quality scores
  - [x] Task 9.2. Move the common body of `estimate()` (locked flag, start and end notifications, confidence, iterations,
    progress delta, `attemptRefine`, exception mapping) to a package-private method. Keep the order of notifications, the
    `finally` unlock, and what really differs between methods, such as keeping inliers or residuals
  - [x] Task 9.3. Share `solvePreliminarySolutions` and `attemptRefine` between the 2D and 3D variants
  - [x] Task 9.4. `SequentialRobustMixedRadioSourceEstimator` / `SequentialRobustRangingAndRssiRadioSourceEstimator`, and
    `MixedRadioSourceEstimator` / `RangingAndRssiRadioSourceEstimator` / `RssiRadioSourceEstimator`: share executable logic
    through package-private helpers
  - [x] Task 9.5. The existing tests pass without changes; test new helpers directly where coverage would drop
- [x] Task 10. Package `position` _(java)_ — `position`: `PositionEstimatorHelper`, new `SequentialPositionEstimatorHelper`, `InnerEstimatorSettings`, `ProgressForwarder`; tests added, including `QualityScoredRobustPositionEstimatorLockedTest`. CPD 65 -> 53 (6 more blocks are shared with `radiosource`). The PROMedS/PROSAC classes are at 100%.
  - [x] Task 10.1. `SequentialRobustMixedPositionEstimator` / `SequentialRobustRangingAndRssiPositionEstimator`: share their
    executable logic (two-stage estimation, selection of readings, listener forwarding) through package-private helpers
  - [x] Task 10.2. `{Linear,NonLinear}{Mixed,Ranging,RangingAndRssi,Rssi}PositionEstimator` and the robust variants: share only
    executable code, in `PositionEstimatorHelper` or similar. One-line delegations to the lateration solver stay for Task 13
  - [x] Task 10.3. The existing tests pass without changes; test new helpers directly where coverage would drop
- [x] Task 11. Package `fingerprint` _(java)_ — `fingerprint`: new `NearestFingerprintsFinder` (+ test). CPD 14 -> 13; the rest (accessors, builders, constructors, per-order `evaluate`) is left for Task 13.
  - [x] Task 11.1. `NonLinearFingerprintPositionEstimator` / `NonLinearFingerprintPositionAndRadioSourceEstimator` and the two
    `BaseFingerprint…` classes: share executable code through package-private helpers, without changing the order of floating
    point operations
  - [x] Task 11.2. The existing tests pass without changes; test new helpers directly where coverage would drop
- [x] Task 12. Root package _(java)_ — Root: `Utils` private helpers, new `KNearestSearch` (+ test). CPD 17 -> 4. `Utils` 99.2% line.
  - [x] Task 12.1. `Utils` (673 duplicated lines in the same file): extract private methods for the repeated blocks, without
    changing the order of floating point operations
  - [x] Task 12.2. `RadioSourceKNearestFinder` / `RadioSourceNoMeanKNearestFinder`: share the search through a package-private
    helper that receives the distance function
  - [x] Task 12.3. The existing tests pass without changes; test new helpers directly where coverage would drop
  - Group validation: 4495 tests, 0 failures; JaCoCo line 11243/11453 (98.17%), branch 3259/3607 (90.35%), above the
    baseline percentages (totals shrank because duplicated code was removed). Checkstyle 0 (main and test), PMD 0,
    SpotBugs 0, CPD 158 (was 273). `javadoc:jar` passes, license headers compliant, `javap -protected` differs from the
    baseline only by the accepted `final` classes and the removed `ReadingSorter` comparators.

### Group 5 — Remaining duplication (Parallelizable: yes — single task)

- [x] Task 13. Document the duplication that stays _(java)_ — validated: 4500 tests pass, line 11072/11244 (98.47%),
  branch 3205/3553 (90.21%); Checkstyle, PMD and SpotBugs 0, `pmd:cpd-check` and `javadoc:jar` pass. Lowest branch
  coverage of a touched class: 75% in the four `NonLinear*PositionEstimator` base classes (100% in their 2D and 3D
  subclasses; lines at least 94% in every touched class).
  - [x] Task 13.1. Review each remaining CPD block: extract it if it is executable code that needs no API change, otherwise
    exclude it. Record the final count here (baseline 271)
    — Final: 155 blocks (158 before this task; radiosource 79, position 53, fingerprint 13, root 4,
    position+radiosource 6). Extracted: fitter input data of `RssiRadioSourceEstimator` (7 methods), solver data of
    `RangingRadioSourceEstimator{2D,3D}`, RSSI residual of the two robust power estimators (`EstimationHelper`),
    collection of lateration data and solver setup of the `position` linear and non-linear estimators
    (`PositionEstimatorHelper`). Tests added in `PositionEstimatorHelperTest` and new `EstimationHelperTest`
  - [x] Task 13.2. Create `cpd-exclusions.txt` with a header explaining its format, the reason of each family, and one line per
    set of classes (fully qualified, comma separated, as narrow as possible). Wire it as `<excludeFromFailureFile>`;
    `mvn pmd:cpd-check` passes
    — 120 lines, every block matched and no unused line. The plugin also leaves excluded blocks out of `cpd.xml`, so
    the count above needs the exclusions emptied. A blank line in the file would accept every single-file duplication
  - [x] Task 13.3. Compare `javap -protected` with the Task 1.1 baseline: only the differences accepted in the Task summary
    — Only the four classes that became `final`, the two removed `ReadingSorter` comparators, removed anonymous classes
    and new package-private types; no public type has a package-private supertype

### Group 6 — Enforcement and documentation (Parallelizable: no — Task 15 documents what Task 14 enables)

- [x] Task 14. Make violations fail the build _(java)_
  - [x] Task 14.1. Restore `failOnViolation=true` in `quality-checkstyle`, and bind `pmd:check`, `pmd:cpd-check` and
    `spotbugs:check` to `verify` with `<skip>${quality.skip}</skip>`. Update the comment of the `quality.skip` property
  - [x] Task 14.2. Run the CI commands of `.github/workflows/develop.yml`:
    `mvn clean jacoco:prepare-agent install jacoco:report javadoc:jar source:jar -P '!build-extras'` and then
    `mvn site -Djacoco.skip -DskipTests -P '!build-extras'`. Both succeed, all tests pass and line coverage is at least the
    baseline. If `site` fails on something that already failed on `develop`, say so here
  - [x] Task 14.3. Prove enforcement: a temporary unused import makes `mvn verify -DskipTests` fail; then revert it
  - [x] Task 14.4. Check license headers of new Java files (`iru-check-license`) and run `iru-check-security`
  - Result: `pom.xml`. Both CI commands succeed (run with `-DforkCount=5 -DreuseForks=true`): 4500 tests, 0 failures;
    JaCoCo line 11071/11244 (98.46%), branch 3205/3553 (90.21%), above the baseline percentages (96.40% and 89.46%;
    totals shrank because duplicated code was removed). `site` succeeds with no errors. A temporary unused import made
    `mvn verify -DskipTests` fail in `quality-checkstyle` and was reverted; with `-Dquality.skip=true` all checks are
    skipped. 19 new Java files have compliant license headers; security scan: 18 pre-existing findings, 0 new.
- [x] Task 15. Update the changelog and documentation
  - [x] Task 15.1. `CHANGELOG.md`, Unreleased: explicit `serialVersionUID` equal to the previous defaults, classes that became
    `final`, and quality tools failing the build
  - [x] Task 15.2. `CLAUDE.md`: update the paragraph saying that the other Checkstyle rules only warn and that PMD, CPD and
    SpotBugs do not run at `verify`; name the suppression files and ask for a reason in each new entry
  - [x] Task 15.3. Run `/iru-update-docs` for the pages affected, if any
  - Result: `CHANGELOG.md` updated; `docs/modules/ROOT/pages/installation.adoc` notes that the build fails on violations
    (Antora build passes); `CLAUDE.md` paragraph updated.
