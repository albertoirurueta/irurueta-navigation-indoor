# Implementation plan: Update dependencies to the latest snapshots

## Task summary

Move the five `com.irurueta` dependencies in `pom.xml` to their latest SNAPSHOT versions and adapt this library to the
API changes of `irurueta-navigation` 1.9.0-SNAPSHOT (albertoirurueta/irurueta-navigation#50 and later changes).

| Dependency | Current | Target |
|---|---|---|
| `irurueta-numerical` | 1.7.1 | 1.9.0-SNAPSHOT |
| `irurueta-geometry` | 1.6.2 | 1.7.0-SNAPSHOT |
| `irurueta-units` | 1.4.1 | 1.5.0-SNAPSHOT |
| `irurueta-algebra` | 1.4.1 | 1.8.0-SNAPSHOT |
| `irurueta-navigation` | 1.8.3 | 1.9.0-SNAPSHOT |

Choices made without asking, open to challenge in review:

- `irurueta-units` goes to 1.5.0-SNAPSHOT because the ticket asks for the latest snapshots. Its sources equal release
  1.4.2, the version `irurueta-navigation` itself declares; both work.
- `getChiSq()` keeps returning the value of the fitter, whose meaning changed upstream. This follows what
  `irurueta-navigation` did for its own `getChiSq()`: document the change, do not hide it by dividing the value.
- Replacing this library's own constructors by builders is issue #28 and is out of scope.
- The `maven-enforcer-plugin` rule that sibling libraries use to block releases depending on SNAPSHOTs is out of scope.

Source: GitHub issue #29
Base branch: develop
Evidence: none
Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "Update irurueta dependencies to latest snapshot versions" | `mvn dependency:tree` lists the five target versions | Task 1, Task 3.1 | text |
| 2 | "for irurueta-navigation, there have been APi changes, and now constructors use builders" | main and test sources compile against 1.9.0-SNAPSHOT | Task 1.3, Task 3.1 | text |
| 3 | derived: the snapshots resolve on a machine without them in its local repository (such as CI) | the Central snapshots repository is declared in `pom.xml` | Task 1.1 | text |
| 4 | derived: all existing tests pass with the new versions | full unit test suite | Task 3.2 | text |
| 5 | derived: coverage and static analysis do not regress | JaCoCo, Checkstyle, PMD and SpotBugs compared with the baseline | Task 3.3 | text |
| 6 | derived: the changed meaning of `getChiSq()` is documented for users | manual: read the Javadoc and the changelog | Task 2, Task 4.1 | none |

## Current code state

- Single-module Maven library (`java-library`, Java 21, no wrapper), version 1.7.0-SNAPSHOT.
- `pom.xml` declares the five dependencies (compile scope) and has no `<repositories>` section.
- A trial in a scratch copy with the target versions gave these results:
  - The only compilation error is in
    `src/main/java/com/irurueta/navigation/indoor/radiosource/RssiRadioSourceEstimator.java`, which imports
    `com.irurueta.navigation.geodesic.Constants`. The class moved to `com.irurueta.navigation.Constants`;
    `SPEED_OF_LIGHT` keeps its name.
  - Main and test code use no removed constructor or `create(...)` overload of `irurueta-navigation`.
  - With that import fixed, the 3812 tests pass.
- `getChiSq()` returns `LevenbergMarquardtMultiDimensionFitter.getChisq()`, which since `irurueta-numerical`
  1.9.0-SNAPSHOT is no longer divided by the degrees of freedom. Existing tests only check its initial value (0.0).
  It is public in three classes:
  - `radiosource/RssiRadioSourceEstimator.java`
  - `fingerprint/NonLinearFingerprintPositionEstimator.java`
  - `fingerprint/NonLinearFingerprintPositionAndRadioSourceEstimator.java`
- `Accuracy2D` and `Accuracy3D` are used only with a standard deviation factor of 1.0 and `getAverageAccuracy()`, so
  the new confidence computation of `irurueta-geometry` has no effect here.
- `docs/modules/ROOT/pages/installation.adoc` points to the retired `s01.oss.sonatype.org` snapshots repository.

## Implementation steps

### Group 1 — Update versions and adapt sources (Parallelizable: yes)

- [x] Task 1. Update the `com.irurueta` dependencies and fix the resulting incompatibility _(java)_ — `pom.xml`, `RssiRadioSourceEstimator.java`; no new tests. 3812 tests pass; `RssiRadioSourceEstimator` 98.0% line / 91.9% branch coverage; no new Checkstyle/PMD/SpotBugs issues.
  - [x] Task 1.1. In `pom.xml`, add a `<repositories>` section before `<dependencies>`, with a comment saying it is
    needed while irurueta dependencies are SNAPSHOTs and must be removed before releasing:
    ```xml
    <repository>
      <id>central-portal-snapshots</id>
      <name>Central Portal Snapshots</name>
      <url>https://central.sonatype.com/repository/maven-snapshots/</url>
      <releases><enabled>false</enabled></releases>
      <snapshots><enabled>true</enabled></snapshots>
    </repository>
    ```
  - [x] Task 1.2. In `pom.xml`, set the five `<version>` values to the targets of the table above
  - [x] Task 1.3. In `RssiRadioSourceEstimator.java`, import `com.irurueta.navigation.Constants` instead of
    `com.irurueta.navigation.geodesic.Constants`, keeping the imports in order
- [x] Task 2. Document the meaning of `getChiSq()` _(java)_ — Javadoc only in the three classes; no new tests. Line/branch coverage: `RssiRadioSourceEstimator` 98.0/91.9%, `NonLinearFingerprintPositionEstimator` 94.1/71.1%, `NonLinearFingerprintPositionAndRadioSourceEstimator` 96.2/79.0% (branch figures predate this change); no new Checkstyle/PMD/SpotBugs issues. Note: `NonLinearFingerprintPositionEstimator2DTest.testEstimateOrderComparison` is randomly flaky (also with the old dependencies).
  - [x] Task 2.1. In the Javadoc of `getChiSq()` of the three classes listed above, state that the value is the sum of
    the squared residuals divided by their variances, and that it is not divided by the degrees of freedom. No code
    change

### Group 2 — Validate (Parallelizable: yes)

- [x] Task 3. Verify build, tests, coverage and quality _(java)_ — five target versions resolved; 3812 tests, 0 failures; coverage 96.98% line / 89.55% branch project-wide (changed classes, line/branch: `RssiRadioSourceEstimator` 98.0/91.9%, `NonLinearFingerprintPositionEstimator` 94.1/71.1%, `NonLinearFingerprintPositionAndRadioSourceEstimator` 96.2/79.0%; the two branch figures under 80% predate this change); no new Checkstyle/PMD/SpotBugs issues (26189 → 26188, 46 → 46, 804 → 804). Added a missing `@param <P>` Javadoc tag to `NonLinearFingerprintPositionAndRadioSourceEstimator`.
  - [x] Task 3.1. Compile main and test sources, and check with `mvn dependency:tree` that the five target versions
    are resolved
  - [x] Task 3.2. Run the full unit test suite via the `iru-gate-runner` agent (`iru-java-test`). Use
    `-DforkCount=4 -DreuseForks=true`, which runs every test class in parallel JVMs (about 90 s)
  - [x] Task 3.3. Check coverage (`iru-java-coverage`) and Checkstyle, PMD and SpotBugs (`iru-java-code-quality`) via
    `iru-gate-runner`, with no regression versus the baseline

### Group 3 — Changelog and documentation (Parallelizable: yes)

- [x] Task 4. Update the changelog and the documentation — `CHANGELOG.md`, `installation.adoc`, `fingerprint-position.adoc`, `README.md`; documentation only, no tests, coverage or static analysis apply. Antora site builds; Mermaid check skipped (validator dependencies not installed, no diagram touched). The changelog states how to compute the degrees of freedom per class, since no method returns them.
  - [x] Task 4.1. In `CHANGELOG.md`, under `[Unreleased]`, add a `### Changed` section with the five version changes,
    the snapshots repository declared in `pom.xml`, and the new meaning of `getChiSq()` in the three classes,
    including how to obtain the previous value (divide by the degrees of freedom)
  - [x] Task 4.2. In `docs/modules/ROOT/pages/installation.adoc`, replace the retired snapshots URL with
    `https://central.sonatype.com/repository/maven-snapshots/`
  - [x] Task 4.3. Run `/iru-update-docs` for any other page affected. Leave `whats-new.adoc` for the release, since it
    only lists released versions
