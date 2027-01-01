# Implementation plan: Update CLAUDE.md to take into account dependencies

## Task summary

Create `CLAUDE.md` at the repository root with a short description of the library and an `## irurueta dependencies`
section. The section tells Claude Code to check the source code of the `com.irurueta` dependencies before writing new
code and to reuse their classes whenever possible. No Java source, test or build file changes.

Choices made without asking, open to challenge in review:

- **Same structure and wording as the `CLAUDE.md` of `irurueta-navigation`** (the result of its issue #42), adapted to this
  library. The ticket names it as the reference.
- **Its `## Coding conventions` section is not copied.** The ticket does not ask for it, and here Checkstyle neither defines
  most of those rules nor runs as a build gate (it is only a site report), so copying it would state things that are false.
- **Class names come from the sources of the versions declared in `pom.xml`**, not from memory.
- **No `CHANGELOG.md` entry**: the file only affects contributors, not users of the library.

Source: GitHub issue #32
Base branch: develop
Evidence: none
Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Verification method | Covered by tasks | Evidence |
|---|---|---|---|---|
| 1 | "`CLAUDE.md` exists at the root of the repository and has a section about irurueta dependencies instructing to consult their source code and reuse existing classes whenever possible instead of reimplementing them." | manual: read the section | Task 1.1, Task 1.2 | none |
| 2 | "The section says when an own implementation is acceptable, that the reason must be justified in a comment/Javadoc, and that missing or limited dependency features must be reported to the user." | manual: read the section | Task 1.2 | none |
| 3 | "The section says the sources are available in Maven Central (and in the Central Portal snapshots repository for `SNAPSHOT` versions) and how to obtain them, with the GitHub repositories as a fallback." | documented Maven commands run and recorded | Task 1.3, Task 2.2 | text |
| 4 | "The section lists the irurueta dependencies currently declared in `pom.xml` (`irurueta-navigation`, `irurueta-algebra`, `irurueta-geometry`, `irurueta-numerical`, `irurueta-units`) and the transitive ones (`irurueta-statistics`, `irurueta-sorting`), with their scope and what each provides." | list compared with `mvn dependency:tree -Dincludes=com.irurueta`; class names checked in the sources jars | Task 1.4, Task 2.1, Task 2.3 | text |

## Current code state

- Single-module Java 21 Maven library (`java-library`, no wrapper). There is no `CLAUDE.md` or `AGENTS.md`, and `.gitignore`
  does not exclude it.
- Packages under `com.irurueta.navigation.indoor`: the root package (radio sources, readings, fingerprints and k-nearest
  finders), `fingerprint`, `position` and `radiosource`.
- `pom.xml` declares five `com.irurueta` dependencies, all `compile` scope and all SNAPSHOT: `irurueta-numerical`,
  `irurueta-geometry`, `irurueta-units`, `irurueta-algebra` and `irurueta-navigation`. `irurueta-statistics` and
  `irurueta-sorting` come transitively through `irurueta-numerical`. The snapshots repository is declared in `pom.xml`.
- How this library uses them today:
  - `irurueta-navigation`: lateration solvers, `LockedException`, `NotReadyException`, `NavigationException`, `Constants`.
  - `irurueta-geometry`: `Point`, `Point2D`/`Point3D`, `InhomogeneousPoint2D`/`InhomogeneousPoint3D`, `Accuracy*`, and k-d trees.
  - `irurueta-algebra`: `Matrix`, `SingularValueDecomposer`, and `MultivariateNormalDist`, which is in package
    `com.irurueta.statistics` but ships in the **algebra** jar, not in the statistics one.
  - `irurueta-numerical`: robust estimators, `LevenbergMarquardtMultiDimensionFitter`, `JacobianEstimator`.
  - `irurueta-statistics`: `UniformRandomizer` and `GaussianRandomizer`, in tests only.
  - `irurueta-units` and `irurueta-sorting`: not imported anywhere in `src`.

## Implementation steps

### Group 1 — Write the file (Parallelizable: yes)

- [x] Task 1. Create `CLAUDE.md` at the repository root, in English, with lines of at most 120 characters
  - [x] Task 1.1. Add the title `# irurueta-navigation-indoor` and one paragraph: Java 21 indoor positioning library built with
    Maven (no wrapper), which estimates positions and radio sources (Wi-Fi access points and beacons) from RSSI and ranging
    readings, plus what each of the four packages contains
  - [x] Task 1.2. Add `## irurueta dependencies` with four rules:
    - check the dependencies before writing any class, algorithm or utility, naming the areas listed in the ticket
    - reuse what exists in main and test code, with the examples of the ticket (lateration solvers, `Matrix`, 2D/3D points,
      `KDTree2D`/`KDTree3D`, `LevenbergMarquardtMultiDimensionFitter`, `RobustEstimator` implementations, `LockedException` and
      `NotReadyException`)
    - write an own implementation only when the algorithm is missing, its behavior does not fit, or it is measurably slower in
      a hot path, and justify it in a comment or Javadoc
    - report missing or limited features to the user, saying which change belongs in which library
  - [x] Task 1.3. Add `### Where to find their source code`: read the exact version in use (versions live in `pom.xml`;
    `mvn dependency:tree -Dincludes=com.irurueta` for transitive ones), `-sources.jar` in Maven Central, the local
    `~/.m2/repository/com/irurueta/<artifact>/<version>/` path, unzipping into the scratchpad, the Central Portal snapshots
    repository for `SNAPSHOT` versions, and GitHub as a fallback. Commands:
    - `mvn dependency:resolve-sources -DincludeGroupIds=com.irurueta`
    - `mvn dependency:get -Dartifact=com.irurueta:<artifact>:<version>:jar:sources`
  - [x] Task 1.4. Add `### Current dependencies`: keep the list up to date and do not write versions in it; the five declared and
    two transitive artifacts, all `compile`, each with a summary of what it provides. Say that `MultivariateNormalDist` ships in
    `irurueta-algebra`

  Done: `CLAUDE.md` created (documentation only; no tests, coverage or static analysis apply). Class names in the
  dependency list checked against the sources jars; longest line is 120 characters.

### Group 2 — Verify the file (Parallelizable: yes)

- [x] Task 2. Check `CLAUDE.md` against the repository, fixing the file if anything does not match
  - [x] Task 2.1. Run `mvn dependency:tree -Dincludes=com.irurueta` and compare artifacts and scopes with the list
  - [x] Task 2.2. Run `mvn dependency:resolve-sources -DincludeGroupIds=com.irurueta` and confirm that it succeeds and that every
    dependency has its `-sources.jar` in `~/.m2`
  - [x] Task 2.3. Check that every class named in `CLAUDE.md` exists in the sources jar of the library it is listed under
  - [x] Task 2.4. Confirm with `git status` that no Java, test or build file changed. Tests, coverage and static analysis
    are not affected by this change, so they do not need to run

  Done: artifacts and scopes match `dependency:tree`; `dependency:resolve-sources` succeeded online and all seven
  `-sources.jar` files are in `~/.m2`; named classes, methods and feature claims found in the sources jars. One fix in
  `CLAUDE.md`: the GitHub fallback wording (`SNAPSHOT` versions have no tag, use `develop`). No Java, test or build file
  changed; tests, coverage and static analysis do not apply (documentation only).
