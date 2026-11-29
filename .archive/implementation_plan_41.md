# Implementation plan: Stop shipping the duplicate `calibration/package-info.class` (Android duplicate-class failure)

## Task summary

Both `irurueta-navigation-inertial` (1.12.1) and this library (1.9.0) ship
`com/irurueta/navigation/inertial/calibration/package-info.class`, so Android apps that depend on both fail
`checkDebugDuplicateClasses` / `checkReleaseDuplicateClasses`. Checkstyle's `JavadocPackage` (`checkstyle.xml`) forbids
deleting `package-info.java`, so the Javadoc source must stay while the compiled class stops reaching the jar. A build
check must also fail whenever this jar and the `irurueta-navigation-inertial` jar share a class.

Decisions taken during planning (no user question needed; challenge them at review):

| Topic | Decision | Rationale |
|---|---|---|
| How to drop the class | Add an explicit `maven-jar-plugin` configuration excluding `com/irurueta/navigation/inertial/calibration/package-info.class`. | Smallest change; the issue names it. Javadoc and Checkstyle read `package-info.java` sources, so both are unaffected. The other `package-info` (`intervals/thresholdfactor`) does not collide and is left shipped. |
| Duplicate check | Script in the existing `groovy-maven-plugin` (new execution in phase `verify`) that lists the entries of the built jar and of the resolved `irurueta-navigation-inertial` dependency jar and fails the build on any shared `.class` path. | `maven-enforcer` `banDuplicateClasses` inspects dependencies only, not this project's own output, so it cannot see the clash. A verify-phase script checks the real artifact. |
| Version / release | Releasing 1.9.1 is **not** part of this change; the branch keeps `1.10.0-SNAPSHOT` and the release is cut afterwards with `/iru-release`. | Version bump and tagging belong to the release flow. The changelog entry goes under `[Unreleased]`. |

Source: GitHub issue #41
Base branch: develop

Open clarifications: none

## Acceptance criteria coverage

| # | Criterion | Covered by tasks |
|---|---|---|
| 1 | "The released jar has no class path in common with `irurueta-navigation-inertial` 1.12.1." | Task 1, Task 2 |
| 2 | "Javadoc for the package is still generated, and Checkstyle, PMD and SpotBugs pass." | Task 1.2, Task 3 |
| 3 | "An Android app depending on both artifacts passes `checkDebugDuplicateClasses`." | Task 2 (jar has no shared class; the Android build itself is verified downstream in irurueta-android-navigation-inertial#9 after release) |
| 4 | derived: a CHANGELOG `Fixed` entry documents the fix | Task 4 |
| 5 | derived: the build fails if a shared class is reintroduced | Task 2 |

## Current code state

- `pom.xml` (single module, packaging `jar`, version `1.10.0-SNAPSHOT`, Java 21): no `maven-jar-plugin` and no
  `maven-enforcer-plugin` declared. `groovy-maven-plugin` 2.1.1 already runs a `validate`-phase script (build info
  properties). Plugins sit under `<build><plugins>` and the `build-extras` profile (active by default, disabled in CI
  with `-P '!build-extras'`); confirm in which block each plugin lives before adding new ones, so the new checks also
  run in CI.
- `src/main/java/com/irurueta/navigation/inertial/calibration/package-info.java` is the colliding source (Javadoc only,
  no annotations). `.../calibration/intervals/thresholdfactor/package-info.java` does not collide.
- `checkstyle.xml:9` enables `JavadocPackage`.
- `CHANGELOG.md` (Keep a Changelog) has an empty `## [Unreleased]` section.
- CI (`.github/workflows/develop.yml`) runs `mvn clean jacoco:prepare-agent install jacoco:report javadoc:jar
  source:jar -P '!build-extras'`, so `install` (and its `verify` phase) must run the new check.
- Docs are Antora (`docs/modules/ROOT/pages`); no page covers packaging, so no docs change is required.

## Implementation steps

### Group 1 — Packaging fix and duplicate check (Parallelizable: no — Task 2 verifies the jar configured by Task 1 and both edit `pom.xml`)

- [x] Task 1. Exclude the duplicate class from the jar _(java)_ — pom.xml only (maven-jar-plugin 3.5.1 in main build plugins, runs in CI); verified jar keeps only thresholdfactor/package-info.class, Javadoc package page still generated; Checkstyle, PMD, SpotBugs pass.
  - [x] Task 1.1. In `pom.xml` add `maven-jar-plugin` (current stable version, matching the other plugin pins) with
    `<excludes><exclude>com/irurueta/navigation/inertial/calibration/package-info.class</exclude></excludes>` and a
    comment referencing issue #41 and the Android duplicate-class failure.
  - [x] Task 1.2. Keep `package-info.java` untouched; verify with `unzip -l target/*.jar | grep package-info` that only
    `intervals/thresholdfactor/package-info.class` remains, and that `mvn javadoc:javadoc` still emits the package page.
- [x] Task 2. Add a build check against classes shared with `irurueta-navigation-inertial` _(java)_ — pom.xml only (second groovy-maven-plugin execution check-duplicate-classes at verify, main build plugins so it runs in CI); mvn verify fails naming calibration/package-info.class without the exclusion, passes with it.
  - [x] Task 2.1. Add a second `groovy-maven-plugin` execution in phase `verify` (after `package`) that opens the built
    artifact (`project.artifact.file`) and the resolved `com.irurueta:irurueta-navigation-inertial` dependency jar
    (from `project.artifacts`), collects `.class` entries of both and throws `MojoFailureException`-style error listing
    every shared path.
  - [x] Task 2.2. Prove it works both ways: temporarily remove the exclusion from Task 1.1 and confirm `mvn verify`
    fails naming `calibration/package-info.class`; restore it and confirm `mvn verify` passes.

### Group 2 — Changelog and verification (Parallelizable: yes)

- [x] Task 3. Run the project gates _(java)_
  - [x] Task 3.1. Delegate to the `iru-gate-runner` agent: `iru-java-test`, then `iru-java-code-quality`
    (Checkstyle, PMD, SpotBugs) and `iru-java-javadoc`; all must pass with no new findings.
- [x] Task 4. Record the fix in `CHANGELOG.md`
  - [x] Task 4.1. Under `## [Unreleased]` add `### Fixed` with an entry: the jar no longer contains
    `com/irurueta/navigation/inertial/calibration/package-info.class`, which clashed with `irurueta-navigation-inertial`
    and broke Android `checkDebugDuplicateClasses`; and a build check now fails on classes shared with that jar.
