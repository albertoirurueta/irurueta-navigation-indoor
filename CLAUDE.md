# irurueta-navigation-indoor

Java 21 indoor positioning library built with Maven (no wrapper). It estimates positions and radio sources (Wi-Fi access
points and beacons) from RSSI and ranging readings. Packages under `com.irurueta.navigation.indoor`: the root package
(radio sources, readings, fingerprints and k-nearest finders and position solvers), `fingerprint` (estimation of
positions, and of positions together with radio sources, from RSSI fingerprints), `position` (linear, non-linear and
robust position estimators from ranging and RSSI readings) and `radiosource` (estimators of radio sources from located
readings).

## irurueta dependencies

This library depends on other `com.irurueta` libraries. Their classes must be reused whenever possible, never
reimplemented here.

- **Check the dependencies before writing any class, algorithm or utility.** Before implementing lateration or position
  solving, linear algebra, decompositions, points, rotations and transformations, circles/spheres, nearest neighbour
  search, measurement units and conversions, polynomials, root finding, optimization, fitting, robust estimation,
  derivative/gradient/Jacobian estimation, sorting/selection, statistics or random number generation code, search the
  source code of the irurueta dependencies listed below for an implementation that covers the need.
- **Reuse what exists, both in main and test code.** For example, use the lateration solvers of `irurueta-navigation`
  for position estimation, `Matrix` for matrices and covariances, `Point2D`/`Point3D`/`InhomogeneousPoint2D`/
  `InhomogeneousPoint3D` for positions, `KDTree2D`/`KDTree3D` for nearest neighbour searches,
  `LevenbergMarquardtMultiDimensionFitter` for non-linear fitting, the `RobustEstimator` implementations for robust
  estimation, and `com.irurueta.navigation.LockedException`/`NotReadyException` for estimator state errors.
- **Only write your own implementation when the dependency cannot be used:** it lacks the algorithm, its behavior does
  not fit (e.g. an absolute tolerance unsuitable for the data) or it is measurably slower in a hot path. Justify the
  reason in a comment or Javadoc.
- **Report missing or limited dependency features.** When an algorithm had to be written here (or a dependency had to
  be worked around), tell the user explicitly which change belongs in which library (e.g. "a symmetric
  eigen-decomposition in irurueta-algebra") so they can file a GitHub issue in that repository.

### Where to find their source code

Always read the sources of the exact version in use. Versions are kept in `pom.xml`, not here; get those of transitive
dependencies with `mvn dependency:tree -Dincludes=com.irurueta`.

- Released versions are published in Maven Central with a `-sources.jar` next to each binary (group `com.irurueta`).
  Once resolved they are in `~/.m2/repository/com/irurueta/<artifact>/<version>/`; if the `-sources.jar` is missing,
  download it with `mvn dependency:resolve-sources -DincludeGroupIds=com.irurueta` (all irurueta dependencies,
  transitive ones included) or `mvn dependency:get -Dartifact=com.irurueta:<artifact>:<version>:jar:sources`. Unzip it
  into the scratchpad to explore it.
- `SNAPSHOT` versions are resolved, sources included, from the Central Portal snapshots repository declared in
  `pom.xml` (`https://central.sonatype.com/repository/maven-snapshots/`) with the same commands.
- As a fallback, use the GitHub repository `https://github.com/albertoirurueta/<artifact>`: for released versions, the
  tag named after the version (e.g. `1.4.2`); for `SNAPSHOT` versions, which have no tag, the `develop` branch, after
  checking that its `pom.xml` declares the version in use (it may be ahead of the resolved snapshot).

### Current dependencies

Keep this list up to date when an irurueta dependency is added or removed (all are currently `compile` scope).

Declared in `pom.xml`:

- `com.irurueta:irurueta-navigation`: lateration solvers in 2D and 3D (homogeneous and inhomogeneous linear,
  non-linear, and robust RANSAC, LMedS, MSAC, PROSAC and PROMedS ones), `LockedException`, `NotReadyException`,
  `NavigationException`, `Constants`, position averaging and clustering, frames and their converters, geodesic and GNSS
  classes.
- `com.irurueta:irurueta-algebra`: `Matrix`, `Utils` (`solve`, `inverse`, `pseudoInverse`, `det`, `normF`,
  `skewMatrix`, `crossProduct`...), `ArrayUtils`, LU/QR/economy QR/RQ/SVD/Cholesky decomposers, norm computers,
  `Complex`, `MultivariateNormalDist` and `MultivariateGaussianRandomizer`. The last two are in package
  `com.irurueta.statistics`, but ship in this library, not in `irurueta-statistics`.
- `com.irurueta:irurueta-geometry`: 2D/3D points, lines and planes, `Circle`, `Sphere`, `Ellipse`, `Ellipsoid`, conics
  and quadrics, polygons and triangulators, `Rotation2D`, `Rotation3D` (`Quaternion`, `MatrixRotation3D`,
  `AxisRotation3D`), Euclidean/metric/affine/projective transformations, their robust estimators and refiners,
  `Accuracy2D`/`Accuracy3D`, `KDTree2D`/`KDTree3D` and pinhole cameras.
- `com.irurueta:irurueta-numerical`: linear and Levenberg-Marquardt fitters, the robust estimation framework
  (`RobustEstimator`, RANSAC, LMedS, MSAC, PROSAC, PROMedS, `InliersData`, subset selectors), `Polynomial` and
  polynomial root estimators, single-root estimators, single and multi-dimensional optimizers, interpolators,
  integrators, derivative/gradient/Jacobian estimators and `KalmanFilter`.
- `com.irurueta:irurueta-units`: measurements with their units, converters and formatters: distance, surface, volume,
  speed, acceleration, angle, angular speed and acceleration, time, frequency, magnetic flux density, temperature,
  pressure, weight, force, energy and power.

Transitive, through `irurueta-numerical`:

- `com.irurueta:irurueta-statistics`: randomizers (`UniformRandomizer` and `GaussianRandomizer` are used in the tests),
  probability distributions (normal, chi-square, Student's t, gamma...) and their estimators, `Erf`, `Gamma` and
  Gauss-Legendre quadrature.
- `com.irurueta:irurueta-sorting`: sorters (quicksort, heapsort, Shell, straight insertion, system), sorting with
  indices, `select` and `median` for primitive and comparable arrays.
