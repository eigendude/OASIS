# Offline geometric calibration

Use [T0](coordinates.md) as the fixed parent. Keep one pose for each
rigid attachment at an installation epoch. A changed camera mount needs
a new pose. A moved paper needs a new attachment. Leave unobserved poses
out of the normal equations. Preserve the original survey, asset digests
and measurement epochs beside the fitted result.

## Building a bundle

The [bundle module](../oasis_perception_py/oasis_perception/calibration/bundle.py)
assembles residual vectors and blockwise central differences for offline
least squares. It needs NumPy. A research caller may use SciPy, for example
`least_squares(graph.residual, graph.initial, jac=graph.jacobian,
loss="soft_l1", x_scale="jac")`. The solver materializes the resulting
Jacobian, so use representative views for small room surveys.

* Register each unknown once with `block(name, value, steps)`. Keep the
  returned slice for reading parameters and covariance. A six-vector can
  represent a rotation vector in radians followed by translation in metres.
  Document order, frame direction and units for each block. Compose a local
  increment with a fixed pose for rotations near a branch cut. Steps are
  absolute, in the same units. Verify directional derivatives at different
  steps on the actual problem.
* Call `factor(names, error)` with a pure function returning a flat vector.
  Put each camera, support and print used in that residual in its dependency
  tuple. Share a block between factors when, for example, the same lens
  calibration affects every view. Use family and ID together for print keys.
  Apply the correct raw or rectified projection. Account for the detector
  pixel origin before comparing with OpenCV coordinates.
* For independent standard deviations `sigma` and a matrix `U` of common
  one-standard-deviation perturbations, return
  `whitener(sigma, U) @ residual`. This applies the inverse Cholesky
  factor of `diag(sigma**2) + U @ U.T`. A common displacement of the
  four corners uses two columns with four stacked 2-by-2 identity blocks
  scaled by the common standard deviation. Treat pixels derived from one
  exposure as one observation. A block shared between groups needs one
  prior, even across different sensors.
* Inspect `information(jacobian, scales, rtol)` before interpreting a fit.
  Scales are physical changes per unit normalized coordinate, independent
  of finite difference steps. Report them and the relative singular value
  threshold. Compare rank with and without priors. A null mode suppresses
  the entire inverse. Retain the full matrix, including cross-covariance,
  when propagating common effects. Conditional curvature omits unresolved
  systematics and cannot establish interval coverage.
* Freeze whole exposures, installations and landmarks before fitting.
  Initialize from training evidence. For held-out pose recovery use only
  its assigned controls. Score remaining observations, including failed
  poses and tail errors. Check different initial conditions. A rank
  supplied by a prior alone provides no independent scale measurement.

See the [synthetic recovery test](../oasis_perception_py/test/test_bundle.py)
and [room overlay contract](room.md). An optimizer result carries no
authority to change a controller, a historical registration or an installed
calibration. Preserve old files and validate dependent backgrounds, model
hashes and optical replay together before changing a production asset.
