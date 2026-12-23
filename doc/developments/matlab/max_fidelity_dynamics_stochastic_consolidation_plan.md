# Force selection and stochastic accelerations of the inertial dynamics

Applies to `EvalRHS_InertialDynMaxFidelity` and `EvalJac_InertialDynMaxFidelity`.
`ResolveInertialDynMaxFidelityConfig` selects the models for both.

## In the code

- One gravity model of the target is active: central, spherical harmonics or polyhedron. Both data sets may be present. If both
  are enabled, the function reports `ConflictingGravityModels`.
- `EvalJac_QuadsModelSRP` gives the analytic Jacobian of the solar pressure on panels.
- One stochastic acceleration in inertial axes: `GenerateGaussMarkovAccelSeq` makes the sequence, `EvalGaussMarkovAccel` reads it.
  No random number is drawn during the propagation.

## Open: solar pressure selection

- [ ] Report an error when the panel or the cannonball model is requested and its data are missing. Now the function falls back to
  the cannonball model without a message when the panel data are missing.
- [ ] Use one selected model number for the solar pressure in right-hand side and Jacobian, as for gravity.

## Open: accelerations scaled by the force model (design)

Two sequences without unit, multiplied by the size of a deterministic acceleration:

| Sequence | Axes | Scale | Zero when |
| --- | --- | --- | --- |
| Gravity | Radial, transverse, normal: `R = unit(r)`, `N = unit(cross(r,v))`, `T = cross(N,R)` | Selected target gravity, without third bodies and solar pressure | Gravity is zero |
| Solar pressure | First axis along the Sun line, two axes across | Selected solar pressure | Solar pressure is off or in eclipse |

- Default correlation time: 6 hours. Default three sigma of the scale: 0.01% to 0.5%, drawn when the sequence is made.
- These accelerations belong to the truth. They are not the process noise of a filter.
- The Jacobian contains the derivative of the scale and of the axes. Undefined axes (position parallel to velocity, zero distance to
  the Sun) are an error, not a zero derivative.
- The existing sequence in inertial axes stays readable.

- [ ] Add the two sequences and their Jacobians, with finite difference tests, tests of the axes and tests of the zero cases.
- [ ] Connect them to right-hand side and Jacobian. The velocity derivative must not change, and both sequences must add linearly.
