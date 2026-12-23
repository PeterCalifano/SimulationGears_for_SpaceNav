# Third-body gravity sign

For spacecraft position `r`, perturbing body position `s` and gravitational parameter `mu`, all in inertial axes with the
origin at the main body:

```text
a_3(r,s) = mu * ((s-r)/|s-r|^3 - s/|s|^3)
```

The releases v0.1.0 to v0.6.0 return the exact negative, in the loop over the bodies and in the separate block for the Sun of
`EvalRHS_InertialDynOrbit`. `EvalRHS_InertialDynMaxFidelity` calls this function and has the same error in v0.4.0 to v0.6.0.
`develop` contains the correction. `testThirdBodyGravity` compares both blocks and the caller with an independent formula; it
fails with the exact negative on the old code.

- [ ] Publish a release with the correction and name the affected versions in its notes.
- [ ] Update repositories that pin an affected version to this release. Generate their C++ code again from MATLAB; do not edit it by
  hand.
