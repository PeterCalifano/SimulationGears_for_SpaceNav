# Propagation interfaces

## Numerical propagation

```matlab
[dxStateHistory, dTimeGrid, strPropagationStats] = PropagateFixedStep(fcnStateDerivative, dTimeSpan, ...
    dxInitialState, dMaximumStep, strDynParams, strModelConfigFlags, enumFixedStepScheme)
[dxStateHistory, dTimeGrid, strPropagationStats] = PropagateAdaptiveStep(fcnStateDerivative, dTimeSpan, ...
    dxInitialState, dInitialStep, strDynParams, strModelConfigFlags, Name=Value)
dxStateDerivative = fcnStateDerivative(dTime, dxState, strDynParams, strModelConfigFlags)
```

- Both structures go unchanged to every evaluation of the derivative. A system without parameters gets `struct()`.
- One state per row, a column of times, exact end points. Forward and backward propagation.
- In generated code the scheme and `strModelConfigFlags` are constants, and `strDynParams` is a run time input.
  `coder.Constant` cannot hold a function handle, so a compiled target needs a small entry function that names the derivative.
  `CodegenInertialFixedStepProbe` in the tests is an example.
- There is no propagator for one special model and no `varargin`.
- Compiled and MATLAB histories agree within 1e-13 in the test with the inertial dynamics.

## Automatic differentiation

- `PropagateRK4StepAutoDiff` and `PropagateRK8StepAutoDiff` do one step. Build a fixed step graph from them; there is no fixed step
  interval function for symbolic states.
- `PropagateAdaptiveStepAutoDiff` does one interval. With numbers it calls `PropagateAdaptiveStep`. With CasADi `MX` states it uses
  CVODES, because the step control cannot branch on symbolic errors. The statistics are then empty.
- The caller loads CasADi. `SetupSimGears` does not. The tests used CasADi 3.6.7.
- The step functions can be written as C code through `casadi.Function`. This is not claimed for the CVODES interval.
- Largest difference to `ode45` with tight tolerances: 1.6e-11 (numbers), 3.7e-10 (`MX`, forward), 1.4e-10 (`MX`, backward).
