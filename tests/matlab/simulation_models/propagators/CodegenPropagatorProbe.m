function dxFinalStates = CodegenPropagatorProbe(dTimeSpan, dxInitialState, dFrequency) %#codegen
%% SIGNATURE
% dxFinalStates = CodegenPropagatorProbe(dTimeSpan, dxInitialState, dFrequency)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Propagate an oscillator with every numerical propagator, so that one MEX file covers them all.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% dTimeSpan       Start and end time [s].
% dxInitialState  Position and velocity at the start time.
% dFrequency      Oscillator frequency [rad/s].
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% dxFinalStates   States at the end time. Columns: RK2 Heun, RK4, RK8, adaptive.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Replace the probe that compiled the RK4 scheme alone.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% PropagateFixedStep, PropagateAdaptiveStep, EnumFixedStepScheme.
% -------------------------------------------------------------------------------------------------------------
arguments (Input)
    dTimeSpan      (1, 2) double
    dxInitialState (2, 1) double
    dFrequency     (1, 1) double
end

arguments (Output)
    dxFinalStates (2, 4) double
end

%% Function code
strDynParams = struct('dFrequency', dFrequency);
dxHeun = PropagateFixedStep(@OscillatorRhs_, dTimeSpan, dxInitialState, 0.3, strDynParams, struct(), ...
    EnumFixedStepScheme.RK2Heun);
dxRK4 = PropagateFixedStep(@OscillatorRhs_, dTimeSpan, dxInitialState, 0.3, strDynParams, struct(), ...
    EnumFixedStepScheme.RK4);
dxRK8 = PropagateFixedStep(@OscillatorRhs_, dTimeSpan, dxInitialState, 0.3, strDynParams, struct(), ...
    EnumFixedStepScheme.RK8);

% The large first step gives rejected steps, and the tolerance makes the history buffers grow.
dxAdaptive = PropagateAdaptiveStep(@OscillatorRhs_, dTimeSpan, dxInitialState, 5, strDynParams, struct(), ...
    'dRelativeTolerance', 1e-10, ...
    'dAbsoluteTolerance', 1e-12);
dxFinalStates = [dxHeun(end, :).', dxRK4(end, :).', dxRK8(end, :).', dxAdaptive(end, :).'];
end

function dxRate = OscillatorRhs_(~, dxState, strDynParams, ~)
% Return the rate of a harmonic oscillator.
arguments (Input)
    ~
    dxState      (2, 1) double
    strDynParams (1, 1) struct
    ~
end

arguments (Output)
    dxRate (2, 1) double
end

dxRate = [dxState(2); -strDynParams.dFrequency^2 * dxState(1)];
end
