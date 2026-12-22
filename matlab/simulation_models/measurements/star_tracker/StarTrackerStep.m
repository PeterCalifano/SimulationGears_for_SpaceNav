function [strPacket, strNext, strTruth] = StarTrackerStep(strModel, strState, strInput, strDraw) %#codegen
%% SIGNATURE
% [strPacket, strNext, strTruth] = StarTrackerStep(strModel, strState, strInput, strDraw)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Resolve one scheduled star tracker attitude measurement from supplied truth and independent
% unit draws. The measured active IN-from-ST rotation is
%   M = T * Exp(a) * Exp(b) * Exp(d) * Exp(h + l + w),
% with T the nominal truth, a the fixed alignment residual, b the internal fixed bias, d the
% thermal rotation, h and l the high- and low-frequency spatial errors (HFSE, LFSE) and w the
% white temporal noise. All rotation vectors are in ST axes and right-multiply T.
% h and l are first-order Gauss-Markov terms. Their unit-variance latent states advance as
%   z_k = rho*z_(k-1) + sqrt(1 - rho^2)*xi_k,   rho = exp(-q),
% where q is the integrated decay of the selected correlation law (ComputeIntegratedDecay_).
% WHITE control mode returns M = T * Exp(w), the legacy isotropic white model.
% The Gauss-Markov term plus white noise follows the hybrid model of Miller et al., ESA GNC 2023,
% Eq. (15), https://www.esa-gnc.eu/papers-open/sopot2023/5.pdf, which uses it for the HFSE only.
% The same form for the LFSE and the decay with motion are assumptions of this model.
% Time-tag perturbation, delivery latency and loss of lock are future host extensions.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% strModel   Resolved SStarTrackerModel settings.
% strState   Previous state from InitStarTrackerState or StarTrackerStep.
% strInput   Epoch record. For code generation, include every field below.
%            dDCM_INfromST        [3x3] nominal active IN-from-ST truth rotation T.
%            dOmegaST_RadPerSec   [3x1] true angular rate in ST axes [rad/s].
%            dExposureSec         Exposure duration [s].
%            ui32StarCount        Number of stars used in the solution.
%            i64TagNs             Tag, used as the effective epoch [ns].
%            ui64AttemptId        Nonzero attempt ID. Must differ from the previous attempt.
%            ui32Regime           Column of the regime tables for this epoch.
%            dThermalRad          [3x1] thermal rotation vector in ST axes [rad]. Optional in
%                                 WHITE control mode, where it must be zero.
%            dFieldTravelRad      Effective field travel since the previous epoch [rad], for the
%                                 angular law. Zero at the first epoch; 0 when unused.
%                                 Pass the model's cone half-angle to EvalSimulatedAttitudeMotion
%                                 when preparing this value from a trajectory.
%            dRegimeDwellSec      [1xR] time spent in each of the R regimes since the previous
%                                 epoch [s], for the time law. Zeros at the first epoch and
%                                 when unused.
%            Time outside the dwell intervals holds the field fixed. The host integral must
%            include all motion between exposures, reversals included.
%            The step compares the attempt ID only with the previous one. Check uniqueness over
%            the whole schedule with MakeStarTrackerDrivers, or in the host for recorded drivers.
% strDraw    dHUnit, dLUnit, dWhiteUnit [3x1] independent standard normal drivers.
%            For legacy white replay, use the original caller's recorded dWhiteUnit draw.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% strPacket  Measurement packet: dDCM_INfromST [3x3] measured rotation M; i64TagNs and
%            i64DeliveryNs [ns], equal until latency is modelled; ui64AttemptId, ui32HeadId,
%            ui32CalibrationId and ui32StarCount; bHasPacket, bValid and bHasCovariance, all
%            true; dCovST_Rad2 [3x3] covariance of the simulated random error in ST axes [rad^2].
% strNext    State to keep for the next attempt.
% strTruth   Diagnostic record, not for the estimator: i64EffectiveNs [ns]; dAlignRad,
%            dBiasST_Rad, dThermalRad, dHighRad, dLowRad and dWhiteRad [3x1] realized terms in
%            ST axes [rad]; dTotalRad, the exact total error Log(T' * M) [rad].
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 13-12-2026  Pietro Califano, Codex GPT-6  Add the pure star tracker measurement step.
% 13-12-2026  Pietro Califano, Codex GPT-6  Reject inconsistent checkpoints and white thermal
%                                            offsets.
% 13-12-2026  Pietro Califano, Claude Opus 5.5  Readability pass.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% ComputeStarTrackerCovariance, ValidateDCM, RotationVectorToDCM, LogMap_SO3toR3.
% -------------------------------------------------------------------------------------------------------------
arguments (Input)
    strModel (1,1) struct
    strState (1,1) struct
    strInput (1,1) struct
    strDraw  (1,1) struct
end

arguments (Output)
    strPacket (1,1) struct
    strNext   (1,1) struct
    strTruth  (1,1) struct
end

%% Function code

% Check the restored state and the epoch inputs before they advance the process.
ValidateCheckpoint_(strModel, strState);
validateattributes(strInput.i64TagNs, {'int64'}, {'scalar'});
validateattributes(strInput.ui64AttemptId, {'uint64'}, {'scalar'});
assert(strInput.ui64AttemptId ~= 0 && strInput.ui64AttemptId ~= strState.ui64AttemptId, ...
    'StarTrackerStep:AttemptId', 'Attempt ID must be nonzero and differ from the last attempt.');
validateattributes(strInput.dDCM_INfromST, {'double'}, {'size', [3, 3]});
assert(ValidateDCM(strInput.dDCM_INfromST, 1e-10, false), ...
    'StarTrackerStep:TruthRotation', 'Supply a proper active IN-from-ST rotation.');
validateattributes(strDraw.dWhiteUnit, {'double'}, {'size', [3, 1], 'real', 'finite'});

% Read the thermal rotation. WHITE control accepts it only when it is zero.
dThermalRad = zeros(3, 1);
if ~strModel.bWhiteControl || isfield(strInput, 'dThermalRad')
    validateattributes(strInput.dThermalRad, {'double'}, {'size', [3, 1], 'real', 'finite'});
    dThermalRad = strInput.dThermalRad;
end
assert(~strModel.bWhiteControl || ~any(dThermalRad), ...
    'StarTrackerStep:WhiteThermal', 'White control requires a zero thermal rotation.');

% Compute the covariance and scale the white-noise roots for this epoch.
[dCovST_Rad2, dWhiteSigmaRad] = ComputeStarTrackerCovariance(strModel, strInput);

% Subtract the integer epochs before converting the interval to seconds. The first attempt of a
% run has no previous epoch and zero elapsed time.
bFirstEpoch = strState.ui64AttemptId == 0;
dElapsedSec = 0;
if ~bFirstEpoch
    i64PreviousNs = strState.i64EffectiveNs;
    i64TagNs = strInput.i64TagNs;
    assert(i64TagNs > i64PreviousNs, 'StarTrackerStep:EpochOrder', ...
        'Effective epochs must increase strictly.');
    assert(i64PreviousNs >= 0 || i64TagNs <= intmax('int64') + i64PreviousNs, ...
        'StarTrackerStep:EpochInterval', 'The interval must fit in signed nanoseconds.');
    dElapsedSec = double(i64TagNs - i64PreviousNs) * 1e-9;
end

% Start the record with independent white scatter. The behavioural mode adds the other terms.
strNext = strState;
dWhiteRad = dWhiteSigmaRad .* strDraw.dWhiteUnit;
dHighRad = zeros(3, 1);
dLowRad = zeros(3, 1);
dDCM_INfromST = strInput.dDCM_INfromST;

if ~strModel.bWhiteControl
    validateattributes(strDraw.dHUnit, {'double'}, {'size', [3, 1], 'real', 'finite'});
    validateattributes(strDraw.dLUnit, {'double'}, {'size', [3, 1], 'real', 'finite'});
    dDecay = ComputeIntegratedDecay_(strModel, strInput, dElapsedSec, bFirstEpoch);

    % Advance the unit-variance H and L states, then scale them by the roots of the current
    % regime. The innovation scale sqrt(1 - rho^2) keeps the states at unit variance, so a
    % regime change alters the output amplitude without restarting the process.
    dRho = exp(-dDecay);
    dInnovationScale = sqrt(-expm1(-2*dDecay));
    strNext.dHUnit = dRho(1)*strState.dHUnit + dInnovationScale(1)*strDraw.dHUnit;
    strNext.dLUnit = dRho(2)*strState.dLUnit + dInnovationScale(2)*strDraw.dLUnit;
    ui32Regime = strInput.ui32Regime;
    dHighRad = strModel.dSigmaH_Rad(:, ui32Regime) .* strNext.dHUnit;
    dLowRad = strModel.dSigmaL_Rad(:, ui32Regime) .* strNext.dLUnit;

    % Compose fixed alignment, internal bias and supplied thermal change in tracker axes.
    dDCM_INfromST = dDCM_INfromST * RotationVectorToDCM(strState.dAlignRad) * ...
        RotationVectorToDCM(strState.dBiasST_Rad) * RotationVectorToDCM(dThermalRad);
end

% Apply the random error as a positive active right perturbation.
dRandomRad = dHighRad + dLowRad + dWhiteRad;
assert(all(isfinite(dRandomRad)), 'StarTrackerStep:RandomError', ...
    'The realized random rotation vector must be finite.');
dDCM_INfromST = dDCM_INfromST * RotationVectorToDCM(dRandomRad);

% Record this attempt for the ID and epoch checks of the next step.
strNext.ui64AttemptId = strInput.ui64AttemptId;
strNext.i64EffectiveNs = strInput.i64TagNs;

% Report one resolved observation. Keep truth and realized components in a separate record.
validateattributes(strInput.ui32StarCount, {'uint32'}, {'scalar'});
strPacket = struct( ...
    'dDCM_INfromST', dDCM_INfromST, ...
    'i64TagNs', strInput.i64TagNs, ...
    'i64DeliveryNs', strInput.i64TagNs, ...
    'ui64AttemptId', strInput.ui64AttemptId, ...
    'ui32HeadId', strModel.ui32HeadId, ...
    'ui32CalibrationId', strModel.ui32CalibrationId, ...
    'ui32StarCount', strInput.ui32StarCount, ...
    'bHasPacket', true, ...
    'bValid', true, ...
    'bHasCovariance', true, ...
    'dCovST_Rad2', dCovST_Rad2);
% Name the generated C struct type.
coder.cstructname(strPacket, "SSimGearsStarTrackerPacket");

strTruth = struct( ...
    'i64EffectiveNs', strInput.i64TagNs, ...
    'dAlignRad', strState.dAlignRad, ...
    'dBiasST_Rad', strState.dBiasST_Rad, ...
    'dThermalRad', dThermalRad, ...
    'dHighRad', dHighRad, ...
    'dLowRad', dLowRad, ...
    'dWhiteRad', dWhiteRad, ...
    'dTotalRad', LogMap_SO3toR3(strInput.dDCM_INfromST.' * dDCM_INfromST));
% Name the generated C struct type.
coder.cstructname(strTruth, "SSimGearsStarTrackerTruth");
end

function ValidateCheckpoint_(strModel, strState)
%% SIGNATURE
% ValidateCheckpoint_(strModel, strState)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Check that a checkpoint belongs to the same head and calibration, that its fixed residuals
% match the model and that its XYZ latent states are finite, before it enters the update.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% strModel   Resolved SStarTrackerModel settings.
% strState   Restored checkpoint.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% None. An invalid checkpoint raises an error.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 13-12-2026  Pietro Califano, Codex GPT-6  Validate checkpoint invariants.
% 13-12-2026  Pietro Califano, Claude Opus 5.5  Readability pass.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% [-]
% -------------------------------------------------------------------------------------------------------------
arguments (Input)
    strModel (1,1) struct
    strState (1,1) struct
end

%% Function code

% Check the integer fields and the head and calibration identity.
validateattributes(strState.ui32HeadId, {'uint32'}, {'scalar'});
validateattributes(strState.ui32CalibrationId, {'uint32'}, {'scalar'});
validateattributes(strState.ui64AttemptId, {'uint64'}, {'scalar'});
validateattributes(strState.i64EffectiveNs, {'int64'}, {'scalar'});
assert(strModel.ui32HeadId == strState.ui32HeadId && ...
    strModel.ui32CalibrationId == strState.ui32CalibrationId, ...
    'StarTrackerStep:Calibration', 'Initialize a new state for this head and calibration.');

% Check the fixed residuals against the model and the latent states for finite values.
validateattributes(strState.dAlignRad, {'double'}, {'size', [3, 1], 'real', 'finite'});
validateattributes(strState.dBiasST_Rad, {'double'}, {'size', [3, 1], 'real', 'finite'});
validateattributes(strState.dHUnit, {'double'}, {'size', [3, 1], 'real', 'finite'});
validateattributes(strState.dLUnit, {'double'}, {'size', [3, 1], 'real', 'finite'});
assert(all(abs(strState.dAlignRad) <= strModel.dAlignBoundRad), ...
    'StarTrackerStep:CheckpointAlignment', 'Checkpoint alignment exceeds the calibrated bounds.');
assert(all(strState.dBiasST_Rad == strModel.dBiasST_Rad), ...
    'StarTrackerStep:CheckpointBias', 'Checkpoint bias differs from the configured fixed bias.');
end

function dDecay = ComputeIntegratedDecay_(strModel, strInput, dElapsedSec, bFirstEpoch)
%% SIGNATURE
% dDecay = ComputeIntegratedDecay_(strModel, strInput, dElapsedSec, bFirstEpoch)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Integrate the dimensionless H and L decay q over one physical interval, per correlation law:
%   0, frozen field:   q = 0.
%   1, angular:        q = dFieldTravelRad / dDecorrAngleHL_Rad(j).
%   2, piecewise time: q = sum over regimes r of dRegimeDwellSec(r) / dTauHL_Sec(j, r).
% A disabled band keeps q = 0.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% strModel      Resolved SStarTrackerModel settings.
% strInput      Epoch record with the motion integral of the selected law.
% dElapsedSec   Elapsed physical interval since the previous epoch [s].
% bFirstEpoch   True for the first attempt of a head run.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% dDecay        [2x1] integrated decay q for H and L [-].
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 13-12-2026  Pietro Califano, Codex GPT-6  Support frozen, angular and piecewise-time decay.
% 13-12-2026  Pietro Califano, Claude Opus 5.5  Readability pass.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% [-]
% -------------------------------------------------------------------------------------------------------------
arguments (Input)
    strModel    (1,1) struct
    strInput    (1,1) struct
    dElapsedSec (1,1) double
    bFirstEpoch (1,1) logical
end

arguments (Output)
    dDecay (2,1) double
end

%% Function code

% Integrate the decay of each enabled band. The frozen law keeps the zero decay.
dDecay = zeros(2, 1);
switch strModel.ui8CorrLaw
    case 1
        % Divide the effective field travel by the decorrelation angle of each band.
        validateattributes(strInput.dFieldTravelRad, {'double'}, ...
            {'scalar', 'real', 'finite', 'nonnegative'});
        assert(~bFirstEpoch || strInput.dFieldTravelRad == 0, ...
            'StarTrackerStep:FirstMotion', 'First-epoch travel must be zero.');
        for dBand = 1:2
            if strModel.bBandEnabled(dBand)
                dDecay(dBand) = strInput.dFieldTravelRad / strModel.dDecorrAngleHL_Rad(dBand);
            end
        end
    case 2
        % Sum the dwell in each regime over its time constant. The dwell cannot exceed the
        % elapsed time; the rest of the interval holds the field fixed.
        validateattributes(strInput.dRegimeDwellSec, {'double'}, ...
            {'size', [1, size(strModel.dTauHL_Sec, 2)], 'real', 'finite', 'nonnegative'});
        dDwellSec = strInput.dRegimeDwellSec;
        assert(sum(dDwellSec) <= dElapsedSec + 16*eps(dElapsedSec), ...
            'StarTrackerStep:RegimeDwell', 'Regime dwell exceeds the elapsed physical time.');
        for dBand = 1:2
            if strModel.bBandEnabled(dBand)
                dDecay(dBand) = sum(dDwellSec ./ strModel.dTauHL_Sec(dBand, :));
            end
        end
end
assert(all(isfinite(dDecay)), 'StarTrackerStep:DecayOverflow', ...
    'The integrated dimensionless decay must be finite.');
end
