function dDynMatrix = EvalJac_InertialDynMaxFidelity(dStateTimetag, ...
                                                     dxState_IN, ...
                                                     strDynParams, ...
                                                     strModelConfigFlags, ...
                                                     strAccelInfo) %#codegen
%% SIGNATURE
% dDynMatrix = EvalJac_InertialDynMaxFidelity(dStateTimetag, dxState_IN, strDynParams, strModelConfigFlags, strAccelInfo)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Model-configured max-fidelity inertial orbit-state Jacobian matching EvalRHS_InertialDynMaxFidelity.
% Point-mass, third-body, cannonball SRP, polyhedron and spherical-harmonic partials are analytical.
% EvalJac_ExtSphHarmExpInTargetFrame supplies the analytical harmonic partials, including at the poles.
% Panel SRP uses the analytical frozen-active-set partial returned by EvalJac_QuadsModelSRP.
% Selected truth LUTs use the derivative of their actual scalar/vector interpolant.
% A supplied spacecraft attitude-position tensor contributes its exact chain rule to panel/LUT partials.
% Target-gravity partials follow the exclusive model ID resolved by ResolveInertialDynMaxFidelityConfig.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% dStateTimetag:       (1,1) double   Dynamics evaluation time.
% dxState_IN:          (:,1) double   Inertial state; first six entries are Cartesian orbit states.
% strDynParams:        (1,1) struct   Dynamics payload with enabled force-model data.
%                                  Fixed coefficient storage bounds the interpolation workspace.
%                                  Active degrees, coefficients and epochs remain runtime data.
%                                  strMainData.strAttData holds the scalar-first INfromTF quaternion.
% strModelConfigFlags: (1,1) struct   Optional compile-time model-configuration overrides.
% strAccelInfo:        (1,1) struct   Optional RHS diagnostic metadata for cached SRP state.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% dDynMatrix:          (6,6) double   Orbit-state Jacobian matrix.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 13-05-2026    Pietro Califano, Codex 5.5      Add max-fidelity Jacobian matching the RHS force model.
% 28-05-2026    Pietro Califano, Codex 5.5      Centralize model configuration and document finite-difference SH partial.
% 01-07-2026    Pietro Califano, Codex 5.5      Document zero state partial for time-indexed stochastic acceleration.
% 01-07-2026    Pietro Califano, Codex 5.5      Wire analytical panel SRP acceleration Jacobian.
% 22-07-2026    Pietro Califano, Codex 5.6      Match RHS exclusive target-gravity model selection.
% 23-07-2026    Pietro Califano, Codex           Fix generated-code Sun ephemeris column orientation.
% 10-09-2026    Pietro Califano, Codex gpt-6    Derive codegen degree bounds from ephemeris storage.
% 11-09-2026  Pietro Califano, Codex gpt-6    Remove unused runtime sign-switch metadata.
% 04-10-2026  Pietro Califano, Codex GPT-6  Keep ephemeris/pressure storage fixed for codegen.
% 06-10-2026  Codex (GPT-6)  Correct attractive third-body partials and support selected truth LUTs.
% 11-10-2026  Pietro Califano  Document analytical spherical-harmonic partials.
% 11-10-2026  Pietro Califano  Document selected SRP and supplied attitude-position partials.
% 11-10-2026  Pietro Califano  Share gravity kernels and match RHS ephemeris rejection.
% 08-12-2026  Pietro Califano, Claude (Opus 5.5)  Read the target quaternion as scalar first, as its ephemeris fit stores it.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% ResolveInertialDynMaxFidelityConfig()
% EvalJac_PointMassGravity(), EvalJac_ThirdBodyGravity()
% EvalJac_ExtSphHarmExpInTargetFrame()
% EvalJac_CannonballSRP()
% IsInCylindricalTargetShadow()
% ComputePolyhedronGravityJacobianCorrection()
% ComputePanelSRPJacobianFromDynParams()
% -------------------------------------------------------------------------------------------------------------

arguments (Input)
    dStateTimetag (1,1) double
    dxState_IN    (:,1) double
    strDynParams  (1,1) struct
    strModelConfigFlags (1,1) struct = struct()
    strAccelInfo  (1,1) struct = struct()
end

arguments (Output)
    dDynMatrix (6, 6) double
end

%% Function code
assert(numel(dxState_IN) >= 6, ...
    'EvalJac_InertialDynMaxFidelity:InvalidStateSize', ...
    'dxState_IN must contain at least the six inertial orbit states.');

% Extract orbit state and position used by acceleration partials.
dxOrbitState = dxState_IN(1:6);
dPosSC_IN = dxOrbitState(1:3);

% Resolve static model configuration to match max-fidelity RHS configuration.
strModelConfig = ResolveInertialDynMaxFidelityConfig(strDynParams, strModelConfigFlags);
ui8SelectedGravityModel = strModelConfig.ui8SelectedGravityModel;
dMainGM = 0.0;

if strModelConfig.bIncludeMainGravity
    dMainGM = strDynParams.strMainData.dGM;
end

dMainCSlmCoeffCols = [];
if ui8SelectedGravityModel == uint8(2)
    dMainCSlmCoeffCols = strDynParams.strMainData.dSHcoeff;
end

ui32MaxSHdegree = strModelConfig.ui32MaxSHdegree;

% Resolve target attitude and third-body ephemerides used by position partials.
dDCMmainAtt_INfromTF = ResolveMainAttitude_(dStateTimetag, ...
                                            strDynParams, ...
                                            strModelConfig.bNeedMainAttitude);

[dBodyEphemerides, d3rdBodiesGM] = ResolveThirdBodyData_(dStateTimetag, ...
                                                         strDynParams, ...
                                                         strModelConfig.bIncludeSunThirdBody, ...
                                                         strModelConfig.bIncludeEarthThirdBody, ...
                                                         strModelConfig.bIncludeThirdBodies, ...
                                                         strModelConfig.bIncludeSRP);

% Resolve SRP pressure and eclipse state used by cannonball and panel Jacobians.
[dCoeffSRP, dSolarPressure, bHasSunEphemeris] = ResolveCannonballSRP_(dxOrbitState, ...
                                                                       strDynParams, ...
                                                                       dBodyEphemerides, ...
                                                                       strModelConfig.bIncludeSRP, ...
                                                                       strModelConfig.bRecomputeSRPpressureFromDistance);
bIsInEclipse = false;
if strModelConfig.bIncludeSRP && strModelConfig.bIncludeEclipse && bHasSunEphemeris
    bIsInEclipse = IsInCylindricalTargetShadow(dPosSC_IN, ...
                                               dBodyEphemerides(1:3, 1), ...
                                               strDynParams.strMainData.dRefRadius);
end

bHasPanelSRP = strModelConfig.bHasPanelSRP;

% Initialize state-transition Jacobian with kinematic velocity block.
dDynMatrix = zeros(6, 6);
dDynMatrix(1:3, 4:6) = eye(3);

% Add central point-mass gravity partial.
if dMainGM > 0.0
    dDynMatrix(4:6, 1:3) = dDynMatrix(4:6, 1:3) + ...
        EvalJac_PointMassGravity(dPosSC_IN, dMainGM);
end

% Add spherical-harmonic gravity partial transformed from target frame to inertial frame.
if ~isempty(dMainCSlmCoeffCols)
    dPosSC_TB = dDCMmainAtt_INfromTF.' * dPosSC_IN;
    dJacSH_TB = EvalJac_ExtSphHarmExpInTargetFrame(dPosSC_TB, ...
                                                   uint32(ui32MaxSHdegree), ...
                                                   dMainCSlmCoeffCols, ...
                                                   dMainGM, ...
                                                   strDynParams.strMainData.dRefRadius);
    dDynMatrix(4:6, 1:3) = dDynMatrix(4:6, 1:3) + ...
        dDCMmainAtt_INfromTF * dJacSH_TB * dDCMmainAtt_INfromTF.';
end

% Add polyhedron gravity correction partial over central gravity.
if ui8SelectedGravityModel == uint8(3)
    dDynMatrix(4:6, 1:3) = dDynMatrix(4:6, 1:3) + ...
        ComputePolyhedronGravityJacobianCorrection(dPosSC_IN, ...
                                                   dDCMmainAtt_INfromTF, ...
                                                   dMainGM, ...
                                                   strDynParams.strMainData.strPolyhedronGravityData);
end

% Add third-body point-mass partials for enabled bodies.
if ~isempty(dBodyEphemerides)

    ui8NumBodies = uint8(numel(dBodyEphemerides) / 3);

    for idB = 1:double(ui8NumBodies)
        dGMbody = d3rdBodiesGM(idB);
        if dGMbody <= 0.0
            continue;
        end

        dBodyRows = 3 * (idB - 1) + (1:3);
        dBodyPosition_IN = dBodyEphemerides(dBodyRows, 1);

        % Match the orbital RHS policy for unavailable body ephemerides.
        if ~(all(isfinite(dBodyPosition_IN)) && any(abs(dBodyPosition_IN) > eps('single')))
            continue;
        end

        dDynMatrix(4:6, 1:3) = dDynMatrix(4:6, 1:3) + ...
            EvalJac_ThirdBodyGravity(dPosSC_IN, dBodyPosition_IN, dGMbody);
    end
end

% Add flat-panel SRP partial when panel geometry is selected.
if bHasPanelSRP && bHasSunEphemeris && ~bIsInEclipse
    dDynMatrix(4:6, 1:3) = dDynMatrix(4:6, 1:3) + ...
        ComputePanelSRPJacobianFromDynParams(dPosSC_IN, ...
                                             dBodyEphemerides(1:3, 1), ...
                                             dSolarPressure, ...
                                             strDynParams, ...
                                             strModelConfig.bRecomputeSRPpressureFromDistance);
end

% Add cannonball SRP partial using RHS diagnostic state when available.
if strModelConfig.bIncludeSRP && bHasSunEphemeris && ~bHasPanelSRP

    dPosSunToSC_IN = zeros(3, 1);
    dPosSunToSC_IN(1) = dPosSC_IN(1) - dBodyEphemerides(1);
    dPosSunToSC_IN(2) = dPosSC_IN(2) - dBodyEphemerides(2);
    dPosSunToSC_IN(3) = dPosSC_IN(3) - dBodyEphemerides(3);
    dSRPdistToSun = 0.0;
    bIsSRPActive = false;

    if coder.const(isfield(strAccelInfo, 'dSRPdistToSun'))
        dSRPdistToSun = strAccelInfo.dSRPdistToSun;
    end
    if coder.const(isfield(strAccelInfo, 'bIsSRPActive'))
        bIsSRPActive = strAccelInfo.bIsSRPActive;
    end

    dDynMatrix(4:6, 1:3) = dDynMatrix(4:6, 1:3) + EvalJac_CannonballSRP(dPosSunToSC_IN, ...
                                                            dCoeffSRP, ...
                                                            bIsInEclipse, ...
                                                            strModelConfig.bRecomputeSRPpressureFromDistance, ...
                                                            dSRPdistToSun, ...
                                                            bIsSRPActive);
end

% Stochastic residual acceleration is evaluated from a time-only pre-generated profile, so v1 has no state partial.

end

function dDCMmainAtt_INfromTF = ResolveMainAttitude_(dStateTimetag, strDynParams, bNeedMainAttitude)
% Evaluate target-fixed to inertial attitude only when gravity terms need target frame.
dDCMmainAtt_INfromTF = eye(3);
if ~bNeedMainAttitude || ~coder.const(isfield(strDynParams.strMainData, 'strAttData'))
    return
end

strAttData = strDynParams.strMainData.strAttData;
if ~coder.const(isfield(strAttData, 'dChbvPolycoeffs')) || isempty(strAttData.dChbvPolycoeffs)
    return
end

% Bound the workspace by fixed storage while retaining the runtime active degree.
ui32AttMaxDegree = coder.const(uint32(floor(numel(strAttData.dChbvPolycoeffs) / 4)) - 1);

dTimeEvalPoint = min(max(dStateTimetag, strAttData.dTimeLowBound), strAttData.dTimeUpBound);
dQuat_INfromTF = evalAttQuatChbvPolyWithCoeffs(strAttData.ui32PolyDeg, ...
                                               4, ...
                                               dTimeEvalPoint, ...
                                               strAttData.dChbvPolycoeffs, ...
                                               strAttData.dTimeLowBound, ...
                                               strAttData.dTimeUpBound, ui32AttMaxDegree);
% EphemeridesDataFactory fits scalar-first quaternions (SVRP+).
dDCMmainAtt_INfromTF = Quat2DCM(dQuat_INfromTF, false);
end

function [dBodyEphemerides, d3rdBodiesGM] = ResolveThirdBodyData_(dStateTimetag, ...
                                                                  strDynParams, ...
                                                                  bIncludeSunThirdBody, ...
                                                                  bIncludeEarthThirdBody, ...
                                                                  bIncludeThirdBodies, ...
                                                                  bNeedSunEphemeris)
% Evaluate third-body positions and GM vector according to enabled model config flags.
if ~coder.const(isfield(strDynParams, 'strBody3rdData')) || isempty(strDynParams.strBody3rdData)
    dBodyEphemerides = [];
    d3rdBodiesGM = [];
    return
end

ui32NumInputBodies = numel(strDynParams.strBody3rdData);
if ~(bNeedSunEphemeris || bIncludeSunThirdBody || bIncludeEarthThirdBody || bIncludeThirdBodies)
    dBodyEphemerides = [];
    d3rdBodiesGM = [];
    return
end

dBodyEphemerides = zeros(3 * ui32NumInputBodies, 1);
d3rdBodiesGM = zeros(ui32NumInputBodies, 1);

for idB = 1:ui32NumInputBodies
    bIncludeBodyGravity = ShouldIncludeBodyGravity_(idB, ...
                                                    bIncludeSunThirdBody, ...
                                                    bIncludeEarthThirdBody, ...
                                                    bIncludeThirdBodies);
    if idB == 1 && bNeedSunEphemeris
        bIncludePosition = true;
    else
        bIncludePosition = bIncludeBodyGravity;
    end

    % Keep row storage fixed at three entries for allocation-free codegen.
    dBodyRows = 3 * (idB - 1) + (1:3);
    if bIncludePosition
        dBodyEphemerides(dBodyRows, 1) = EvalBodyOrbitData_( ...
            dStateTimetag, strDynParams.strBody3rdData(idB).strOrbitData);
    end
    if bIncludeBodyGravity && coder.const(isfield(strDynParams.strBody3rdData(idB), 'dGM'))
        d3rdBodiesGM(idB) = strDynParams.strBody3rdData(idB).dGM;
    end
end
end

function bIncludeBodyGravity = ShouldIncludeBodyGravity_(idB, bIncludeSun, bIncludeEarth, bIncludeOther)
% Select third-body gravity flag by convention: Sun first, Earth second, others generic.
if idB == 1
    bIncludeBodyGravity = bIncludeSun;
elseif idB == 2
    bIncludeBodyGravity = bIncludeEarth;
else
    bIncludeBodyGravity = bIncludeOther;
end
end

function dPosition_IN = EvalBodyOrbitData_(dStateTimetag, strOrbitData)
% Evaluate Chebyshev body ephemeris with endpoint clamping.
% Bound the workspace by fixed storage while retaining the runtime active degree.
ui32OrbitMaxDegree = coder.const(uint32(floor(numel(strOrbitData.dChbvPolycoeffs) / 3)) - 1);
ui32ActiveCoeffCount = uint32(3) * (strOrbitData.ui32PolyDeg + 1);
dTimeEvalPoint = min(max(dStateTimetag, strOrbitData.dTimeLowBound), strOrbitData.dTimeUpBound);
dPosition_IN = evalChbvPolyWithCoeffs(strOrbitData.ui32PolyDeg, ...
                                      3, ...
                                      dTimeEvalPoint, ...
                                      strOrbitData.dChbvPolycoeffs, ...
                                      strOrbitData.dTimeLowBound, ...
                                      strOrbitData.dTimeUpBound, ...
                                      ui32ActiveCoeffCount, ui32OrbitMaxDegree);
end

function [dCoeffSRP, dSolarPressure, bHasSunEphemeris] = ResolveCannonballSRP_(dxOrbitState, ...
                                                                               strDynParams, ...
                                                                               dBodyEphemerides, ...
                                                                               bIncludeSRP, ...
                                                                               bRecomputePressureFromDistance)
% Keep pressure/coefficient storage scalar across runtime inactive branches.
dCoeffSRP = 0.0;
dSolarPressure = 0.0;
bHasSunEphemeris = ~isempty(dBodyEphemerides) && ...
    norm(dBodyEphemerides(1:3, 1)) > eps('single');

if ~bIncludeSRP || ~bHasSunEphemeris || ~coder.const(isfield(strDynParams, 'strSRPdata')) || ...
        ~coder.const(isfield(strDynParams, 'strSCdata'))
    return
end

if bRecomputePressureFromDistance
    dPosSunToSC_IN = zeros(3, 1);
    dPosSunToSC_IN(1) = dxOrbitState(1) - dBodyEphemerides(1);
    dPosSunToSC_IN(2) = dxOrbitState(2) - dBodyEphemerides(2);
    dPosSunToSC_IN(3) = dxOrbitState(3) - dBodyEphemerides(3);

    dDistSunToSC2 = dPosSunToSC_IN(1)^2 + dPosSunToSC_IN(2)^2 + dPosSunToSC_IN(3)^2;
    assert(dDistSunToSC2 > 0.0, ...
        'EvalJac_InertialDynMaxFidelity:ZeroSunSpacecraftDistance', ...
        'Sun-spacecraft distance must be positive when SRP pressure is recomputed from distance.');
    dSolarPressure = strDynParams.strSRPdata.dP_SRP0 * ...
        (strDynParams.strSRPdata.dReferenceDistance^2 / dDistSunToSC2);
else
    dSolarPressure = strDynParams.strSRPdata.dP_SRP;
end

dCoeffSRP = dSolarPressure * strDynParams.strSCdata.dReflCoeff * ...
    strDynParams.strSCdata.dA_SRP / strDynParams.strSCdata.dSCmass;
end
