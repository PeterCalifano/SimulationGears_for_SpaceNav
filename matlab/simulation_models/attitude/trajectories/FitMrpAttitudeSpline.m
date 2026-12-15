function strSpline = FitMrpAttitudeSpline(dTimeSec, dDCM_INfromB)
%% SIGNATURE
% strSpline = FitMrpAttitudeSpline(dTimeSec, dDCM_INfromB)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Fit a C2 attitude interpolant from local quintic B-spline segments in modified Rodrigues
% parameter (MRP) coordinates. Each segment uses its starting attitude as the reference and
% shares physical body rates and accelerations with its neighbors at the samples.
% Adapt Tanygin (2003), Attitude Interpolation, AAS 03-197, by estimating knot derivatives
% from up to six recentered samples using MRPs. Use the MRP kinematics and derivative
% constraints of Calaon and Schaub (2022), Sec. II.A and III.B, doi:10.2514/1.A35294.
% Each Hermite segment is stored in Bézier form, a single clamped B-spline span (Piegl and
% Tiller, The NURBS Book (1997), Sec. 3.3, doi:10.1007/978-3-642-59223-2).
% This fit is host-only. EvalMrpAttitudeSpline supports MATLAB Coder.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% dTimeSec       [1, N] sample epochs, N >= 4, strictly increasing [s].
% dDCM_INfromB   [3, 3, N] active rotations from body to inertial axes, one per epoch.
%                The cadence must resolve the motion: each step is lifted along the shorter arc.
%                Adjacent samples exactly a half turn apart are rejected as ambiguous.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% strSpline      Spline record for EvalMrpAttitudeSpline, with fields:
%                dStartSec, dEndSec   First and last sample epochs [s].
%                dDurationSec         dEndSec - dStartSec [s].
%                dTimeSec             [1, N] physical segment boundaries [s].
%                dKnots               Normalized boundaries with four copies of each endpoint.
%                                     Existing consumers read the interior breaks at 5:end-4.
%                dRefDCM              [3, 3, N-1] start attitude of each local chart.
%                dControl             [3, 6, N-1] local MRP controls.
%                dControlD1           [3, 5, N-1] controls for dsigma/du, u local to each span.
%                dControlD2           [3, 4, N-1] controls for d2sigma/du2.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 13-12-2026  Pietro Califano, Codex GPT-6  Add an interpolating MRP trajectory fit.
% 13-12-2026  Pietro Califano, Claude Opus 5.5  Readability pass.
% 13-12-2026  Codex, GPT-6  Use local C2 quintic MRP spans for long trajectories.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% ValidateDCM, DCM2quat, Quat2DCM, skewSymm.
% Private: AttitudeMrpMatrix, AttitudeMrpBodyRates.
% -------------------------------------------------------------------------------------------------------------

arguments (Input)
    dTimeSec     (1,:) double {mustBeReal, mustBeFinite}
    dDCM_INfromB (3,3,:) double {mustBeReal, mustBeFinite}
end

arguments (Output)
    strSpline (1,1) struct
end

%% Function code

% Check the sample count and construct the normalized boundary grid for consumers.
dNumSamples = numel(dTimeSec);
assert(dNumSamples >= 4 && size(dDCM_INfromB, 3) == dNumSamples, ...
    'FitMrpAttitudeSpline:Samples', 'Supply at least four epochs and one DCM per epoch.');

dDurationSec = dTimeSec(end) - dTimeSec(1);
assert(isfinite(dDurationSec) && dDurationSec > 0, 'FitMrpAttitudeSpline:TimeGrid', ...
    'The time span must be positive and finite.');

dSampleParam = (dTimeSec - dTimeSec(1))/dDurationSec;
assert(all(diff(dSampleParam) > 0), 'FitMrpAttitudeSpline:TimeGrid', ...
    'Epochs must be strictly increasing and distinct in normalized time.');

dKnots = [zeros(1, 4), dSampleParam(2:end-1), ones(1, 4)];

% Estimate the physical derivatives once per sample. Sharing them gives C2 attitude across
% boundaries even though the MRP coordinates on each side use different references.
dQuatHist = LiftAttitudeQuat_(dDCM_INfromB);
[dOmegaB, dAlphaB] = FitKnotRates_(dTimeSec, dQuatHist);
dControl = zeros(3, 6, dNumSamples-1);
dRefDCM = zeros(3, 3, dNumSamples-1);
for dSpan = 1:dNumSamples-1
    dSpanSec = dTimeSec(dSpan+1) - dTimeSec(dSpan);
    % Form the chart reference from the same unit quaternions as the endpoint MRPs.
    dRefDCM(:, :, dSpan) = Quat2DCM(dQuatHist(:, dSpan), false).';
    dControl(:, :, dSpan) = FitSpan_(dQuatHist(:, dSpan:dSpan+1), ...
        dSpanSec*dOmegaB(:, dSpan:dSpan+1), dSpanSec*(dSpanSec*dAlphaB(:, dSpan:dSpan+1)));
end

% Precompute derivatives in the local normalized parameter (Calaon and Schaub, Eq. 21).
dControlD1 = 5*diff(dControl, 1, 2);
dControlD2 = 4*diff(dControlD1, 1, 2);
assert(all(isfinite(dControl(:))) && all(isfinite(dControlD1(:))) && ...
    all(isfinite(dControlD2(:))), ...
    'FitMrpAttitudeSpline:Derivatives', 'The time grid produced unrepresentable derivatives.');

strSpline = struct( ...
    'dStartSec', dTimeSec(1), ...
    'dEndSec', dTimeSec(end), ...
    'dDurationSec', dDurationSec, ...
    'dTimeSec', dTimeSec, ...
    'dRefDCM', dRefDCM, ...
    'dKnots', dKnots, ...
    'dControl', dControl, ...
    'dControlD1', dControlD1, ...
    'dControlD2', dControlD2);
end

function dQuatHist = LiftAttitudeQuat_(dDCM_INfromB)
%% SIGNATURE
% dQuatHist = LiftAttitudeQuat_(dDCM_INfromB)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Convert the samples to unit quaternions and flip signs so that adjacent quaternions have a
% nonnegative dot product. The result is one continuous path on the unit quaternion sphere.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% dDCM_INfromB   [3, 3, N] active rotations from body to inertial axes.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% dQuatHist      [4, N] scalar-first active quaternion lift with continuous signs.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 13-12-2026  Pietro Califano, Codex GPT-6  Lift across the shadow boundary without a jump.
% 13-12-2026  Pietro Califano, Claude Opus 5.5  Readability pass.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% ValidateDCM, DCM2quat.
% -------------------------------------------------------------------------------------------------------------

arguments (Input)
    dDCM_INfromB (3,3,:) double
end

arguments (Output)
    dQuatHist (4,:) double
end

%% Function code

% Convert each DCM to a scalar-first quaternion and keep adjacent quaternions in the same
% hemisphere. DCM2quat expects the passive DCM, hence the transpose.
dNumSamples = size(dDCM_INfromB, 3);
dQuatHist = zeros(4, dNumSamples);

for dSample = 1:dNumSamples
    dDCM = dDCM_INfromB(:, :, dSample);
    assert(ValidateDCM(dDCM, 1e-10, false), 'FitMrpAttitudeSpline:DCM', ...
        'Each sample must be a proper rotation.');
    dQuat = DCM2quat(dDCM.', false);

    if dSample > 1
        dNeighborDot = dot(dQuatHist(:, dSample-1), dQuat);
        assert(abs(dNeighborDot) > 8*eps, 'FitMrpAttitudeSpline:HalfTurn', ...
            'Adjacent half-turn samples need an intermediate attitude to resolve their lift.');
        if dNeighborDot < 0
            dQuat = -dQuat;
        end
    end
    dQuatHist(:, dSample) = dQuat;
end
end

function [dOmegaB, dAlphaB] = FitKnotRates_(dTimeSec, dQuatHist)
%% SIGNATURE
% [dOmegaB, dAlphaB] = FitKnotRates_(dTimeSec, dQuatHist)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Estimate physical knot derivatives by differentiating an interpolating polynomial in a
% well-conditioned local MRP chart. The neighborhood is bounded independently of path length.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% dTimeSec     Sample epochs [s].
% dQuatHist    Sign-continuous active quaternion samples.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% dOmegaB, dAlphaB    Body rates and accelerations at the samples.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 13-12-2026  Codex, GPT-6  Estimate shared knot derivatives from nearby samples.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% ProjectAttitudeMrp_, AttitudeMrpBodyRates.
% -------------------------------------------------------------------------------------------------------------

arguments (Input)
    dTimeSec  (1,:) double
    dQuatHist (4,:) double
end

arguments (Output)
    dOmegaB (3,:) double
    dAlphaB (3,:) double
end

%% Function code
dNumSamples = numel(dTimeSec);
dWindowSize = min(6, dNumSamples);
dLeftCount = floor((dWindowSize-1)/2);
dPower = 0:dWindowSize-1;
dOmegaB = zeros(3, dNumSamples);
dAlphaB = zeros(3, dNumSamples);
for dSample = 1:dNumSamples
    dFirst = min(max(dSample-dLeftCount, 1), dNumSamples-dWindowSize+1);
    dIndices = dFirst:dFirst+dWindowSize-1;
    dOffsetSec = dTimeSec(dIndices).' - dTimeSec(dSample);
    dScaleSec = max(abs(dOffsetSec));
    dVandermonde = (dOffsetSec/dScaleSec).^dPower;
    assert(rcond(dVandermonde) > 16*eps, 'FitMrpAttitudeSpline:Chart', ...
        'Neighbor epochs are too unevenly spaced to recover local MRP derivatives.');

    % Ordinarily use the current sample as the chart center. If the window approaches its
    % pole, choose the reference with the greatest clearance, keeping the lifted signs.
    dWindowQuat = dQuatHist(:, dIndices);
    dRefQuat = dQuatHist(:, dSample);
    if min(1 + dRefQuat.'*dWindowQuat) < 0.25
        [dEigVectors, dEigValues] = eig(dWindowQuat*dWindowQuat.', 'vector');
        [~, dLeastIdx] = min(dEigValues);
        dLeastQuat = dEigVectors(:, dLeastIdx);
        dCandidates = [dWindowQuat, dLeastQuat, -dLeastQuat, eye(4), -eye(4)];
        [~, dCenterIdx] = max(min(1 + dCandidates.'*dWindowQuat, [], 2));
        dRefQuat = dCandidates(:, dCenterIdx);
    end
    dMrp = ProjectAttitudeMrp_(dRefQuat, dWindowQuat);

    % At the centered epoch only the linear and quadratic coefficients contribute to the
    % derivatives. Convert them to physical body derivatives in this same chart.
    dPolynomial = dVandermonde \ dMrp.';
    dMrpDot = dPolynomial(2, :).'/dScaleSec;
    dMrpDDot = (2*dPolynomial(3, :).'/dScaleSec)/dScaleSec;
    [dOmegaB(:, dSample), dAlphaB(:, dSample)] = AttitudeMrpBodyRates( ...
        dMrp(:, dSample-dFirst+1), dMrpDot, dMrpDDot);
end
end

function dControl = FitSpan_(dEndpoints, dOmegaU, dAlphaU)
%% SIGNATURE
% dControl = FitSpan_(dEndpoints, dOmegaU, dAlphaU)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Construct one clamped quintic MRP span from its endpoint attitude, rate and acceleration.
% Anchor the chart at the left endpoint and impose equivalent MRP derivatives at each end.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% dEndpoints   [4, 2] lifted endpoint quaternions.
% dOmegaU      [3, 2] body rates with respect to local normalized time.
% dAlphaU      [3, 2] body accelerations with respect to local normalized time.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% dControl     [3, 6] Bézier controls of the local B-spline span.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 13-12-2026  Codex, GPT-6  Match both endpoint derivatives in each local chart.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% ProjectAttitudeMrp_, AttitudeMrpMatrix.
% -------------------------------------------------------------------------------------------------------------

arguments (Input)
    dEndpoints (4,2) double
    dOmegaU    (3,2) double
    dAlphaU    (3,2) double
end

arguments (Output)
    dControl (3,6) double
end

%% Function code

% At the chart origin, B=I and dB/du*omega_U vanishes. At the right endpoint use the
% full MRP kinematics to express its shared physical derivatives in the left chart.
dEndMrp = ProjectAttitudeMrp_(dEndpoints(:, 1), dEndpoints(:, 2));
dStartDot = 0.25*dOmegaU(:, 1);
dStartDDot = 0.25*dAlphaU(:, 1);
dEndDot = 0.25*AttitudeMrpMatrix(dEndMrp)*dOmegaU(:, 2);
[dMatrixB, dMatrixBDot] = AttitudeMrpMatrix(dEndMrp, dEndDot);
dEndDDot = 0.25*(dMatrixB*dAlphaU(:, 2) + dMatrixBDot*dOmegaU(:, 2));

% A quintic Bézier endpoint has first and second differences scaled by 5 and 20.
dSecondCtrl = dStartDot/5;
dFifthCtrl = dEndMrp - dEndDot/5;
dControl = [zeros(3,1), dSecondCtrl, 2*dSecondCtrl + dStartDDot/20, ...
    2*dFifthCtrl - dEndMrp + dEndDDot/20, dFifthCtrl, dEndMrp];
end

function dMrp = ProjectAttitudeMrp_(dRefQuat, dQuatHist)
%% SIGNATURE
% dMrp = ProjectAttitudeMrp_(dRefQuat, dQuatHist)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Project the relative quaternion conj(q_ref)*q onto an MRP chart with its lifted sign.
% See Schaub and Junkins (1996), Stereographic Orientation Parameters for Attitude
% Dynamics, AAS 95-137.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% dRefQuat    Scalar-first active chart reference quaternion.
% dQuatHist   [4, N] relative-chart input quaternions in the inertial frame.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% dMrp        [3, N] MRPs relative to the reference.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 13-12-2026  Codex, GPT-6  Share the local MRP projection.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% skewSymm.
% -------------------------------------------------------------------------------------------------------------

arguments (Input)
    dRefQuat  (4,1) double
    dQuatHist (4,:) double
end

arguments (Output)
    dMrp (3,:) double
end

%% Function code

% Guard the stereographic denominator and keep the chart origin exact for repeated poses.
dRefVec = dRefQuat(2:4);
dDenom = 1 + dRefQuat.'*dQuatHist;
assert(all(dDenom > sqrt(eps)), 'FitMrpAttitudeSpline:Chart', ...
    'A lifted attitude is too close to the local MRP chart pole.');
dRelVec = (dRefQuat(1)*eye(3) - skewSymm(dRefVec))*dQuatHist(2:4, :) - ...
    dRefVec*dQuatHist(1, :);
dMrp = dRelVec ./ dDenom;
dMrp(:, all(dQuatHist == dRefQuat, 1)) = 0;
end
