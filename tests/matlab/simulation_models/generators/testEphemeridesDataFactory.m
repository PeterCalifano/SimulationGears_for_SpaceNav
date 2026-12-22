function tests = testEphemeridesDataFactory
%% SIGNATURE
% tests = testEphemeridesDataFactory
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Check that the coefficients of EphemeridesDataFactory give back the target attitude, the Sun position and the
% position of a third body in each time domain, that the target rate is copied with its regime, and that
% inconsistent rate and spin axis data are rejected.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% None.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% tests    MATLAB unit-test suite.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 13-08-2026  Pietro Califano, Codex gpt-5.6     First implementation.
% 22-08-2026  Pietro Califano, Codex              Require explicit constant-rate capability metadata.
% 23-08-2026  Pietro Califano, Codex              Replace nominal-rate field presence with a typed regime.
% 29-09-2026  Pietro Califano, Codex gpt-6      Cover both layouts, time domains and absent-rate reuse.
% 13-11-2026  Pietro Califano, Claude Opus 5.5   Prefix the target rate and spin-axis fields with Target.
% 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Evaluate the coefficients; merge the rejection cases; remove
%                                                 the cases that need functions outside this repository.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% EphemeridesDataFactory, EnumTargetAngularVelocityRegime, RotationVectorToDCM, DCM2quat,
% evalChbvPolyWithCoeffs, evalAttQuatChbvPolyWithCoeffs.
% -------------------------------------------------------------------------------------------------------------

tests = functiontests(localfunctions);
end

function testCoefficientsReproduceSource(testCase)
% Between the samples, the polynomials give the attitude of a constant rotation and quadratic positions.
[dTimes, strSource, dAngVel_IN, dDCM0_INfromTB, dSunCoeffs] = BuildSource_();
str3rdBody.strOrbitData.dPosition_W = -2 * strSource.dSunPosition_IN;
strDynParams = struct('strMainData', struct(), 'strBody3rdData', [struct('dGM', 1), struct('dGM', 2)]);

for bAbsoluteTime = [false, true]
    for bDays = [false, true]
        strOutput = EphemeridesDataFactory(dTimes, uint32(4), uint32(12), strDynParams, strSource, str3rdBody, ...
            bEnableInterpValidation=false, bAdd3rdBodiesPosition=true, bAdd3rdBodiesAttitude=false, ...
            bUseInterpFcnFromRCS1=false, bUseAbsoluteTimegrid=bAbsoluteTime, bScaleTimeToDays=bDays);

        % Relative time starts at zero and stays in seconds. Only absolute time can be in days.
        dDomain = dTimes - ~bAbsoluteTime * dTimes(1);
        dDomain = dDomain / (1 + 86399 * (bAbsoluteTime && bDays));
        strAttitude = strOutput.strMainData.strAttData;
        verifyEqual(testCase, strAttitude.dTargetAngVelTimegrid, dDomain, 'RelTol', 1e-14);
        for dFraction = [0.013, 0.51, 0.987]
            dElapsed = dFraction * (dTimes(end) - dTimes(1));
            dEvalPoint = dDomain(1) + dFraction * (dDomain(end) - dDomain(1));
            dQuat_INfromTB = evalAttQuatChbvPolyWithCoeffs(strAttitude.ui32PolyDeg, uint32(4), dEvalPoint, ...
                strAttitude.dChbvPolycoeffs, strAttitude.dTimeLowBound, strAttitude.dTimeUpBound);
            dQuatExpected = DCM2quat(RotationVectorToDCM(dElapsed * dAngVel_IN) * dDCM0_INfromTB, false);
            verifyEqual(testCase, abs(dot(dQuat_INfromTB, dQuatExpected)), 1, 'AbsTol', 1e-9);
            verifyEqual(testCase, norm(dQuat_INfromTB), 1, 'AbsTol', 1e-6);

            dSunExpected = dSunCoeffs * [1; dElapsed; dElapsed^2];
            for dBody = 1:2
                strOrbit = strOutput.strBody3rdData(dBody).strOrbitData;
                dPosition = evalChbvPolyWithCoeffs(strOrbit.ui32PolyDeg, uint32(3), dEvalPoint, ...
                    strOrbit.dChbvPolycoeffs, strOrbit.dTimeLowBound, strOrbit.dTimeUpBound);
                verifyEqual(testCase, dPosition, (4 - 3 * dBody) * dSunExpected, 'RelTol', 1e-9);
            end
        end
    end
end
end

function testRotationDataReplacePreviousSource(testCase)
% The rate, its regime and the spin axis come from the source. Values of an earlier source are removed, also
% when the source has no rate. Other fields stay.
[dTimes, strSource, dAngVel_IN] = BuildSource_();
strOld = struct('dTargetAngVel_IN', ones(3, 16), 'dTargetAngVelTimegrid', dTimes + 1000, ...
    'dTargetAngVel_TB', ones(3, 16), 'dNominalAngVel_IN', ones(3, 1), 'dTargetSpinAxis_TB', [1; 0; 0], ...
    'charTargetSpinAxisSource', "OLD", 'charOther', "kept");
strDynParams = struct('strMainData', struct('strAttData', strOld), 'strBody3rdData', struct());

strAttitude = Run_(dTimes, strDynParams, strSource).strMainData.strAttData;
verifyEqual(testCase, strAttitude.dTargetAngVel_IN, repmat(dAngVel_IN, 1, 16));
verifyEqual(testCase, strAttitude.enumTargetAngularVelocityRegime, EnumTargetAngularVelocityRegime.CONSTANT_INERTIAL);
verifyFalse(testCase, any(isfield(strAttitude, {'dTargetAngVel_TB', 'dNominalAngVel_IN', 'dTargetSpinAxis_TB', ...
    'charTargetSpinAxisSource'})));
verifyEqual(testCase, strAttitude.charOther, "kept");

strSource = rmfield(strSource, 'dTargetAngVel_IN');
strSource.enumTargetAngularVelocityRegime = EnumTargetAngularVelocityRegime.UNAVAILABLE;
strSource.dTargetSpinAxis_TB = [0; 1; 0];
strSource.charTargetSpinAxisSource = "SCENARIO_DECLARED";
strAttitude = Run_(dTimes, strDynParams, strSource).strMainData.strAttData;
verifyFalse(testCase, any(isfield(strAttitude, {'dTargetAngVel_IN', 'dTargetAngVelTimegrid'})));
verifyEqual(testCase, strAttitude.dTargetSpinAxis_TB, [0; 1; 0]);
verifyEqual(testCase, strAttitude.charTargetSpinAxisSource, "SCENARIO_DECLARED");
end

function testInconsistentSourceIsRejected(testCase)
% Each row changes the source and gives the error.
[dTimes, strSource] = BuildSource_();
dVaryingRate = [linspace(0.01, 0.02, 16); zeros(2, 16)];
dNanRate = strSource.dTargetAngVel_IN;
dNanRate(2, 7) = NaN;
cellCases = { ...
    {'dTargetAngVel_IN', dVaryingRate},                                       'InconsistentAngularVelocityRegime'; ...
    {'enumTargetAngularVelocityRegime', EnumTargetAngularVelocityRegime.UNAVAILABLE}, ...
                                                                              'InconsistentAngularVelocityRegime'; ...
    {'dTargetAngVel_IN', dNanRate},                                           'InvalidTargetAngularVelocity'; ...
    {'dTargetAngVel_IN', zeros(3, 15)},                                       'InvalidTargetAngularVelocity'; ...
    {'dTargetAngVel_TB', 1i * ones(3, 16)},                                   'InvalidTargetBodyAngularVelocity'; ...
    {'dTargetSpinAxis_TB', [0; 0; 1]},                                        'IncompleteTargetSpinAxisMetadata'; ...
    {'charTargetSpinAxisSource', "SCENARIO_DECLARED"},                        'IncompleteTargetSpinAxisMetadata'; ...
    {'dTargetSpinAxis_TB', [0; NaN; 1], 'charTargetSpinAxisSource', "DECLARED"}, 'InvalidTargetSpinAxis'; ...
    {'dTargetSpinAxis_TB', [0; 0; 2], 'charTargetSpinAxisSource', "DECLARED"}, 'InvalidTargetSpinAxis'; ...
    {'dTargetSpinAxis_TB', [0; 0; 1], 'charTargetSpinAxisSource', "  "},      'InvalidTargetSpinAxis'};
strDynParams = struct('strMainData', struct(), 'strBody3rdData', struct());
for dCase = 1:height(cellCases)
    strChanged = strSource;
    for dField = 1:2:numel(cellCases{dCase, 1})
        strChanged.(cellCases{dCase, 1}{dField}) = cellCases{dCase, 1}{dField + 1};
    end
    verifyError(testCase, @() Run_(dTimes, strDynParams, strChanged), ...
        ['EphemeridesDataFactory:', cellCases{dCase, 2}]);
end
end

%% Local functions
function strOutput = Run_(dTimes, strDynParams, strSource)
strOutput = EphemeridesDataFactory(dTimes, uint32(4), uint32(12), strDynParams, strSource, [], ...
    bEnableInterpValidation=false, bAdd3rdBodiesPosition=false, bAdd3rdBodiesAttitude=false, ...
    bUseInterpFcnFromRCS1=false, bUseAbsoluteTimegrid=true, bScaleTimeToDays=false);
end

function [dTimes, strSource, dAngVel_IN, dDCM0_INfromTB, dSunCoeffs] = BuildSource_()
% 16 samples of a constant rotation by 3 rad and of a Sun position that is quadratic in time.
dTimes = linspace(100, 800, 16);
dAngVel_IN = 3 / 700 * [2; -1; 2] / 3;
dDCM0_INfromTB = RotationVectorToDCM([0.23; -0.17; 0.09]);
dSunCoeffs = [1.4e8, 3e2, 0.2; 2e7, -5e2, 0.1; -6e6, 1e2, -0.3];
strSource.dDCM_INfromTB = zeros(3, 3, 16);
strSource.dSunPosition_IN = zeros(3, 16);
for dTimeIdx = 1:16
    dElapsed = dTimes(dTimeIdx) - dTimes(1);
    strSource.dDCM_INfromTB(:, :, dTimeIdx) = RotationVectorToDCM(dElapsed * dAngVel_IN) * dDCM0_INfromTB;
    strSource.dSunPosition_IN(:, dTimeIdx) = dSunCoeffs * [1; dElapsed; dElapsed^2];
end
strSource.dTargetAngVel_IN = repmat(dAngVel_IN, 1, 16);
strSource.enumTargetAngularVelocityRegime = EnumTargetAngularVelocityRegime.CONSTANT_INERTIAL;
end
