classdef testCScenarioGeneratorTargetAttitude < matlab.unittest.TestCase
    %% DESCRIPTION
    % Check the target attitude that CScenarioGenerator packages from a fitted attitude ephemeris.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 08-12-2026  Pietro Califano, Claude (Opus 5.5)  First implementation.
    % -------------------------------------------------------------------------------------------------------------

    methods (Test)
        function testPackagesTargetFromWorldAttitude(testCase)
            %% SIGNATURE
            % testPackagesTargetFromWorldAttitude(testCase)
            % -----------------------------------------------------------------------------------------------------
            %% DESCRIPTION
            % Fit a known target rotation as the ephemeris factory does and recover it from the dataset.
            % -----------------------------------------------------------------------------------------------------
            %% INPUT
            % testCase    Active MATLAB unit-test instance.
            % -----------------------------------------------------------------------------------------------------
            %% OUTPUT
            % None. Assertions compare the packaged matrices with the analytic rotation.
            % -----------------------------------------------------------------------------------------------------
            %% CHANGELOG
            % 08-12-2026  Pietro Califano, Claude (Opus 5.5)  First implementation.
            % -----------------------------------------------------------------------------------------------------
            %% DEPENDENCIES
            % CScenarioGenerator, DCM2quatSeq, fitAttQuatChbvPolynmials, fitChbvPolynomials.
            % -----------------------------------------------------------------------------------------------------

            % Spin the target about an axis oblique to every world and target axis.
            dSpinVector_W = 3.0e-4 * [1; -2; 3] / sqrt(14);
            dCross = @(dVec) [0, -dVec(3), dVec(2); dVec(3), 0, -dVec(1); -dVec(2), dVec(1), 0];
            dInitialDCM_WfromTB = expm(dCross([0.3; -0.7; 0.4]));
            dEvalDCM_WfromTB = @(dTime) expm(dTime * dCross(dSpinVector_W)) * dInitialDCM_WfromTB;

            dFitTimegrid = 0:200:20000;
            dDCM_WfromTB = zeros(3, 3, numel(dFitTimegrid));
            for idT = 1:numel(dFitTimegrid)
                dDCM_WfromTB(:, :, idT) = dEvalDCM_WfromTB(dFitTimegrid(idT));
            end

            ui32PolyDeg = uint32(25);
            dAttitudeCoefficients = fitAttQuatChbvPolynmials(ui32PolyDeg, ...
                                                             dFitTimegrid, ...
                                                             DCM2quatSeq(dDCM_WfromTB, false), ...
                                                             dFitTimegrid(1), ...
                                                             dFitTimegrid(end), ...
                                                             false);
            dSunCoefficients = fitChbvPolynomials(uint32(4), ...
                                                  dFitTimegrid, ...
                                                  repmat([1.0e5; 2.0e5; 0.5e5], 1, numel(dFitTimegrid)), ...
                                                  dFitTimegrid(1), ...
                                                  dFitTimegrid(end), ...
                                                  false);

            strDynParams = struct();
            strDynParams.strMainData.strAttData = struct('ui32PolyDeg', ui32PolyDeg, ...
                                                         'dChbvPolycoeffs', dAttitudeCoefficients, ...
                                                         'dTimeLowBound', dFitTimegrid(1), ...
                                                         'dTimeUpBound', dFitTimegrid(end));
            strDynParams.strBody3rdData.strOrbitData = struct('ui32PolyDeg', uint32(4), ...
                                                              'dChbvPolycoeffs', dSunCoefficients, ...
                                                              'dTimeLowBound', dFitTimegrid(1), ...
                                                              'dTimeUpBound', dFitTimegrid(end));

            % A uniform motion keeps the trajectory independent of the attitude under test.
            dTimegrid = [0.0, 3130.0, 11470.0, 20000.0];
            objGenerator = CScenarioGenerator([2.0; 0.5; 0.3; 0.0; 1.0e-5; 0.0], ...
                                              dTimegrid, ...
                                              strDynParams, ...
                                              'objOrbitDynamicFcnHandle', ...
                                              @(dTime, dxState, varargin) [dxState(4:6); zeros(3, 1)], ...
                                              'enumGenerationMode', "OrbitPointing");
            objDataset = objGenerator.generateData();

            for idT = 1:numel(dTimegrid)
                testCase.verifyEqual(objDataset.dDCM_TBfromW(:, :, idT), ...
                                     transpose(dEvalDCM_WfromTB(dTimegrid(idT))), 'AbsTol', 1.0e-8);
            end
        end
    end
end
