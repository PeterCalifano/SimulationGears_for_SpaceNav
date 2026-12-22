classdef testInertialDynMaxFidelityMexParity < matlab.unittest.TestCase
    %% DESCRIPTION
    % Compare compiled and interpreted max-fidelity dynamics: the four targets of the MEX builder, and one
    % statically allocated MEX whose plate, attitude, ephemeris and propagation data change at run time.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 24-07-2026  Pietro Califano, Codex    Add generated-code ephemeris orientation and parity regression.
    % 10-09-2026  Pietro Califano, Codex gpt-6    Cover runtime attitude data and fixed degree bounds.
    % 11-09-2026  Pietro Califano, Codex gpt-6    Remove unused runtime sign-switch metadata.
    % 01-10-2026  Pietro Califano, Codex GPT-6  Compare selected-SRP diagnostics in generated targets.
    % 11-10-2026  Pietro Califano  Consolidate fixture paths and scalar-last attitude inputs.
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Check all runtime data with one MEX file and include the
    %                                                 plate cases of the solar pressure Jacobian tests.
    % -------------------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % BuildMexTargets_InertialDynMaxFidelity, EvalRHS_InertialDynMaxFidelity, EvalJac_InertialDynMaxFidelity,
    % CodegenInertialFixedStepProbe, BuildInertialDynTestFixture, BuildShadowedPlatesFixture, MATLAB Coder.
    % -------------------------------------------------------------------------------------------------------------

    properties (SetAccess = private)
        charBuildDir = ''  % Folder of the generated files, on the path during the tests.
    end

    methods (TestClassSetup)
        function PrepareBuildFolder(self)
            self.assumeTrue(license('test', 'MATLAB_Coder') == 1, 'MATLAB Coder is not available.');
            charModelTests = fileparts(fileparts(mfilename('fullpath')));
            self.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(charModelTests, 'propagators')));
            objFolder = self.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            self.charBuildDir = objFolder.Folder;
            self.applyFixture(matlab.unittest.fixtures.PathFixture(self.charBuildDir));
        end
    end

    methods (Test)
        function testBuilderTargetsMatchMatlab(self)
            % The builder makes a rate and a Jacobian target for each of the two gravity models.
            strMexInfo = BuildMexTargets_InertialDynMaxFidelity(self.charBuildDir);
            self.addTeardown(@() clear(strMexInfo.cellMexTargets{:}));
            [strDynParams, strFlags, dxState] = BuildInertialDynTestFixture();
            strFlags.bIncludeMainGravity = true;
            strFlags.bIncludeThirdBodies = true;
            strFlags.bIncludeSunThirdBody = true;
            strFlags.bIncludeEarthThirdBody = true;
            strFlags.bIncludeSRP = true;
            strFlags.bIncludeEclipse = true;
            self.verifyEqual(strMexInfo.cellGravityModelNames, {'spherical_harmonics', 'polyhedron'});
            for ui32Model = uint32(1):uint32(2)
                strFlags.bIncludeSphericalHarmonics = ui32Model == 1;
                strFlags.bIncludePolyhedronGravity = ui32Model == 2;
                [dRate, strInfo] = EvalRHS_InertialDynMaxFidelity(50, dxState, strDynParams, strFlags);
                strJacInfo = struct('dSRPdistToSun', strInfo.dSRPdistToSun, 'bIsSRPActive', strInfo.bIsSRPActive);
                dJacobian = EvalJac_InertialDynMaxFidelity(50, dxState, strDynParams, strFlags, strJacInfo);

                [dActualRate, strActualInfo] = feval( ...
                    strMexInfo.cellMexTargets{2 * ui32Model - 1}, 50, dxState, strDynParams, strFlags);
                dActualJacobian = feval( ...
                    strMexInfo.cellMexTargets{2 * ui32Model}, 50, dxState, strDynParams, strFlags, strJacInfo);
                self.verifyEqual(dActualRate, dRate, 'AbsTol', 1e-13);
                self.verifyEqual(dActualJacobian, dJacobian, 'AbsTol', 1e-12);
                self.verifyEqual(strActualInfo, strInfo, 'AbsTol', 1e-13);
            end
        end

        function testRuntimeDataMatchMatlab(self)
            % Reserve attitude degree 4 and ephemeris degree 3. Lower degrees must ignore the unused storage.
            [strDynParams, strFlags, dxState] = BuildInertialDynTestFixture();
            strFlags.bIncludeMainGravity = true;
            strFlags.bIncludePolyhedronGravity = true;
            strFlags.bIncludeSunThirdBody = true;
            strFlags.bIncludeSRP = true;
            strFlags.bUsePanelSRP = true;
            strDynParams.strMainData.strAttData = struct( ...
                'ui32PolyDeg', uint32(2), ...
                'dChbvPolycoeffs', [1; zeros(11, 1); nan(8, 1)], ...
                'dTimeLowBound', -100.0, ...
                'dTimeUpBound', 100.0);
            for ui32Body = uint32(1):uint32(2)
                strDynParams.strBody3rdData(ui32Body).strOrbitData.dChbvPolycoeffs(10:12) = NaN;
            end
            strDynParams.strSRPdata.dReferenceDistance = 2e10;  % Large enough to select metres
            strDynParams.strSRPdata.dP_SRP0 = 1e-18;            % Pressure 4 at distance 10
            strDynParams.strSCdata.strSRPpanelData = BuildShadowedPlatesFixture('m');
            strDynParams.strSCdata.dQuat_INfromSCB = [cos(0.6); 0; -sin(0.6); 0];  % Turns the plates to the Sun
            strDynParams.strSCdata.dCoMpos_SCB = [0.1; -0.2; 0.3];
            strDynParams.strSCdata.dJacDCMWrtPos_INfromSCB = reshape(0.1 * sin(1:27), 3, 3, 3);

            objConfig = coder.config('mex');
            objConfig.EnableDynamicMemoryAllocation = false;
            objConfig.EnableVariableSizing = false;
            cellInputs = {0, dxState, strDynParams, coder.Constant(strFlags)};
            codegen('-config', objConfig, '-d', fullfile(self.charBuildDir, 'runtime'), ...
                '-o', fullfile(self.charBuildDir, 'InertialDynRuntime_mex'), ...
                'EvalRHS_InertialDynMaxFidelity', '-args', cellInputs, '-nargout', 2, ...
                'EvalJac_InertialDynMaxFidelity', '-args', cellInputs);
            self.addTeardown(@() clear('InertialDynRuntime_mex'));
            fcnMex = str2func('InertialDynRuntime_mex');

            cellCases = BuildRuntimeCases_(strDynParams);
            dRates = zeros(6, numel(cellCases));
            for ui32Case = uint32(1):uint32(numel(cellCases))
                strCase = cellCases{ui32Case};
                [dRate, strInfo] = EvalRHS_InertialDynMaxFidelity(50, dxState, strCase, strFlags);
                [dActualRate, strActualInfo] = fcnMex( ...
                    'EvalRHS_InertialDynMaxFidelity', 50, dxState, strCase, strFlags);
                self.verifyEqual(dActualRate, dRate, 'AbsTol', 1e-13);
                self.verifyEqual(strActualInfo.dSRPtorque_SCB, strInfo.dSRPtorque_SCB, 'AbsTol', 1e-13);
                self.verifyEqual( ...
                    fcnMex('EvalJac_InertialDynMaxFidelity', 50, dxState, strCase, strFlags), ...
                    EvalJac_InertialDynMaxFidelity(50, dxState, strCase, strFlags), 'AbsTol', 1e-12);
                dRates(:, ui32Case) = dRate;
            end
            self.verifyGreaterThan(vecnorm(dRates(:, 2:end) - dRates(:, 1)), 1e-5);

            % A degree above the reserved storage is an error.
            strDynParams.strMainData.strAttData.ui32PolyDeg = uint32(5);
            for cellEntry = {'EvalRHS_InertialDynMaxFidelity', 'EvalJac_InertialDynMaxFidelity'}
                self.verifyError(@() fcnMex(cellEntry{1}, 50, dxState, strDynParams, strFlags), ...
                    'evalChbvPolyWithCoeffs:DegreeExceedsMaximum');
            end
        end

        function testCompiledPropagationUsesRuntimeData(self)
            % The fixed-step integrator receives the dynamics as a function handle with a runtime payload.
            [strDynParams, strFlags, dxState] = BuildInertialDynTestFixture();
            strFlags.bIncludeMainGravity = true;
            strFlags.bIncludeSunThirdBody = true;
            strFlags.bIncludeSRP = true;
            codegen('-config', coder.config('mex'), '-d', fullfile(self.charBuildDir, 'propagation'), ...
                '-o', fullfile(self.charBuildDir, 'InertialPropagation_mex'), ...
                'CodegenInertialFixedStepProbe', '-args', {[0, 0.2], dxState, 0.1, strDynParams, ...
                coder.Constant(strFlags), coder.Constant(EnumFixedStepScheme.RK4)});
            self.addTeardown(@() clear('InertialPropagation_mex'));
            fcnMex = str2func('InertialPropagation_mex');

            dFinalStates = zeros(6, 2);
            for ui32Case = uint32(1):uint32(2)
                strDynParams.strMainData.dGM = double(ui32Case);
                cellInputs = {[0, 0.25], dxState, 0.1, strDynParams, strFlags, EnumFixedStepScheme.RK4};
                [dxHistory, dTimeGrid] = CodegenInertialFixedStepProbe(cellInputs{:});
                [dxActual, dActualGrid] = fcnMex(cellInputs{:});
                self.verifyEqual(dActualGrid, dTimeGrid);
                self.verifyEqual(dxActual, dxHistory, 'AbsTol', 1e-13);
                dFinalStates(:, ui32Case) = dxHistory(end, :).';
            end
            self.verifyGreaterThan(norm(diff(dFinalStates, 1, 2)), 1e-3);
        end
    end
end

function cellCases = BuildRuntimeCases_(strDynParams)
% Return the nominal data followed by variations of one item each.
arguments (Input)
    strDynParams (1, 1) struct
end

arguments (Output)
    cellCases (1, :) cell
end

cellCases = repmat({strDynParams}, 1, 7);
cellCases{2}.strSCdata.dQuat_INfromSCB = [cos(0.7); 0; -sin(0.7); 0];
cellCases{3}.strSCdata.dSCmass = 12;
cellCases{4}.strSRPdata.dP_SRP0 = 0;
cellCases{5}.strBody3rdData(1).strOrbitData.ui32PolyDeg = uint32(3);
cellCases{5}.strBody3rdData(1).strOrbitData.dChbvPolycoeffs = [20; 1; 0; 1; 0; 2; 0; 1; 0; 0; 0; 1];

% Rotate the target by 0.4 rad about X, with the lowest and highest attitude degrees.
cellCases{6}.strMainData.strAttData.dChbvPolycoeffs([1, 4]) = [cos(0.2); sin(0.2)];
cellCases{7}.strMainData.strAttData.ui32PolyDeg = uint32(4);
cellCases{7}.strMainData.strAttData.dChbvPolycoeffs = zeros(20, 1);
cellCases{7}.strMainData.strAttData.dChbvPolycoeffs([1, 6]) = [cos(0.2); sin(0.2)];
end
