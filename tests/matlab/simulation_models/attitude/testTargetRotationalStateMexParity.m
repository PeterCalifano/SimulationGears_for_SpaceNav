classdef testTargetRotationalStateMexParity < matlab.unittest.TestCase
    %% DESCRIPTION
    % Check that the compiled torque-free history equals the MATLAB one, and that a second request uses the
    % existing build.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 23-08-2026  Pietro Califano, Codex     First whole-history MEX parity regression.
    % 24-08-2026  Pietro Califano, Codex     Verify opt-in build, exact reuse, and explicit dispatch.
    % 11-11-2026  Pietro Califano, Claude Opus 5.5   Readability pass.
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Select the backend through the public history function.
    % -------------------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % BuildMexTargets_TargetRotation, BuildTargetRotationalStateHistory, STargetRotationalStateConfig,
    % MATLAB Coder.
    % -------------------------------------------------------------------------------------------------------------

    methods (Test)
        function testHistoryMatchesMatlab(self)
            self.assumeTrue(license('test', 'MATLAB_Coder') == 1, 'MATLAB Coder is not available.');
            objFolder = self.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            charBuildRoot = char(objFolder.Folder);
            strFirstBuild = BuildMexTargets_TargetRotation(charBuildRoot);
            strSecondBuild = BuildMexTargets_TargetRotation(charBuildRoot);
            self.verifyEqual([strFirstBuild.bArtifactBuilt, strSecondBuild.bArtifactBuilt], [true, false]);
            self.verifyEqual(strSecondBuild.charArtifactPath, strFirstBuild.charArtifactPath);

            % The history function adds the build folder to the path. Restore the path before the folder goes.
            self.applyFixture(matlab.unittest.fixtures.PathFixture(strFirstBuild.charArtifactDir));
            self.addTeardown(@() clear(strFirstBuild.charTargetFunctionName));

            % The cases cover a full tensor, one interval below the maximum step, and equal moments.
            cellTimegrids = {[50.0, 50.17, 50.53, 51.2], [0.0, 4.0], [0.0, 0.4, 1.1]};
            cellInertias = {[2.1, 0.08, -0.03; 0.08, 2.7, 0.05; -0.03, 0.05, 3.4], diag([1.8, 2.3, 3.1]), 2 * eye(3)};
            dMaxSteps = [0.03, 10.0, 0.02];
            for ui32Case = uint32(1):uint32(3)
                objConfig = STargetRotationalStateConfig.FromConfigStruct(struct( ...
                    'source', 'generated', ...
                    'dynamics_model', 'rigid_body_torque_free', ...
                    'initial_quaternion_INfromTB', [0.96, 0.14, -0.08, 0.11], ...
                    'initial_angular_velocity_TB_rad_s', [0.14, -0.09, 0.27], ...
                    'inertia_tensor_TB_kg_m2', cellInertias{ui32Case}, ...
                    'max_integration_step_s', dMaxSteps(ui32Case)));
                strExpected = BuildTargetRotationalStateHistory(objConfig, cellTimegrids{ui32Case}, struct(), ...
                    'enumBackend', EnumTargetRotationalStateBackend.MATLAB);
                strHistory = BuildTargetRotationalStateHistory(objConfig, cellTimegrids{ui32Case}, struct(), ...
                    'enumBackend', EnumTargetRotationalStateBackend.MEX, ...
                    'charMexOutputRoot', charBuildRoot);
                self.verifyEqual(strHistory, strExpected, 'AbsTol', 2e-14);
            end
        end
    end
end
