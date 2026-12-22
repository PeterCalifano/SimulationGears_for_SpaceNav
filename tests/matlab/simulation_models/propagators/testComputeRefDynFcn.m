classdef testComputeRefDynFcn < matlab.unittest.TestCase
    %% DESCRIPTION
    % Check the reference dynamics with and without a state transition matrix, for both gravity field models.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Use the shared dynamics data with all forces and a
    %                                                 transition matrix that is not the identity.
    % -------------------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % ComputeRefDynFcn, EvalRHS_InertialDynMaxFidelity, BuildInertialDynTestFixture, ComputeFiniteDiffJacobian.
    % -------------------------------------------------------------------------------------------------------------

    properties (TestParameter)
        charFieldModel = {'harmonics', 'polyhedron'}
    end

    methods (TestClassSetup)
        function AddDynamicsFixture(self)
            charModelTests = fileparts(fileparts(mfilename('fullpath')));
            self.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(charModelTests, 'dynamics')));
        end
    end

    methods (Test)
        function testRatesAndTransitionMatrix(self, charFieldModel)
            % Every force whose data are present must act, without any model flag. The polyhedron case has no
            % other bodies.
            [strDynParams, strFlags, dxState] = BuildInertialDynTestFixture();
            strDynParams.strSCdata = rmfield(strDynParams.strSCdata, 'strSRPpanelData');
            for cellFlag = {'bIncludeMainGravity', 'bIncludeSunThirdBody', 'bIncludeEarthThirdBody', ...
                            'bIncludeSRP', 'bIncludeEclipse'}
                strFlags.(cellFlag{1}) = true;
            end
            if strcmp(charFieldModel, 'harmonics')
                strDynParams.strMainData = rmfield(strDynParams.strMainData, 'strPolyhedronGravityData');
                strFlags.bIncludeSphericalHarmonics = true;
            else
                strDynParams.strMainData.dSHcoeff = [];
                strDynParams = rmfield(strDynParams, 'strBody3rdData');
                strFlags.bIncludePolyhedronGravity = true;
            end
            dTransition = reshape(sin(1:36), 6, 6);
            dRate = ComputeRefDynFcn(50, [dxState; dTransition(:)], strDynParams);
            [~, ~, dJacobian] = ComputeRefDynFcn(50, dxState, strDynParams);
            dJacobianFD = ComputeFiniteDiffJacobian( ...
                @(dxTmp) ComputeRefDynFcn(50, dxTmp, strDynParams), dxState, 1e-5);
            self.verifyEqual(dRate(1:6), ...
                EvalRHS_InertialDynMaxFidelity(50, dxState, strDynParams, strFlags), 'AbsTol', 1e-14);
            self.verifyEqual(dJacobian, dJacobianFD, 'AbsTol', 1e-8);
            self.verifyEqual(reshape(dRate(7:42), 6, 6), dJacobianFD * dTransition, 'AbsTol', 1e-7);
        end

        function testInvalidStateSizeIsRejected(self)
            self.verifyError(@() ComputeRefDynFcn(0, zeros(7, 1), BuildInertialDynTestFixture()), ...
                'ComputeRefDynFcn:InvalidStateSize');
        end
    end
end
