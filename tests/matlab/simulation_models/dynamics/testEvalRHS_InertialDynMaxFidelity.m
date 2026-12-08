classdef testEvalRHS_InertialDynMaxFidelity < matlab.unittest.TestCase
    %% DESCRIPTION
    % Verify force-model selection and independent acceleration references.
    % Check that the selected panel or cannonball force occupies dAccSRP.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 01-10-2026  Pietro Califano, Codex GPT-6  Verify shared selected-SRP diagnostics.
    % 08-12-2026  Pietro Califano, Claude (Opus 5.5)  Verify that body-fixed gravity follows the fitted target attitude.
    % -------------------------------------------------------------------------------------------------------------
    methods (Test)
        function testMatchesOrbitRHSWhenPerturbationsDisabled(testCase)
            dxState = [4; 0; 0; 0; 0.2; 0];
            strDynParams = testCase.buildDynParams();
            strModelConfigFlags = struct('bIncludeThirdBodies', false, ...
                              'bIncludeSRP', false, ...
                              'bIncludeSphericalHarmonics', false);

            dxMax = EvalRHS_InertialDynMaxFidelity(0.0, dxState, strDynParams, strModelConfigFlags);
            dxOrbit = EvalRHS_InertialDynOrbit(dxState, eye(3), ...
                                               strDynParams.strMainData.dGM, ...
                                               strDynParams.strMainData.dRefRadius, ...
                                               [], [], [], [], uint32(0));

            testCase.verifyEqual(dxMax, dxOrbit, 'AbsTol', 0.0);
        end

        function testAllZeroSphericalHarmonicsPayloadIsValid(testCase)
            dxState = [7200.0; 300.0; -200.0; 0.0; 7.2; 0.1];
            strDynParams = testCase.buildDynParams();
            strDynParams.strMainData.dSHcoeff = zeros(4, 2);
            strDynParams.strMainData.ui16MaxSHdegree = uint16(2);
            strModelConfigFlags = struct('bIncludeThirdBodies', false, ...
                                         'bIncludeSRP', false, ...
                                         'bIncludeSphericalHarmonics', true);

            dxWithZeroSH = EvalRHS_InertialDynMaxFidelity(0.0, dxState, strDynParams, strModelConfigFlags);

            strDynParams.strMainData.dSHcoeff = [];
            strDynParams.strMainData.ui16MaxSHdegree = uint16(0);
            dxCentral = EvalRHS_InertialDynMaxFidelity(0.0, dxState, strDynParams, strModelConfigFlags);

            testCase.verifyEqual(dxWithZeroSH, dxCentral, 'AbsTol', 1e-14);
        end

        function testNonEmptySphericalHarmonicsRequiresValidDegree(testCase)
            dxState = [7200.0; 300.0; -200.0; 0.0; 7.2; 0.1];
            strModelConfigFlags = struct('bIncludeThirdBodies', false, ...
                                         'bIncludeSRP', false, ...
                                         'bIncludeSphericalHarmonics', true);

            strDynParamsMissingDegree = testCase.buildDynParams();
            strDynParamsMissingDegree.strMainData.dSHcoeff = zeros(4, 2);
            strDynParamsMissingDegree.strMainData = rmfield(strDynParamsMissingDegree.strMainData, 'ui16MaxSHdegree');

            testCase.verifyError(@() EvalRHS_InertialDynMaxFidelity(0.0, dxState, ...
                strDynParamsMissingDegree, strModelConfigFlags), ...
                'ResolveInertialDynMaxFidelityConfig:MissingSHDegree');

            strDynParamsInvalidDegree = testCase.buildDynParams();
            strDynParamsInvalidDegree.strMainData.dSHcoeff = zeros(4, 2);
            strDynParamsInvalidDegree.strMainData.ui16MaxSHdegree = uint16(1);

            testCase.verifyError(@() EvalRHS_InertialDynMaxFidelity(0.0, dxState, ...
                strDynParamsInvalidDegree, strModelConfigFlags), ...
                'ResolveInertialDynMaxFidelityConfig:InvalidSHDegree');
        end

        function testBodyFixedGravityFollowsFittedTargetAttitude(testCase)
            %% SIGNATURE
            % testBodyFixedGravityFollowsFittedTargetAttitude(testCase)
            % -----------------------------------------------------------------------------------------------------
            %% DESCRIPTION
            % Fit the attitude of a spinning target with the production quaternion writer, then check that the
            % harmonic acceleration and its Jacobian turn with the target. The reference is the same field
            % evaluated in the target frame, without attitude data, and rotated with the known matrix.
            % -----------------------------------------------------------------------------------------------------
            %% INPUT
            % testCase    Active MATLAB unit-test instance.
            % -----------------------------------------------------------------------------------------------------
            %% OUTPUT
            % None. Assertions compare rotated target-frame and inertial evaluations.
            % -----------------------------------------------------------------------------------------------------
            %% CHANGELOG
            % 08-12-2026  Pietro Califano, Claude (Opus 5.5)  First implementation.
            % -----------------------------------------------------------------------------------------------------
            %% DEPENDENCIES
            % EvalRHS_InertialDynMaxFidelity, EvalJac_InertialDynMaxFidelity, DCM2quatSeq, fitAttQuatChbvPolynmials.
            % -----------------------------------------------------------------------------------------------------

            strTargetFrame = testCase.buildDynParams();
            strTargetFrame.strMainData.dSHcoeff = [0, 0; -0.05, 0; 0.01, -0.02; 0.02, 0.015];
            strTargetFrame.strMainData.ui16MaxSHdegree = uint16(2);
            strFlags = struct('bIncludeThirdBodies', false, ...
                              'bIncludeSRP', false, ...
                              'bIncludeSphericalHarmonics', true);

            % Spin the target about an axis oblique to every inertial and target axis.
            dSpinVector_IN = 3.0e-4 * [1; -2; 3] / sqrt(14);
            dCross = @(dVec) [0, -dVec(3), dVec(2); dVec(3), 0, -dVec(1); -dVec(2), dVec(1), 0];
            dInitialDCM_INfromTF = expm(dCross([0.3; -0.7; 0.4]));
            dEvalDCM_INfromTF = @(dTime) expm(dTime * dCross(dSpinVector_IN)) * dInitialDCM_INfromTF;

            dTimegrid = 0:200:20000;
            dDCM_INfromTF = zeros(3, 3, numel(dTimegrid));
            for idT = 1:numel(dTimegrid)
                dDCM_INfromTF(:, :, idT) = dEvalDCM_INfromTF(dTimegrid(idT));
            end

            ui32PolyDeg = uint32(25);
            dCoefficients = fitAttQuatChbvPolynmials(ui32PolyDeg, ...
                                                     dTimegrid, ...
                                                     DCM2quatSeq(dDCM_INfromTF, false), ...
                                                     dTimegrid(1), ...
                                                     dTimegrid(end), ...
                                                     false);
            strInertial = strTargetFrame;
            strInertial.strMainData.strAttData = struct('ui32PolyDeg', ui32PolyDeg, ...
                                                        'dChbvPolycoeffs', dCoefficients, ...
                                                        'dTimeLowBound', dTimegrid(1), ...
                                                        'dTimeUpBound', dTimegrid(end));

            dPosition_TF = 2.0 * strTargetFrame.strMainData.dRefRadius * [0.48; -0.6; 0.64];
            dRefRHS_TF = EvalRHS_InertialDynMaxFidelity(0.0, [dPosition_TF; zeros(3, 1)], strTargetFrame, strFlags);
            dRefJac_TF = EvalJac_InertialDynMaxFidelity(0.0, [dPosition_TF; zeros(3, 1)], strTargetFrame, strFlags);

            for dTime = [0.0, 3130.0, 11470.0, 20000.0]
                dRotation = dEvalDCM_INfromTF(dTime);
                dxState_IN = [dRotation * dPosition_TF; zeros(3, 1)];
                dRHS = EvalRHS_InertialDynMaxFidelity(dTime, dxState_IN, strInertial, strFlags);
                dJac = EvalJac_InertialDynMaxFidelity(dTime, dxState_IN, strInertial, strFlags);

                testCase.verifyEqual(dRHS(4:6), dRotation * dRefRHS_TF(4:6), ...
                    'AbsTol', 1e-8 * norm(dRefRHS_TF(4:6)));
                testCase.verifyEqual(dJac(4:6, 1:3), dRotation * dRefJac_TF(4:6, 1:3) * dRotation', ...
                    'AbsTol', 1e-8 * norm(dRefJac_TF(4:6, 1:3)));
            end
        end

        function testThirdBodyToggles(testCase)
            dxState = [1; 0; 0; 0; 0; 0];
            strDynParams = testCase.buildDynParams();
            strDynParams.strMainData.dGM = 0.0;
            strModelConfigFlagsOff = struct('bIncludeThirdBodies', false, 'bIncludeSRP', false, 'bIncludeSphericalHarmonics', false);
            strModelConfigFlagsOn = struct('bIncludeSunThirdBody', true, ...
                                'bIncludeEarthThirdBody', true, ...
                                'bIncludeSRP', false, ...
                                'bIncludeSphericalHarmonics', false);

            [dxOff, strInfoOff] = EvalRHS_InertialDynMaxFidelity(0.0, dxState, strDynParams, strModelConfigFlagsOff);
            [dxOn, strInfoOn] = EvalRHS_InertialDynMaxFidelity(0.0, dxState, strDynParams, strModelConfigFlagsOn);

            testCase.verifyEqual(dxOff(4:6), zeros(3, 1), 'AbsTol', 0.0);
            testCase.verifyGreaterThan(norm(dxOn(4:6)), 0.0);
            testCase.verifyEqual(strInfoOff.d3rdBodiesGM, zeros(size(strInfoOff.d3rdBodiesGM)), 'AbsTol', 0.0);
            testCase.verifyEqual(strInfoOn.d3rdBodiesGM(1:2), [strDynParams.strBody3rdData(1:2).dGM].', 'AbsTol', 0.0);
        end

        function testCannonballSRPDistanceScalingAndEclipse(testCase)
            strDynParams = testCase.buildDynParams();
            strDynParams.strMainData.dGM = 0.0;
            strDynParams.strBody3rdData(1).dGM = 0.0;
            strDynParams.strBody3rdData(2).dGM = 0.0;
            strModelConfigFlags = struct('bIncludeSunThirdBody', false, ...
                              'bIncludeEarthThirdBody', false, ...
                              'bIncludeSRP', true, ...
                              'bIncludeEclipse', false, ...
                              'bIncludeSphericalHarmonics', false);

            dxNear = EvalRHS_InertialDynMaxFidelity(0.0, [1; 0; 0; 0; 0; 0], strDynParams, strModelConfigFlags);
            strDynParams.strBody3rdData(1).strOrbitData.dChbvPolycoeffs = testCase.constantChebPosition([21; 0; 0]);
            dxFar = EvalRHS_InertialDynMaxFidelity(0.0, [1; 0; 0; 0; 0; 0], strDynParams, strModelConfigFlags);

            testCase.verifyEqual(dxNear(4), -8.0, 'AbsTol', 1e-14);
            testCase.verifyEqual(dxFar(4), -2.0, 'AbsTol', 1e-14);

            strModelConfigFlags.bIncludeEclipse = true;
            strDynParams.strBody3rdData(1).strOrbitData.dChbvPolycoeffs = testCase.constantChebPosition([10; 0; 0]);
            [dxEclipse, strInfo] = EvalRHS_InertialDynMaxFidelity(0.0, [-2; 0; 0; 0; 0; 0], strDynParams, strModelConfigFlags);

            testCase.verifyTrue(strInfo.bIsInEclipse);
            testCase.verifyEqual(dxEclipse(4:6), zeros(3, 1), 'AbsTol', 0.0);
            testCase.verifyEqual(strInfo.dAccSRP, zeros(3, 1), 'AbsTol', 0.0);
            testCase.verifyFalse(strInfo.bIsSRPActive);
        end

        function testLegacyFixedPressureSRPDefaultsWithoutReferenceDistance(testCase)
            dxState = [1; 0; 0; 0; 0; 0];
            strDynParams = testCase.buildDynParams();
            strDynParams.strSRPdata = struct('dP_SRP', 4.0);
            strModelConfigFlags = struct('bIncludeMainGravity', false, ...
                                         'bIncludeThirdBodies', false, ...
                                         'bIncludeSunThirdBody', false, ...
                                         'bIncludeEarthThirdBody', false, ...
                                         'bIncludeSRP', true, ...
                                         'bIncludeEclipse', false, ...
                                         'bUsePanelSRP', false, ...
                                         'bIncludeSphericalHarmonics', false, ...
                                         'bIncludePolyhedronGravity', false);

            [dDxDt, strAccelInfo] = EvalRHS_InertialDynMaxFidelity(0.0, ...
                dxState, strDynParams, strModelConfigFlags);
            dDynMatrix = EvalJac_InertialDynMaxFidelity(0.0, ...
                dxState, strDynParams, strModelConfigFlags, strAccelInfo);

            testCase.verifyEqual(dDxDt(4:6), [-8; 0; 0], 'AbsTol', 1e-14);
            testCase.verifyEqual(dDynMatrix(4:6, 1:3), diag([0.0, 0.8, 0.8]), ...
                'AbsTol', 1e-14);
        end

        function testPanelSRPSelectedOnlyWhenPanelDataExists(testCase)
            strDynParams = testCase.buildDynParams();
            strDynParams.strMainData.dGM = 0.0;
            strDynParams.strBody3rdData(1).dGM = 0.0;
            strDynParams.strBody3rdData(2).dGM = 0.0;
            strDynParams.strSRPdata.bRecomputePressureFromDistance = false;
            strModelConfigFlags = struct('bIncludeSunThirdBody', false, ...
                              'bIncludeEarthThirdBody', false, ...
                              'bIncludeSRP', true, ...
                              'bIncludeEclipse', false, ...
                              'bUsePanelSRP', true, ...
                              'bIncludeSphericalHarmonics', false, ...
                              'bRecomputeSRPpressureFromDistance', true);

            [dxCannonball, strInfoCannonball] = EvalRHS_InertialDynMaxFidelity(0.0, ...
                [1; 0; 0; 0; 0; 0], strDynParams, strModelConfigFlags);
            testCase.verifyTrue(strInfoCannonball.bCannonballSRPSelected);
            testCase.verifyFalse(strInfoCannonball.bPanelSRPSelected);
            testCase.verifyEqual(strInfoCannonball.dAccSRP, dxCannonball(4:6), 'AbsTol', 0.0);

            strDynParams.strSCdata.strSRPpanelData = struct( ...
                'dSCquadsArea', 2.0, ...
                'dDiffSpecQuadsCoeffs', [0.0 0.0], ...
                'dQuadsNormals_SCB', [1; 0; 0], ...
                'dQuadsPressCentre_SCB', [0; 0; 0], ...
                'charLengthUnit', 'm');
            strDynParams.strSCdata.dA_SRP = 999.0;

            [dxPanel, strInfoPanel] = EvalRHS_InertialDynMaxFidelity(0.0, ...
                [1; 0; 0; 0; 0; 0], strDynParams, strModelConfigFlags);

            testCase.verifyTrue(strInfoPanel.bPanelSRPSelected);
            testCase.verifyFalse(strInfoPanel.bCannonballSRPSelected);
            testCase.verifyEqual(strInfoPanel.dAccSRP, dxPanel(4:6), 'AbsTol', 0.0);
            testCase.verifyGreaterThan(norm(strInfoPanel.dAccSRP), 0.0);
            testCase.verifyTrue(strInfoPanel.bIsSRPActive);
            testCase.verifyEqual(fieldnames(strInfoPanel), fieldnames(strInfoCannonball));
            testCase.verifyNotEqual(dxPanel(4:6), dxCannonball(4:6));
        end

        function testPolyhedronGravityMatchesExactEvaluator(testCase)
            [ui32Faces, dVerts] = testCase.buildCubeMesh();
            [ui32Edges, dEe, dFf] = ComputePolyhedronFaceEdgeData(ui32Faces, dVerts);
            [dVolume, ~] = ComputeMeshModelVolumeAndCoM(ui32Faces, dVerts);

            dDensity = 2000.0;
            dGravConst = 6.67430e-11;
            dGravParam = dGravConst * dDensity * dVolume;

            strDynParams = testCase.buildDynParams();
            strDynParams.strMainData.dGM = dGravParam;
            strDynParams.strMainData.dRefRadius = 1.0;
            strDynParams.strMainData.dSHcoeff = [];
            strDynParams.strMainData.ui16MaxSHdegree = uint16(0);
            strDynParams.strMainData.strPolyhedronGravityData = struct( ...
                'ui32FaceVertexIds', ui32Faces, ...
                'dVerticesPos', dVerts, ...
                'dDensity', dDensity, ...
                'ui32EdgeVertexIds', ui32Edges, ...
                'dEdgeDyadics', dEe, ...
                'dFaceDyadics', dFf, ...
                'dGravConst', dGravConst, ...
                'dGravParam', dGravParam);

            strModelConfigFlags = struct('bIncludeThirdBodies', false, ...
                              'bIncludeSRP', false, ...
                              'bIncludeSphericalHarmonics', false);
            dxState = [4.0; 0.3; -0.2; 0.0; 0.0; 0.0];

            [dDxDt, strInfo] = EvalRHS_InertialDynMaxFidelity(0.0, dxState, strDynParams, strModelConfigFlags);
            dAccPolyTotal = EvalPolyhedronGrav(dxState(1:3), ...
                ui32Faces, dVerts, dDensity, ui32Edges, dEe, dFf, dGravConst);
            dAccCentral = -dGravParam * dxState(1:3) / norm(dxState(1:3))^3;

            testCase.verifyEqual(dDxDt(4:6), dAccPolyTotal, 'RelTol', 1e-12, 'AbsTol', 1e-18);
            testCase.verifyEqual(strInfo.dAccPolyhedronPert_IN, dAccPolyTotal - dAccCentral, ...
                'RelTol', 1e-12, 'AbsTol', 1e-18);
        end

        function testConflictingGravityModelsAreRejected(testCase)
            [ui32Faces, dVerts] = testCase.buildCubeMesh();
            [ui32Edges, dEe, dFf] = ComputePolyhedronFaceEdgeData(ui32Faces, dVerts);
            [dVolume, ~] = ComputeMeshModelVolumeAndCoM(ui32Faces, dVerts);

            dDensity = 2000.0;
            dGravConst = 6.67430e-11;
            dGravParam = dGravConst * dDensity * dVolume;

            strDynParams = testCase.buildDynParams();
            strDynParams.strMainData.dGM = dGravParam;
            strDynParams.strMainData.strPolyhedronGravityData = struct( ...
                'ui32FaceVertexIds', ui32Faces, ...
                'dVerticesPos', dVerts, ...
                'dDensity', dDensity, ...
                'ui32EdgeVertexIds', ui32Edges, ...
                'dEdgeDyadics', dEe, ...
                'dFaceDyadics', dFf, ...
                'dGravConst', dGravConst, ...
                'dGravParam', dGravParam);

            strModelConfigFlags = struct('bIncludeThirdBodies', false, ...
                                         'bIncludeSRP', false, ...
                                         'bIncludeSphericalHarmonics', true, ...
                                         'bIncludePolyhedronGravity', true);
            dxState = [4.0; 0.3; -0.2; 0.0; 0.0; 0.0];

            testCase.verifyError(@() EvalRHS_InertialDynMaxFidelity( ...
                0.0, dxState, strDynParams, strModelConfigFlags), ...
                'ResolveInertialDynMaxFidelityConfig:ConflictingGravityModels');
        end

        function testReportsExclusiveSelectedGravityModel(testCase)
            [ui32Faces, dVerts] = testCase.buildCubeMesh();
            [ui32Edges, dEe, dFf] = ComputePolyhedronFaceEdgeData(ui32Faces, dVerts);
            [dVolume, ~] = ComputeMeshModelVolumeAndCoM(ui32Faces, dVerts);

            dDensity = 2000.0;
            dGravConst = 6.67430e-11;
            dGravParam = dGravConst * dDensity * dVolume;

            strDynParams = testCase.buildDynParams();
            strDynParams.strMainData.dGM = dGravParam;
            strDynParams.strMainData.dSHcoeff(2, 1) = -1.0e-3;
            strDynParams.strMainData.strPolyhedronGravityData = struct( ...
                'ui32FaceVertexIds', ui32Faces, ...
                'dVerticesPos', dVerts, ...
                'dDensity', dDensity, ...
                'ui32EdgeVertexIds', ui32Edges, ...
                'dEdgeDyadics', dEe, ...
                'dFaceDyadics', dFf, ...
                'dGravConst', dGravConst, ...
                'dGravParam', dGravParam);

            strFlags = struct('bIncludeMainGravity', true, ...
                              'bIncludeThirdBodies', false, ...
                              'bIncludeSRP', false, ...
                              'bIncludeSphericalHarmonics', false, ...
                              'bIncludePolyhedronGravity', false);
            dxState = [4.0; 0.3; -0.2; 0.0; 0.0; 0.0];

            [~, strInfoCentral] = EvalRHS_InertialDynMaxFidelity(0.0, dxState, strDynParams, strFlags);

            strFlags.bIncludeMainGravity = false;
            [~, strInfoNone] = EvalRHS_InertialDynMaxFidelity(0.0, dxState, strDynParams, strFlags);

            strFlags.bIncludeMainGravity = true;
            strFlags.bIncludeSphericalHarmonics = true;
            [~, strInfoSH] = EvalRHS_InertialDynMaxFidelity(0.0, dxState, strDynParams, strFlags);

            strFlags.bIncludeSphericalHarmonics = false;
            strFlags.bIncludePolyhedronGravity = true;
            [~, strInfoPolyhedron] = EvalRHS_InertialDynMaxFidelity(0.0, dxState, strDynParams, strFlags);

            cellAccelInfo = {strInfoNone, strInfoCentral, strInfoSH, strInfoPolyhedron};
            bHasSelectionDiagnostic = cellfun( ...
                @(strInfo) isfield(strInfo, 'ui8SelectedGravityModel'), cellAccelInfo);
            testCase.verifyTrue(all(bHasSelectionDiagnostic), ...
                'Max-fidelity acceleration diagnostics must report the selected gravity model.');

            if all(bHasSelectionDiagnostic)
                testCase.verifyEqual(strInfoNone.ui8SelectedGravityModel, uint8(0));
                testCase.verifyEqual(strInfoCentral.ui8SelectedGravityModel, uint8(1));
                testCase.verifyEqual(strInfoSH.ui8SelectedGravityModel, uint8(2));
                testCase.verifyEqual(strInfoPolyhedron.ui8SelectedGravityModel, uint8(3));
                testCase.verifyEqual(strInfoSH.dAccPolyhedronPert_IN, zeros(3, 1), 'AbsTol', 0.0);
                testCase.verifyGreaterThan(norm(strInfoSH.dAccNonSphr_IN), 0.0);
                testCase.verifyEqual(strInfoPolyhedron.dAccNonSphr_IN, zeros(3, 1), 'AbsTol', 0.0);
                testCase.verifyGreaterThan(norm(strInfoPolyhedron.dAccPolyhedronPert_IN), 0.0);
            end
        end
    end

    methods (Access = private)
        function strDynParams = buildDynParams(testCase)
            strDynParams = struct();
            strDynParams.strMainData = struct('dGM', 1.0, ...
                                              'dRefRadius', 1.0, ...
                                              'dSHcoeff', zeros(4, 2), ...
                                              'ui16MaxSHdegree', uint16(2));
            strDynParams.strBody3rdData(1).dGM = 3.0;
            strDynParams.strBody3rdData(1).dRefRadius = 696000.0;
            strDynParams.strBody3rdData(1).strOrbitData = testCase.constantOrbitData([11; 0; 0]);
            strDynParams.strBody3rdData(2).dGM = 5.0;
            strDynParams.strBody3rdData(2).dRefRadius = 6378.0;
            strDynParams.strBody3rdData(2).strOrbitData = testCase.constantOrbitData([0; 13; 0]);
            strDynParams.strSRPdata = struct('dP_SRP0', 4.0, ...
                                             'dP_SRP', 4.0, ...
                                             'dReferenceDistance', 10.0, ...
                                             'bRecomputePressureFromDistance', true);
            strDynParams.strSCdata = struct('dReflCoeff', 1.0, ...
                                            'dSCmass', 1.0, ...
                                            'dA_SRP', 2.0);
        end

        function strOrbitData = constantOrbitData(testCase, dPosition)
            strOrbitData = struct('ui32PolyDeg', uint32(2), ...
                                  'dChbvPolycoeffs', testCase.constantChebPosition(dPosition), ...
                                  'dTimeLowBound', -100.0, ...
                                  'dTimeUpBound', 100.0);
        end

        function dCoeffs = constantChebPosition(~, dPosition)
            dCoeffs = [dPosition(1); 0; 0; ...
                       dPosition(2); 0; 0; ...
                       dPosition(3); 0; 0];
        end

        function [ui32Faces, dVerts] = buildCubeMesh(~)
            dVerts = [-1 -1 -1; ...
                       1 -1 -1; ...
                       1  1 -1; ...
                      -1  1 -1; ...
                      -1 -1  1; ...
                       1 -1  1; ...
                       1  1  1; ...
                      -1  1  1];

            ui32Faces = uint32([1 4 3; ...
                                1 3 2; ...
                                5 6 7; ...
                                5 7 8; ...
                                2 7 6; ...
                                2 3 7; ...
                                1 5 8; ...
                                1 8 4; ...
                                4 7 3; ...
                                4 8 7; ...
                                1 2 6; ...
                                1 6 5]);
        end
    end
end
