classdef testEvalRHS_InertialDynMaxFidelity < matlab.unittest.TestCase
    %% DESCRIPTION
    % Check how the max-fidelity dynamics combine their models: gravity model selection, target attitude,
    % third bodies, cannonball solar pressure, eclipse, the Jacobian of the sum, and invalid gravity data.
    % testEvalJac_InertialDynMaxFidelityPanelSRP covers the plate and table models.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 01-10-2026  Pietro Califano, Codex GPT-6  Verify shared selected-SRP diagnostics.
    % 08-12-2026  Pietro Califano, Claude (Opus 5.5)  Verify that body-fixed gravity follows the fitted target attitude.
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Merge the gravity selection cases and check the Jacobian of
    %                                                 all models together.
    % -------------------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % EvalRHS_InertialDynMaxFidelity, EvalJac_InertialDynMaxFidelity, EvalPolyhedronGrav,
    % EvalExtSphHarmExpInWorldFrame, BuildInertialDynTestFixture, ComputeFiniteDiffJacobian.
    % -------------------------------------------------------------------------------------------------------------

    properties (TestParameter)
        charGravityModel = {'none', 'central', 'harmonics', 'polyhedron'}
        charFieldModel = {'harmonics', 'polyhedron'}
    end

    methods (Test)
        function testGravityModelSelection(self, charGravityModel)
            % The data hold all models. The flags must select exactly one, on top of central gravity.
            [strDynParams, strFlags, dxState] = BuildInertialDynTestFixture();
            strMain = strDynParams.strMainData;
            dPosition = dxState(1:3);
            dExpected = -strMain.dGM * dPosition / norm(dPosition)^3;
            strFlags.bIncludeMainGravity = true;
            switch charGravityModel
                case 'none'
                    strFlags.bIncludeMainGravity = false;
                    dExpected = zeros(3, 1);
                    ui8ExpectedModel = uint8(0);
                case 'central'
                    ui8ExpectedModel = uint8(1);
                case 'harmonics'
                    strFlags.bIncludeSphericalHarmonics = true;
                    [~, dFieldAccel] = EvalExtSphHarmExpInWorldFrame(dPosition, eye(3), uint32(2), ...
                        strMain.dSHcoeff, strMain.dGM, strMain.dRefRadius);
                    dExpected = dExpected + dFieldAccel;
                    ui8ExpectedModel = uint8(2);
                case 'polyhedron'
                    strFlags.bIncludePolyhedronGravity = true;
                    strMesh = strMain.strPolyhedronGravityData;
                    dExpected = EvalPolyhedronGrav(dPosition, strMesh.ui32FaceVertexIds, ...
                        strMesh.dVerticesPos, strMesh.dDensity, strMesh.ui32EdgeVertexIds, ...
                        strMesh.dEdgeDyadics, strMesh.dFaceDyadics, strMesh.dGravConst);
                    ui8ExpectedModel = uint8(3);
            end
            [dRate, strInfo] = EvalRHS_InertialDynMaxFidelity(0.0, dxState, strDynParams, strFlags);
            self.verifyEqual(dRate, [dxState(4:6); dExpected], 'AbsTol', 1e-14);
            self.verifyEqual(strInfo.ui8SelectedGravityModel, ui8ExpectedModel);
        end

        function testInvalidGravityDataIsRejected(self)
            [strDynParams, strFlags, dxState] = BuildInertialDynTestFixture();
            strFlags.bIncludeMainGravity = true;
            strFlags.bIncludeSphericalHarmonics = true;
            fcnEvaluate = @(strData, strSelection) EvalRHS_InertialDynMaxFidelity(0.0, dxState, strData, strSelection);

            strNoDegree = strDynParams;
            strNoDegree.strMainData = rmfield(strNoDegree.strMainData, 'ui16MaxSHdegree');
            self.verifyError(@() fcnEvaluate(strNoDegree, strFlags), ...
                'ResolveInertialDynMaxFidelityConfig:MissingSHDegree');
            strLowDegree = strDynParams;
            strLowDegree.strMainData.ui16MaxSHdegree = uint16(1);
            self.verifyError(@() fcnEvaluate(strLowDegree, strFlags), ...
                'ResolveInertialDynMaxFidelityConfig:InvalidSHDegree');
            strFlags.bIncludePolyhedronGravity = true;
            self.verifyError(@() fcnEvaluate(strDynParams, strFlags), ...
                'ResolveInertialDynMaxFidelityConfig:ConflictingGravityModels');
        end

        function testBodyFixedGravityFollowsTargetAttitude(self)
            % Fit the attitude of a spinning body and compare with the field rotated by the true attitude.
            [strTargetFrame, strFlags] = BuildInertialDynTestFixture();
            strFlags.bIncludeMainGravity = true;
            strFlags.bIncludeSphericalHarmonics = true;
            dPosition_TF = [0.96; -1.2; 1.28];
            dReferenceRate = EvalRHS_InertialDynMaxFidelity(0.0, [dPosition_TF; zeros(3, 1)], strTargetFrame, strFlags);
            dReferenceJac = EvalJac_InertialDynMaxFidelity(0.0, [dPosition_TF; zeros(3, 1)], strTargetFrame, strFlags);

            fcnCross = @(dVec) [0, -dVec(3), dVec(2); dVec(3), 0, -dVec(1); -dVec(2), dVec(1), 0];
            dSpinCross_IN = fcnCross(3e-4 * [1; -2; 3] / sqrt(14));
            dInitialDCM_INfromTF = expm(fcnCross([0.3; -0.7; 0.4]));
            dTimegrid = 0:200:20000;
            dDCM_INfromTF = zeros(3, 3, numel(dTimegrid));
            for ui32Time = uint32(1):uint32(numel(dTimegrid))
                dDCM_INfromTF(:, :, ui32Time) = expm(dTimegrid(ui32Time) * dSpinCross_IN) * dInitialDCM_INfromTF;
            end
            strInertial = strTargetFrame;
            strInertial.strMainData.strAttData = struct( ...
                'ui32PolyDeg', uint32(25), ...
                'dChbvPolycoeffs', fitAttQuatChbvPolynmials(uint32(25), dTimegrid, ...
                    DCM2quatSeq(dDCM_INfromTF, false), dTimegrid(1), dTimegrid(end), false), ...
                'dTimeLowBound', dTimegrid(1), ...
                'dTimeUpBound', dTimegrid(end));

            for dTime = [0.0, 3130.0, 20000.0]
                dRotation = expm(dTime * dSpinCross_IN) * dInitialDCM_INfromTF;
                dxState = [dRotation * dPosition_TF; zeros(3, 1)];
                dRate = EvalRHS_InertialDynMaxFidelity(dTime, dxState, strInertial, strFlags);
                dJacobian = EvalJac_InertialDynMaxFidelity(dTime, dxState, strInertial, strFlags);
                self.verifyEqual(dRate(4:6), dRotation * dReferenceRate(4:6), 'AbsTol', 1e-9);
                self.verifyEqual(dJacobian(4:6, 1:3), dRotation * dReferenceJac(4:6, 1:3) * dRotation.', ...
                    'AbsTol', 1e-8);
            end
        end

        function testEachFlagAddsItsBody(self)
            % Add a third body. The Sun ephemeris is linear in time and is held outside its interval.
            [strDynParams, strFlags, dxState] = BuildInertialDynTestFixture();
            strDynParams.strBody3rdData(3) = strDynParams.strBody3rdData(2);
            strDynParams.strBody3rdData(3).dGM = 700.0;
            strDynParams.strBody3rdData(3).strOrbitData.dChbvPolycoeffs = [0; 0; 0; 0; 0; 0; -25; 0; 0];
            cellFlags = {'bIncludeSunThirdBody', 'bIncludeEarthThirdBody', 'bIncludeThirdBodies'};
            dGravParams = [300.0, 500.0, 700.0];
            for dTime = [50.0, 170.0]
                dSunPosition = [20.0; 0.0; 0.0] + min(dTime, 100.0) / 100.0 * [1.0; 2.0; 0.0];
                dBodies = [dSunPosition, [0; 30; 0], [0; 0; -25]];
                for ui32Body = uint32(1):uint32(3)
                    strSelected = strFlags;
                    strSelected.(cellFlags{ui32Body}) = true;
                    dRate = EvalRHS_InertialDynMaxFidelity(dTime, dxState, strDynParams, strSelected);
                    dToBody = dBodies(:, ui32Body) - dxState(1:3);
                    dExpected = dGravParams(ui32Body) * (dToBody / norm(dToBody)^3 - ...
                        dBodies(:, ui32Body) / norm(dBodies(:, ui32Body))^3);
                    self.verifyEqual(dRate(4:6), dExpected, 'AbsTol', 1e-13);
                end
            end
        end

        function testCannonballPressureLaws(self)
            % The Sun is at distance 10, where the pressure is 4 and the acceleration 8. The far point is at 40.
            % The panel flag alone must not disable the cannonball model when no plate data exist.
            [strDynParams, strFlags] = BuildInertialDynTestFixture();
            strDynParams.strSCdata = rmfield(strDynParams.strSCdata, 'strSRPpanelData');
            strFlags.bIncludeSRP = true;
            strFlags.bUsePanelSRP = true;
            strFixedPressure = strDynParams;
            strFixedPressure.strSRPdata = struct('dP_SRP', 4.0);
            cellParams = {strDynParams, strFixedPressure};
            cellJacobians = {diag([-1.6, 0.8, 0.8]), diag([0.0, 0.8, 0.8])};
            dFarAccel = [-0.5, -8.0];
            for ui32Law = uint32(1):uint32(2)
                strFlags.bRecomputeSRPpressureFromDistance = ui32Law == 1;
                [dRate, strInfo] = EvalRHS_InertialDynMaxFidelity( ...
                    0.0, [10; 0; 0; 0; 0; 0], cellParams{ui32Law}, strFlags);
                dJacobian = EvalJac_InertialDynMaxFidelity( ...
                    0.0, [10; 0; 0; 0; 0; 0], cellParams{ui32Law}, strFlags, strInfo);
                dFarRate = EvalRHS_InertialDynMaxFidelity( ...
                    0.0, [-20; 0; 0; 0; 0; 0], cellParams{ui32Law}, strFlags);
                self.verifyEqual(dRate(4:6), [-8; 0; 0], 'AbsTol', 1e-14);
                self.verifyEqual(dJacobian(4:6, 1:3), cellJacobians{ui32Law}, 'AbsTol', 1e-14);
                self.verifyEqual(dFarRate(4:6), [dFarAccel(ui32Law); 0; 0], 'AbsTol', 1e-14);
                self.verifyTrue(strInfo.bCannonballSRPSelected);
            end
        end

        function testEclipseRemovesSolarPressure(self)
            % The spacecraft is behind the body as seen from the Sun.
            [strDynParams, strFlags] = BuildInertialDynTestFixture();
            strFlags.bIncludeSRP = true;
            dxState = [-2; 0; 0; 0; 0; 0];
            for bIncludeEclipse = [false, true]
                strFlags.bIncludeEclipse = bIncludeEclipse;
                [dRate, strInfo] = EvalRHS_InertialDynMaxFidelity(0.0, dxState, strDynParams, strFlags);
                dJacobian = EvalJac_InertialDynMaxFidelity(0.0, dxState, strDynParams, strFlags, strInfo);
                self.verifyEqual(dRate(4:6), [-800 / 22^2 * double(~bIncludeEclipse); 0; 0], 'AbsTol', 1e-14);
                self.verifyEqual(any(dJacobian(4:6, 1:3), 'all'), ~bIncludeEclipse);
                self.verifyEqual([strInfo.bIsInEclipse, strInfo.bIsSRPActive], [bIncludeEclipse, ~bIncludeEclipse]);
            end
        end

        function testJacobianOfAllModels(self, charFieldModel)
            % Rotate the target by 0.7 rad about [1; 2; 2] / 3 so that the field frame differs from inertial.
            [strDynParams, strFlags, dxState] = BuildInertialDynTestFixture();
            strDynParams.strMainData.strAttData = struct( ...
                'ui32PolyDeg', uint32(2), ...
                'dChbvPolycoeffs', kron([cos(0.35); sin(0.35) * [1; 2; 2] / 3], [1; 0; 0]), ...
                'dTimeLowBound', -100.0, ...
                'dTimeUpBound', 100.0);
            strFlags.bIncludeMainGravity = true;
            strFlags.bIncludeSphericalHarmonics = strcmp(charFieldModel, 'harmonics');
            strFlags.bIncludePolyhedronGravity = strcmp(charFieldModel, 'polyhedron');
            strFlags.bIncludeSunThirdBody = true;
            strFlags.bIncludeEarthThirdBody = true;
            strFlags.bIncludeSRP = true;
            strFlags.bIncludeEclipse = true;
            strFlags.bIncludeStochasticAcceleration = true;
            dxState(1:3) = 0.4 * dxState(1:3);
            [~, strInfo] = EvalRHS_InertialDynMaxFidelity(0.5, dxState, strDynParams, strFlags);
            dJacobian = EvalJac_InertialDynMaxFidelity(0.5, dxState, strDynParams, strFlags, strInfo);
            dJacobianFD = ComputeFiniteDiffJacobian( ...
                @(dxTmp) EvalRHS_InertialDynMaxFidelity(0.5, dxTmp, strDynParams, strFlags), dxState, 1e-5);
            self.verifyEqual(dJacobian, dJacobianFD, 'AbsTol', 1e-8);
        end
    end
end
