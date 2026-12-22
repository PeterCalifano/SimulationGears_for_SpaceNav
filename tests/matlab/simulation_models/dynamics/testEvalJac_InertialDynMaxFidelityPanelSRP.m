classdef testEvalJac_InertialDynMaxFidelityPanelSRP < matlab.unittest.TestCase
    %% DESCRIPTION
    % Check plate and table solar pressure in the max-fidelity dynamics: force, torque and Jacobian with
    % self-shadowing, the attitude chain of a Sun-pointing spacecraft, length units, and inactive cases.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Use closed-form plate values, add a centre-of-mass offset,
    %                                                 and move the compiled cases to the MEX parity file.
    % -------------------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % EvalRHS_InertialDynMaxFidelity, EvalJac_InertialDynMaxFidelity, EvalNadirSunPointingWithJacobian,
    % BuildSrpResponseLut, BuildInertialDynTestFixture, BuildShadowedPlatesFixture, BuildSrpLutTestFixture,
    % ComputeFiniteDiffJacobian.
    % -------------------------------------------------------------------------------------------------------------

    properties (TestParameter)
        bUseTable = struct('plates', false, 'table', true)
        bLivePressure = struct('fixed_pressure', false, 'live_pressure', true)
    end

    methods (TestClassSetup)
        function AddTableFixture(self)
            charFixtureFolder = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'accelerations', 'srp_lut');
            self.applyFixture(matlab.unittest.fixtures.PathFixture(charFixtureFolder));
        end
    end

    methods (Test)
        function testShadowedPlatesForceTorqueAndJacobian(self, bLivePressure)
            % Visible areas are 1.5 and 0.5 m^2. The normal factors 1.3 and 1.65 give 1.95 and 0.825 m^2.
            % The pressure is 4e-6 N/m^2 at 1.5e11 m, the Sun distance 1.2e11 m and the mass 8 kg.
            [strDynParams, strFlags, dxState] = BuildShadowedCase_('m', 'm');
            strFlags.bRecomputeSRPpressureFromDistance = bLivePressure;
            strDynParams.strSCdata.dCoMpos_SCB = [0.1; -0.2; 0.3];
            dPressure = 4e-6;
            dRadialPartial = 0.0;
            if bLivePressure
                dPressure = 6.25e-6;
                dRadialPartial = -2 * dPressure * 2.775 / (8 * 1.2e11);
            end
            [dRate, strInfo] = EvalRHS_InertialDynMaxFidelity(0, dxState, strDynParams, strFlags);
            dJacobian = EvalJac_InertialDynMaxFidelity(0, dxState, strDynParams, strFlags);
            self.verifyEqual(dRate(4:6), [0; 0; -dPressure * 2.775 / 8], 'RelTol', 1e-13, 'AbsTol', 1e-21);
            self.verifyEqual(strInfo.dSRPtorque_SCB, dPressure * [-2.13; 1.2975; 0], ...
                'RelTol', 1e-13, 'AbsTol', 1e-20);
            dTangentialPartial = dPressure * 1.725 / (8 * 1.2e11);
            self.verifyEqual(dJacobian(4:6, 1:3), ...
                diag([dTangentialPartial, dTangentialPartial, dRadialPartial]), 'RelTol', 1e-12, 'AbsTol', 1e-30);
        end

        function testPointingChainJacobian(self, bUseTable, bLivePressure)
            % The spacecraft keeps Z to the body and X to the Sun, so its attitude changes with position.
            [strTable, ~, strTablePanel] = BuildSrpLutTestFixture();
            strTablePanel.charLengthUnit = 'm';
            strTablePanel.strResponseLut = strTable;
            dNormals = [[1; 0; 0], [1; 0.4; 0.2], [-1; 0; 0]];
            strPlates = struct( ...
                'dSCquadsArea', [1.1; 0.7; 0.5], ...
                'dDiffSpecQuadsCoeffs', [0.2, 0.1; 0.4, 0.25; 0.6, 0.2], ...
                'dQuadsNormals_SCB', dNormals ./ vecnorm(dNormals), ...
                'dQuadsPressCentre_SCB', zeros(3, 3), ...
                'charLengthUnit', 'm');
            dJacobians = zeros(3, 3, 2);
            for ui32Unit = uint32(1):uint32(2)
                dLength = 1000^double(ui32Unit - 1);  % Metres in one length unit
                [strDynParams, strFlags, dxState] = BuildShadowedCase_('m', 'm');
                strFlags.bRecomputeSRPpressureFromDistance = bLivePressure;
                strDynParams = ScaleLength_(strDynParams, dLength);
                dPosition = dxState(1:3) / dLength;
                dSunPosition = [1.2e11; 4e10; 3e10] / dLength;
                strDynParams.strBody3rdData(1).strOrbitData.dChbvPolycoeffs = kron(dSunPosition, [1; 0; 0]);
                strDynParams.strSCdata.strSRPpanelData = strPlates;
                if bUseTable
                    strDynParams.strSCdata.strSRPpanelData = strTablePanel;
                end

                dAcceleration = @(dPositionTmp) PointedAcceleration_( ...
                    dPositionTmp, dSunPosition, strDynParams, strFlags);
                dJacobianFD = ComputeFiniteDiffJacobian(dAcceleration, dPosition, 0.1 / dLength);
                [dDCM_INfromSCB, strDynParams.strSCdata.dJacDCMWrtPos_INfromSCB] = ...
                    EvalNadirSunPointingWithJacobian(dPosition, dSunPosition, true);
                strDynParams.strSCdata.dQuat_INfromSCB = DCM2quat(dDCM_INfromSCB, false);
                dJacobian = EvalJac_InertialDynMaxFidelity(0, [dPosition; zeros(3, 1)], strDynParams, strFlags);
                self.verifyEqual(dJacobian(4:6, 1:3), dJacobianFD, 'AbsTol', 2e-6 * norm(dJacobianFD));
                dJacobians(:, :, ui32Unit) = dJacobian(4:6, 1:3);
            end
            self.verifyEqual(dJacobians(:, :, 2), dJacobians(:, :, 1), 'AbsTol', 1e-12 * norm(dJacobians(:, :, 1)));
        end

        function testTableGivesPlateForceAndTorque(self)
            % One plate of 0.5 m^2 faces the Sun, which lies on a table node. Its normal factor is 1.85.
            [~, ~, strPanel] = BuildSrpLutTestFixture();
            strTable = BuildSrpResponseLut(strPanel, 0.5, 30, ...
                bSelfShadowing=false, ...
                ui32ShadowLevel=uint32(0), ...
                bUseCodegen=false, ...
                bIncludeTransverse=true, ...
                bIncludeTorque=true);
            strPanel.charLengthUnit = 'm';
            strPanel.strResponseLut = strTable.strResponseLut;
            [strDynParams, strFlags, dxState] = BuildShadowedCase_('m', 'm');
            strDynParams.strSCdata.strSRPpanelData = strPanel;
            strDynParams.strSCdata.dCoMpos_SCB = [0.1; -0.2; 0.3];
            strDynParams.strSCdata.dQuat_INfromSCB = [cos(pi / 4); 0; sin(pi / 4); 0];  % Turns +X to the Sun
            [dRate, strInfo] = EvalRHS_InertialDynMaxFidelity(0, dxState, strDynParams, strFlags);
            self.verifyEqual(dRate(4:6), [0; 0; -6.25e-6 * 0.925 / 8], 'RelTol', 1e-12, 'AbsTol', 1e-20);
            self.verifyEqual(strInfo.dSRPtorque_SCB, 6.25e-6 * 0.925 * [0; -1 / 30; 16 / 30], ...
                'RelTol', 1e-12, 'AbsTol', 1e-20);
        end

        function testLengthUnitsAndAttitude(self)
            % Dynamics and plates may use different length units. The centre of mass has the unit of the plates.
            [strDynParams, strFlags, dxState] = BuildShadowedCase_('m', 'm');
            strDynParams.strSCdata.dCoMpos_SCB = [0.1; -0.2; 0.3];
            [dReferenceRate, strReference] = EvalRHS_InertialDynMaxFidelity(0, dxState, strDynParams, strFlags);
            dReferenceJac = EvalJac_InertialDynMaxFidelity(0, dxState, strDynParams, strFlags);
            for cellUnits = {'km', 'km', 'm'; 'm', 'km', 'km'}  % Dynamics unit over plate unit
                dMetres = 1 + 999 * strcmp(cellUnits, 'km');
                [strScaled, ~, dxScaled] = BuildShadowedCase_(cellUnits{:});
                strScaled.strSCdata.dCoMpos_SCB = [0.1; -0.2; 0.3] / dMetres(2);
                [dRate, strInfo] = EvalRHS_InertialDynMaxFidelity(0, dxScaled, strScaled, strFlags);
                dJacobian = EvalJac_InertialDynMaxFidelity(0, dxScaled, strScaled, strFlags);
                self.verifyEqual(dMetres(1) * dRate(4:6), dReferenceRate(4:6), 'RelTol', 1e-12, 'AbsTol', 1e-20);
                self.verifyEqual(strInfo.dSRPtorque_SCB, strReference.dSRPtorque_SCB, ...
                    'RelTol', 1e-12, 'AbsTol', 1e-20);
                self.verifyEqual(dJacobian, dReferenceJac, 'RelTol', 1e-12, 'AbsTol', 1e-28);
            end

            % Rotate the spacecraft and the Sun together. The quaternion does not have unit length.
            dQuaternion = [cos(0.3); sin(0.3) * [1; 2; 2] / 3];
            dRotation = Quat2DCM(dQuaternion);
            strDynParams.strSCdata.dQuat_INfromSCB = 3 * dQuaternion;
            strDynParams.strBody3rdData(1).strOrbitData.dChbvPolycoeffs = ...
                kron(dxState(1:3) + dRotation * [0; 0; 1.2e11], [1; 0; 0]);
            dRate = EvalRHS_InertialDynMaxFidelity(0, dxState, strDynParams, strFlags);
            dJacobian = EvalJac_InertialDynMaxFidelity(0, dxState, strDynParams, strFlags);
            self.verifyEqual(dRate(4:6), dRotation * dReferenceRate(4:6), 'RelTol', 1e-12);
            self.verifyEqual(dJacobian(4:6, 1:3), dRotation * dReferenceJac(4:6, 1:3) * dRotation.', ...
                'AbsTol', 1e-12 * norm(dReferenceJac(4:6, 1:3)));
        end

        function testCoveredPlateGivesNoForce(self)
            % The upper plate faces away from the Sun and hides the lower plate completely. Moving only the
            % shadow geometry aside exposes the lower plate again.
            [strDynParams, strFlags, dxState] = BuildShadowedCase_('m', 'm');
            strPanel = strDynParams.strSCdata.strSRPpanelData;
            strPanel.dVerticesPos(4:6, 1:2) = 2 * strPanel.dVerticesPos(4:6, 1:2);
            strPanel.dSCquadsArea(2) = 2;
            strPanel.dQuadsNormals_SCB(:, 2) = [0; 0; -1];
            [dVertices, dSamples] = BuildPanelSrpShadowData(strPanel, uint32(3));
            strPanel.strShadowData.dFaceVertices_SCB = dVertices;
            strPanel.strShadowData.dSamplePoints_SCB = dSamples;
            for dOffset = [0, 5]
                strPanel.strShadowData.dFaceVertices_SCB(1, :, 2) = dVertices(1, :, 2) + dOffset;
                strPanel.strShadowData.dSamplePoints_SCB(1, :, 2) = dSamples(1, :, 2) + dOffset;
                strDynParams.strSCdata.strSRPpanelData = strPanel;
                dRate = EvalRHS_InertialDynMaxFidelity(0, dxState, strDynParams, strFlags);
                dJacobian = EvalJac_InertialDynMaxFidelity(0, dxState, strDynParams, strFlags);
                self.verifyEqual(dRate(4:6), [0; 0; -6.25e-6 * 2.6 / 8 * double(dOffset > 0)], ...
                    'RelTol', 1e-13, 'AbsTol', 1e-21);
                self.verifyEqual(any(dJacobian(4:6, 1:3), 'all'), dOffset > 0);
            end
        end

        function testSelectionAndInactiveCases(self)
            % Without the plate flag the cannonball model applies: area 2 m^2, coefficient 1, mass 8 kg.
            [strDynParams, strFlags, dxState] = BuildShadowedCase_('m', 'm');
            strFlags.bUsePanelSRP = false;
            [dRate, strInfo] = EvalRHS_InertialDynMaxFidelity(0, dxState, strDynParams, strFlags);
            self.verifyEqual(dRate(4:6), [0; 0; -6.25e-6 * 2 / 8], 'RelTol', 1e-12, 'AbsTol', 1e-20);
            self.verifyTrue(strInfo.bCannonballSRPSelected);
            strFlags.bUsePanelSRP = true;

            strNoPressure = strDynParams;
            strNoPressure.strSRPdata.dP_SRP0 = 0;
            strNoFlag = strFlags;
            strNoFlag.bIncludeSRP = false;
            strEclipsed = strDynParams;  % The body is between the Sun and the spacecraft
            strEclipsed.strMainData.dRefRadius = 100;
            strEclipsed.strBody3rdData(1).strOrbitData.dChbvPolycoeffs = kron(-1e7 * dxState(1:3), [1; 0; 0]);
            strEclipseFlags = strFlags;
            strEclipseFlags.bIncludeEclipse = true;
            cellCases = {strNoPressure, strFlags; strDynParams, strNoFlag; strEclipsed, strEclipseFlags};
            for ui32Case = uint32(1):uint32(3)
                [dRate, strInfo] = EvalRHS_InertialDynMaxFidelity( ...
                    0, dxState, cellCases{ui32Case, 1}, cellCases{ui32Case, 2});
                dJacobian = EvalJac_InertialDynMaxFidelity( ...
                    0, dxState, cellCases{ui32Case, 1}, cellCases{ui32Case, 2});
                self.verifyEqual([dRate(4:6), strInfo.dSRPtorque_SCB, dJacobian(4:6, 1:3)], zeros(3, 5));
                self.verifyFalse(strInfo.bIsSRPActive);
            end
        end
    end
end

function [strDynParams, strFlags, dxState] = BuildShadowedCase_(charDynamicsUnit, charPlateUnit)
% Place the Sun 1.2e11 m from the spacecraft along +Z of the shadowed plates, and enable plates only.
arguments (Input)
    charDynamicsUnit (1, :) char
    charPlateUnit    (1, :) char
end

arguments (Output)
    strDynParams (1, 1) struct
    strFlags     (1, 1) struct
    dxState      (6, 1) double
end

[strDynParams, strFlags] = BuildInertialDynTestFixture();
strFlags.bIncludeSRP = true;
strFlags.bUsePanelSRP = true;
dxState = [1e4; -5e3; 3e3; 0; 0; 0];
strDynParams.strBody3rdData(1).strOrbitData.dChbvPolycoeffs = kron(dxState(1:3) + [0; 0; 1.2e11], [1; 0; 0]);
strDynParams.strSRPdata.dP_SRP0 = 4e-6;
strDynParams.strSRPdata.dP_SRP = 4e-6;
strDynParams.strSRPdata.dReferenceDistance = 1.5e11;
strDynParams.strSCdata.dSCmass = 8;
strDynParams.strSCdata.strSRPpanelData = BuildShadowedPlatesFixture(charPlateUnit);
if strcmp(charDynamicsUnit, 'km')
    dxState = dxState / 1000;
    strDynParams = ScaleLength_(strDynParams, 1000);
end
end

function strDynParams = ScaleLength_(strDynParams, dLength)
% Convert the solar data from metres to a length unit of dLength metres.
arguments (Input)
    strDynParams (1, 1) struct
    dLength      (1, 1) double
end

arguments (Output)
    strDynParams (1, 1) struct
end

strDynParams.strBody3rdData(1).strOrbitData.dChbvPolycoeffs = ...
    strDynParams.strBody3rdData(1).strOrbitData.dChbvPolycoeffs / dLength;
strDynParams.strSRPdata.dReferenceDistance = strDynParams.strSRPdata.dReferenceDistance / dLength;
strDynParams.strSRPdata.dP_SRP0 = strDynParams.strSRPdata.dP_SRP0 * dLength;
strDynParams.strSRPdata.dP_SRP = strDynParams.strSRPdata.dP_SRP * dLength;
end

function dAcceleration = PointedAcceleration_(dPosition, dSunPosition, strDynParams, strFlags)
% Point the spacecraft at the given position and return its acceleration.
arguments (Input)
    dPosition    (3, 1) double
    dSunPosition (3, 1) double
    strDynParams (1, 1) struct
    strFlags     (1, 1) struct
end

arguments (Output)
    dAcceleration (3, 1) double
end

strDynParams.strSCdata.dQuat_INfromSCB = DCM2quat( ...
    EvalNadirSunPointingWithJacobian(dPosition, dSunPosition, false), false);
dRate = EvalRHS_InertialDynMaxFidelity(0, [dPosition; zeros(3, 1)], strDynParams, strFlags);
dAcceleration = dRate(4:6);
end
