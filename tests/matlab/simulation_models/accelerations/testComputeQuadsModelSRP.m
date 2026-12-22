classdef testComputeQuadsModelSRP < matlab.unittest.TestCase
    %% DESCRIPTION
    % Check the flat-panel SRP force, torque and position Jacobian against a closed-form sphere, one
    % reference panel, a cube read from an OBJ file, and finite differences.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Merge repeated cases; use reference values for the
    %                                                 single panel and check a rotated spacecraft.
    % -------------------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % ComputeQuadsModelSRP, EvalJac_QuadsModelSRP, BuildQuadsModelSRPDataFromObj,
    % BuildCubeMeshFixture, ComputeFiniteDiffJacobian.
    % -------------------------------------------------------------------------------------------------------------

    properties (TestParameter)
        bInverseSquare = {false, true}
    end

    methods (Test)
        function testSphericalShellMatchesClosedForm(self)
            % A sphere with diffuse coefficient d has force -P pi R^2 (1 + 4 d / 9) along the Sun line.
            dRadius = 1.7;
            dMass = 120.0;
            dPressure = 4.56e-6;
            [dAreas, dNormals_SCB] = BuildSphericalShell_(dRadius, 48, 96);
            dOpticalCases = [0.0, 0.0; 1.0, 0.0; 0.0, 1.0; 0.35, 0.40];

            for ui32Case = uint32(1):uint32(size(dOpticalCases, 1))
                dDiffuse = dOpticalCases(ui32Case, 1);
                [dAccel_IN, dTorque_SCB] = ComputeQuadsModelSRP( ...
                    [1; 0; 0], [1; 0; 0; 0], dMass, zeros(3, 1), dPressure, dAreas, ...
                    repmat(dOpticalCases(ui32Case, :), numel(dAreas), 1), ...
                    dNormals_SCB, dRadius * dNormals_SCB);

                dExpected = dPressure * pi * dRadius^2 * (1 + 4 * dDiffuse / 9) / dMass;
                self.verifyEqual(dAccel_IN, [-dExpected; 0; 0], 'AbsTol', 1.2e-2 * dExpected, ...
                    sprintf('Optical case %u differs.', ui32Case));
                self.verifyLessThan(norm(dTorque_SCB), 1.5e-2 * dPressure * pi * dRadius^3);
            end
        end

        function testSinglePanelReferenceValues(self)
            % Area 2, diffuse 0.3 and specular 0.2 at normal incidence give a force of -2.8 P.
            % The inertial frame is the body frame turned by +90 deg about Z, so body X is inertial -Y.
            dPressure = 4.56e-6;
            [dAccel_IN, dTorque_SCB, dCosSunAngle] = ComputeQuadsModelSRP( ...
                [1; 0; 0], ...
                [cosd(45); 0; 0; sind(45)], ...
                100.0, ...
                [0.0; 0.0; -0.25], ...
                dPressure, ...
                2.0, ...
                [0.3, 0.2], ...
                [1; 0; 0], ...
                [0.0; 0.5; 0.0]);

            self.verifyEqual(dCosSunAngle, 1.0, 'AbsTol', 1e-15);
            self.verifyEqual(dAccel_IN, dPressure * [0.0; 0.028; 0.0], 'AbsTol', 1e-21);
            self.verifyEqual(dTorque_SCB, dPressure * [0.0; -0.7; 1.4], 'AbsTol', 1e-19);
        end

        function testObjMeshGivesPanelData(self)
            % Read a cube of side 2 with its centre at the centre of mass, away from the origin.
            % Only the +X face (area 4) is lit, with diffuse 0.25 and specular 0.15.
            objFolder = self.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            charObjPath = fullfile(objFolder.Folder, 'cube.obj');
            dCoMpos_SCB = [5.0; -3.0; 2.0];
            [ui32Faces, dVerts] = BuildCubeMeshFixture();
            writelines([compose("v %g %g %g", dVerts + dCoMpos_SCB.'); compose("f %u %u %u", ui32Faces)], charObjPath);

            strPanels = BuildQuadsModelSRPDataFromObj(charObjPath, dDiffuseCoeff=0.25, dSpecularCoeff=0.15);
            self.verifyEqual(sum(strPanels.dSCquadsArea), 24.0, 'AbsTol', 1e-13);

            [dAccel_IN, dTorque_SCB, dCosSunAngle] = ComputeQuadsModelSRP( ...
                [1; 0; 0], [1; 0; 0; 0], 1.0, dCoMpos_SCB, 1.0, ...
                strPanels.dSCquadsArea, ...
                strPanels.dDiffSpecQuadsCoeffs, ...
                strPanels.dQuadsNormals_SCB, ...
                strPanels.dQuadsPressCentre_SCB);
            self.verifyEqual(nnz(dCosSunAngle > 0), 2);
            self.verifyEqual(dAccel_IN, [-4.0 * (1.0 + 0.5 / 3.0 + 0.15); 0.0; 0.0], 'AbsTol', 1e-13);
            self.verifyEqual(dTorque_SCB, zeros(3, 1), 'AbsTol', 1e-13);
        end

        function testJacobianMatchesFiniteDifferences(self, bInverseSquare)
            % Move the spacecraft under a rotated attitude with three lit panels and one dark panel.
            dSCtoSun_IN = [11.0; 6.0; 3.4];
            dAxis = [0.3; -0.4; 0.5] / norm([0.3; -0.4; 0.5]);
            dQuat_INfromSCB = [cos(0.3); sin(0.3) * dAxis];
            dMass = 9.5;
            dPressure = 1.7;
            dAreas = [1.2; 0.9; 0.7; 0.5];
            dOptical = [0.2, 0.1; 0.5, 0.3; 0.1, 0.6; 0.4, 0.2];

            % Tilt the lit normals from the body Sun direction.
            dDCM_INfromSCB = Quat2DCM(dQuat_INfromSCB);
            dSunDir_SCB = dDCM_INfromSCB.' * dSCtoSun_IN / norm(dSCtoSun_IN);
            dNormals_SCB = [dSunDir_SCB + [0.35; 0.0; 0.0], ...
                            dSunDir_SCB + [-0.2; 0.25; 0.1], ...
                            dSunDir_SCB + [0.0; 0.0; 0.3], ...
                            -dSunDir_SCB];
            dNormals_SCB = dNormals_SCB ./ vecnorm(dNormals_SCB);

            dJacobian = EvalJac_QuadsModelSRP(dSCtoSun_IN, dQuat_INfromSCB, dMass, dPressure, dAreas, ...
                dOptical, dNormals_SCB, false, bInverseSquare);

            fcnPressure = @(dToSun) dPressure * (norm(dSCtoSun_IN) / norm(dToSun))^(2 * double(bInverseSquare));
            fcnAccel = @(dOffset) ComputeQuadsModelSRP( ...
                dDCM_INfromSCB.' * (dSCtoSun_IN - dOffset), dQuat_INfromSCB, dMass, zeros(3, 1), ...
                fcnPressure(dSCtoSun_IN - dOffset), dAreas, dOptical, dNormals_SCB, zeros(3, 4));
            dJacobianFD = ComputeFiniteDiffJacobian(fcnAccel, zeros(3, 1), 1e-5);
            self.verifyEqual(dJacobian, dJacobianFD, 'AbsTol', 1e-8 * norm(dJacobianFD));
        end

        function testJacobianLimits(self)
            % Dark, edge-on and eclipsed panels have no derivative; a zero Sun distance is rejected.
            fcnJacobian = @(dSCtoSun_IN, dNormal_SCB, bEclipse) EvalJac_QuadsModelSRP( ...
                dSCtoSun_IN, [1; 0; 0; 0], 120.0, 4.56e-6, 1.0, [0.3, 0.2], dNormal_SCB, bEclipse, true);

            self.verifyEqual(fcnJacobian([5; 0; 0], [-1; 0; 0], false), zeros(3, 3));
            self.verifyEqual(fcnJacobian([5; 0; 0], [0; 1; 0], false), zeros(3, 3));
            self.verifyEqual(fcnJacobian([5; 0; 0], [1; 0; 0], true), zeros(3, 3));
            self.verifyError(@() fcnJacobian(zeros(3, 1), [1; 0; 0], false), ...
                'EvalJac_QuadsModelSRP:ZeroSunSpacecraftDistance');
        end
    end
end

function [dAreas, dNormals] = BuildSphericalShell_(dRadius, dNumHeights, dNumAzimuths)
% Divide a sphere into cells of equal area with radial normals.
arguments (Input)
    dRadius      (1, 1) double
    dNumHeights  (1, 1) double
    dNumAzimuths (1, 1) double
end

arguments (Output)
    dAreas   (:, 1) double
    dNormals (3, :) double
end

dHeight = ((1:dNumHeights) - 0.5) * 2 / dNumHeights - 1;
dAzimuth = ((1:dNumAzimuths) - 0.5) * 2 * pi / dNumAzimuths;
[dHeight, dAzimuth] = meshgrid(dHeight, dAzimuth);
dRing = sqrt(1 - dHeight.^2);
dNormals = [(dRing(:) .* cos(dAzimuth(:))).'; (dRing(:) .* sin(dAzimuth(:))).'; dHeight(:).'];
dAreas = 4 * pi * dRadius^2 / numel(dHeight) * ones(numel(dHeight), 1);
end
