classdef testSrpLutAcceleration < matlab.unittest.TestCase
    %% DESCRIPTION
    % Check the acceleration from a solar-pressure response table: force law and inverse-square pressure,
    % additive bias along the force, derivatives with a pointing chain, length units and inactive cases.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Convert to a unit-test class and include the bias cases.
    % -------------------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % ComputeSrpLutAcceleration, EvalRHS_SRPLutWithBias, ComputeFiniteDiffJacobian, BuildSrpLutTestFixture.
    % -------------------------------------------------------------------------------------------------------------

    properties (TestParameter)
        bKilometres = struct('metres', false, 'kilometres', true)
        bTransverse = struct('radial_only', false, 'with_transverse', true)
    end

    methods (Test)
        function testRadialTableMatchesCannonball(self, bKilometres)
            % A table with constant coefficient two and area 0.5 m^2 gives the cannonball force and Jacobian.
            [dPosSCtoSun_IN, strSrpData, dLength] = BuildCase_(bKilometres);
            strSrpData.dBiasAcceleration = 2e-8 / dLength;
            strLut = BuildSrpLutTestFixture(true, false);
            dSunRange = norm(dPosSCtoSun_IN);
            dSunDir_IN = dPosSCtoSun_IN / dSunRange;
            dNominal = 4e-6 * (1e4 / (dLength * dSunRange))^2 / 12 / dLength;
            dTotal = dNominal + strSrpData.dBiasAcceleration;

            [dAccel_IN, dJacPos, dJacBias] = EvalRHS_SRPLutWithBias(dPosSCtoSun_IN, strSrpData, strLut, false);
            dExpectedJac = (dTotal * eye(3) - (2 * dNominal + dTotal) * (dSunDir_IN * dSunDir_IN.')) / dSunRange;
            self.verifyEqual(dAccel_IN, -dTotal * dSunDir_IN, 'AbsTol', 1e-12 * dTotal);
            self.verifyEqual(dJacPos, dExpectedJac, 'AbsTol', 1e-12 * norm(dExpectedJac));
            self.verifyEqual(dJacBias, -dSunDir_IN, 'AbsTol', 1e-14);
        end

        function testPlateForceAndBias(self, bKilometres)
            % Evaluate the flat-plate law at a table node, then add the bias along the plate force.
            [~, strSrpData, dLength] = BuildCase_(bKilometres);
            strSrpData.strPointing.dDCM_INfromSCB = [0, -1, 0; 1, 0, 0; 0, 0, 1];
            strSrpData.dBiasAcceleration = 2e-8 / dLength;
            dSunDir_SCB = [cosd(20) * cosd(40); cosd(20) * sind(40); sind(20)];
            dCosine = dSunDir_SCB(1);
            dForce_SCB = -4e-6 * 0.5 * dCosine * ...
                ((1 - 0.75) * dSunDir_SCB + 2 * (0.75 * dCosine + 0.15 / 3) * [1; 0; 0]);
            dForce_IN = [-dForce_SCB(2); dForce_SCB(1); dForce_SCB(3)];
            dSunDir_IN = [-dSunDir_SCB(2); dSunDir_SCB(1); dSunDir_SCB(3)];

            dAccel_IN = EvalRHS_SRPLutWithBias( ...
                1e4 / dLength * dSunDir_IN, strSrpData, BuildSrpLutTestFixture(false), true);
            dExpected_IN = dForce_IN / 12 / dLength + strSrpData.dBiasAcceleration * dForce_IN / norm(dForce_IN);
            self.verifyEqual(dAccel_IN, dExpected_IN, 'AbsTol', 1e-12 * norm(dExpected_IN));
        end

        function testAttitudeAndMassJacobians(self, bTransverse)
            % Perturb the attitude on the body side and the mass.
            [dPosSCtoSun_IN, strSrpData] = BuildCase_(false);
            strLut = BuildSrpLutTestFixture(false);
            dDCM_INfromSCB = strSrpData.strPointing.dDCM_INfromSCB;
            fcnAccel = @(dRotation, dMass) ComputeSrpLutAcceleration( ...
                dPosSCtoSun_IN, dDCM_INfromSCB * expm(skewSymm(dRotation)), dMass, 4e-6, strLut, bTransverse, true);
            [~, ~, dJacAttitude, dJacMass] = ComputeSrpLutAcceleration( ...
                dPosSCtoSun_IN, dDCM_INfromSCB, 12, 4e-6, strLut, bTransverse, true);

            dAttitudeFD = ComputeFiniteDiffJacobian(@(dRotation) fcnAccel(dRotation, 12), zeros(3, 1), 1e-6);
            dMassFD = ComputeFiniteDiffJacobian(@(dMass) fcnAccel(zeros(3, 1), dMass), 12, 1e-3);
            self.verifyEqual(dJacAttitude, dAttitudeFD, 'AbsTol', 1e-8 * norm(dAttitudeFD));
            self.verifyEqual(dJacMass, dMassFD, 'AbsTol', 1e-7 * norm(dMassFD));
        end

        function testPositionJacobianWithPointing(self, bKilometres, bTransverse)
            % The attitude depends on position. A bias of minus one times the force cancels it.
            [dPosSCtoSun_IN, strSrpData, dLength] = BuildCase_(bKilometres);
            strLut = BuildSrpLutTestFixture(false);
            dAngleGradient = [2e-4, -1e-4, 3e-4] * dLength;
            dDCM_INfromSCB = strSrpData.strPointing.dDCM_INfromSCB;
            for ui32Axis = uint32(1):uint32(3)
                strSrpData.strPointing.dJacDCMWrtPos_INfromSCB(:, :, ui32Axis) = ...
                    dDCM_INfromSCB * skewSymm([0; 0; dAngleGradient(ui32Axis)]);
            end
            dNominal_IN = EvalRHS_SRPLutWithBias(dPosSCtoSun_IN, strSrpData, strLut, bTransverse);
            for dBiasFactor = [-2, -1, 0, 0.4]
                strSrpData.dBiasAcceleration = dBiasFactor * norm(dNominal_IN);
                [dAccel_IN, dJacPos] = EvalRHS_SRPLutWithBias(dPosSCtoSun_IN, strSrpData, strLut, bTransverse);
                dJacobianFD = ComputeFiniteDiffJacobian(@(dOffset) ShiftedAccel_( ...
                    dOffset, dPosSCtoSun_IN, strSrpData, dAngleGradient, strLut, bTransverse), ...
                    zeros(3, 1), 1e-3 / dLength);
                self.verifyEqual(dAccel_IN, (1 + dBiasFactor) * dNominal_IN, 'AbsTol', 1e-12 * norm(dNominal_IN));
                self.verifyEqual(dJacPos, dJacobianFD, 'AbsTol', 2e-7 * norm(dJacPos, 'fro'));

                % A request for one output or four outputs uses other branches.
                [dFourAccel_IN, dFourJac] = FourOutputs_(dPosSCtoSun_IN, strSrpData, strLut, bTransverse);
                self.verifyEqual(EvalRHS_SRPLutWithBias(dPosSCtoSun_IN, strSrpData, strLut, bTransverse), dAccel_IN);
                self.verifyEqual({dFourAccel_IN, dFourJac}, {dAccel_IN, dJacPos});
            end
        end

        function testInactiveCasesHaveNoBias(self)
            % A plate with the Sun behind it, zero pressure and a Sun at the origin give no force.
            [dPosSCtoSun_IN, strSrpData] = BuildCase_(false);
            strSrpData.dBiasAcceleration = 1e-8;
            strLut = BuildSrpLutTestFixture(false);
            strZeroPressure = strSrpData;
            strZeroPressure.dReferencePressure = 0;
            cellCases = {-dPosSCtoSun_IN, strSrpData, false
                         dPosSCtoSun_IN, strZeroPressure, true
                         zeros(3, 1), strSrpData, true};
            for ui32Case = uint32(1):uint32(3)
                [dAccel_IN, dJacPos, dJacBias, bRegular] = EvalRHS_SRPLutWithBias( ...
                    cellCases{ui32Case, 1}, cellCases{ui32Case, 2}, strLut, true);
                self.verifyEqual([dAccel_IN, dJacPos, dJacBias], zeros(3, 5));
                self.verifyEqual(bRegular, cellCases{ui32Case, 3});
            end

            strSrpData.dBiasAcceleration = NaN;
            self.verifyError(@() EvalRHS_SRPLutWithBias(dPosSCtoSun_IN, strSrpData, strLut, true), ...
                'EvalRHS_SRPLutWithBias:InvalidBias');
        end
    end
end

function [dPosSCtoSun_IN, strSrpData, dLength] = BuildCase_(bKilometres)
% Build a 12 kg spacecraft 14 km from the Sun, with 4e-6 N/m^2 at 10 km.
arguments (Input)
    bKilometres (1, 1) logical
end

arguments (Output)
    dPosSCtoSun_IN (3, 1) double
    strSrpData     (1, 1) struct
    dLength        (1, 1) double  % Metres in one length unit
end

dLength = 1;
if bKilometres
    dLength = 1000;
end
dPosSCtoSun_IN = [13000; 3700; 2800] / dLength;

% The reference pressure refers to one astronomical unit and is in kg/(length s^2).
strSrpData = struct('dReferencePressure', 4e-6 * (1e4 / 1.495978707e11)^2 * dLength, ...
                    'dMass', 12, ...
                    'dBiasAcceleration', 0, ...
                    'bUseKilometersScale', bKilometres, ...
                    'strPointing', struct('dDCM_INfromSCB', expm(skewSymm([0; 0; 0.21])), ...
                                          'dJacDCMWrtPos_INfromSCB', zeros(3, 3, 3)));
end

function dAccel_IN = ShiftedAccel_(dOffset, dPosSCtoSun_IN, strSrpData, dAngleGradient, strLut, bTransverse)
% Move the spacecraft and turn its attitude with the position.
arguments (Input)
    dOffset        (3, 1) double
    dPosSCtoSun_IN (3, 1) double
    strSrpData     (1, 1) struct
    dAngleGradient (1, 3) double
    strLut         (1, 1) struct
    bTransverse    (1, 1) logical
end

arguments (Output)
    dAccel_IN (3, 1) double
end

strSrpData.strPointing.dDCM_INfromSCB = ...
    strSrpData.strPointing.dDCM_INfromSCB * expm(skewSymm([0; 0; dAngleGradient * dOffset]));
dAccel_IN = EvalRHS_SRPLutWithBias(dPosSCtoSun_IN - dOffset, strSrpData, strLut, bTransverse);
end

function [dAccel_IN, dJacPos] = FourOutputs_(dPosSCtoSun_IN, strSrpData, strLut, bTransverse)
% Request all outputs and return the first two.
arguments (Input)
    dPosSCtoSun_IN (3, 1) double
    strSrpData     (1, 1) struct
    strLut         (1, 1) struct
    bTransverse    (1, 1) logical
end

arguments (Output)
    dAccel_IN (3, 1) double
    dJacPos   (3, 3) double
end

[dAccel_IN, dJacPos, ~, ~] = EvalRHS_SRPLutWithBias(dPosSCtoSun_IN, strSrpData, strLut, bTransverse);
end
