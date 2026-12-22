classdef testOrbitalSrpLutModels < matlab.unittest.TestCase
    %% DESCRIPTION
    % Check solar pressure in the orbital right-hand side for the cannonball and table models: force,
    % bias, length units, eclipse, inactive cases and the reported acceleration data.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 30-09-2026  Pietro Califano, Codex gpt-6  Verify shared orbital-RHS ownership of LUT SRP.
    % 01-10-2026  Pietro Califano, Codex gpt-6  Keep eclipse handling in the orbital RHS.
    % 01-10-2026  Pietro Califano, Codex GPT-6  Cover nodal transverse data and constant inclusion.
    % 01-10-2026  Pietro Califano, Codex GPT-6  Verify the shared selected-SRP diagnostic contract.
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Convert to a unit-test class and add the cannonball cases.
    % -------------------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % EvalRHS_InertialDynOrbit, BuildSrpLutTestFixture.
    % -------------------------------------------------------------------------------------------------------------

    properties (TestParameter)
        bKilometres = struct('metres', false, 'kilometres', true)
    end

    methods (TestClassSetup)
        function AddTableFixture(self)
            charFixtureFolder = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'accelerations', 'srp_lut');
            self.applyFixture(matlab.unittest.fixtures.PathFixture(charFixtureFolder));
        end
    end

    methods (Test)
        function testTableForceIsAddedOnce(self, bKilometres)
            % The table has constant coefficient two and area 0.5 m^2. The cannonball coefficient of the
            % same call must have no effect.
            [dxState, dSunPos_IN, strSrpData, dLength] = BuildCase_(bKilometres);
            strLut = BuildSrpLutTestFixture(true);
            dResidualAccel = [3e-10; -2e-10; 1e-10] / dLength;
            dSCtoSun_IN = dSunPos_IN - dxState(1:3);
            dSunRange = norm(dSCtoSun_IN);
            dNominal = 4e-6 * (1e4 / (dLength * dSunRange))^2 / 12 / dLength;
            for dBias = [-2e-8, 0, 2e-8] / dLength
                strSrpData.dBiasAcceleration = dBias;
                for bIsInEclipse = [false, true]
                    [dRate, strInfo] = EvaluateTableModel_( ...
                        dxState, dSunPos_IN, dResidualAccel, bIsInEclipse, strLut, strSrpData);
                    dExpected = -double(~bIsInEclipse) * (dNominal + dBias) * dSCtoSun_IN / dSunRange;
                    self.verifyEqual(dRate, [dxState(4:6); dExpected + dResidualAccel], 'AbsTol', 1e-20);
                    self.verifyEqual(strInfo.dAccSRP, dExpected, 'AbsTol', 1e-20);
                    self.verifyEqual(strInfo.bIsSRPActive, ~bIsInEclipse);
                    self.verifyEqual(strInfo.dSRPdistToSun, dSunRange);
                end
            end
        end

        function testMissingPressureOrSunGivesNoForce(self)
            [dxState, dSunPos_IN, strSrpData] = BuildCase_(false);
            strZeroPressure = strSrpData;
            strZeroPressure.dReferencePressure = 0;
            cellCases = {dSunPos_IN, strZeroPressure; zeros(3, 1), strSrpData};
            for ui32Case = uint32(1):uint32(2)
                [dRate, strInfo] = EvaluateTableModel_(dxState, cellCases{ui32Case, 1}, zeros(3, 1), ...
                    false, BuildSrpLutTestFixture(true), cellCases{ui32Case, 2});
                self.verifyEqual([dRate(4:6), strInfo.dAccSRP], zeros(3, 2));
                self.verifyFalse(strInfo.bIsSRPActive);
            end
        end

        function testCannonballForceAndEclipse(self)
            % The coefficient is the acceleration itself. Both models must report the same fields.
            for bIsInEclipse = [false, true]
                [dRate, strInfo] = EvalRHS_InertialDynOrbit( ...
                    [4; 0; 0; 0.1; 0.2; 0.3], eye(3), 0, 1, 4e-7, 0, [1; 0; 0], [], uint32(0), ...
                    uint16([1, 6]), zeros(3, 1), bIsInEclipse);
                dExpected = [4e-7 * double(~bIsInEclipse); 0; 0];
                self.verifyEqual(dRate, [0.1; 0.2; 0.3; dExpected], 'AbsTol', 1e-20);
                self.verifyEqual(strInfo.dAccSRP, dExpected, 'AbsTol', 1e-20);
                self.verifyEqual(strInfo.bIsSRPActive, ~bIsInEclipse);
            end
            [dxState, dSunPos_IN, strSrpData] = BuildCase_(false);
            [~, strTableInfo] = EvaluateTableModel_( ...
                dxState, dSunPos_IN, zeros(3, 1), false, BuildSrpLutTestFixture(true), strSrpData);
            self.verifyEqual(fieldnames(strTableInfo), fieldnames(strInfo));
        end
    end
end

function [dxState, dSunPos_IN, strSrpData, dLength] = BuildCase_(bKilometres)
% Build a 12 kg spacecraft about 17 km from the Sun, with 4e-6 N/m^2 at 10 km.
arguments (Input)
    bKilometres (1, 1) logical
end

arguments (Output)
    dxState    (6, 1) double
    dSunPos_IN (3, 1) double
    strSrpData (1, 1) struct
    dLength    (1, 1) double  % Metres in one length unit
end

dLength = 1;
if bKilometres
    dLength = 1000;
end
dxState = [1200; 500; 300; 0.01; 0.03; -0.01] / dLength;
dSunPos_IN = [15200; 9200; 4800] / dLength;
strSrpData = struct('dReferencePressure', 4e-6 * (1e4 / 1.495978707e11)^2 * dLength, ...
                    'dMass', 12, ...
                    'dBiasAcceleration', 0, ...
                    'bUseKilometersScale', bKilometres, ...
                    'strPointing', struct('dDCM_INfromSCB', eye(3), ...
                                          'dJacDCMWrtPos_INfromSCB', zeros(3, 3, 3)));
end

function [dRate, strInfo] = EvaluateTableModel_(dxState, dSunPos_IN, dResidualAccel, bIsInEclipse, ...
                                                strLut, strSrpData)
% Evaluate the table model without gravity. The cannonball coefficient of 9 must be ignored.
arguments (Input)
    dxState        (6, 1) double
    dSunPos_IN     (3, 1) double
    dResidualAccel (3, 1) double
    bIsInEclipse   (1, 1) logical
    strLut         (1, 1) struct
    strSrpData     (1, 1) struct
end

arguments (Output)
    dRate   (6, 1) double
    strInfo (1, 1) struct
end

[dRate, strInfo] = EvalRHS_InertialDynOrbit(dxState, eye(3), 0, 1, 9, 0, dSunPos_IN, [], uint32(0), ...
    uint16([1, 6]), dResidualAccel, bIsInEclipse, true, strLut, strSrpData, true);
end
