classdef testSSphericalHarmonicsGravityData < matlab.unittest.TestCase
    %% DESCRIPTION
    % Check saved spherical-harmonic gravity data: file round trips, schema rejection, the change of
    % reference radius, and use of a coefficient file by the scenario generator.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Merge the file formats, schema errors and scenario
    %                                                 paths; remove constructor and default-value checks.
    % -------------------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % SSphericalHarmonicsGravityData, RescaleSphericalHarmonicsReferenceRadius,
    % EvalExtSphHarmSamplesInTargetFrame, CScenarioGenerator, CScenarioRegistry.
    % -------------------------------------------------------------------------------------------------------------

    properties (TestParameter)
        charFileExtension = {'.mat', '.json'}
    end

    methods (Test)
        function testFileRoundTripKeepsData(self, charFileExtension)
            % A NaN density is stored as null in JSON and must come back as NaN.
            objData = BuildMoonData_();
            objFolder = self.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            charPath = fullfile(objFolder.Folder, 'new_folder', ['moon', charFileExtension]);

            objData.saveToFile(charPath);
            objLoaded = SSphericalHarmonicsGravityData.fromFile(charPath);

            self.verifyEqual(objLoaded, objData);
        end

        function testInvalidSavedDataAreRejected(self)
            % Change one field of a valid file at a time.
            cellChanges = {
                'charNormalization', 'normalized',   'InvalidSchema'
                'dUnexpected',       1.0,            'InvalidSchema'
                'dGravConst',        6.67430e-11,    'InvalidSchema'   % SI value in kilometre data
                'dGravParam',        -42.0,          'InvalidSchema'
                'dCSlmCoeffCols',    zeros(12, 2),   'InvalidCoefficientRows'
                'dCSlmCoeffCols',    NaN(13, 2),     'InvalidSchema'};
            for ui32Change = uint32(1):uint32(size(cellChanges, 1))
                strInvalid = BuildMoonData_().toSavedStruct();
                strInvalid.(cellChanges{ui32Change, 1}) = cellChanges{ui32Change, 2};
                self.verifyError(@() SSphericalHarmonicsGravityData.fromSavedStruct(strInvalid), ...
                    ['SSphericalHarmonicsGravityData:', cellChanges{ui32Change, 3}], ...
                    cellChanges{ui32Change, 1});
            end
            strMissing = rmfield(BuildMoonData_().toSavedStruct(), 'dBodyRadiusRef');
            self.verifyError(@() SSphericalHarmonicsGravityData.fromSavedStruct(strMissing), ...
                'SSphericalHarmonicsGravityData:InvalidSchema');
        end

        function testReferenceRadiusChangeKeepsField(self)
            strModel = BuildMoonData_().toGravityDataStruct(uint32(4));
            strRescaled = RescaleSphericalHarmonicsReferenceRadius(strModel, 14.0);

            dSamplePos_TB = [30.0, 40.0; 2.0, -3.0; 1.0, 4.0];
            [dPotential, dAccel_TB] = EvalExtSphHarmSamplesInTargetFrame(dSamplePos_TB, uint32(4), ...
                strModel.dCSlmCoeffCols, strModel.dGravParam, strModel.dBodyRadiusRef);
            [dNewPotential, dNewAccel_TB] = EvalExtSphHarmSamplesInTargetFrame(dSamplePos_TB, uint32(4), ...
                strRescaled.dCSlmCoeffCols, strRescaled.dGravParam, 14.0);
            self.verifyEqual(strRescaled.dBodyRadiusRef, 14.0);
            self.verifyEqual(dNewPotential, dPotential, 'RelTol', 1e-14);
            self.verifyEqual(dNewAccel_TB, dAccel_TB, 'RelTol', 1e-13);
        end

        function testScenarioUsesCoefficientFile(self)
            % A degree-two request must keep the first four rows of a degree-four file.
            objData = BuildMoonData_();
            objFolder = self.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            charPath = fullfile(objFolder.Folder, 'moon.mat');
            objData.saveToFile(charPath);

            cellOptions = {'bUseKilometersScale', true, 'bAddNonSphericalGravityCoeffs', true, ...
                           'charSpherHarmCoeffInputFileName', charPath, 'ui16MaxSHdegree', uint16(2)};
            [~, ~, strDefaultParams] = CScenarioGenerator.LoadDefaultScenarioData( ...
                'Moon', struct(), cellOptions{:});
            [~, ~, strDatasetParams] = CScenarioGenerator.BuildReferenceScenarioDataset( ...
                'Moon', zeros(6, 2), [0.0, 1.0], 'bCompleteFromReferences', true, cellOptions{:});
            for strDynParams = {strDefaultParams, strDatasetParams}
                strMainData = strDynParams{1}.strMainData;
                self.verifyEqual(strMainData.ui16MaxSHdegree, uint16(2));
                self.verifyEqual(strMainData.dSHcoeff, objData.dCSlmCoeffCols(1:4, :));
                self.verifyEqual([strMainData.dGM, strMainData.dRefRadius], [42.0, 7.0]);
            end

            [dCoefficients, ui16Degree] = CScenarioGenerator.LoadSpherHarmCoefficients('Moon', charPath);
            self.verifyEqual(dCoefficients, objData.dCSlmCoeffCols);
            self.verifyEqual(ui16Degree, uint16(4));
        end

        function testIncompatibleScenarioFilesAreRejected(self)
            % Reject a missing degree, another body and another length unit.
            objFolder = self.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            charMoonPath = fullfile(objFolder.Folder, 'moon.mat');
            objData = BuildMoonData_();
            objData.saveToFile(charMoonPath);
            charItokawaPath = fullfile(objFolder.Folder, 'itokawa.mat');
            objData.charScenarioName = 'Itokawa';
            objData.saveToFile(charItokawaPath);

            fcnLoad = @(charPath, ui16Degree, bKilometres) CScenarioGenerator.LoadDefaultScenarioData( ...
                'Moon', struct(), ...
                'bUseKilometersScale', bKilometres, ...
                'bAddNonSphericalGravityCoeffs', true, ...
                'charSpherHarmCoeffInputFileName', charPath, ...
                'ui16MaxSHdegree', ui16Degree);
            self.verifyError(@() fcnLoad(charMoonPath, uint16(5), true), ...
                'SSphericalHarmonicsGravityData:RequestedDegreeUnavailable');
            self.verifyError(@() fcnLoad(charItokawaPath, uint16(2), true), ...
                'SSphericalHarmonicsGravityData:ScenarioMismatch');
            self.verifyError(@() fcnLoad(charMoonPath, uint16(2), false), ...
                'SSphericalHarmonicsGravityData:LengthUnitMismatch');
        end

        function testZeroDegreeDisablesHarmonics(self)
            [~, ~, strDynParams] = CScenarioGenerator.LoadDefaultScenarioData( ...
                'Moon', struct(), ...
                'bUseKilometersScale', true, ...
                'bAddNonSphericalGravityCoeffs', true, ...
                'ui16MaxSHdegree', uint16(0));
            self.verifyEmpty(strDynParams.strMainData.dSHcoeff);
            self.verifyEmpty(strDynParams.strMainData.ui16MaxSHdegree);
        end
    end
end

function objData = BuildMoonData_()
% Build degree-four data in kilometres with three nonzero coefficients.
arguments (Output)
    objData (1, 1) SSphericalHarmonicsGravityData
end

dCoefficients = zeros(13, 2);
dCoefficients(2, 1) = -0.125;    % C20
dCoefficients(4, 2) = 0.03125;   % S22
dCoefficients(9, 1) = 0.0625;    % C40
objData = SSphericalHarmonicsGravityData( ...
    charScenarioName="Moon", ...
    charLengthUnits="km", ...
    ui32MaxDegree=uint32(4), ...
    dCSlmCoeffCols=dCoefficients, ...
    dGravParam=42.0, ...
    dBodyRadiusRef=7.0, ...
    charSource="unit-test");
end
