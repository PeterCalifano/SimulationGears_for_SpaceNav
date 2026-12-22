classdef testCScenarioRegistry < matlab.unittest.TestCase
    %% DESCRIPTION
    % Check the constants of the scenario registry against published values and against each other, the names it
    % accepts, and that the shape model and the scenario generator use its gravity fields.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Compare with published densities and quadrupoles instead
    %                                                 of copies of the table; merge the cases of each body.
    % -------------------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % CScenarioRegistry, CScenarioGenerator, CShapeModel.
    % -------------------------------------------------------------------------------------------------------------

    methods (Test)
        function testNamesResolve(testCase)
            % Other names of a body give its enum and its registered name. Unknown names are rejected.
            charNames = ["Dydimos", "Didymoon", "67P", "433 Eros", "Mars I", "Saturn II", "Custom", "passthrough"];
            charExpected = ["Didymos", "Dimorphos", "Comet67P", "Eros", "Phobos", "Enceladus", ...
                "FromShape", "NotDefined"];
            for dName = 1:numel(charNames)
                [enumScenarioName, charCanonicalName] = CScenarioRegistry.ResolveScenario(charNames(dName));
                testCase.verifyEqual(enumScenarioName, EnumScenarioName.(charExpected(dName)));
                testCase.verifyEqual(charCanonicalName, charExpected(dName));
            end
            testCase.verifyError(@() CScenarioRegistry.ResolveScenario("ItokawaModified"), ...
                "CScenarioRegistry:UnsupportedScenario");
        end

        function testEnumNumbersStayFixed(testCase)
            % Saved simulation setups store these numbers.
            charNames = ["Didymos", "Eros", "Mars", "Toutatis", "Phobos", "Deimos", "Enceladus", "Saturn", "Dimorphos"];
            ui32Numbers = uint32([1, 4, 9, 16, 17, 18, 19, 20, 21]);
            testCase.verifyEqual(arrayfun(@(charName) uint32(EnumScenarioName.(charName)), charNames), ui32Numbers);
        end

        function testUnitsScaleAllConstants(testCase)
            % 1 km is 1000 m for every body. The ends of the ellipsoid axes lie on the reference ellipsoid.
            for charName = CScenarioRegistry.ListSupportedScenarios()
                strSpecM = CScenarioRegistry.GetScenarioSpec(charName, charLengthUnits="m");
                strSpecKm = CScenarioRegistry.GetScenarioSpec(charName, charLengthUnits=EnumLengthUnits.km);
                testCase.verifyEqual(strSpecM.dGravParam, 1e9 * strSpecKm.dGravParam, charName, RelTol=1e-14);
                for charField = ["dReferenceRadius", "dShapeReferenceSize", "dEllipsoidAxes"]
                    testCase.verifyEqual(strSpecM.(charField), 1e3 * strSpecKm.(charField), charName, RelTol=1e-14);
                end
                testCase.verifyEqual(strSpecM.strSphericalHarmonics.dGravParam, ...
                    1e9 * strSpecKm.strSphericalHarmonics.dGravParam, charName, RelTol=1e-14);
                testCase.verifyEqual(strSpecM.strSphericalHarmonics.dBodyRadiusRef, ...
                    1e3 * strSpecKm.strSphericalHarmonics.dBodyRadiusRef, charName, RelTol=1e-14);
                dEnds = diag(strSpecKm.dEllipsoidAxes);
                if all(isfinite(dEnds), 'all')
                    testCase.verifyEqual(diag(dEnds' * strSpecKm.dTargetShapeMatrix_OF * dEnds), ones(3, 1), ...
                        charName, RelTol=1e-14);
                end
            end
        end

        function testMassesGivePublishedDensities(testCase)
            % GM and the ellipsoid axes give the mean density [g/cm^3]. The axes of the small bodies are
            % rounded or give the extent of the shape, so their density is less accurate.
            cellDensities = {"Earth", 5.513, 0.01; "Moon", 3.344, 0.01; "Mars", 3.934, 0.01; ...
                "Saturn", 0.687, 0.01; "Enceladus", 1.611, 0.01; "Ceres", 2.162, 0.01; ...
                "Phobos", 1.86, 0.03; "Deimos", 1.47, 0.03; ...
                "Bennu", 1.19, 0.2; "Itokawa", 1.95, 0.2; "Eros", 2.67, 0.2; "Didymos", 2.4, 0.2; ...
                "Dimorphos", 2.4, 0.2};
            dGravConst = 6.6743e-11;
            for dBody = 1:height(cellDensities)
                strSpec = CScenarioRegistry.GetScenarioSpec(cellDensities{dBody, 1}, charLengthUnits="m");
                dVolume = 4 / 3 * pi * prod(strSpec.dEllipsoidAxes);
                testCase.verifyEqual(strSpec.dGravParam / dGravConst / dVolume / 1000, cellDensities{dBody, 2}, ...
                    cellDensities{dBody, 1}, RelTol=cellDensities{dBody, 3});
            end
        end

        function testMeasuredFieldsGivePublishedQuadrupoles(testCase)
            % Unnormalized C20 = -J2 and C22 of the measured fields. Moon: GRAIL. Mars: MRO. Ceres: Dawn.
            % Saturn: Iess et al. 2019. Enceladus: Park et al. 2024. Eros: Miller et al. 2002.
            cellQuadrupoles = {"Moon", 2.0322e-4, 2.238e-5; "Mars", 1.9566e-3, -5.463e-5; ...
                "Ceres", 2.6499e-2, NaN; "Saturn", 1.62906e-2, 0; "Enceladus", 5.4775e-3, 1.5179e-3; ...
                "Eros", 0.052478 * sqrt(5), 0.082538 * sqrt(5 / 12)};
            for dBody = 1:height(cellQuadrupoles)
                % Rows: degree 1 order 1, then orders 0 to n of each degree n >= 2
                strData = CScenarioRegistry.GetSphericalHarmonicsGravityData( ...
                    cellQuadrupoles{dBody, 1}, uint32(3), "km");
                testCase.verifyEqual(strData.dCSlmCoeffCols(2, 1), -cellQuadrupoles{dBody, 2}, ...
                    cellQuadrupoles{dBody, 1}, RelTol=3e-3);
                if ~isnan(cellQuadrupoles{dBody, 3})
                    testCase.verifyEqual(strData.dCSlmCoeffCols(4, 1), cellQuadrupoles{dBody, 3}, ...
                        cellQuadrupoles{dBody, 1}, RelTol=3e-3);
                end
            end
        end

        function testGeneratorUsesRegistryField(testCase)
            % A lower degree gives the first rows of the field. The generator takes the coefficients with their
            % own GM and radius, in both units. A degree above the field is not available.
            for charName = ["Apophis", "Itokawa", "Bennu", "Eros", "Moon"]
                strMetadata = CScenarioRegistry.GetScenarioSpec(charName).strSphericalHarmonics;
                ui32MaxDegree = uint32(strMetadata.ui32HardcodedMaxDegree);
                strFull = CScenarioRegistry.GetSphericalHarmonicsGravityData(charName, ui32MaxDegree, "km");
                for charUnits = ["km", "m"]
                    dMetresScale = 1 + 999 * (charUnits == "m");
                    [~, ~, strDynParams] = CScenarioGenerator.LoadDefaultScenarioData(charName, struct(), ...
                        bUseKilometersScale=charUnits == "km", bAddNonSphericalGravityCoeffs=true, ...
                        ui16MaxSHdegree=uint16(4));
                    testCase.verifyEqual(strDynParams.strMainData.dSHcoeff, strFull.dCSlmCoeffCols(1:13, :), charName);
                    testCase.verifyEqual(strDynParams.strMainData.dGM, dMetresScale^3 * strFull.dGravParam, ...
                        charName, RelTol=1e-14);
                    testCase.verifyEqual(strDynParams.strMainData.dRefRadius, dMetresScale * strFull.dBodyRadiusRef, ...
                        charName, RelTol=1e-14);
                end

                strAbove = CScenarioRegistry.GetSphericalHarmonicsGravityData(charName, ui32MaxDegree + 1, "km");
                testCase.verifyEmpty(strAbove.dCSlmCoeffCols, charName);
                testCase.verifyError(@() CScenarioGenerator.LoadDefaultScenarioData(charName, struct(), ...
                    bAddNonSphericalGravityCoeffs=true, ui16MaxSHdegree=uint16(ui32MaxDegree + 1)), ...
                    "CScenarioGenerator:RegistrySHUnavailable");
            end
        end

        function testShapeModelUsesRegistryField(testCase)
            objShapeModel = CShapeModel("file_obj", "", "km", "km", true, "Itokawa", false);
            objShapeModel = objShapeModel.BuildAndSetSphericalHarmonicsGravityData(uint32(16), charMode="registry");
            strRegistry = CScenarioRegistry.GetSphericalHarmonicsGravityData("Itokawa", uint32(16), "km");
            strCached = objShapeModel.getSphericalHarmonicsGravityData();
            testCase.verifyEqual(strCached.dCSlmCoeffCols, strRegistry.dCSlmCoeffCols);
        end

        function testReferenceDatasetHoldsGivenAndFilledValues(testCase)
            % Given values go to the dataset. Positions that are not given become zero on request.
            dStateSC_W = reshape(1:18, 6, 3);
            dSunPosition_W = 1e8 * reshape(1:9, 3, 3);
            [objDataset, strEnvironment] = CScenarioGenerator.BuildReferenceScenarioDataset("Moon", dStateSC_W, ...
                [10, 20, 40], dSunPosition_W=dSunPosition_W, bCompleteFromReferences=true, bUseKilometersScale=true);
            testCase.verifyEqual(objDataset.dStateSC_W, dStateSC_W);
            testCase.verifyEqual(objDataset.dRelativeTimestamps, [0, 10, 30]);
            testCase.verifyEqual(objDataset.dSunPosition_W, dSunPosition_W);
            testCase.verifyEqual(objDataset.dEarthPosition_W, zeros(3, 3));
            testCase.verifyEqual(strEnvironment.dReferenceRadius, 1737.4);
            testCase.verifyError(@() CScenarioGenerator.BuildReferenceScenarioDataset("Moon", dStateSC_W, [10, 20]), ...
                "CScenarioGenerator:InvalidScenarioDatasetInput");
        end
    end
end
