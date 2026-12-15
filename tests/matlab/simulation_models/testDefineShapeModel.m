classdef testDefineShapeModel < matlab.unittest.TestCase
    % Registered-body tests read the shape assets under the asset root
    % ($SPECTRA_RT_RENDERING_DATA) and are filtered by assumption when an asset is absent.

    properties (TestParameter)
        % Published mean radii and their 1-sigma uncertainties, in km; Eros from its mean
        % diameter of 16.84 +- 0.06 km. Eros has a DSK shape, the others an OBJ shape.
        strIrregularBody = struct( ...
            'Phobos', struct('charName', "Phobos", 'dMeanRadius_km', 11.08, 'dSigma_km', 0.04), ...
            'Deimos', struct('charName', "Deimos", 'dMeanRadius_km', 6.2, 'dSigma_km', 0.18), ...
            'Enceladus', struct('charName', "Enceladus", 'dMeanRadius_km', 252.1, 'dSigma_km', 0.2), ...
            'Eros', struct('charName', "Eros", 'dMeanRadius_km', 8.42, 'dSigma_km', 0.03));

        % IAU equatorial and polar radii, in km.
        strEllipsoidBody = struct( ...
            'Mars', struct('charName', "Mars", 'dAxes_km', [3396.19, 3396.19, 3376.20]), ...
            'Saturn', struct('charName', "Saturn", 'dAxes_km', [60268, 60268, 54364]));
    end

    methods (Test)
        function testUsesRegistryReferenceDefaults(testCase)
            fixture = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            charOriginalPath = path;
            objPathCleanup = onCleanup(@() path(charOriginalPath));
            charFakeCspicePath = fullfile(string(fixture.Folder), "fake_cspice");
            testDefineShapeModel.writeFakeCspiceBodvrd_(charFakeCspicePath);
            addpath(charFakeCspicePath, "-begin");

            cellScenarioNames = {"Apophis", "ApophisElongated", "Itokawa", "Bennu", "Moon", "Mars", "Ceres"};

            for idxScenario = 1:numel(cellScenarioNames)
                charScenarioName = cellScenarioNames{idxScenario};
                [objShapeModel, strBpyPaths, strMetadata] = DefineShapeModel(charScenarioName, "", string(fixture.Folder), ...
                    bLoadShapeModel=false, ...
                    bInitSphericalHarmonicsGravityData=false);
                strScenarioSpec = CScenarioRegistry.GetScenarioSpec(charScenarioName, charLengthUnits="m");

                testCase.verifyEqual(objShapeModel.dObjectReferenceSize, ...
                    strScenarioSpec.dShapeReferenceSize, RelTol=1e-14);
                testCase.verifyEqual(objShapeModel.dTargetShapeMatrix_OF, ...
                    strScenarioSpec.dTargetShapeMatrix_OF, RelTol=1e-14);

                if strlength(strScenarioSpec.charDefaultBlenderRelativePath) > 0
                    charExpectedBlenderPath = fullfile(string(fixture.Folder), strScenarioSpec.charDefaultBlenderRelativePath);
                    testCase.verifyEqual(string(strBpyPaths.charBlenderModelPath), charExpectedBlenderPath);
                    testCase.verifyEqual(string(strMetadata.charBlenderModelPath), charExpectedBlenderPath);
                end
            end
        end

        function testRegisteredBodyMatchesPublishedMeanRadius(testCase, strIrregularBody)
            % The volume-equivalent radius of the registered mesh lies within the published 1-sigma
            % uncertainty of the body's mean radius.
            objBundle = testDefineShapeModel.assumeRegisteredShape_(testCase, strIrregularBody.charName);

            [objShapeModel, ~, strMetadata] = DefineShapeModel(strIrregularBody.charName, "", "", ...
                charOutputLengthUnits="km", ...
                bInitSphericalHarmonicsGravityData=false);

            testCase.verifyTrue(objShapeModel.hasData());
            testCase.verifyEqual(string(strMetadata.charShapeModelObjPath), string(objBundle.charShapePath));
            testCase.verifyEqual(string(strMetadata.charShapeModelInputUnits), "km");
            testDefineShapeModel.verifyFaceIndicesAddressVertices_(testCase, objShapeModel);
            testCase.verifyEqual(testDefineShapeModel.computeVolumeEquivalentRadius_(objShapeModel), ...
                strIrregularBody.dMeanRadius_km, AbsTol=strIrregularBody.dSigma_km);
        end

        function testDimorphosLoadsItsProceduralShape(testCase)
            % The default Dimorphos shape is the procedural model of the binary-system delivery, not
            % the DART shape, so only the load route is checked here, not a published radius.
            objBundle = testDefineShapeModel.assumeRegisteredShape_(testCase, "Dimorphos");

            [objShapeModel, ~, strMetadata] = DefineShapeModel("Dimorphos", "", "", ...
                charOutputLengthUnits="km", ...
                bInitSphericalHarmonicsGravityData=false);

            testCase.verifyTrue(objShapeModel.hasData());
            testCase.verifyEqual(string(strMetadata.charShapeModelObjPath), string(objBundle.charShapePath));
            testCase.verifyEqual(string(strMetadata.charShapeModelInputUnits), "km");
            testDefineShapeModel.verifyFaceIndicesAddressVertices_(testCase, objShapeModel);
        end

        function testRegisteredEllipsoidMatchesIauAxes(testCase, strEllipsoidBody)
            % Every vertex of the registered ellipsoid grid lies on the IAU ellipsoid.
            testDefineShapeModel.assumeRegisteredShape_(testCase, strEllipsoidBody.charName);

            objShapeModel = DefineShapeModel(strEllipsoidBody.charName, "", "", ...
                charOutputLengthUnits="km", ...
                bInitSphericalHarmonicsGravityData=false);

            testDefineShapeModel.verifyFaceIndicesAddressVertices_(testCase, objShapeModel);
            dQuadraticForm = sum((objShapeModel.dVerticesPos ./ strEllipsoidBody.dAxes_km.').^2, 1);
            testCase.verifyEqual(dQuadraticForm, ones(size(dQuadraticForm)), AbsTol=1e-9);
        end

        function testRegisteredShapeScalesToMetres(testCase)
            % The metre output is the kilometre output times 1000, with the same faces.
            testDefineShapeModel.assumeRegisteredShape_(testCase, "Phobos");

            objShapeKm = DefineShapeModel("Phobos", "", "", ...
                charOutputLengthUnits="km", ...
                bInitSphericalHarmonicsGravityData=false);
            objShapeM = DefineShapeModel("Phobos", "", "", ...
                charOutputLengthUnits="m", ...
                bInitSphericalHarmonicsGravityData=false);

            testCase.verifyEqual(objShapeM.ui32triangVertexPtr, objShapeKm.ui32triangVertexPtr);
            testCase.verifyEqual(objShapeM.dVerticesPos, 1000.0 * objShapeKm.dVerticesPos);
            testCase.verifyEqual(objShapeM.dObjectReferenceSize, 1000.0 * objShapeKm.dObjectReferenceSize, ...
                RelTol=1e-14);
        end

        function testRegisteredShapeUsesRegistrySphericalHarmonics(testCase)
            % Registry mode attaches the registry coefficients and gravitational parameter.
            testDefineShapeModel.assumeRegisteredShape_(testCase, "Phobos");
            strScenarioSpec = CScenarioRegistry.GetScenarioSpec("Phobos", charLengthUnits="km");

            objShapeModel = DefineShapeModel("Phobos", "", "", ...
                charOutputLengthUnits="km", ...
                bInitSphericalHarmonicsGravityData=true, ...
                charSphericalHarmonicsGravityMode="registry", ...
                ui32SphericalHarmonicsGravityMaxDegree=uint32(4));
            strSHgravityData = objShapeModel.getSphericalHarmonicsGravityData();

            testCase.verifyTrue(strSHgravityData.bRegistryBacked);
            testCase.verifyEqual(strSHgravityData.ui32MaxDegree, uint32(4));
            testCase.verifyEqual(strSHgravityData.dGravParam, strScenarioSpec.dGravParam, RelTol=1e-12);
        end

        function testAutoModeCapsDegreeAtRegisteredField(testCase)
            % Enceladus has a measured degree-3 field (Park et al. 2024); auto mode with the
            % default degree 4 attaches it at degree 3 instead of no field.
            testDefineShapeModel.assumeRegisteredShape_(testCase, "Enceladus");

            objShapeModel = DefineShapeModel("Enceladus", "", "", ...
                charOutputLengthUnits="km", ...
                bInitSphericalHarmonicsGravityData=true, ...
                charSphericalHarmonicsGravityMode="auto", ...
                ui32SphericalHarmonicsGravityMaxDegree=uint32(4));
            strSHgravityData = objShapeModel.getSphericalHarmonicsGravityData();

            testCase.verifyTrue(strSHgravityData.bRegistryBacked);
            testCase.verifyEqual(strSHgravityData.ui32MaxDegree, uint32(3));
        end
    end

    methods (Static, Access = private)
        function objBundle = assumeRegisteredShape_(testCase, charBodyName)
            % Filter the test when a payload of the default load (shape, material, maps) is not
            % under the asset root, or when a DSK shape has no MICE.
            objBundle = ResolveTargetAssetBundle(charBodyName, bRequireFiles=false);
            testCase.assumeTrue(isfile(objBundle.charShapePath), ...
                sprintf("Shape asset of %s is not under the asset root: %s", ...
                charBodyName, objBundle.charShapePath));
            try
                ResolveTargetAssetBundle(charBodyName, bRequireFiles=true);
            catch objError
                testCase.assumeFalse(strcmp(objError.identifier, ...
                    "ResolveTargetAssetBundle:MissingAssetFile"), objError.message);
                rethrow(objError);
            end
            if strcmpi(objBundle.charShapeFormat, "dsk")
                testCase.assumeFalse(isempty(which("cspice_furnsh")), ...
                    "DSK shapes need NAIF MICE on the MATLAB path.");
                charKernelPath = char(objBundle.charShapePath);
                testCase.addTeardown(@() cspice_unload(charKernelPath));
            end
        end

        function verifyFaceIndicesAddressVertices_(testCase, objShapeModel)
            ui32Faces = objShapeModel.ui32triangVertexPtr;
            testCase.verifyGreaterThan(size(ui32Faces, 2), 0);
            testCase.verifyGreaterThanOrEqual(min(ui32Faces, [], "all"), uint32(1));
            testCase.verifyLessThanOrEqual(max(ui32Faces, [], "all"), ...
                uint32(size(objShapeModel.dVerticesPos, 2)));
        end

        function dRadius = computeVolumeEquivalentRadius_(objShapeModel)
            % Sum the signed tetrahedra from the origin over all faces (divergence theorem).
            dVertices = objShapeModel.dVerticesPos;
            ui32Faces = double(objShapeModel.ui32triangVertexPtr);
            dFirst = dVertices(:, ui32Faces(1, :));
            dSecond = dVertices(:, ui32Faces(2, :));
            dThird = dVertices(:, ui32Faces(3, :));
            dVolume = abs(sum(dot(dFirst, cross(dSecond, dThird, 1), 1))) / 6.0;
            dRadius = (3.0 * dVolume / (4.0 * pi))^(1.0 / 3.0);
        end

        function writeFakeCspiceBodvrd_(charFolder)
            mkdir(charFolder);
            fileId = fopen(fullfile(string(charFolder), "cspice_bodvrd.m"), "w");
            assert(fileId ~= -1, "testDefineShapeModel:FileOpenFailed", ...
                "Failed to create fake cspice_bodvrd.m");
            objCleanup = onCleanup(@() fclose(fileId));
            fprintf(fileId, "function dRadii = cspice_bodvrd(varargin)\n");
            fprintf(fileId, "dRadii = [999.0; 999.0; 999.0];\n");
            fprintf(fileId, "end\n");
            clear objCleanup
        end
    end
end
