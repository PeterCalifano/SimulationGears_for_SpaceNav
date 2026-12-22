classdef testDefineShapeModel < matlab.unittest.TestCase
    %% DESCRIPTION
    % Check DefineShapeModel: units of an explicit shape, missing shapes, gravity from the physical inputs of a
    % custom shape, and size and gravity field of the registered shapes. The registered-shape cases read
    % the shape assets under the asset root ($SPECTRA_RT_RENDERING_DATA) and are filtered by assumption when
    % an asset is absent.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Move the DefineShapeModel cases here; load each
    %                                              registered shape once.
    % -------------------------------------------------------------------------------------------------------------

    properties (TestParameter)
        % Published mean radii and their 1-sigma uncertainties, in km; Eros from its mean
        % diameter of 16.84 +- 0.06 km. Eros has a DSK shape, the others an OBJ shape. The last value is the
        % degree of the published gravity field, capped at the requested degree 4.
        strIrregularBody = struct( ...
            'Phobos', struct('charName', "Phobos", 'dMeanRadius_km', 11.08, 'dSigma_km', 0.04, 'dDegree', 4), ...
            'Deimos', struct('charName', "Deimos", 'dMeanRadius_km', 6.2, 'dSigma_km', 0.18, 'dDegree', 4), ...
            'Enceladus', struct('charName', "Enceladus", 'dMeanRadius_km', 252.1, 'dSigma_km', 0.2, 'dDegree', 3), ...
            'Eros', struct('charName', "Eros", 'dMeanRadius_km', 8.42, 'dSigma_km', 0.03, 'dDegree', 4));

        % IAU equatorial and polar radii, in km.
        strEllipsoidBody = struct( ...
            'Mars', struct('charName', "Mars", 'dAxes_km', [3396.19, 3396.19, 3376.20]), ...
            'Saturn', struct('charName', "Saturn", 'dAxes_km', [60268, 60268, 54364]));
    end

    methods (Test)
        function testExplicitShapeIsReadInItsUnits(testCase)
            % The file units are those of the call, also for Phobos, whose registered shape is in km. The Moon
            % has no registered shape. The keep fraction reaches the mesh reduction.
            charObjPath = WriteBox_(testCase, [2, 3, 4]);
            cellCases = {"Moon", "km", "m", 1e3; "Phobos", "m", "km", 1e-3; "FromShape", "km", "m", 1e3};
            for dCase = 1:height(cellCases)
                [charName, charFileUnits, charOutputUnits, dScale] = cellCases{dCase, :};
                [objShapeModel, ~, strMetadata] = DefineShapeModel(charName, "", "", ...
                    charOutputLengthUnits=charOutputUnits, charShapeModelInputUnits=charFileUnits, ...
                    charShapeModelObjPath=charObjPath, bInitSphericalHarmonicsGravityData=false);
                testCase.verifyEqual(max(objShapeModel.dVerticesPos, [], 2), dScale * [1; 1.5; 2], 'RelTol', 1e-14);
                testCase.verifyEqual(string(strMetadata.charShapeModelInputUnits), charFileUnits);
                testCase.verifyEqual(string(strMetadata.charShapeModelObjPath), charObjPath);
                testCase.verifyEqual(string(strMetadata.charCanonicalTargetName), charName);
            end
            objReduced = DefineShapeModel("FromShape", "", "", charShapeModelObjPath=charObjPath, ...
                charShapeModelInputUnits="m", dMeshSimplifyFactor=0.5, bInitSphericalHarmonicsGravityData=false);
            testCase.verifyLessThan(size(objReduced.ui32triangVertexPtr, 2), 12);
        end

        function testBodyWithoutShapeFile(testCase)
            % The Moon and the Earth have no registered shape, and an empty asset root has no Arrokoth shape.
            % The error of a registered shape gives the command that fetches it. Metadata need no shape: the
            % reference size is the mean radius, 1737.4 km and 6371 km, or the size of the call.
            for charName = ["Moon", "Earth"]
                testCase.verifyError(@() DefineShapeModel(charName, "", "", ...
                    bInitSphericalHarmonicsGravityData=false), 'DefineShapeModel:NoShapeSource');
            end
            for cellBody = {"Moon", "Earth"; 1737.4e3, 6371e3}
                objShapeModel = DefineShapeModel(cellBody{1}, "", "", bLoadShapeModel=false, ...
                    charOutputLengthUnits="m");
                testCase.verifyFalse(objShapeModel.hasData());
                testCase.verifyEqual(objShapeModel.dObjectReferenceSize, cellBody{2}, 'RelTol', 1e-3);
            end
            objShapeModel = DefineShapeModel("Moon", "", "", bLoadShapeModel=false, charOutputLengthUnits="m", ...
                dObjectReferenceSizeInKm=0.5);
            testCase.verifyEqual(objShapeModel.dObjectReferenceSize, 500);

            objFolder = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            try
                DefineShapeModel("Arrokoth", "", "", charAssetRootPath=string(objFolder.Folder));
                testCase.verifyFail('The missing shape was not reported.');
            catch objError
                testCase.verifyEqual(objError.identifier, 'DefineShapeModel:MissingShapeAsset');
                testCase.verifySubstring(objError.message, 'mu69_fr2kf_hipoly.obj');
                testCase.verifySubstring(objError.message, 'python3 tools/data/fetch_scenario_assets.py');
                testCase.verifySubstring(objError.message, '--scenario Arrokoth');
                testCase.verifySubstring(objError.message, '--asset-id pds_new_horizons_arrokoth_obj');
            end
        end

        function testGravityOfCustomShapeFromMass(testCase)
            % A box of 2 x 3 x 4 m and 48 t has the density 2000 kg/m^3. A gravity field needs a mass, a
            % density or a gravitational parameter, and these must agree with the volume.
            charObjPath = WriteBox_(testCase, [2, 3, 4]);
            [objShapeModel, ~, strMetadata] = DefineShapeModel("FromShape", "", "", ...
                charOutputLengthUnits="km", charShapeModelInputUnits="m", charShapeModelObjPath=charObjPath, ...
                dMass_kg=48e3, ui32SphericalHarmonicsGravityMaxDegree=uint32(2), ...
                ui32SphericalHarmonicsGravityMaxFitIterations=uint32(1));
            strPhysical = strMetadata.strPhysicalMetadata;
            testCase.verifyEqual(strPhysical.dVolume_m3, 24, 'RelTol', 1e-12);
            testCase.verifyEqual(strPhysical.dDensity_kgm3, 2000, 'RelTol', 1e-12);
            testCase.verifyEqual(strPhysical.dGravParam_m3mps2, 6.67430e-11 * 48e3, 'RelTol', 1e-12);
            strGravity = objShapeModel.getSphericalHarmonicsGravityData();
            testCase.verifyEqual(strGravity.dGravParam, 6.67430e-20 * 48e3, 'RelTol', 1e-12);
            testCase.verifyEqual(strGravity.ui32MaxDegree, uint32(2));

            testCase.verifyError(@() DefineShapeModel("FromShape", "", "", charShapeModelObjPath=charObjPath, ...
                bInitSphericalHarmonicsGravityData=true, charSphericalHarmonicsGravityMode="auto"), ...
                'DefineShapeModel:MissingPhysicalInputs');
            testCase.verifyError(@() DefineShapeModel("FromShape", "", "", charShapeModelObjPath=charObjPath, ...
                dMass_kg=10, dDensity_kgm3=1, dVolume_m3=1), ...
                'BuildShapeModelPhysicalMetadata:InconsistentPhysicalInputs');
        end

        function testRegisteredBodyMatchesPublishedMeanRadius(testCase, strIrregularBody)
            % The volume-equivalent radius of the registered mesh lies within the published 1-sigma
            % uncertainty of the body's mean radius. The registered field is attached up to its own degree.
            assumeRegisteredShape_(testCase, strIrregularBody.charName);
            objShapeModel = DefineShapeModel(strIrregularBody.charName, "", "", ...
                charOutputLengthUnits="km", ...
                bInitSphericalHarmonicsGravityData=true, ...
                charSphericalHarmonicsGravityMode="auto", ...
                ui32SphericalHarmonicsGravityMaxDegree=uint32(4));
            dVolume = ComputeMeshModelVolumeAndCoM( ...
                uint32(objShapeModel.ui32triangVertexPtr.'), objShapeModel.dVerticesPos.');
            testCase.verifyEqual((3 * dVolume / (4 * pi))^(1/3), ...
                strIrregularBody.dMeanRadius_km, 'AbsTol', strIrregularBody.dSigma_km);
            strGravity = objShapeModel.getSphericalHarmonicsGravityData();
            testCase.verifyTrue(strGravity.bRegistryBacked);
            testCase.verifyEqual(strGravity.ui32MaxDegree, uint32(strIrregularBody.dDegree));
        end

        function testRegisteredEllipsoidMatchesIauAxes(testCase, strEllipsoidBody)
            % Every vertex of the registered ellipsoid grid lies on the IAU ellipsoid, and the faces enclose
            % its volume.
            assumeRegisteredShape_(testCase, strEllipsoidBody.charName);
            objShapeModel = DefineShapeModel(strEllipsoidBody.charName, "", "", ...
                charOutputLengthUnits="km", ...
                bInitSphericalHarmonicsGravityData=false);
            dQuadraticForm = sum((objShapeModel.dVerticesPos ./ strEllipsoidBody.dAxes_km.').^2, 1);
            testCase.verifyEqual(dQuadraticForm, ones(size(dQuadraticForm)), 'AbsTol', 1e-9);
            dVolume = ComputeMeshModelVolumeAndCoM( ...
                uint32(objShapeModel.ui32triangVertexPtr.'), objShapeModel.dVerticesPos.');
            testCase.verifyEqual(dVolume, 4/3 * pi * prod(strEllipsoidBody.dAxes_km), 'RelTol', 5e-3);
        end
    end
end

function assumeRegisteredShape_(testCase, charBodyName)
%% DESCRIPTION
% Filter the test when a file of the default load (shape, material, maps) is not under the asset root, or
% when a DSK shape has no MICE. A DSK is unloaded after the test.
% -------------------------------------------------------------------------------------------------------------
try
    objBundle = ResolveTargetAssetBundle(charBodyName, bRequireFiles=true);
catch objError
    testCase.assumeFalse(strcmp(objError.identifier, "ResolveTargetAssetBundle:MissingAssetFile"), objError.message);
    rethrow(objError);
end
if strcmpi(objBundle.charShapeFormat, "dsk")
    testCase.assumeNotEmpty(which("cspice_furnsh"), "DSK shapes need NAIF MICE on the MATLAB path.");
    charKernelPath = char(objBundle.charShapePath);
    testCase.addTeardown(@() cspice_unload(charKernelPath));
end
end

function charObjPath = WriteBox_(testCase, dSides)
%% DESCRIPTION
% Write a closed box around the origin with outward faces to an OBJ file in a temporary folder.
% -------------------------------------------------------------------------------------------------------------
[dX, dY, dZ] = ndgrid(0.5 * [-1, 1] * dSides(1), 0.5 * [-1, 1] * dSides(2), 0.5 * [-1, 1] * dSides(3));
dVertices = [dX(:), dY(:), dZ(:)];
objFolder = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
charObjPath = fullfile(string(objFolder.Folder), "box.obj");
writelines([compose("v %.17g %.17g %.17g", dVertices); compose("f %d %d %d", convhull(dVertices))], charObjPath);
end
