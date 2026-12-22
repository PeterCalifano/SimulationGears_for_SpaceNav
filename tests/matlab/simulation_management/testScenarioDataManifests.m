classdef testScenarioDataManifests < matlab.unittest.TestCase
    % Verify tracked manifest metadata and shared external asset resolution. The assertions on
    % registry paths and tags are contract checks: the registry exists to return those values.
    %
    % 21-09-2026  Pietro Califano, Codex gpt-5.6  Cover shared truth-render assets.
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Merge the rejection and alignment cases; check absent files.

    methods (Test)
        function testInvalidManifestsAreRejected(testCase)
            % Each change of a valid manifest gives its own error.
            strValid = testScenarioDataManifests.buildValidManifest_();
            ValidateScenarioDataManifest(strValid, "Eros");
            cellChanges = { ...
                "InvalidSchema",           @(strManifest) rmfield(strManifest, "tags"); ...
                "ScenarioMismatch",        @(strManifest) setfield(strManifest, "scenario_name", "Moon"); ...
                "MissingAssets",           @(strManifest) setfield(strManifest, "assets", []); ...
                "DefaultShapeMismatch",    @(strManifest) setfield(strManifest, "default_shape_asset_id", "other"); ...
                "MissingDefaultShape",     @(strManifest) setfield(strManifest, "assets", "asset_id", "other"); ...
                "InvalidDefaultShape",     @(strManifest) setfield(strManifest, "assets", "asset_type", "albedo"); ...
                "UnsupportedShapeFormat",  @(strManifest) setfield(strManifest, "assets", "content_format", "stl"); ...
                "DefaultShapeNotRunnable", @(strManifest) setfield(strManifest, "assets", ...
                                               "required_for_shape_runnable", false); ...
                "DefaultShapePathMismatch", @(strManifest) setfield(strManifest, "assets", "local_path", "other.bds")};
            for dChange = 1:height(cellChanges)
                testCase.verifyError(@() ValidateScenarioDataManifest(cellChanges{dChange, 2}(strValid), "Eros"), ...
                    "ValidateScenarioDataManifest:" + cellChanges{dChange, 1});
            end
            testCase.verifyError(@() LoadScenarioDataManifest("Moon"), "LoadScenarioDataManifest:ManifestUnavailable");
        end

        function testAbsentFilesArePlannedOrRejected(testCase)
            % In an empty asset root, a dry run plans the download of every file. The functions that need the
            % files fail.
            objFixture = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            charAssetRoot = string(objFixture.Folder);
            strPlan = FetchScenarioData("Bennu", bDryRun=true, charAssetRootPath=charAssetRoot);
            testCase.verifyTrue(all([strPlan.strAssets.bWouldDownload]));
            testCase.verifyTrue(all(startsWith([strPlan.strAssets.charLocalPath], charAssetRoot)));
            testCase.verifyEmpty(setdiff(string({dir(charAssetRoot).name}), [".", ".."]));

            % A file that is there is not planned. An asset can be selected by name.
            mkdir(fileparts(strPlan.strAssets(2).charLocalPath));
            writelines("", strPlan.strAssets(2).charLocalPath);
            strPlan = FetchScenarioData("Bennu", bDryRun=true, charAssetRootPath=charAssetRoot, ...
                cellAssetIds={char(strPlan.strAssets(1).charAssetId), char(strPlan.strAssets(2).charAssetId)});
            testCase.verifyEqual([strPlan.strAssets.bWouldDownload], [true, false]);
            testCase.verifyError(@() FetchScenarioData("Bennu", bDryRun=true, cellAssetIds={'no_asset'}), ...
                "FetchScenarioData:UnknownAsset");

            strManifest = LoadScenarioDataManifest("Bennu");
            testCase.verifyError(@() ValidateScenarioDataManifest(strManifest, "Bennu", ...
                charAssetRootPath=charAssetRoot, bRequireLocalAssets=true), ...
                "ValidateScenarioDataManifest:MissingAsset");
            testCase.verifyError(@() ResolveTargetAssetBundle("Bennu", charAssetRootPath=charAssetRoot, ...
                bRequireFiles=true), "ResolveTargetAssetBundle:MissingAssetFile");
        end

        function testAssetBundlesOfTexturedBodies(testCase)
            % The profile of a body gives its maps in mesh texture coordinates. Apophis has no map.
            for charBody = ["Bennu", "Phobos", "Deimos", "Enceladus", "Mars", "Saturn"]
                objAssets = ResolveTargetAssetBundle(charBody, bRequireFiles=false);
                testCase.verifyEqual(objAssets.enumShapeInputUnits, EnumLengthUnits.km, charBody);
                testCase.verifyTrue(objAssets.bLoadMaterials, charBody);
                testCase.verifyEqual(objAssets.enumAlbedoMapping, EnumSurfaceMapMapping.MESH_UV, charBody);
                testCase.verifyTrue(ismember(objAssets.charAlbedoColorSpace, ["linear", "sRGB"]), charBody);
                testCase.verifyNotEmpty(objAssets.charAlbedoMapPaths, charBody);
            end
            testCase.verifyEmpty(ResolveTargetAssetBundle("Apophis", bRequireFiles=false).charAlbedoMapPaths);
            testCase.verifyError(@() ResolveTargetAssetBundle("Bennu", charAppearanceProfileId="none", ...
                bRequireFiles=false), "ResolveTargetAssetBundle:UnknownAppearanceProfile");
        end

        function testWriteSpectraQuerySceneRecordsProvenance(testCase)
            % The query scene must carry provenance, identity and a body instance, with manifest units and frame.
            charFixtureDir = tempname;
            mkdir(charFixtureDir);
            testCase.addTeardown(@() rmdir(charFixtureDir, 's'));
            charShapePath = fullfile(charFixtureDir, 'fixture.obj');
            writelines(["v 0 0 0", "v 1 0 0", "v 0 1 0", "f 1 2 3"], charShapePath);
            charScenePath = fullfile(charFixtureDir, 'scene.yml');

            objAssets = CTargetAssetBundle(charScenarioName="Fixture", charShapeAssetId="fixture_obj", ...
                charShapePath=charShapePath, charShapeFormat="OBJ", enumShapeInputUnits=EnumLengthUnits.km, ...
                charBodyFixedFrame="FIXTURE_FIXED");
            objAssets.writeSpectraQueryScene(charScenePath);
            strScene = yaml.loadFile(charScenePath);
            strAsset = strScene.assets{1};
            strInstance = strScene.instances{1};
            testCase.verifyEqual(string(strAsset.mesh_model_path), string(charShapePath));
            testCase.verifyEqual(string(strAsset.preparation.input_unit), "km");
            testCase.verifyEqual(string(strAsset.preparation.output_unit), "m");
            testCase.verifyEqual(string(strAsset.preparation.frame), "FIXTURE_FIXED");
            testCase.verifyTrue(strAsset.preparation.record_provenance);
            testCase.verifyEqual(string(strAsset.preparation.identity.asset_id), "fixture_obj");
            testCase.verifyEqual(string(strAsset.preparation.identity.geometry_revision), ...
                string(ComputeFileSha256(charShapePath)));
            testCase.verifyEqual(string(strInstance.asset_key), string(strAsset.key));
            testCase.verifyEqual(double(strInstance.body_instance_id), 1);

            % A manifest hash is the revision; a missing frame name is rejected.
            objHashed = CTargetAssetBundle(charScenarioName="Fixture", charShapeAssetId="fixture_obj", ...
                charShapePath=charShapePath, charShapeFormat="obj", enumShapeInputUnits=EnumLengthUnits.m, ...
                charBodyFixedFrame="FIXTURE_FIXED", charShapeSha256=repmat('a', 1, 64));
            objHashed.writeSpectraQueryScene(charScenePath);
            strScene = yaml.loadFile(charScenePath);
            testCase.verifyEqual(string(strScene.assets{1}.preparation.identity.geometry_revision), ...
                string(repmat('a', 1, 64)));
            objNoFrame = CTargetAssetBundle(charScenarioName="Fixture", charShapeAssetId="fixture_obj", ...
                charShapePath=charShapePath, charShapeFormat="obj", enumShapeInputUnits=EnumLengthUnits.m, ...
                charBodyFixedFrame="");
            testCase.verifyError(@() objNoFrame.writeSpectraQueryScene(charScenePath), ...
                'CTargetAssetBundle:QuerySceneFrame');
        end

        function testTrackedManifestsAgreeWithRegistry(testCase)
            % The registry points to every manifest in the data folder. Both give the same default shape, body
            % frame and metakernel. The Eros manifest does not list its metakernel.
            charDataRoot = fullfile(fileparts(fileparts(fileparts(fileparts(mfilename('fullpath'))))), 'data');
            strFiles = dir(fullfile(charDataRoot, 'scenarios', '*', 'manifest.json'));
            charManifests = strings(1, 0);
            for charScenarioName = CScenarioRegistry.ListSupportedScenarios()
                strSpec = CScenarioRegistry.GetScenarioSpec(charScenarioName);
                if strlength(string(strSpec.charDataManifestRelativePath)) == 0
                    continue
                end
                charManifests(end + 1) = fullfile(charDataRoot, strSpec.charDataManifestRelativePath); %#ok<AGROW>

                % The load checks the ID and the path of the default shape against the registry
                strManifest = LoadScenarioDataManifest(charScenarioName, charDataRootPath=charDataRoot);
                strAssets = NormalizeManifestStructArray(strManifest.assets);
                strShape = strAssets(string({strAssets.asset_id}) == string(strManifest.default_shape_asset_id));
                [~, ~, charExtension] = fileparts(string(strShape.local_path));
                charFormat = string(strShape.content_format);
                testCase.verifyEqual(charFormat, string(strSpec.charShapeSourceType), charScenarioName);
                testCase.verifyEqual(charExtension == ".obj", charFormat == "obj", charScenarioName);
                testCase.verifyEqual(string(strShape.body_fixed_frame), string(strSpec.charTargetFixedFrame), ...
                    charScenarioName);

                charMetaKernel = string(strSpec.charDefaultSpiceMetaKernelRelativePath);
                if strlength(charMetaKernel) > 0 && string(charScenarioName) ~= "Eros"
                    testCase.verifyTrue(ismember(charMetaKernel, string({strAssets.local_path})), charScenarioName);
                end
            end
            testCase.verifyEqual(sort(charManifests), sort(string(fullfile({strFiles.folder}, {strFiles.name}))));
        end
    end

    methods (Static, Access = private)
        function strManifest = buildValidManifest_()
            strAsset = struct( ...
                "asset_id", "naif_eros_dsk_q64", ...
                "asset_type", "shape", ...
                "local_path", "assets/bodies/eros/shape/near-a-msi-5-erosshape-v1_0_64q.bds", ...
                "source_url", "https://naif.jpl.nasa.gov/pub/naif/generic_kernels/dsk/asteroids/eros/near-a-msi-5-erosshape-v1_0_64q.cmt", ...
                "download_url", "", ...
                "sha256", "", ...
                "size_gb", 0.005, ...
                "fidelity", "loadable_fast_fallback", ...
                "required_for_shape_runnable", true, ...
                "content_format", "dsk", ...
                "input_units", "km", ...
                "body_fixed_frame", "IAU_EROS", ...
                "load_materials", false);
            strManifest = struct( ...
                "schema_version", 2, ...
                "scenario_name", "Eros", ...
                "canonical_name", "Eros", ...
                "aliases", {{"433 Eros", "(433) Eros", "Eros"}}, ...
                "confidence", "high", ...
                "tags", {{"shape_runnable"}}, ...
                "default_shape_asset_id", "naif_eros_dsk_q64", ...
                "assets", strAsset);
        end
    end
end
