classdef testScenarioDataManifests < matlab.unittest.TestCase
    % Verify tracked manifest metadata and shared external asset resolution. The assertions on
    % registry paths and tags are contract checks: the registry exists to return those values.
    %
    % 21-09-2026  Pietro Califano, Codex gpt-5.6  Cover shared truth-render assets.

    methods (Test)
        function testResolveDataRootDefaultsToSimGearsData(testCase)
            charDataRoot = ResolveSimGearsDataRoot();

            % A linked worktree is a valid owner; its basename need not match
            % the primary checkout. Explicit environment overrides still win.
            charExpectedRoot = string(getenv("SIMGEARS_DATA_ROOT"));
            if strlength(charExpectedRoot) == 0
                charExpectedRoot = fullfile(fileparts(fileparts(fileparts( ...
                    which('ResolveSimGearsDataRoot')))), 'data');
            end
            testCase.verifyEqual(string(charDataRoot), string(charExpectedRoot));
            testCase.verifyTrue(isfolder(charDataRoot));
        end

        function testLoadTrackedScenarioManifest(testCase)
            strManifest = LoadScenarioDataManifest("Eros");

            testCase.verifyEqual(string(strManifest.scenario_name), "Eros");
            testCase.verifyEqual(string(strManifest.default_shape_asset_id), "naif_eros_dsk_q64");
            testCase.verifyTrue(numel(strManifest.assets) >= 2);
        end

        function testManifestValidationFailsOnScenarioMismatch(testCase)
            strManifest = testScenarioDataManifests.buildValidManifest_();
            strManifest.scenario_name = "Moon";

            testCase.verifyError(@() ValidateScenarioDataManifest(strManifest, "Eros"), ...
                "ValidateScenarioDataManifest:ScenarioMismatch");
        end

        function testManifestValidationFailsOnMissingDefaultShape(testCase)
            strManifest = testScenarioDataManifests.buildValidManifest_();
            strManifest.assets.asset_id = "missing";

            testCase.verifyError(@() ValidateScenarioDataManifest(strManifest, "Eros"), ...
                "ValidateScenarioDataManifest:MissingDefaultShape");
        end

        function testManifestValidationFailsOnRegistryDefaultMismatch(testCase)
            strManifest = testScenarioDataManifests.buildValidManifest_();
            strManifest.default_shape_asset_id = "gaskell_eros_shape_v1_1";

            testCase.verifyError(@() ValidateScenarioDataManifest(strManifest, "Eros"), ...
                "ValidateScenarioDataManifest:DefaultShapeMismatch");
        end

        function testManifestValidationFailsWhenRunnableDefaultIsNotRequired(testCase)
            strManifest = testScenarioDataManifests.buildValidManifest_();
            strManifest.assets.required_for_shape_runnable = false;

            testCase.verifyError(@() ValidateScenarioDataManifest(strManifest, "Eros"), ...
                "ValidateScenarioDataManifest:DefaultShapeNotRunnable");
        end

        function testManifestValidationFailsOnRegistryDefaultPathMismatch(testCase)
            strManifest = testScenarioDataManifests.buildValidManifest_();
            strManifest.assets.local_path = "scenarios/Eros/assets/shape/other.bds";

            testCase.verifyError(@() ValidateScenarioDataManifest(strManifest, "Eros"), ...
                "ValidateScenarioDataManifest:DefaultShapePathMismatch");
        end

        function testManifestValidationChecksLocalShapeAssetWhenRequested(testCase)
            fixture = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            strManifest = testScenarioDataManifests.buildValidManifest_();

            testCase.verifyError(@() ValidateScenarioDataManifest(strManifest, "Eros", ...
                charAssetRootPath=string(fixture.Folder), bRequireLocalAssets=true), ...
                "ValidateScenarioDataManifest:MissingAsset");
        end

        function testResolveDetailedTargetAssetBundles(testCase)
            charAssetRoot = testScenarioDataManifests.assetRoot_();

            objApophisAssets = ResolveTargetAssetBundle("Apophis", ...
                charAssetRootPath=charAssetRoot);
            objBennuAssets = ResolveTargetAssetBundle("Bennu", ...
                charAssetRootPath=charAssetRoot);

            testCase.verifyEqual(objApophisAssets.charShapeFormat, "obj");
            testCase.verifyEqual(objApophisAssets.enumShapeInputUnits, EnumLengthUnits.km);
            testCase.verifyTrue(isfile(objApophisAssets.charShapePath));
            testCase.verifyEqual(objBennuAssets.charShapeFormat, "obj");
            testCase.verifyTrue(objBennuAssets.bLoadMaterials);
            testCase.verifyEqual(objBennuAssets.enumAlbedoMapping, ...
                EnumSurfaceMapMapping.MESH_UV);
            testCase.verifyTrue(all(isfile(objBennuAssets.charAlbedoMapPaths)));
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

        function testResolvePlanetaryBodyAssetBundles(testCase)
            % Check the manifest contract only; installed files are checked by the fetcher.
            for charBody = ["Phobos", "Deimos", "Enceladus", "Mars", "Saturn"]
                objAssets = ResolveTargetAssetBundle(charBody, bRequireFiles=false);

                testCase.verifyEqual(objAssets.charShapeFormat, "obj", charBody);
                testCase.verifyEqual(objAssets.enumShapeInputUnits, EnumLengthUnits.km, charBody);
                testCase.verifyTrue(objAssets.bLoadMaterials, charBody);
                testCase.verifyEqual(objAssets.enumAlbedoMapping, EnumSurfaceMapMapping.MESH_UV, charBody);
                testCase.verifyEqual(objAssets.charAlbedoColorSpace, "linear", charBody);
                testCase.verifyNotEmpty(objAssets.charAlbedoMapPaths, charBody);
                testCase.verifyEqual(strlength(objAssets.charShapeSha256), strlength(repmat('0', 1, 64)), charBody);
            end
        end

        function testFetchScenarioDataDryRunReturnsPlannedAssets(testCase)
            strPlan = FetchScenarioData("Eros", bDryRun=true);

            testCase.verifyEqual(string(strPlan.charScenarioName), "Eros");
            testCase.verifyGreaterThanOrEqual(numel(strPlan.strAssets), 2);
            testCase.verifyTrue(all([strPlan.strAssets.bWouldDownload] | [strPlan.strAssets.bExists]));
        end

        function testAllManifestBackedScenariosHaveAlignedDefaults(testCase)
            % Validate this checkout's tracked payload, even when the process
            % has an external data-root override for another experiment.
            charOwnedDataRoot = fullfile(fileparts(fileparts(fileparts( ...
                fileparts(mfilename('fullpath'))))), 'data');
            cellExpectedManifestBacked = ["Apophis", "ApophisElongated", "Itokawa", "Bennu", ...
                "Didymos", "Eros", "Arrokoth", "Comet67P", "Toutatis", ...
                "Phobos", "Deimos", "Enceladus", "Mars", "Saturn", "Dimorphos"];
            cellManifestBacked = strings(1, 0);

            for charScenarioName = CScenarioRegistry.ListSupportedScenarios()
                strSpec = CScenarioRegistry.GetScenarioSpec(charScenarioName);
                if strlength(string(strSpec.charDataManifestRelativePath)) == 0
                    continue
                end

                cellManifestBacked(end + 1) = string(strSpec.charCanonicalName); %#ok<AGROW>
                strManifest = LoadScenarioDataManifest(strSpec.enumScenarioName, ...
                    charDataRootPath=charOwnedDataRoot);
                testCase.verifyEqual(string(strManifest.default_shape_asset_id), ...
                    string(strSpec.charDefaultShapeAssetId), string(strSpec.charCanonicalName));

                strAssets = NormalizeManifestStructArray(strManifest.assets);
                strAssetIds = string({strAssets.asset_id});
                idxDefaultShape = find(strAssetIds == string(strManifest.default_shape_asset_id), 1);
                testCase.verifyNotEmpty(idxDefaultShape, string(strSpec.charCanonicalName));
                testCase.verifyEqual(string(strAssets(idxDefaultShape).local_path), ...
                    string(strSpec.charDefaultShapeRelativePath), string(strSpec.charCanonicalName));

                if any(strcmp(string(strManifest.tags), "shape_runnable"))
                    testCase.verifyTrue(logical(strAssets(idxDefaultShape).required_for_shape_runnable), ...
                        string(strSpec.charCanonicalName));
                end
            end

            testCase.verifyEqual(sort(cellManifestBacked), sort(cellExpectedManifestBacked));
        end

        function testRegisteredSpiceMetaKernelIsDeclaredByManifest(testCase)
            for charScenarioName = ["Apophis", "Didymos", "Dimorphos"]
                strSpec = CScenarioRegistry.GetScenarioSpec(charScenarioName);
                strManifest = LoadScenarioDataManifest(charScenarioName);
                strAssets = NormalizeManifestStructArray(strManifest.assets);
                cellAssetPaths = string({strAssets.local_path});

                testCase.verifyTrue(any(cellAssetPaths == ...
                    string(strSpec.charDefaultSpiceMetaKernelRelativePath)), charScenarioName);
            end
        end

        function testManifestBackedDefaultShapePathsMatchLoaderContracts(testCase)
            for charScenarioName = CScenarioRegistry.ListSupportedScenarios()
                strSpec = CScenarioRegistry.GetScenarioSpec(charScenarioName);
                if strlength(string(strSpec.charDataManifestRelativePath)) == 0
                    continue
                end

                [~, ~, charExtension] = fileparts(string(strSpec.charDefaultShapeRelativePath));
                switch string(strSpec.charShapeSourceType)
                    case "dsk"
                        testCase.verifyTrue(any(strcmpi(string(charExtension), [".bds", ".dsk"])), ...
                            string(strSpec.charCanonicalName));
                    case "obj"
                        testCase.verifyEqual(lower(string(charExtension)), ".obj", ...
                            string(strSpec.charCanonicalName));
                    otherwise
                        testCase.verifyFail("Unsupported loader contract for " + string(strSpec.charCanonicalName));
                end
            end
        end

        function testLegacyMetadataScenariosAreNotManifestBacked(testCase)
            for charScenarioName = ["Moon", "Ceres", "Earth", "FromShape", "NotDefined"]
                strSpec = CScenarioRegistry.GetScenarioSpec(charScenarioName);
                testCase.verifyEqual(strlength(string(strSpec.charDataManifestRelativePath)), 0, charScenarioName);
                testCase.verifyEmpty(string(strSpec.cellTags), charScenarioName);
            end

            testCase.verifyError(@() LoadScenarioDataManifest("Moon"), ...
                "LoadScenarioDataManifest:ManifestUnavailable");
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


        function charAssetRoot = assetRoot_()
            charAssetRoot = ResolveSimulationRenderingAssetsRoot();
        end
    end
end
