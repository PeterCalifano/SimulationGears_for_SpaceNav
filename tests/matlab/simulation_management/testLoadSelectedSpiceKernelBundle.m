classdef testLoadSelectedSpiceKernelBundle < matlab.unittest.TestCase
    %% DESCRIPTION
    % Load a small kernel bundle from a temporary asset root and check which kernels are in the SPICE pool after
    % success and after each error. One case loads the installed bundle of the tracked manifest.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 27-09-2026  Pietro Califano, Codex gpt-6  Add selected-bundle integrity tests.
    % 29-09-2026  Pietro Califano     Strengthen caller-pool and folder preservation checks.
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Use a generated bundle, so that the checks run without the
    %                                                 installed assets.
    % -------------------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % LoadSelectedSpiceKernelBundle, LoadScenarioDataManifest, ComputeFileSha256, MICE.
    % -------------------------------------------------------------------------------------------------------------

    properties
        charRoot (1,1) string   % Data root and asset root of the generated bundle
        strManifest struct      % Its manifest: one metakernel, one text kernel and one trajectory
    end

    methods (TestMethodSetup)
        function writeBundle(self)
            % Write the kernels and a copy of the tracked Apophis manifest that lists them.
            self.assumeNotEmpty(which('cspice_furnsh'), 'Needs the MICE toolbox on the path.');
            objFixture = self.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            self.charRoot = objFixture.Folder;
            self.addTeardown(@cspice_kclear);
            cspice_kclear();

            writelines(["KPL/MK", "\begindata", "KERNELS_TO_LOAD = ( 'radii.tpc' )", "\begintext"], ...
                fullfile(self.charRoot, 'bundle.mk'));
            WriteTextKernel_(fullfile(self.charRoot, 'radii.tpc'), "BODY999_RADII = ( 1 2 3 )");
            i32Handle = cspice_spkopn(char(fullfile(self.charRoot, 'path.bsp')), 'test', int32(0));
            cspice_spkw09(i32Handle, int32(-100001), int32(0), 'J2000', 0, 10, 'test', int32(1), ...
                [1, 1; zeros(5, 2)], [0; 10]);
            cspice_spkcls(i32Handle);

            self.strManifest = LoadScenarioDataManifest('Apophis');
            self.strManifest.kernel_bundles = struct('bundle_id', 'test_bundle', ...
                'trajectory_asset_id', 'test_path', 'source_repository_path', '', ...
                'meta_kernel', self.createAsset('bundle.mk'), 'loaded_kernels', self.createAsset('radii.tpc'));
            self.strManifest.external_trajectories = self.createAsset('path.bsp');
            self.strManifest.external_trajectories.asset_id = 'test_path';
            self.writeManifest(self.strManifest);
        end
    end

    methods (Test)
        function testDigestOfPublishedVector(self)
            % FIPS 180-2, appendix B.1: SHA-256 of "abc"
            charFile = fullfile(self.charRoot, 'abc.txt');
            dFileId = fopen(charFile, 'w');
            fprintf(dFileId, 'abc');
            fclose(dFileId);
            self.verifyEqual(ComputeFileSha256(charFile), ...
                'ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad');
        end

        function testBundleReplacesThePool(self)
            % The bundle replaces a kernel of the caller. A relative asset root starts at the working folder.
            objFixture = self.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            charCallerKernel = fullfile(objFixture.Folder, 'caller.tpc');
            WriteTextKernel_(charCallerKernel, "BODY998_RADII = ( 4 5 6 )");
            cspice_furnsh(charCallerKernel);
            [charParent, charName] = fileparts(self.charRoot);
            self.applyFixture(matlab.unittest.fixtures.CurrentFolderFixture(charParent));
            charFolder = pwd;

            strBundle = LoadSelectedSpiceKernelBundle('Apophis', 'test_bundle', ...
                charDataRootPath=self.charRoot, charAssetRootPath=charName);

            self.verifyEqual(pwd, charFolder);
            self.verifyEqual(strBundle.ui32LoadedKernelCount, uint32(3));
            self.verifyEqual(cspice_ktotal('ALL'), 3);
            self.verifyEqual(cspice_bodvcd(999, 'RADII', 3), [1; 2; 3]);
            self.verifyFalse(cspice_bodfnd(998, 'RADII'));
            self.verifyEqual(strBundle.charTrajectoryFile, char(java.io.File( ...
                fullfile(self.charRoot, 'path.bsp')).getCanonicalPath()));
        end

        function testRejectedFileKeepsThePool(self)
            % Every file is checked before the pool is cleared, so the kernels of the caller stay loaded.
            cspice_furnsh(char(fullfile(self.charRoot, 'radii.tpc')));
            WriteTextKernel_(fullfile(self.charRoot, 'radii.tpc'), "BODY999_RADII = ( 1 2 4 )");
            self.verifyLoadError('HashMismatch', 1);
            delete(fullfile(self.charRoot, 'radii.tpc'));
            self.verifyLoadError('MissingAsset', 1);
            strChanged = self.strManifest;
            strChanged.kernel_bundles.trajectory_asset_id = 'other_path';
            self.writeManifest(strChanged);
            self.verifyLoadError('UnknownTrajectory', 1);
        end

        function testOtherLoadedFilesClearThePool(self)
            % The metakernel loads one kernel more than the manifest lists, or a different one.
            strChanged = self.strManifest;
            WriteTextKernel_(fullfile(self.charRoot, 'other.tpc'), "BODY997_RADII = ( 7 8 9 )");
            strChanged.kernel_bundles.loaded_kernels = [self.createAsset('radii.tpc'), self.createAsset('other.tpc')];
            self.writeManifest(strChanged);
            self.verifyLoadError('UnexpectedKernelCount', 0);
            strChanged.kernel_bundles.loaded_kernels = self.createAsset('other.tpc');
            self.writeManifest(strChanged);
            self.verifyLoadError('LoadedKernelMismatch', 0);
        end

        function testInstalledBundleLoads(self)
            % The files of the tracked bundle match their digests and load without the default ephemeris.
            strBundles = LoadScenarioDataManifest('Apophis').kernel_bundles;
            charMetaKernel = ResolveScenarioAssetPath(strBundles(1).meta_kernel.local_path);
            self.assumeTrue(isfile(charMetaKernel), "Needs the installed kernel bundle: " + charMetaKernel);
            strBundle = LoadSelectedSpiceKernelBundle('Apophis', strBundles(1).bundle_id);
            self.verifyEqual(strBundle.ui32LoadedKernelCount, uint32(numel(strBundles(1).loaded_kernels) + 2));
            for dKernel = 1:cspice_ktotal('SPK')
                self.verifyFalse(endsWith(cspice_kdata(dKernel, 'SPK'), '/spk/apophis.bsp'));
            end
        end
    end

    methods (Access = private)
        function strAsset = createAsset(self, charName)
            % Manifest entry of a file in the asset root, with its digest.
            charDigest = ComputeFileSha256(char(fullfile(self.charRoot, charName)));
            strAsset = struct('local_path', charName, 'sha256', charDigest);
        end

        function writeManifest(self, strManifest)
            charFolder = fullfile(self.charRoot, 'scenarios', 'Apophis');
            if ~isfolder(charFolder)
                mkdir(charFolder);
            end
            writelines(jsonencode(strManifest), fullfile(charFolder, 'manifest.json'));
        end

        function verifyLoadError(self, charError, dExpectedKernels)
            % The load fails with the error, keeps the working folder and leaves the given number of kernels.
            charFolder = pwd;
            self.verifyError(@() LoadSelectedSpiceKernelBundle('Apophis', 'test_bundle', ...
                charDataRootPath=self.charRoot, charAssetRootPath=self.charRoot), ...
                ['LoadSelectedSpiceKernelBundle:', charError]);
            self.verifyEqual(pwd, charFolder);
            self.verifyEqual(cspice_ktotal('ALL'), dExpectedKernels, charError);
        end
    end
end

function WriteTextKernel_(charPath, charAssignment)
writelines(["KPL/PCK", "\begindata", charAssignment, "\begintext"], charPath);
end
