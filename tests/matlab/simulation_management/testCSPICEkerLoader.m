classdef testCSPICEkerLoader < matlab.unittest.TestCase
    %% DESCRIPTION
    % Verify registry-owned scenario routing performed by CSPICEkerLoader
    % without depending on external kernel repositories or initializer scripts.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 03-08-2026  Pietro Califano, Codex     Add SimulationGears-owned Apophis metakernel coverage.
    % 14-11-2026  Pietro Califano, Claude Opus 5.5  Route Didymos and Dimorphos to the asset root; check the
    %                                             installed Hera kernels against Kepler's third law.
    % -------------------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % CSPICEkerLoader, MICE
    % -------------------------------------------------------------------------------------------------------------

    methods (Test)
        function testErosUsesIsolatedExternalAssetRoot(testCase)
            % The existing registry route needs no production asset replacement or legacy scenario switch.
            testCase.assumeNotEmpty(which('cspice_furnsh'), 'MICE is required.');
            testCase.addTeardown(@cspice_kclear);
            objFixture = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            charMetaFolder = fullfile(objFixture.Folder, 'assets', 'bodies', 'eros', 'spice', 'mk');
            mkdir(charMetaFolder);
            testCSPICEkerLoader.WriteMinimalMetaKernel_(fullfile(charMetaFolder, 'metakernel.mk'));
            charOriginalAssetRoot = getenv('SPECTRA_RT_RENDERING_DATA');
            testCase.addTeardown(@setenv, 'SPECTRA_RT_RENDERING_DATA', charOriginalAssetRoot);
            setenv('SPECTRA_RT_RENDERING_DATA', objFixture.Folder);
            objLoader = CSPICEkerLoader(fullfile(objFixture.Folder, 'absent_legacy_root'), ...
                EnumScenarioName.Eros, false); %#ok<NASGU>
            testCase.verifyGreaterThanOrEqual(cspice_ktotal('META'), int32(1));
            cspice_kclear();
        end

        function testPlanetaryBodiesUseExternalAssetRoot(testCase)
            % Moons, planets and the Didymos system take their metakernels from the shared asset
            % root, like Eros. Didymos used the legacy Milani_KERNELS folder before 14 Nov 2026.
            testCase.assumeNotEmpty(which('cspice_furnsh'), 'MICE is required.');
            testCase.addTeardown(@cspice_kclear);
            objFixture = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            charOriginalAssetRoot = getenv('SPECTRA_RT_RENDERING_DATA');
            testCase.addTeardown(@setenv, 'SPECTRA_RT_RENDERING_DATA', charOriginalAssetRoot);
            setenv('SPECTRA_RT_RENDERING_DATA', objFixture.Folder);
            for charBody = ["Phobos", "Deimos", "Enceladus", "Mars", "Saturn", "Didymos", "Dimorphos"]
                charMetaFolder = fullfile(objFixture.Folder, 'assets', 'bodies', char(lower(charBody)), 'spice', 'mk');
                mkdir(charMetaFolder);
                testCSPICEkerLoader.WriteMinimalMetaKernel_(fullfile(charMetaFolder, 'metakernel.mk'));
                objLoader = CSPICEkerLoader(fullfile(objFixture.Folder, 'absent_legacy_root'), ...
                    EnumScenarioName.(charBody), false); %#ok<NASGU>
                testCase.verifyGreaterThanOrEqual(cspice_ktotal('META'), int32(1), charBody);
                cspice_kclear();
            end
        end

        function testInstalledHeraKernelsMatchRegistryMasses(testCase)
            % Kepler's third law with the registry GMs must give the Dimorphos orbit radius of the
            % installed Hera kernels; DIMORPHOS_FIXED +X points to Didymos by its FK definition.
            testCase.assumeNotEmpty(which('cspice_furnsh'), 'MICE is required.');
            charMetaKernel = ResolveScenarioAssetPath( ...
                CScenarioRegistry.GetScenarioSpec("Dimorphos").charDefaultSpiceMetaKernelRelativePath);
            testCase.assumeTrue(isfile(charMetaKernel), 'Hera kernels are not installed in the asset root.');
            testCase.addTeardown(@cspice_kclear);
            objLoader = CSPICEkerLoader("", EnumScenarioName.Dimorphos, false); %#ok<NASGU>

            % Two epochs 4 h apart inside the flp_000007 window (2026-07-01 to 2027-07-01); the
            % orbit is circular and 4 h is about 2.2 rad of the 11.4 h period.
            dEpochs = cspice_str2et('2027-01-15 00:00:00 TDB') + [0, 4 * 3600];
            dRelPos_km = cspice_spkpos('DIMORPHOS', dEpochs, 'J2000', 'NONE', 'DIDYMOS');
            dRadius_km = vecnorm(dRelPos_km, 2, 1);
            dAngle_rad = atan2(norm(cross(dRelPos_km(:, 1), dRelPos_km(:, 2))), dRelPos_km(:, 1)' * dRelPos_km(:, 2));
            dMeanMotion_rads = dAngle_rad / (dEpochs(2) - dEpochs(1));

            dSystemGM_km3s2 = CScenarioRegistry.GetScenarioSpec("Didymos", charLengthUnits="km").dGravParam + ...
                CScenarioRegistry.GetScenarioSpec("Dimorphos", charLengthUnits="km").dGravParam;
            dKeplerRadius_km = (dSystemGM_km3s2 / dMeanMotion_rads^2)^(1/3);
            testCase.verifyEqual(mean(dRadius_km), dKeplerRadius_km, RelTol=0.01);

            dDCM_FixedFromJ2000 = cspice_pxform('J2000', 'DIMORPHOS_FIXED', dEpochs(1));
            testCase.verifyEqual(dDCM_FixedFromJ2000 * (-dRelPos_km(:, 1) / dRadius_km(1)), [1; 0; 0], AbsTol=1e-9);
            cspice_kclear();
        end

        function testApophisUsesRegistryOwnedDataRoot(testCase)
            % A temporary minimal metakernel isolates registry routing from the
            % contents of the production Apophis kernel pack.
            testCase.assumeNotEmpty(which('cspice_furnsh'), ...
                'MICE is required for CSPICEkerLoader tests.');
            testCase.addTeardown(@cspice_kclear);
            objFixture = testCase.applyFixture( ...
                matlab.unittest.fixtures.TemporaryFolderFixture);
            charDataRoot = fullfile(objFixture.Folder, 'simgears_data');
            charMetaKernelFolder = fullfile(charDataRoot, 'scenarios', ...
                'Apophis', 'assets', 'spice', 'mk');
            mkdir(charMetaKernelFolder);
            testCSPICEkerLoader.WriteMinimalMetaKernel_( ...
                fullfile(charMetaKernelFolder, 'metakernel.mk'));

            % Preserve the process environment while proving that the
            % SimulationGears data root removes any requirement for a legacy
            % kernel root to exist for a registry-owned scenario.
            charOriginalDataRoot = getenv('SIMGEARS_DATA_ROOT');
            testCase.addTeardown(@setenv, 'SIMGEARS_DATA_ROOT', ...
                charOriginalDataRoot);
            setenv('SIMGEARS_DATA_ROOT', charDataRoot);
            charLegacyKernelRoot = fullfile(objFixture.Folder, ...
                'legacy_kernel_root');

            objLoader = CSPICEkerLoader(charLegacyKernelRoot, ...
                EnumScenarioName.Apophis, false); %#ok<NASGU>
            testCase.verifyGreaterThanOrEqual(cspice_ktotal('META'), int32(1));
            cspice_kclear();
        end
    end

    methods (Static, Access = private)
        function WriteMinimalMetaKernel_(charMetaKernelPath)
            %% SIGNATURE
            % WriteMinimalMetaKernel_(charMetaKernelPath)
            % -------------------------------------------------------------------------------------------------------------
            %% DESCRIPTION
            % Write a minimal SPICE metakernel and one referenced text kernel
            % used by routing tests.
            % -------------------------------------------------------------------------------------------------------------
            %% INPUT
            % charMetaKernelPath    Destination path for the temporary metakernel.
            % -------------------------------------------------------------------------------------------------------------
            %% OUTPUT
            % [-]
            % -------------------------------------------------------------------------------------------------------------
            %% CHANGELOG
            % 03-08-2026  Pietro Califano, Codex     First implementation.
            % -------------------------------------------------------------------------------------------------------------
            %% DEPENDENCIES
            % fopen, onCleanup
            % -------------------------------------------------------------------------------------------------------------

            arguments (Input)
                charMetaKernelPath (1,:) char
            end

            i32MetaKernelFileId = fopen(charMetaKernelPath, 'w');
            assert(i32MetaKernelFileId ~= -1, ...
                'Unable to create temporary SPICE metakernel fixture.');
            objMetaKernelCleanup = onCleanup( ...
                @() fclose(i32MetaKernelFileId));
            fprintf(i32MetaKernelFileId, [ ...
                'KPL/MK\n\n', ...
                '\\begindata\n\n', ...
                'KERNELS_TO_LOAD = ( ''fixture.tpc'' )\n\n', ...
                '\\begintext\n']);

            charTextKernelPath = fullfile( ...
                fileparts(charMetaKernelPath), 'fixture.tpc');
            i32TextKernelFileId = fopen(charTextKernelPath, 'w');
            assert(i32TextKernelFileId ~= -1, ...
                'Unable to create temporary SPICE text-kernel fixture.');
            objTextKernelCleanup = onCleanup( ...
                @() fclose(i32TextKernelFileId));
            fprintf(i32TextKernelFileId, [ ...
                'KPL/PCK\n\n', ...
                '\\begindata\n\n', ...
                'BODY999_RADII = ( 1.0 1.0 1.0 )\n\n', ...
                '\\begintext\n']);
        end
    end
end
