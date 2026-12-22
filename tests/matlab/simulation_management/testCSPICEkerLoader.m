classdef testCSPICEkerLoader < matlab.unittest.TestCase
    %% DESCRIPTION
    % Verify registry-owned scenario routing performed by CSPICEkerLoader
    % without depending on external kernel repositories or initializer scripts.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 03-08-2026  Pietro Califano, Codex     Add SimulationGears-owned Apophis metakernel coverage.
    % 14-11-2026  Pietro Califano, Claude Opus 5.5  Route Didymos and Dimorphos to the asset root; check the
    %                                             installed Hera kernels against Kepler's third law.
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Merge the routing cases; check which file was loaded,
    %                                             the given folder and the errors.
    % -------------------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % CSPICEkerLoader, MICE
    % -------------------------------------------------------------------------------------------------------------

    methods (Test)
        function testBodiesLoadTheirOwnMetaKernel(testCase)
            % Each body loads the metakernel in its folder under the asset root and drops the previous
            % kernels. The working folder stays, and the folder of the first argument is not used.
            testCase.assumeNotEmpty(which('cspice_furnsh'), 'Needs the MICE toolbox on the path.');
            testCase.addTeardown(@cspice_kclear);
            objFixture = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            charOriginalAssetRoot = getenv('SPECTRA_RT_RENDERING_DATA');
            testCase.addTeardown(@setenv, 'SPECTRA_RT_RENDERING_DATA', charOriginalAssetRoot);
            setenv('SPECTRA_RT_RENDERING_DATA', objFixture.Folder);
            charFolder = pwd;

            charBodies = ["Apophis", "Eros", "Phobos", "Deimos", "Enceladus", "Mars", "Saturn", "Didymos", "Dimorphos"];
            for dBody = 1:numel(charBodies)
                testCSPICEkerLoader.WriteMinimalMetaKernel_(fullfile(objFixture.Folder, 'assets', 'bodies', ...
                    lower(charBodies(dBody)), 'spice', 'mk'), dBody);
            end
            for dBody = 1:numel(charBodies)
                CSPICEkerLoader(fullfile(objFixture.Folder, 'absent'), charBodies(dBody), false);
                testCase.verifyEqual(cspice_ktotal('ALL'), 2, charBodies(dBody));
                testCase.verifyEqual(cspice_bodvcd(999, 'RADII', 3), [dBody; dBody; dBody], charBodies(dBody));
            end
            testCase.verifyEqual(pwd, charFolder);

            delete(fullfile(objFixture.Folder, 'assets', 'bodies', 'eros', 'spice', 'mk', 'metakernel.mk'));
            testCase.verifyError(@() CSPICEkerLoader("", "Eros", false), 'CSPICEkerLoader:MissingMetaKernel');
        end

        function testOtherBodiesUseTheGivenFolder(testCase)
            % Itokawa has no registered metakernel. Its kernels and the common ones come from the folder of the
            % first argument, by default from its subfolder Itokawa. A body without a kernel folder is rejected.
            testCase.assumeNotEmpty(which('cspice_furnsh'), 'Needs the MICE toolbox on the path.');
            testCase.addTeardown(@cspice_kclear);
            objFixture = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            testCSPICEkerLoader.WriteMinimalMetaKernel_(fullfile(objFixture.Folder, 'my_target', 'mk'), 5);
            CSPICEkerLoader(objFixture.Folder, "Itokawa", false, "my_target");
            testCase.verifyEqual(cspice_bodvcd(999, 'RADII', 3), [5; 5; 5]);

            testCSPICEkerLoader.WriteMinimalMetaKernel_(fullfile(objFixture.Folder, 'common'), 6);
            movefile(fullfile(objFixture.Folder, 'common', 'metakernel.mk'), ...
                fullfile(objFixture.Folder, 'common', 'mkcommon.mk'));
            testCSPICEkerLoader.WriteMinimalMetaKernel_(fullfile(objFixture.Folder, 'Itokawa', 'mk'), 7);
            CSPICEkerLoader(objFixture.Folder, "Itokawa", true);
            testCase.verifyEqual(cspice_ktotal('ALL'), 4);
            testCase.verifyError(@() CSPICEkerLoader(objFixture.Folder, "Toutatis", false), ...
                'CSPICEkerLoader:UnsupportedLegacyScenario');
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
    end

    methods (Static, Access = private)
        function WriteMinimalMetaKernel_(charFolder, dRadius_km)
            % Write a metakernel that loads one text kernel with the radii of body 999.
            mkdir(charFolder);
            writelines(["KPL/MK", "\begindata", "KERNELS_TO_LOAD = ( 'fixture.tpc' )", "\begintext"], ...
                fullfile(charFolder, 'metakernel.mk'));
            writelines(["KPL/PCK", "\begindata", "BODY999_RADII = ( " + join(string([1, 1, 1] * dRadius_km)) + " )", ...
                "\begintext"], fullfile(charFolder, 'fixture.tpc'));
        end
    end
end
