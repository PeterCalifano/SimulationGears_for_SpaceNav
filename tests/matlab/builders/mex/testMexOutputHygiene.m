classdef testMexOutputHygiene < matlab.unittest.TestCase
    %% DESCRIPTION
    % Check where the MEX builders put their output and the guard against MEX files in the repository root.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Move the path checks to testSetupSimGears and merge the
    %                                              others.
    % -------------------------------------------------------------------------------------------------------------

    methods (Test)
        function testResolverCreatesOutputFolder(testCase)
            % The default is matlab/mex plus the given subfolders; an explicit folder is kept. A missing folder
            % is created.
            charMexRoot = fullfile(fileparts(which('SetupSimGears')), 'mex');
            [~, charName] = fileparts(tempname);
            charDefaultDir = fullfile(charMexRoot, 'simulation_models', charName);
            testCase.addTeardown(@() rmdir(charDefaultDir));
            testCase.verifyEqual(char(ResolveMexBuildDirectory('', 'simulation_models', charName)), charDefaultDir);
            testCase.verifyTrue(isfolder(charDefaultDir));

            objFolder = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            charExplicitDir = fullfile(objFolder.Folder, 'explicit');
            testCase.verifyEqual(char(ResolveMexBuildDirectory(charExplicitDir, 'simulation_models')), ...
                charExplicitDir);
            testCase.verifyTrue(isfolder(charExplicitDir));
        end

        function testGuardRejectsMexFileInRoot(testCase)
            % A MEX file in a subfolder is allowed, one in the root folder is not.
            objFolder = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            mkdir(fullfile(objFolder.Folder, 'mex'));
            writelines("placeholder", fullfile(objFolder.Folder, 'mex', 'generated_target.mexa64'));
            testCase.verifyWarningFree(@() AssertNoRootMexArtifacts(objFolder.Folder));
            writelines("placeholder", fullfile(objFolder.Folder, 'generated_target.mexa64'));
            testCase.verifyError(@() AssertNoRootMexArtifacts(objFolder.Folder), ...
                'AssertNoRootMexArtifacts:RootMexArtifactsFound');
        end
    end
end
