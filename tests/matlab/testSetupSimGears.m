function objTests = testSetupSimGears()
%% SIGNATURE
% objTests = testSetupSimGears()
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Verify the opt-in external directories of SetupSimGears: set variables add the expected folders at
% the expected end of the path, a wrong root fails with its own error identifier.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% None.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% objTests  MATLAB function-test suite.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 11-11-2026  Pietro Califano, Claude Opus 5.5  Cover the Spectra-RT and CommManager4MATLAB variables.
% 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Check the whole path after one setup call.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% SetupSimGears.
% -------------------------------------------------------------------------------------------------------------
objTests = functiontests(localfunctions);
end

function setup(testCase)
% Restore the path and the three variables after each test; start every test with them unset.
charOriginalPath = path;
cellVariables = {'SIM_GEARS_CAMERA_NOISE_MEX_DIR', 'SIM_GEARS_SPECTRA_RT_DIR', 'SIM_GEARS_COMM_MANAGER_DIR'};
cellOriginalValues = cellfun(@getenv, cellVariables, 'UniformOutput', false);
testCase.addTeardown(@() RestoreState_(charOriginalPath, cellVariables, cellOriginalValues));

for ui32VariableIdx = uint32(1):uint32(numel(cellVariables))
    setenv(cellVariables{ui32VariableIdx}, '');
end

charRoot = tempname;
mkdir(charRoot);
testCase.addTeardown(@() rmdir(charRoot, 's'));
testCase.TestData.charRoot = charRoot;
end

function testSetupOrdersSourceAndExternalFolders(testCase)
% The Spectra-RT wrapper folders come before the SimulationGears folders, the CommManager4MATLAB folder and its
% subfolders after them. MathCore comes from its submodule, and generated MEX folders are not added.
charRoot = testCase.TestData.charRoot;
charWrapper = fullfile(charRoot, 'wrap', 'spectra_rt');
charWrapperMex = fullfile(charRoot, 'wrap', 'spectra_rt_mex');
charManager = fullfile(charRoot, 'src');
charMatlabRoot = fileparts(which('SetupSimGears'));
charGenerated = tempname(fullfile(charMatlabRoot, 'mex'));
bHasMexFolder = isfolder(fileparts(charGenerated));
cellfun(@mkdir, {charWrapper, charWrapperMex, fullfile(charManager, 'utils'), charGenerated});
if bHasMexFolder
    testCase.addTeardown(@() rmdir(charGenerated));
else
    testCase.addTeardown(@() rmdir(fileparts(charGenerated), 's'));
end
setenv('SIM_GEARS_SPECTRA_RT_DIR', charRoot);
setenv('SIM_GEARS_COMM_MANAGER_DIR', charRoot);
SetupSimGears();

cellPath = strsplit(path, pathsep);
cellExpected = {charWrapper, charWrapperMex, charMatlabRoot, charManager, fullfile(charManager, 'utils')};
[bFound, dPositions] = ismember(cellExpected, cellPath);
assertTrue(testCase, all(bFound));
verifyLessThan(testCase, dPositions(1:2), dPositions(3));
verifyGreaterThan(testCase, dPositions(4:5), dPositions(3));
verifySubstring(testCase, which('NormalizeVector'), ...
    fullfile('lib', 'MathCore_for_ComputerVision', 'matlab'));
verifyFalse(testCase, ismember(charGenerated, cellPath));
end

function testSpectraRootWithoutWrapperFails(testCase)
% A root without the wrapper folders fails and adds none of its folders.
setenv('SIM_GEARS_SPECTRA_RT_DIR', testCase.TestData.charRoot);
verifyError(testCase, @() SetupSimGears(), 'SetupSimGears:MissingSpectraRtDirectory');
verifyFalse(testCase, contains(path, testCase.TestData.charRoot));
end

function RestoreState_(charOriginalPath, cellVariables, cellOriginalValues)
% Put back the MATLAB path and the environment variables.
arguments (Input)
    charOriginalPath (1,:) char
    cellVariables (1,:) cell
    cellOriginalValues (1,:) cell
end

path(charOriginalPath);
for ui32VariableIdx = uint32(1):uint32(numel(cellVariables))
    setenv(cellVariables{ui32VariableIdx}, cellOriginalValues{ui32VariableIdx});
end
end
