function objTests = testCameraShotNoiseBackends()
%% SIGNATURE
% objTests = testCameraShotNoiseBackends()
% -------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Verify the counts of each shot sampler, its dependence on the caller's random stream and the
% errors for a missing MEX. The accelerated cases need their separately built MEX modules on the path.
% -------------------------------------------------------------------------------------------------
%% INPUT
% None.
% -------------------------------------------------------------------------------------------------
%% OUTPUT
% objTests    MATLAB function-test suite.
% -------------------------------------------------------------------------------------------------
%% CHANGELOG
% 19-10-2026  Pietro Califano     Cover reusable MATLAB, CPU MEX and CUDA shot sampling.
% 11-11-2026  Pietro Califano, Claude Opus 5.5  Readability pass.
% 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Check count statistics and the exposure key on every backend.
% -------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% SampleCameraShotCharge.
% -------------------------------------------------------------------------------------------------
objTests = functiontests(localfunctions);
end

function setup(objTestCase)
% Restore the caller RNG state after each test.
strOriginalRng = rng;
objTestCase.addTeardown(@() rng(strOriginalRng));
end

function testMatlabBackend(objTestCase)
[~, ui64ExposureSeed] = VerifyBackend_(objTestCase, "matlab");
verifyEqual(objTestCase, ui64ExposureSeed, uint64(0));
end

function testCpuMexBackend(objTestCase)
assumeEqual(objTestCase, exist('DrawPoissonCountsCpu_mex', 'file'), 3, ...
    'Needs DrawPoissonCountsCpu_mex. Build it with BuildMexTargets_CameraPoisson.');
[~, ui64ExposureSeed] = VerifyBackend_(objTestCase, "cpu_mex");
verifyEqual(objTestCase, ui64ExposureSeed, uint64(0));
end

function testCudaBackendAndExposureKey(objTestCase)
% The returned key alone reproduces the exposure.
RequireCudaMex_(objTestCase);
[dCounts, ui64ExposureSeed, dExpectations] = VerifyBackend_(objTestCase, "cuda");
verifyEqual(objTestCase, DrawPoissonCountsCuda_mex(dExpectations, ui64ExposureSeed, uint32(0)), dCounts);
end

function testCudaChunkingAndCallOrderPreservePixelIdentity(objTestCase)
% Splitting the image into chunks with a pixel offset gives the same draw per pixel.
RequireCudaMex_(objTestCase);
dExpectations = reshape(linspace(0, 12000, 4096), 64, 64);
ui64Seed = bitor(bitshift(uint64(1), 61), uint64(20261019));
dReference = DrawPoissonCountsCuda_mex(dExpectations, ui64Seed, uint32(17));
dOther = DrawPoissonCountsCuda_mex(dExpectations, ui64Seed, uint32(18));
verifyNotEqual(objTestCase, dReference, dOther);
dChunks = zeros(size(dExpectations));
dChunks(1:137) = DrawPoissonCountsCuda_mex(dExpectations(1:137), ui64Seed, uint32(17));
dChunks(138:end) = DrawPoissonCountsCuda_mex(dExpectations(138:end), ...
    ui64Seed, uint32(17), uint32(137));
verifyEqual(objTestCase, dChunks, dReference);
end

function testMissingMexIsReported(objTestCase)
% An accelerated backend without its MEX fails and does not fall back to another sampler.
bBuilt = [exist('DrawPoissonCountsCpu_mex', 'file'), exist('DrawPoissonCountsCuda_mex', 'file')] == 3;
assumeFalse(objTestCase, any(bBuilt), 'Needs a path without the shot-noise MEX modules.');
verifyError(objTestCase, @() SampleCameraShotCharge(1, "cpu_mex"), 'SampleCameraShotCharge:MissingCpuMex');
verifyError(objTestCase, @() SampleCameraShotCharge(1, "cuda"), 'SampleCameraShotCharge:MissingCudaMex');
end

function [dCounts, ui64ExposureSeed, dExpectations] = VerifyBackend_(objTestCase, charBackend)
% Check integer counts with Poisson mean and variance for 0, 4 and 6300 electrons. The same caller stream
% repeats the exposure and the stream after it. The next exposure differs.
dExpectations = repmat([0, 4, 6300], 20000, 1);
rng(8417, 'twister');
[dCounts, ui64ExposureSeed] = SampleCameraShotCharge(dExpectations, charBackend);
strFirstRng = rng;
dNextCounts = SampleCameraShotCharge(dExpectations, charBackend);
rng(8417, 'twister');
[dRepeated, ui64RepeatedSeed] = SampleCameraShotCharge(dExpectations, charBackend);

verifyEqual(objTestCase, dCounts, floor(dCounts));
verifyEqual(objTestCase, mean(dCounts), [0, 4, 6300], 'AbsTol', [0, 0.06, 2.5]);
verifyEqual(objTestCase, var(dCounts), [0, 4, 6300], 'AbsTol', [0, 0.2, 280]);
verifyEqual(objTestCase, dRepeated, dCounts);
verifyEqual(objTestCase, ui64RepeatedSeed, ui64ExposureSeed);
verifyEqual(objTestCase, rng, strFirstRng);
verifyNotEqual(objTestCase, dNextCounts(:, 3), dCounts(:, 3));
end

function RequireCudaMex_(objTestCase)
% Skip the test when the cuda MEX is not on the path.
assumeEqual(objTestCase, exist('DrawPoissonCountsCuda_mex', 'file'), 3, ...
    'Needs DrawPoissonCountsCuda_mex from the Spectra-RT image_noise component.');
end
