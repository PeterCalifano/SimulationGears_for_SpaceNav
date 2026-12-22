function objTests = testCameraImageErrors()
%% SIGNATURE
% objTests = testCameraImageErrors()
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Verify charge/DN statistics, effect order, clipping, conversion and caller RNG.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% None.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% objTests  MATLAB function-test suite.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 12-10-2026  Pietro Califano, Codex gpt-6.1  Cover migrated sensor-model defects.
% 18-10-2026  Pietro Califano, Codex gpt-6.1  Cover gain, independent noise and clipping.
% 19-10-2026  Pietro Califano, Codex GPT-6  Verify resolved detector normalization levels.
% 11-11-2026  Pietro Califano, Claude Opus 5.5  Readability pass.
% 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Check statistics instead of a copy of the pipeline.
% 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Check that a bloom leaves the other direction dark.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% ApplyCameraImageErrors, SImageErrorsPipelineSettings, Image Processing and Statistics Toolboxes.
% -------------------------------------------------------------------------------------------------------------
objTests = functiontests(localfunctions);
end

function testDisabledEffectsPreservePixelsAndStream(testCase)
% With every effect off, the image passes and the RNG state stays for each shot-noise backend, built or not.
strBefore = rng;
ui8Input = uint8([0, 51; 102, 255]);
for charBackend = ["matlab", "cpu_mex", "cuda"]
    objSettings = SImageErrorsPipelineSettings('charShotNoiseBackend', charBackend);
    [ui8Image, fSignal, dSigmaNorm, dNormalizationLevels] = ApplyCameraImageErrors(ui8Input, objSettings);
    verifyEqual(testCase, ui8Image, ui8Input);
    verifyEqual(testCase, fSignal, single([0, 0.2; 0.4, 1]));
    verifyEqual(testCase, dSigmaNorm, 0);
    verifyEqual(testCase, dNormalizationLevels, 255);
    verifyEqual(testCase, rng, strBefore);
end
end

function testGammaCorrection(testCase)
% Gamma 2 maps mid-grey 128 to 64.
objSettings = SImageErrorsPipelineSettings('dGammaValue', 2);
ui8Image = ApplyCameraImageErrors(uint8(128*ones(4)), objSettings);
verifyEqual(testCase, ui8Image, uint8(64*ones(4)));
end

function testDeadPixelsAndColumnsZeroTheirFraction(testCase)
% A quarter of the columns or of the pixels turns black and the rest keeps its value.
strBefore = rng;
objCleanup = onCleanup(@() rng(strBefore));
rng(71);
objSettings = SImageErrorsPipelineSettings('dDeadBucketFraction', 0.25);
ui8Image = ApplyCameraImageErrors(uint8(128*ones(4, 8)), objSettings);
verifyEqual(testCase, sum(all(ui8Image == 0, 1)), 2);
verifyEqual(testCase, sum(all(ui8Image == 128, 1)), 6);

objSettings = SImageErrorsPipelineSettings('dDeadPixelPerc', 0.25);
ui8Image = ApplyCameraImageErrors(uint8(128*ones(4, 8)), objSettings);
verifyEqual(testCase, nnz(ui8Image == 0), 8);
verifyEqual(testCase, nnz(ui8Image == 128), 24);
end

function testLevelsNormalizeSignalNotPreview(testCase)
% The signal is the DN over dNUM_LEVELS. The output class changes neither the signal nor the DN.
ui8Input = uint8([0, 25; 50, 100]);
for charClass = ["uint8", "uint16"]
    objSettings = SImageErrorsPipelineSettings('charOutputDataType', charClass, 'dNUM_LEVELS', 100);
    [varPreview, fSignal, ~, dLevels] = ApplyCameraImageErrors(ui8Input, objSettings);
    verifyEqual(testCase, varPreview, cast([0, 25; 50, 100], charClass));
    verifyEqual(testCase, fSignal, single([0, 0.25; 0.5, 1]));
    verifyEqual(testCase, dLevels, 100);
end
end

function testSignedDarkReadNoisePrecedesPreviewClipping(testCase)
% On a dark frame the signed signal keeps zero-mean read noise; the clipped preview has the half-normal mean.
strBefore = rng;
objCleanup = onCleanup(@() rng(strBefore));
objSettings = SImageErrorsPipelineSettings('charOutputDataType', 'double', ...
                                           'dSigmaDigitNumRelGenericWN', 3.5/255);
rng(1801, 'twister');
[dPreview, fSignal, dSigma] = ApplyCameraImageErrors(zeros(256), objSettings);
dSignalDN = double(fSignal)*255;

verifyClass(testCase, fSignal, 'single');
verifyEqual(testCase, dSigma, 3.5/255, 'AbsTol', 0);
verifyLessThan(testCase, abs(mean(dSignalDN, 'all')), 0.08);
verifyEqual(testCase, std(dSignalDN(:)), 3.5, 'AbsTol', 0.04);
verifyEqual(testCase, mean(dPreview, 'all'), 3.5/sqrt(2*pi), 'AbsTol', 0.06);
end

function testLegacyNoiseAliasesReportResolvedSigma(testCase)
% Both legacy white-noise aliases resolve to the same normalized read-noise sigma.
strBefore = rng;
objCleanup = onCleanup(@() rng(strBefore));
cellSettings = { ...
    SImageErrorsPipelineSettings('dSigmaGenericWNRel', 3.5/255), ...
    SImageErrorsPipelineSettings('dSigmaGenericWN', (3.5^2)/255)};
for ui32CaseIdx = uint32(1):uint32(numel(cellSettings))
    [~, ~, dSigma] = ApplyCameraImageErrors(zeros(4), cellSettings{ui32CaseIdx});
    verifyEqual(testCase, dSigma, 3.5/255, 'AbsTol', 1e-15);
end
end

function testShotNoiseVarianceAfterBlur(testCase)
% The blur acts on the scene, before the shot and read noise. On a flat image it changes nothing, so the
% variance is the charge variance I/g plus the read-noise variance. A blur of the noise would reduce it.
strBefore = rng;
objCleanup = onCleanup(@() rng(strBefore));
objSettings = SImageErrorsPipelineSettings('charOutputDataType', 'double', ...
                                           'dSigmaGenericBlur', 1, ...
                                           'dGenericBlurFilterSize', int32(5), ...
                                           'bAddShotNoise', true, ...
                                           'dGainElectronsPerDN', 8, ...
                                           'dSigmaDigitNumRelGenericWN', 3/255);
rng(1607, 'twister');
[dImage, fSignal] = ApplyCameraImageErrors(128*ones(256), objSettings);
verifyEqual(testCase, mean(dImage, 'all'), 128, 'AbsTol', 0.1);
verifyEqual(testCase, var(dImage(:)), 16 + 9, 'AbsTol', 0.6);
verifyEqual(testCase, double(fSignal)*255, dImage, 'AbsTol', 1e-4);
end

function testSaturationOccursAfterReadNoise(testCase)
% At the level of 255 e- the shot sigma is sqrt(255) DN. With 20 DN of read noise and one clip at 255, the
% mean is 255 - sqrt(255 + 400)/sqrt(2*pi) = 244.79 DN. A clip before the read noise gives about 243 DN.
strBefore = rng;
objCleanup = onCleanup(@() rng(strBefore));
objSettings = SImageErrorsPipelineSettings('charOutputDataType', 'double', ...
                                           'bAddShotNoise', true, ...
                                           'dGainElectronsPerDN', 1, ...
                                           'dSigmaDigitNumRelGenericWN', 20/255);
rng(704, 'twister');
dImage = ApplyCameraImageErrors(255*ones(256), objSettings);
verifyEqual(testCase, mean(dImage, 'all'), 244.79, 'AbsTol', 0.25);
verifyEqual(testCase, max(dImage, [], 'all'), 255);
end

function testFinalIntegerConversionMatchesFloatingDN(testCase)
% The uint8 output equals the double output cast to uint8 for the same seed.
strBefore = rng;
objCleanup = onCleanup(@() rng(strBefore));
objSettings = SImageErrorsPipelineSettings('bAddShotNoise', true, ...
                                           'dGainElectronsPerDN', 8, ...
                                           'dSigmaDigitNumRelGenericWN', 5/255);
objFloatSettings = objSettings;
objFloatSettings.charOutputDataType = 'double';
ui8Input = uint8(repmat([0, 2, 128, 253, 255], 9, 1));
rng(509, 'twister');
dFloat = ApplyCameraImageErrors(ui8Input, objFloatSettings);
rng(509, 'twister');
ui8Image = ApplyCameraImageErrors(ui8Input, objSettings);

verifyEqual(testCase, ui8Image, uint8(dFloat));

% Without noise a fraction of a DN rounds to the nearest DN
objSettings = SImageErrorsPipelineSettings('charOutputDataType', 'uint8', 'dNUM_LEVELS', 255);
verifyEqual(testCase, ApplyCameraImageErrors([10.4, 10.6], objSettings), uint8([10, 11]));
end

function testBloomSpreadsFromSaturatedPixel(testCase)
% One saturated pixel in a dark 15x15 image blooms to a 13-pixel disk, along its row or along its column.
strBefore = rng;
objCleanup = onCleanup(@() rng(strBefore));
ui8Input = repmat(uint8(10), 15, 15);
ui8Input(8, 8) = 255;
[dColumns, dRows] = meshgrid(-7:7);

rng(9);
objSettings = SImageErrorsPipelineSettings('charBloomType', "blob", ...
                                           'dBloomingProbability', 1, ...
                                           'dBloomPoissonMean', 50);
ui8Image = ApplyCameraImageErrors(ui8Input, objSettings);
bDisk = abs(dColumns) + abs(dRows) <= 2;
verifyEqual(testCase, ui8Image(bDisk), repmat(uint8(255), 13, 1));
verifyEqual(testCase, ui8Image(~bDisk), repmat(uint8(10), 212, 1));

% The two neighbours along the named line brighten; nothing off this line changes
cellCases = {"row", [113 - 15, 113 + 15], dRows == 0; "col", [113 - 1, 113 + 1], dColumns == 0};
for ui32CaseIdx = uint32(1):uint32(2)
    objSettings.charBloomType = cellCases{ui32CaseIdx, 1};
    objSettings.dPartialBloomFraction = 0.2;
    ui8Image = ApplyCameraImageErrors(ui8Input, objSettings);
    verifyGreaterThan(testCase, ui8Image(cellCases{ui32CaseIdx, 2}), uint8(10));
    verifyEqual(testCase, ui8Image(8, 8), uint8(255));
    verifyEqual(testCase, ui8Image(~cellCases{ui32CaseIdx, 3}), repmat(uint8(10), 210, 1));
end
end
