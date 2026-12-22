function objTests = testCameraLinearReadout()
%% SIGNATURE
% objTests = testCameraLinearReadout()
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Verify the optional signed readout shares one render and one noise realization.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% None.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% objTests  MATLAB function-test suite.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 19-10-2026  Pietro Califano, Codex GPT-6  Verify signed camera readout behavior.
% 19-10-2026  Pietro Califano, Codex GPT-6  Cover detector scale resolution.
% 11-11-2026  Pietro Califano, Claude Opus 5.5  Readability pass; typed loop counters.
% 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Merge the level and label cases.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% RenderCameraFrame, CCameraBlenderRendererFixture, ApplyCameraImageErrors.
% -------------------------------------------------------------------------------------------------------------
objTests = functiontests(localfunctions);
end

function testNoisyReadoutUsesSameRenderAndNoiseDraw(objTestCase)
% The noisy image, signal, noise sigma and levels match one ApplyCameraImageErrors call on the raw render.
strBefore = rng;
objCleanup = onCleanup(@() rng(strBefore));
objSettings = SImageErrorsPipelineSettings('charOutputDataType', 'double', ...
    'dNUM_LEVELS', 200, 'bAddShotNoise', true, 'dGainElectronsPerDN', 32, ...
    'dSigmaDigitNumRelGenericWN', 3.5/200);
objRequest = BuildRequest_(objSettings);
objRenderer = CCameraBlenderRendererFixture();

rng(1409, 'twister');
[dImage, strDiagnostics, dRawImage, ~, fSignal] = RenderCameraFrame(objRequest, objRenderer);
strRenderRNG = rng;

rng(1409, 'twister');
[dExpected, fExpectedSignal] = ApplyCameraImageErrors(dRawImage, objSettings);
strExpectedRNG = rng;

verifyEqual(objTestCase, objRenderer.ui32RenderCount, uint32(1));
verifyEqual(objTestCase, dRawImage, 128*ones(4, 5));
verifyEqual(objTestCase, dImage, dExpected);
verifyEqual(objTestCase, fSignal, fExpectedSignal);
verifyEqual(objTestCase, strRenderRNG, strExpectedRNG);
verifyTrue(objTestCase, strDiagnostics.bHasLinearDetectorImage);
verifyEqual(objTestCase, strDiagnostics.dReadNoiseSigmaNorm, 3.5/200);
verifyEqual(objTestCase, strDiagnostics.dDetectorNormalizationLevels, 200);
end

function testAutomaticCleanReadoutUsesIntegerAndFloatScales(objTestCase)
% Automatic levels follow the integer storage range, or 255 DN for float renders.
strBefore = rng;
objCleanup = onCleanup(@() rng(strBefore));
objSettings = SImageErrorsPipelineSettings('dNUM_LEVELS', 0);

rng(8761, 'twister');
strExpectedRng = rng;
cellRenderedImages = {uint8(128*ones(4, 5)), ...
    uint16(128*ones(4, 5)), single(0.5*ones(4, 5))};
cellExpectedRawImages = {uint8(128*ones(4, 5)), ...
    uint16(128*ones(4, 5)), single(127.5*ones(4, 5))};
dExpectedLevels = [255, 65535, 255];
dExpectedSignals = [128/255, 128/65535, 0.5];

% Automatic clean scaling uses integer storage range, or the renderer's fixed 8-bit float DN.
for ui32CaseIdx = uint32(1):uint32(numel(cellRenderedImages))
    objRequest = BuildRequest_(objSettings);
    objRenderer = CCameraBlenderRendererFixture();
    objRenderer.dImage = cellRenderedImages{ui32CaseIdx};

    [varImage, strDiagnostics, varRawImage, ~, fSignal] = RenderCameraFrame(objRequest, objRenderer);

    verifyEqual(objTestCase, varRawImage, cellExpectedRawImages{ui32CaseIdx});
    verifyEqual(objTestCase, varImage, varRawImage);
    verifyEqual(objTestCase, strDiagnostics.dDetectorNormalizationLevels, ...
        dExpectedLevels(ui32CaseIdx));
    verifyEqual(objTestCase, fSignal, single(dExpectedSignals(ui32CaseIdx)*ones(4, 5)));
    verifyEqual(objTestCase, strDiagnostics.dReadNoiseSigmaNorm, 0);
    verifyTrue(objTestCase, strDiagnostics.bHasLinearDetectorImage);
    verifyEqual(objTestCase, objRenderer.ui32RenderCount, uint32(1));
    verifyEqual(objTestCase, rng, strExpectedRng);
end
end

function testExampleReturnsTheDocumentedSignal(objTestCase)
% RunCameraFrameExample renders once and returns the image with its signal over 255 DN.
objRenderer = CCameraRendererFixture();

[ui8Image, strDiagnostics, fSignal] = RunCameraFrameExample(objRenderer);

verifyEqual(objTestCase, objRenderer.ui32RenderCount, uint32(1));
verifyEqual(objTestCase, ui8Image, repmat(uint8(128), 4, 5));
verifyEqual(objTestCase, fSignal, single(128/255*ones(4, 5)));
verifyTrue(objTestCase, strDiagnostics.bHasLinearDetectorImage);
end

function testLabelsComeFromTheSameRender(objTestCase)
% The labels of the fourth output belong to the one render of the frame. A Blender provider has no labels.
strLabelsExpected = struct('status', uint32(3*ones(4, 5)));
objRequest = BuildRequest_(SImageErrorsPipelineSettings());
objRenderer = CCameraRendererFixture();
objRenderer.strSurfaceLabels = strLabelsExpected;

[~, ~, ~, strLabels, fSignal] = RenderCameraFrame(objRequest, objRenderer, 'bCaptureSurfaceLabels', true);

verifyEqual(objTestCase, strLabels, strLabelsExpected);
verifyEqual(objTestCase, fSignal, single(128/255*ones(4, 5)));
verifyEqual(objTestCase, objRenderer.ui32RenderCount, uint32(1));
verifyEqual(objTestCase, objRenderer.strCaptureInfo.frame_id, '2');
verifyError(objTestCase, @() RenderCameraFrame(objRequest, CCameraBlenderRendererFixture(), ...
    'bCaptureSurfaceLabels', true), 'RenderCameraFrame:SurfaceLabelsUnavailable');
end

function testDownstreamEffectsMarkLinearSignalUnavailable(objTestCase)
% Gamma, dead pixels or columns, bloom and bright spots each withhold the linear signal.
cellSettings = { ...
    SImageErrorsPipelineSettings('dGammaValue', 2), ...
    SImageErrorsPipelineSettings('dDeadPixelPerc', 0.2), ...
    SImageErrorsPipelineSettings('dDeadBucketFraction', 0.25), ...
    SImageErrorsPipelineSettings('dBloomingProbability', 1, 'dBloomPoissonMean', 2), ...
    SImageErrorsPipelineSettings('dBrightSpotsProbability', 1, 'dBrightSpotsPoissonRate', 1)};

for ui32CaseIdx = uint32(1):uint32(numel(cellSettings))
    objRequest = BuildRequest_(cellSettings{ui32CaseIdx});
    objRenderer = CCameraBlenderRendererFixture();

    [dImage, strDiagnostics, ~, ~, fSignal] = RenderCameraFrame(objRequest, objRenderer);

    verifyFalse(objTestCase, strDiagnostics.bHasLinearDetectorImage);
    verifyEmpty(objTestCase, fSignal);
    verifyEqual(objTestCase, objRenderer.ui32RenderCount, uint32(1));
    verifyEqual(objTestCase, size(dImage), [4, 5]);
end
end

function objRequest = BuildRequest_(objSettings)
% Build the shared acquisition: camera on +Z, Sun on +X, target at the origin.
arguments (Input)
    objSettings (1,1) SImageErrorsPipelineSettings
end

objRequest = SImageRequest(uint32(9), int32(2), 0.5, [10; 0; 0], [0; 0; 10], ...
    eye(3), zeros(3, 1), eye(3), 'objImageErrorSettings', objSettings);
end
