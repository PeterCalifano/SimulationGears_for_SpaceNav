function AssertHostedCameraNoiseCompatible(objSettings, objRenderer)
%% SIGNATURE
% AssertHostedCameraNoiseCompatible(objSettings, objRenderer)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Prevent double noise. Throw when the MATLAB image pipeline adds random noise
% and the renderer already models the detector. A Spectra-RT wrapper reports
% this with hasSensorConfiguration. Any other renderer that has a detector
% interface is rejected, because its state cannot be read.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% objSettings  Hosted image-error settings; deterministic effects remain valid.
% objRenderer  Injected renderer inspected only for native detector entry points.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% None. Throw AssertHostedCameraNoiseCompatible:NativeDetectorProvider when
% the renderer models the detector or cannot report that it does not.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 18-10-2026  Pietro Califano, Codex gpt-6.1  Guard preview noise ownership.
% 15-12-2026  Pietro Califano, Codex (GPT-6)  Recognize an explicit native mode query.
% 16-12-2026  Pietro Califano, Codex (gpt-6.3-astra)  Query the configured measurement mode on the renderer.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% SImageErrorsPipelineSettings
% -------------------------------------------------------------------------------------------------------------
arguments (Input)
    objSettings (1,1) SImageErrorsPipelineSettings
    objRenderer (1,1)
end

% Match enabled stochastic stages, including retained white-noise aliases.
bHostedStochasticNoise = objSettings.bAddShotNoise || ...
    objSettings.dSigmaDigitNumRelGenericWN > 0 || objSettings.dSigmaGenericWNRel > 0 || ...
    objSettings.dSigmaGenericWN > 0 || objSettings.dDeadPixelPerc > 0 || ...
    objSettings.dDeadBucketFraction > 0 || ...
    (objSettings.dBloomingProbability > 0 && objSettings.dBloomPoissonMean > 0) || ...
    (objSettings.dBrightSpotsProbability > 0 && objSettings.dBrightSpotsPoissonRate > 0);

% Ask the Spectra-RT wrapper whether a physical sensor is configured.
if bHostedStochasticNoise && isa(objRenderer, 'spectra_rt.CSpectralRayTracerWrapper') && ...
        ismethod(objRenderer, 'hasSensorConfiguration')
    % gtwrap returns native boolean scalars as numeric values in MATLAB.
    assert(isequal(objRenderer.hasSensorConfiguration(), false), ...
        'AssertHostedCameraNoiseCompatible:NativeDetectorProvider', 'Expected a confirmed preview.');
    return
end

% Reject any other renderer that has a detector interface.
if bHostedStochasticNoise && (ismethod(objRenderer, 'setDetectorNoise') || ...
        ismethod(objRenderer, 'captureSensorFrame'))
    error('AssertHostedCameraNoiseCompatible:NativeDetectorProvider', ...
        ['Hosted stochastic image errors require a noise-free preview provider. ', ...
         'Disable hosted noise or supply that provider; native detector providers ', ...
         'need a separate integration that establishes sampling ownership.']);
end
end
