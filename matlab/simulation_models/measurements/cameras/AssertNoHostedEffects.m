function AssertNoHostedEffects(objSettings)
%% SIGNATURE
% AssertNoHostedEffects(objSettings)
% --------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Throw when the MATLAB image pipeline applies any effect. The physical camera models the noise before
% readout (EMVA 1288 Linear 4.0, sections 2 and 3), so a second effect on its frames is an error.
% --------------------------------------------------------------------------------------------------
%% INPUT
% objSettings    Image-error settings of the MATLAB pipeline.
% --------------------------------------------------------------------------------------------------
%% OUTPUT
% None. Throw AssertNoHostedEffects:Conflict when an effect is active.
% --------------------------------------------------------------------------------------------------
%% CHANGELOG
% 15-12-2026  Pietro Califano, Codex (GPT-6)  Reject both legacy sigma aliases and all hosted image effects.
% 16-12-2026  Pietro Califano, Codex (gpt-6.3-astra)  Reject every active hosted effect on a native camera.
% --------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% SImageErrorsPipelineSettings.
% --------------------------------------------------------------------------------------------------

%% Function code

arguments (Input)
    objSettings (1,1)
end

% Check every noise, blur, gamma, bloom, dead-pixel and bright-spot setting, including the older aliases.
dEffects = [objSettings.dMeanGenericWN, objSettings.dSigmaDigitNumRelGenericWN, ...
    objSettings.dSigmaGenericWNRel, objSettings.dSigmaGenericWN, objSettings.dSigmaGenericBlur, ...
    objSettings.dDeadPixelPerc, objSettings.dDeadBucketFraction, objSettings.dGammaValue, ...
    objSettings.dBloomingProbability, objSettings.dBloomPoissonMean, objSettings.dPartialBloomFraction, ...
    objSettings.dBrightSpotsProbability, objSettings.dBrightSpotsPoissonRate];
assert(~objSettings.bAddShotNoise && all(dEffects == 0), ...
    'AssertNoHostedEffects:Conflict', 'Disable all MATLAB image effects for physical acquisition.');
end
