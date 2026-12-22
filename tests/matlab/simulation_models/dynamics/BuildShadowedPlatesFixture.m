function strPanel = BuildShadowedPlatesFixture(charLengthUnit)
%% SIGNATURE
% strPanel = BuildShadowedPlatesFixture(charLengthUnit)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Return two triangular plates facing +Z. The upper plate has 0.5 m^2 at height 1 m. It covers one quarter of
% the lower plate, which has 2 m^2, when the Sun is along +Z.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% charLengthUnit  Length unit of the plate data, 'm' or 'km'.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% strPanel        Plate data for ComputeQuadsModelSRP consumers, including the shadow geometry.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Share the shadowed plates between the dynamics tests.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% BuildPanelSrpShadowData.
% -------------------------------------------------------------------------------------------------------------
arguments (Input)
    charLengthUnit (1, :) char {mustBeMember(charLengthUnit, {'m', 'km'})}
end

arguments (Output)
    strPanel (1, 1) struct
end

%% Function code
dScale = 1.0;
if strcmp(charLengthUnit, 'km')
    dScale = 1e-3;
end
strPanel = struct( ...
    'dVerticesPos', dScale * [0, 0, 0; 2, 0, 0; 0, 2, 0; 0, 0, 1; 1, 0, 1; 0, 1, 1], ...
    'ui32FaceVertexIds', uint32([1, 2, 3; 4, 5, 6]), ...
    'dSCquadsArea', dScale^2 * [2.0; 0.5], ...
    'dDiffSpecQuadsCoeffs', [0.3, 0.1; 0.6, 0.25], ...
    'dQuadsNormals_SCB', [0, 0; 0, 0; 1, 1], ...
    'dQuadsPressCentre_SCB', dScale * [2/3, 1/3; 2/3, 1/3; 0, 1], ...
    'charLengthUnit', charLengthUnit);
[dVertices, dSamples] = BuildPanelSrpShadowData(strPanel, uint32(3));
strPanel.strShadowData = struct('dFaceVertices_SCB', dVertices, ...
                                'dSamplePoints_SCB', dSamples, ...
                                'dRayOffset', 1e-8 * dScale);
end
