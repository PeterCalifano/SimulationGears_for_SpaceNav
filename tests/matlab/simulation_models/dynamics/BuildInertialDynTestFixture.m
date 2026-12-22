function [strDynParams, strFlags, dxState] = BuildInertialDynTestFixture()
%% SIGNATURE
% [strDynParams, strFlags, dxState] = BuildInertialDynTestFixture()
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Return one normalized case for the inertial dynamics tests. The data hold every force model, and all model
% flags are off. The central body has unit GM and radius. The Sun moves from [20; 0; 0] by [1; 2; 0] and the
% Earth stays at [0; 30; 0] over 100 s. Field order and array sizes match the MEX builder
% BuildMexTargets_InertialDynMaxFidelity.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% None.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% strDynParams  Dynamics data with a tetrahedron, degree-two harmonics, Sun, Earth and one flat plate.
% strFlags      Model flags, all false.
% dxState       Position and velocity outside the body.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Share one payload between the inertial dynamics tests.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% ComputePolyhedronFaceEdgeData, GenerateGaussMarkovAccelSeq.
% -------------------------------------------------------------------------------------------------------------
arguments (Output)
    strDynParams (1, 1) struct
    strFlags     (1, 1) struct
    dxState      (6, 1) double
end

%% Function code
dxState = [4.0; 0.3; -0.2; 0.0; 0.01; 0.0];

% The tetrahedron has volume 8/3 and its centre of mass at the origin.
ui32Faces = uint32([1, 2, 3; 1, 4, 2; 1, 3, 4; 2, 4, 3]);
dVertices = [1, 1, 1; 1, -1, -1; -1, 1, -1; -1, -1, 1];
[ui32Edges, dEdgeDyadics, dFaceDyadics] = ComputePolyhedronFaceEdgeData(ui32Faces, dVertices);

strDynParams = struct();
strDynParams.strMainData.dGM = 1.0;
strDynParams.strMainData.dRefRadius = 1.0;
strDynParams.strMainData.dSHcoeff = [0, 0; -0.05, 0; 0.01, -0.02; 0.02, 0.015];
strDynParams.strMainData.ui16MaxSHdegree = uint16(2);
strDynParams.strMainData.strPolyhedronGravityData = struct( ...
    'ui32FaceVertexIds', ui32Faces, ...
    'dVerticesPos', dVertices, ...
    'dDensity', 0.375, ...
    'ui32EdgeVertexIds', ui32Edges, ...
    'dEdgeDyadics', dEdgeDyadics, ...
    'dFaceDyadics', dFaceDyadics, ...
    'dGravConst', 1.0);

strDynParams.strBody3rdData(1).dGM = 300.0;
strDynParams.strBody3rdData(1).dRefRadius = 0.1;
strDynParams.strBody3rdData(1).strOrbitData = struct( ...
    'ui32PolyDeg', uint32(2), ...
    'dChbvPolycoeffs', [20; 1; 0; 0; 2; 0; 0; 0; 0], ...
    'dTimeLowBound', -100.0, ...
    'dTimeUpBound', 100.0);
strDynParams.strBody3rdData(2) = strDynParams.strBody3rdData(1);
strDynParams.strBody3rdData(2).dGM = 500.0;
strDynParams.strBody3rdData(2).strOrbitData.dChbvPolycoeffs = [0; 0; 0; 30; 0; 0; 0; 0; 0];

strDynParams.strSRPdata.dP_SRP0 = 4.0;
strDynParams.strSRPdata.dP_SRP = 4.0;
strDynParams.strSRPdata.dReferenceDistance = 10.0;
strDynParams.strSRPdata.bRecomputePressureFromDistance = true;

strDynParams.strSCdata.dReflCoeff = 1.0;
strDynParams.strSCdata.dSCmass = 1.0;
strDynParams.strSCdata.dA_SRP = 2.0;
strDynParams.strSCdata.strSRPpanelData = struct( ...
    'dSCquadsArea', 1.0, ...
    'dDiffSpecQuadsCoeffs', [0.0, 0.0], ...
    'dQuadsNormals_SCB', [1.0; 0.0; 0.0], ...
    'dQuadsPressCentre_SCB', zeros(3, 1), ...
    'charLengthUnit', 'm');
strDynParams.strStochasticAccelData = GenerateGaussMarkovAccelSeq( ...
    [0.0, 1.0], zeros(3, 1), ones(3, 1), 1.0, uint32(1), 'bSampleInitialAccel', false);

strFlags = struct();
strFlags.bIncludeMainGravity = false;
strFlags.bIncludeSphericalHarmonics = false;
strFlags.bIncludeThirdBodies = false;
strFlags.bIncludeSunThirdBody = false;
strFlags.bIncludeEarthThirdBody = false;
strFlags.bIncludeSRP = false;
strFlags.bIncludeEclipse = false;
strFlags.bUsePanelSRP = false;
strFlags.bIncludeStochasticAcceleration = false;
strFlags.bIncludePolyhedronGravity = false;
strFlags.bRecomputeSRPpressureFromDistance = true;
end
