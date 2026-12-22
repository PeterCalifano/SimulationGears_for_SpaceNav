function objTests = testComputePanelSunVisibility
%% SIGNATURE
% objTests = testComputePanelSunVisibility
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Verify direct Sun visibility against full, partial, absent and two-sided occlusion cases, and the panel
% force, torque and direction derivative that use it. Check common-frame/unit transformations, face ordering,
% the ray-offset boundary, the batched response table and the compiled force provider.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% None.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% objTests    Function-based MATLAB tests.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 28-09-2026  Pietro Califano, Codex gpt-6  First fixture harness.
% 30-09-2026  Pietro Califano, Codex gpt-6  Extend geometry invariants and boundary coverage.
% 08-10-2026  Pietro Califano, Codex (GPT-6)  Cover batched response and LUT tail handling.
% 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Convert to a test suite, so that the runner finds it; check
%                                              the force of ideal surfaces and the derivative.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% ComputePanelSunVisibility, ComputePanelSrpResponse, BuildSrpResponseLut, CodegenPanelSrpResponse,
% BuildTriangleRayData, ComputeFiniteDiffJacobian.
% -------------------------------------------------------------------------------------------------------------
objTests = functiontests(localfunctions);
end

function testBlockerAboveLowerFace(objTest)
% Both faces have the normal +Z. Columns: transform of the unit triangle to the upper face, Sun direction and
% expected visible fraction of the lower and the upper face.
dTriangle = [0, 1, 0; 0, 0, 1; 0, 0, 0];
cellCases = {dTriangle + [0; 0; 1], [0; 0; 1], [0; 1]; ...            % Complete overlap
    dTriangle + [0; 0; 1], [0; 0; 17], [0; 1]; ...                    % Length of the Sun vector
    dTriangle(:, [1, 3, 2]) + [0; 0; 1], [0; 0; 1], [0; 1]; ...       % Reversed winding still blocks
    0.5 * dTriangle + [0; 0; 1], [0; 0; 1], [0.75; 1]; ...            % A quarter of the area
    dTriangle + [2; 0; 1], [0; 0; 1], [1; 1]; ...                     % Beside the lower face
    dTriangle + [2; 0; 1], [2; 0; 1], [0; 1]; ...                     % In the way of an oblique Sun
    dTriangle + [0; 0; -1], [0; 0; 1], [1; 0]; ...                    % Second face is below the first
    dTriangle + [0; 0; 1], [0; 0; -1], [0; 0]; ...                    % Sun behind the faces
    dTriangle + [0; 0; 1], [1; 0; 0], [0; 0]};                        % Sun in the plane of the faces
for dCase = 1:height(cellCases)
    dVertices = cat(3, dTriangle, cellCases{dCase, 1});
    objTest.verifyEqual(ComputePanelSunVisibility(cellCases{dCase, 2}, repmat([0; 0; 1], 1, 2), ...
        Samples_(dVertices), dVertices, 1e-8), cellCases{dCase, 3}, sprintf('Case %d', dCase));
end
% A single face does not block itself
objTest.verifyEqual(ComputePanelSunVisibility([0; 0; 1], [0; 0; 1], Samples_(dTriangle), dTriangle, 1e-8), 1);
end

function testRigidMotionScaleAndFaceOrder(objTest)
% The visible fractions [0.75, 1] stay the same in a rotated and shifted frame and in other length units, and
% follow the faces when their order changes.
[dVertices, dNormals] = QuarterBlocker_();
dDCM = [2, -2, 1; 1, 2, 2; -2, -1, 2] / 3;
dShift = [3; -4; 5];
objTest.verifyEqual(ComputePanelSunVisibility(dDCM(:, 3), dDCM * dNormals, ...
    pagemtimes(dDCM, Samples_(dVertices)) + dShift, pagemtimes(dDCM, dVertices) + dShift, 1e-8), [0.75; 1]);
for dScale = [1e-3, 1e3]
    objTest.verifyEqual(ComputePanelSunVisibility([0; 0; 1], dNormals, ...
        dScale * Samples_(dVertices), dScale * dVertices, dScale * 1e-8), [0.75; 1]);
end
dVertices = flip(dVertices, 3);
objTest.verifyEqual(ComputePanelSunVisibility( ...
    [0; 0; 1], dNormals, Samples_(dVertices), dVertices, 1e-8), [1; 0.75]);
end

function testBlockerWithinTwiceTheRayOffsetIsIgnored(objTest)
% The ray starts one offset above the face and hits count only beyond a second offset.
dTriangle = [0, 1, 0; 0, 0, 1; 0, 0, 0];
dRayOffset = 1e-4;
for dSeparation = [0, 1.9, 2.1] * dRayOffset
    dVertices = cat(3, dTriangle, dTriangle + [0; 0; dSeparation]);
    objTest.verifyEqual(ComputePanelSunVisibility([0; 0; 1], repmat([0; 0; 1], 1, 2), ...
        Samples_(dVertices), dVertices, dRayOffset), [double(dSeparation < 2 * dRayOffset); 1]);
end
end

function testInvalidGeometryIsRejected(objTest)
[dVertices, dNormals] = QuarterBlocker_();
dSamples = Samples_(dVertices);
objTest.verifyError(@() ComputePanelSunVisibility(zeros(3, 1), dNormals, dSamples, dVertices, 1e-8), ...
    'ComputePanelSunVisibility:ZeroSunDirection');
charSizeError = 'ComputePanelSunVisibility:GeometrySizeMismatch';
objTest.verifyError(@() ComputePanelSunVisibility( ...
    [0; 0; 1], dNormals, dSamples(:, :, 1), dVertices, 1e-8), charSizeError);
objTest.verifyError(@() ComputePanelSunVisibility( ...
    [0; 0; 1], dNormals, dSamples, dVertices(:, :, 1), 1e-8), charSizeError);
objTest.verifyError(@() ComputePanelSunVisibility( ...
    [0; 0; 1], dNormals, zeros(3, 0, 2), dVertices, 1e-8), charSizeError);
end

function testForceTorqueAndDerivativeOfIdealSurfaces(objTest)
% Force per pressure of a face of area A, normal n and visible area fraction v at Sun direction s, with
% c = n.s: black -A*v*c*s, mirror -2*A*v*c^2*n, white diffuse -A*v*c*(s + 2/3*n). The torque is r x F.
strPanel = Panel_();
dSunDir = [0.1; -0.05; 1] / norm([0.1; -0.05; 1]);
dVisible = ComputePanelSunVisibility(dSunDir, strPanel.dQuadsNormals_SCB, ...
    strPanel.strShadowData.dSamplePoints_SCB, strPanel.strShadowData.dFaceVertices_SCB, 1e-8);
objTest.assertEqual(dVisible, [0.75; 1]);
dNormal = [0; 0; 1];
dCosine = dSunDir(3);
dLoadedArea = strPanel.dSCquadsArea.' .* dVisible.' * dCosine;
cellCases = {[0, 0], dSunDir; [0, 1], 2 * dCosine * dNormal; [1, 0], dSunDir + 2/3 * dNormal};
for dCase = 1:height(cellCases)
    strPanel.dDiffSpecQuadsCoeffs = repmat(cellCases{dCase, 1}, 2, 1);
    dFaceForces = -cellCases{dCase, 2} * dLoadedArea;
    [dForce, dJacobian, dTorque] = ComputePanelSrpResponse(dSunDir, strPanel, true);
    objTest.verifyEqual(dForce, sum(dFaceForces, 2), 'AbsTol', 1e-14);
    objTest.verifyEqual(dTorque, sum(cross(strPanel.dQuadsPressCentre_SCB, dFaceForces), 2), 'AbsTol', 1e-14);
    objTest.verifyEqual(ComputePanelSrpResponse(dSunDir, strPanel, true), dForce, 'AbsTol', 1e-14);
    dNumeric = ComputeFiniteDiffJacobian( ...
        @(dDirection) ComputePanelSrpResponse(dDirection, strPanel, true), dSunDir, 1e-6);
    objTest.verifyEqual(dJacobian, dNumeric, 'AbsTol', 1e-8);
end
end

function testBatchesLayoutsAndProvidersAgree(objTest)
% Several directions in one call, the three layouts of the shadow data, the batch size of the response table
% (six directions do not fill the second batch of four) and an external provider give the same response.
strPanel = Panel_();
dDirections = [0, 0.25, -0.25; 0, 0.5, 0.5; 1, 1, 1];
[dForce, dJacobian, dTorque] = ComputePanelSrpResponse(dDirections, strPanel, true);
for idD = 1:3
    [dOneForce, dOneJacobian, dOneTorque] = ComputePanelSrpResponse(dDirections(:, idD), strPanel, true);
    objTest.verifyEqual([dForce(:, idD), dJacobian(:, :, idD), dTorque(:, idD)], ...
        [dOneForce, dOneJacobian, dOneTorque]);
end

strRayData = BuildTriangleRayData(strPanel.strShadowData.dFaceVertices_SCB, false);
strRayPanel = strPanel;
strRayPanel.strShadowData.strRayData = strRayData;
strEdgesPanel = strPanel;
strEdgesPanel.strShadowData.strTriangleEdges = struct('dVertex0', strRayData.dVertex0, ...
    'dEdge1', strRayData.dEdge1, 'dEdge2', strRayData.dEdge2);
for cellPanel = {strRayPanel, strEdgesPanel}
    [dOtherForce, dOtherJacobian, dOtherTorque] = ComputePanelSrpResponse(dDirections, cellPanel{1}, true);
    objTest.verifyEqual(dOtherForce, dForce);
    objTest.verifyEqual(dOtherJacobian, dJacobian);
    objTest.verifyEqual(dOtherTorque, dTorque);
end

strLut = BuildSrpResponseLut(strRayPanel, 1, 90, ui32BatchCount=uint32(1), bUseCodegen=false);
strBatchLut = BuildSrpResponseLut(strRayPanel, 1, 90, ui32BatchCount=uint32(4), bUseCodegen=false);
strProviderLut = BuildSrpResponseLut(strRayPanel, 1, 90, ui32BatchCount=uint32(4), ...
    fcnPanelResponse=@ComputePanelSrpResponse, bIncludeTorque=true);
objTest.verifyEqual(strBatchLut.dForcePerPressure, strLut.dForcePerPressure);
objTest.verifyEqual(strBatchLut.dEffectiveCr, strLut.dEffectiveCr);
objTest.verifyEqual(strBatchLut.dTransverseForcePerPressure, strLut.dTransverseForcePerPressure);
objTest.verifyEqual(strProviderLut.dForcePerPressure, strLut.dForcePerPressure, 'AbsTol', 1e-14);
objTest.verifyError(@() BuildSrpResponseLut(strRayPanel, 1, 90, fcnPanelResponse=@ComputePanelSrpResponse, ...
    fcnVisibility=@ComputePanelSunVisibility), 'BuildSrpResponseLut:ProviderPolicy');
end

function testCompiledProviderMatchesMatlab(objTest)
% The generated force, derivative and torque provider gives the MATLAB response.
objTest.assumeTrue(license('test', 'MATLAB_Coder') == 1, 'MATLAB Coder is not available.');
strPanel = Panel_();
strPanel.strShadowData = struct('dSamplePoints_SCB', strPanel.strShadowData.dSamplePoints_SCB, ...
    'dRayOffset', 1e-8, 'strRayData', BuildTriangleRayData(strPanel.strShadowData.dFaceVertices_SCB, false));
dDirections = [0, 0.25, -0.25; 0, 0.5, 0.5; 1, 1, 1];
objFolder = objTest.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
strBuild = CodegenPanelSrpResponse(objFolder.Folder, strPanel, ui32DirectionCount=uint32(3), ...
    ui8OutputCount=uint8(3), charKernelName='PanelSrpResponseTest_mex');
objTest.applyFixture(matlab.unittest.fixtures.PathFixture(objFolder.Folder));
fcnProvider = str2func('PanelSrpResponseTest_mex');
[dForce, dJacobian, dTorque] = ComputePanelSrpResponse(dDirections, strPanel, true);
[dMexForce, dMexJacobian, dMexTorque] = fcnProvider(dDirections, strBuild.strNumericPanel, true);
objTest.verifyEqual(dMexForce, dForce, 'AbsTol', 1e-13);
objTest.verifyEqual(dMexJacobian, dJacobian, 'AbsTol', 1e-13);
objTest.verifyEqual(dMexTorque, dTorque, 'AbsTol', 1e-13);
clear('PanelSrpResponseTest_mex');
end

function dSamples = Samples_(dVertices)
%% DESCRIPTION
% Return the centroids of the four equal-area parts of each triangle, 3x4xN.
% -------------------------------------------------------------------------------------------------------------
dSamples = pagemtimes(dVertices, [4, 1, 1, 2; 1, 4, 1, 2; 1, 1, 4, 2] / 6);
end

function [dVertices, dNormals] = QuarterBlocker_()
%% DESCRIPTION
% Return two faces with normal +Z; the upper one covers a quarter of the lower one.
% -------------------------------------------------------------------------------------------------------------
dTriangle = [0, 1, 0; 0, 0, 1; 0, 0, 0];
dVertices = cat(3, dTriangle, 0.5 * dTriangle + [0; 0; 1]);
dNormals = repmat([0; 0; 1], 1, 2);
end

function strPanel = Panel_()
%% DESCRIPTION
% Return the panel model of QuarterBlocker_ with different optics for the two faces.
% -------------------------------------------------------------------------------------------------------------
[dVertices, dNormals] = QuarterBlocker_();
strPanel = struct('dSCquadsArea', [0.5; 0.125], 'dDiffSpecQuadsCoeffs', [0.2, 0.3; 0.1, 0.6], ...
    'dQuadsNormals_SCB', dNormals, 'dQuadsPressCentre_SCB', reshape(mean(dVertices, 2), 3, []), ...
    'dVerticesPos', reshape(dVertices, 3, []).', 'ui32FaceVertexIds', reshape(uint32(1:6), 3, []).', ...
    'strShadowData', struct('dSamplePoints_SCB', Samples_(dVertices), 'dFaceVertices_SCB', dVertices, ...
    'dRayOffset', 1e-8));
end
