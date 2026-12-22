classdef testCShapeModel < matlab.unittest.TestCase
    %% DESCRIPTION
    % Check the mesh reduction of CShapeModel, the search for MICE by the DSK loader and the deprecated
    % LoadModelFromObj entry point.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Split from testCShapeModelSimplifyMesh; its reader
    %                                              cases are in testLoadShapeMesh, its DefineShapeModel
    %                                              cases in testDefineShapeModel.
    % -------------------------------------------------------------------------------------------------------------

    methods (Test)
        function testReducedSphereStaysClosed(testCase)
            % The reduced mesh of a unit sphere is closed (each edge belongs to two faces), uses all its
            % vertices and has nearly the volume of the first mesh. The gravity data of the first mesh are not
            % valid any more. Reading the file with a keep fraction gives the same mesh.
            [charObjPath, ui32NumFaces] = WriteSphere_(testCase);
            objShapeModel = CShapeModel("file_obj", charObjPath, "m", "m", true, "sphere", true);
            dVolumeBefore = ComputeMeshModelVolumeAndCoM( ...
                objShapeModel.ui32triangVertexPtr.', objShapeModel.dVerticesPos.');
            objShapeModel = objShapeModel.BuildPolyhedronGravityData();
            testCase.verifyNotEmpty(objShapeModel.getPolyhedronGravityData());

            [objReduced, strStats] = objShapeModel.SimplifyMesh(40);
            ui32Faces = objReduced.ui32triangVertexPtr.';
            ui32NumReduced = uint32(size(ui32Faces, 1));
            testCase.verifyEqual(double(ui32NumReduced) / double(ui32NumFaces), 0.6, 'AbsTol', 0.02);
            testCase.verifyEqual([strStats.ui32NumFacesBefore, strStats.ui32NumFacesAfter], ...
                [ui32NumFaces, ui32NumReduced]);
            testCase.verifyEqual(strStats.dAchievedFaceReductionPercent, ...
                100 * (1 - double(ui32NumReduced) / double(ui32NumFaces)), 'AbsTol', 1e-10);
            testCase.verifyEqual(unique(ui32Faces), (1:objReduced.ui32NumOfVertices).');
            [~, ~, dEdgeId] = unique(sort([ui32Faces(:, 1:2); ui32Faces(:, 2:3); ui32Faces(:, [3, 1])], 2), 'rows');
            testCase.verifyEqual(accumarray(dEdgeId, 1), 2 * ones(max(dEdgeId), 1));
            testCase.verifyEqual(ComputeMeshModelVolumeAndCoM(ui32Faces, objReduced.dVerticesPos.'), ...
                dVolumeBefore, 'RelTol', 0.05);
            testCase.verifyError(@() objReduced.getPolyhedronGravityData(), "CShapeModel:NoGravityData");

            objRead = CShapeModel("file_obj", charObjPath, "m", "m", true, "sphere", true, dMeshSimplifyFactor=0.6);
            testCase.verifyEqual(objRead.dVerticesPos, objReduced.dVerticesPos);
            testCase.verifyEqual(objRead.ui32triangVertexPtr, objReduced.ui32triangVertexPtr);
        end

        function testKeepFractionIsLimitedToUnitInterval(testCase)
            [charObjPath, ui32NumFaces] = WriteSphere_(testCase);
            objShapeModel = CShapeModel("file_obj", charObjPath, "m", "m", true, "sphere", true, ...
                dMeshSimplifyFactor=1.7);
            testCase.verifyEqual(uint32(size(objShapeModel.ui32triangVertexPtr, 2)), ui32NumFaces);
            objShapeModel = CShapeModel("file_obj", charObjPath, "m", "m", true, "sphere", true, ...
                dMeshSimplifyFactor=-0.2);
            testCase.verifyEmpty(objShapeModel.ui32triangVertexPtr);
            testCase.verifyEmpty(objShapeModel.dVerticesPos);
        end

        function testDskLoaderSearchesMiceInWorkspaces(testCase)
            % Without MICE on the path the DSK loader uses the installation in WS_SIMGEARS, then the one next to
            % WS_NAVSYS. The two stand-ins raise different errors.
            strSearchPath = path;
            testCase.addTeardown(@() path(strSearchPath));
            objFolder = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            charFirst = WriteMiceStandIn_(fullfile(objFolder.Folder, 'first'), 'StandInMice:First');
            charSecond = fullfile(WriteMiceStandIn_(fullfile(objFolder.Folder, 'second'), 'StandInMice:Second'), ...
                'repository');
            cellCases = {charFirst, charSecond, 'StandInMice:First'; '', charSecond, 'StandInMice:Second'; ...
                '', '', 'CShapeModel:CSPICEUnavailable'};
            for dCase = 1:height(cellCases)
                path(strSearchPath);
                charEntries = string(strsplit(path, pathsep));
                charMiceEntries = charEntries(contains(charEntries, fullfile('mice', 'src', 'mice')) | ...
                    contains(charEntries, fullfile('mice', 'lib')));
                if ~isempty(charMiceEntries)
                    rmpath(charMiceEntries{:});
                end
                testCase.applyFixture(matlab.unittest.fixtures.EnvironmentVariableFixture( ...
                    "WS_SIMGEARS", cellCases{dCase, 1}));
                testCase.applyFixture(matlab.unittest.fixtures.EnvironmentVariableFixture( ...
                    "WS_NAVSYS", cellCases{dCase, 2}));
                testCase.verifyError(@() CShapeModel("cspice", "shape.bds", "km", "m", true, "shape", true), ...
                    cellCases{dCase, 3});
            end
        end

        function testDeprecatedReaderReturnsMesh(testCase)
            objFolder = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            charObjPath = fullfile(string(objFolder.Folder), "triangle.obj");
            writelines(["v 0 0 0"; "v 1 0 0"; "v 0 2 0"; "f 1 3 2"], charObjPath);
            [ui32Faces, dVertices] = LoadModelFromObj(charObjPath, true);
            testCase.verifyEqual(ui32Faces, uint32([1; 3; 2]));
            testCase.verifyEqual(dVertices, [0, 1, 0; 0, 0, 2; 0, 0, 0]);
        end
    end
end

function [charObjPath, ui32NumFaces] = WriteSphere_(testCase)
%% DESCRIPTION
% Write the convex hull of 200 points of a unit sphere (Fibonacci grid) to an OBJ file.
% -------------------------------------------------------------------------------------------------------------
dIds = (0.5:199.5).';
dHeight = 1 - 2 * dIds / 200;
dLongitude = pi * (1 + sqrt(5)) * dIds;
dVertices = [sqrt(1 - dHeight.^2) .* [cos(dLongitude), sin(dLongitude)], dHeight];
dFaces = convhull(dVertices);
ui32NumFaces = uint32(size(dFaces, 1));
objFolder = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
charObjPath = fullfile(string(objFolder.Folder), "sphere.obj");
writelines([compose("v %.17g %.17g %.17g", dVertices); compose("f %d %d %d", dFaces)], charObjPath);
end

function charRoot = WriteMiceStandIn_(charRoot, charErrorId)
%% DESCRIPTION
% Write a folder with the layout of a MICE installation whose cspice_furnsh raises the given error.
% -------------------------------------------------------------------------------------------------------------
mkdir(fullfile(charRoot, 'mice', 'src', 'mice'));
mkdir(fullfile(charRoot, 'mice', 'lib'));
writelines(["function cspice_furnsh(varargin)"; "error('" + charErrorId + "', 'Stand-in for MICE.');"; "end"], ...
    fullfile(charRoot, 'mice', 'src', 'mice', 'cspice_furnsh.m'));
end
