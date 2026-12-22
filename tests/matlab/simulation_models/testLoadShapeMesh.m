classdef testLoadShapeMesh < matlab.unittest.TestCase
    %% DESCRIPTION
    % Check the OBJ and STL readers of LoadShapeMesh and the CShapeModel interface to them: index syntaxes,
    % polygons, mesh repair, texture and normal data, and rejected files.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Merge the cases of one rule and the reader cases of
    %                                              testCShapeModelSimplifyMesh.
    % -------------------------------------------------------------------------------------------------------------

    methods (Test)
        function TestConcavePolygonAfterTrianglesKeepsArea(self)
            % The polygon follows a triangle, so it must not be cut to its first three indices. The second time it
            % starts at its reflex corner, which cannot be cut off.
            [charFixtureRoot, objCleanup] = testLoadShapeMesh.MakeFixtureRoot_(); %#ok<ASGLU>
            charObjPath = fullfile(charFixtureRoot, 'concave.obj');
            for charPolygon = ["f 1 2 3 4 5", "f 4 5 1 2 3"]
                testLoadShapeMesh.WriteTextFile_(charObjPath, [ ...
                    "v 0 0 0"; "v 2 0 0"; "v 2 2 0"; "v 1 1 0"; "v 0 2 0"; "v 0 0 1"; ...
                    "f 1 2 6"; ...
                    charPolygon]);

                strMesh = LoadShapeMesh(charObjPath, bRepairMesh=false);
                dTriangleArea = testLoadShapeMesh.ComputeTriangleAreas_(strMesh);

                self.verifyEqual(strMesh.ui32NumFaces, uint32(4));
                self.verifyEqual(strMesh.ui32FaceVertexIds(1, :), uint32([1, 2, 6]));
                self.verifyEqual(sum(dTriangleArea(2:4)), 3.0, 'AbsTol', 1.0e-14);
                self.verifyGreaterThan(min(dTriangleArea), 0.0);
            end
        end

        function TestMixedSlashAndNegativeObjIndices(self)
            [charFixtureRoot, objCleanup] = testLoadShapeMesh.MakeFixtureRoot_(); %#ok<ASGLU>
            charObjPath = fullfile(charFixtureRoot, 'slash_negative.obj');
            testLoadShapeMesh.WriteTextFile_(charObjPath, [ ...
                "v 0 0 0"; ...
                "v 1 0 0"; ...
                "v 1 1 0"; ...
                "v 0 1 0"; ...
                "f -4/1/1 -3//1 -2/3 -1"]);

            strMesh = LoadShapeMesh(charObjPath, bRepairMesh=false);

            self.verifyEqual(strMesh.ui32NumFaces, uint32(2));
            self.verifyEqual(sort(unique(strMesh.ui32FaceVertexIds)), uint32((1:4).'));
            self.verifyEqual(sum(testLoadShapeMesh.ComputeTriangleAreas_(strMesh)), 1.0, 'AbsTol', 1.0e-14);
        end

        function TestRepairWeldsVerticesAndRemovesDegenerateFaces(self)
            [charFixtureRoot, objCleanup] = testLoadShapeMesh.MakeFixtureRoot_(); %#ok<ASGLU>
            charObjPath = fullfile(charFixtureRoot, 'repair.obj');
            testLoadShapeMesh.WriteTextFile_(charObjPath, [ ...
                "v 0 0 0"; ...
                "v 1 0 0"; ...
                "v 0 1 0"; ...
                "v 0 0 0"; ...
                "v 2 0 0"; ...
                "f 1 2 3"; ...
                "f 4 2 5"]);

            strRawMesh = LoadShapeMesh(charObjPath, bRepairMesh=false);
            strRepairedMesh = LoadShapeMesh(charObjPath, bRepairMesh=true);

            self.verifyEqual(strRawMesh.ui32NumVertices, uint32(5));
            self.verifyEqual(strRawMesh.ui32NumFaces, uint32(2));
            self.verifyEqual(strRepairedMesh.ui32NumVertices, uint32(3));
            self.verifyEqual(strRepairedMesh.ui32NumFaces, uint32(1));
        end

        function TestInvalidObjGeometryIsRejected(self)
            [charFixtureRoot, objCleanup] = testLoadShapeMesh.MakeFixtureRoot_(); %#ok<ASGLU>
            cellCases = {["v 0 0 0"; "v 1 0 0"; "v 0 1 0"; "f 1 2 99"], 'BadFaceIndex'; ...
                ["v 0 0 0"; "v 1 0 0"; "v 1 1 0"; "v 0 1 0.1"; "f 1 2 3 4"], 'BadObjFace'; ... % Not planar
                ["v 0 0 0"; "v 1 1 0"; "v 0 1 0"; "v 1 0 0"; "f 1 2 3 4"], 'BadObjFace'; ...   % Crossing edges
                ["v 0 0 0"; "v not_a_number 0 0"; "v 0 1 0"; "f 1 2 3"], 'BadObjVertex'; ...
                "# no geometry", 'EmptyMesh'};
            for dCase = 1:height(cellCases)
                charObjPath = fullfile(charFixtureRoot, sprintf('invalid_%d.obj', dCase));
                testLoadShapeMesh.WriteTextFile_(charObjPath, cellCases{dCase, 1});
                self.verifyError(@() LoadShapeMesh(charObjPath, bRepairMesh=false), ...
                    ['LoadShapeMesh:', cellCases{dCase, 2}]);
            end
        end

        function TestAsciiStlVerticesAreWeldedByRepair(self)
            % Two facets of one square: STL repeats the shared vertices, the repair joins them.
            [charFixtureRoot, objCleanup] = testLoadShapeMesh.MakeFixtureRoot_(); %#ok<ASGLU>
            charStlPath = fullfile(charFixtureRoot, 'square.stl');
            testLoadShapeMesh.WriteTextFile_(charStlPath, [ ...
                "solid"; ...
                "facet normal 0 0 1"; "outer loop"; ...
                "vertex 0 0 0"; "vertex 1 0 0"; "vertex 1 1 0"; ...
                "endloop"; "endfacet"; ...
                "facet normal 0 0 1"; "outer loop"; ...
                "vertex 0 0 0"; "vertex 1 1 0"; "vertex 0 1 0"; ...
                "endloop"; "endfacet"; ...
                "endsolid"]);

            strRawMesh = LoadShapeMesh(charStlPath, bRepairMesh=false);
            strRepairedMesh = LoadShapeMesh(charStlPath, bRepairMesh=true);
            self.verifyEqual([strRawMesh.ui32NumVertices, strRawMesh.ui32NumFaces], uint32([6, 2]));
            self.verifyEqual([strRepairedMesh.ui32NumVertices, strRepairedMesh.ui32NumFaces], uint32([4, 2]));
            self.verifyEqual(sum(testLoadShapeMesh.ComputeTriangleAreas_(strRepairedMesh)), 1.0, 'AbsTol', 1.0e-14);

            objShapeModel = CShapeModel("file_mesh", string(charStlPath), "m", "m", true, "square", true);
            self.verifyEqual(objShapeModel.ui32NumOfVertices, uint32(4));
            self.verifyError(@() CShapeModel("file_mesh", string(charStlPath), "m", "m", false, "square", true), ...
                "CShapeModel:MeshAuxiliaryDataUnsupported");
        end

        function TestBinaryStlWithSolidHeaderLoads(self)
            [charFixtureRoot, objCleanup] = testLoadShapeMesh.MakeFixtureRoot_(); %#ok<ASGLU>
            charStlPath = fullfile(charFixtureRoot, 'solid_header_binary.stl');
            testLoadShapeMesh.WriteBinaryStl_(charStlPath, 'solid binary header');

            strMesh = LoadShapeMesh(charStlPath, bRepairMesh=false);

            self.verifyEqual(strMesh.ui32NumFaces, uint32(1));
            self.verifyEqual(strMesh.dVerticesPos, [0, 0, 0; 1, 0, 0; 0, 1, 0]);
        end

        function TestMalformedStlFailsClearly(self)
            [charFixtureRoot, objCleanup] = testLoadShapeMesh.MakeFixtureRoot_(); %#ok<ASGLU>
            charTruncatedPath = fullfile(charFixtureRoot, 'truncated.stl');
            i32FileId = fopen(charTruncatedPath, 'w', 'ieee-le');
            self.assertGreaterThan(i32FileId, 0);
            fwrite(i32FileId, zeros(80, 1, 'uint8'), 'uint8');
            fwrite(i32FileId, uint32(1), 'uint32');
            fwrite(i32FileId, zeros(10, 1, 'uint8'), 'uint8');
            fclose(i32FileId);

            self.verifyError(@() LoadShapeMesh(charTruncatedPath, bRepairMesh=false), ...
                'LoadShapeMesh:TruncatedBinaryStl');

            % A loop of two or four vertices, a missing coordinate, a vertex outside the loop, an open facet and
            % no facet
            charAsciiPath = fullfile(charFixtureRoot, 'malformed_ascii.stl');
            charOpen = ["facet normal 0 0 1"; "outer loop"];
            charVertices = ["vertex 0 0 0"; "vertex 1 0 0"; "vertex 0 1 0"];
            charClose = ["endloop"; "endfacet"];
            cellCases = {[charOpen; charVertices(1:2); charClose], ...
                [charOpen; charVertices; "vertex 1 1 0"; charClose], ...
                [charOpen; charVertices(1:2); "vertex 0 1"; charClose], [charOpen(1); charVertices; charClose], ...
                [charOpen; charVertices; "endloop"], strings(0, 1)};
            for dCase = 1:numel(cellCases)
                testLoadShapeMesh.WriteTextFile_(charAsciiPath, ["solid case"; cellCases{dCase}; "endsolid case"]);
                self.verifyError(@() LoadShapeMesh(charAsciiPath, bRepairMesh=false), ...
                    'LoadShapeMesh:BadAsciiStl', sprintf('Case %d', dCase));
            end
        end

        function TestEveryTriangleIndexSyntaxReturnsAuxiliaryData(self)
            % Each triangle syntax gives the same geometry; texture and normal indices follow it.
            [charFixtureRoot, objCleanup] = testLoadShapeMesh.MakeFixtureRoot_(); %#ok<ASGLU>
            strHeader = ["v 0 0 0"; "v 1 0 0"; "v 1 1 0"; "v 0 1 0"; ...
                "vt 0 0"; "vt 1 0"; "vt 1 1"; "vt 0 1"; "vn 0 0 1"];
            strSyntaxes = ["plain", "f 1 2 3", "f 1 3 4"; ...
                "v_vt", "f 1/1 2/2 3/3", "f 1/1 3/3 4/4"; ...
                "v_vt_vn", "f 1/1/1 2/2/1 3/3/1", "f 1/1/1 3/3/1 4/4/1"; ...
                "v_vn", "f 1//1 2//1 3//1", "f 1//1 3//1 4//1"];
            bHasTexCoordIds = [false, true, true, false];
            bHasNormalIds = [false, false, true, true];

            for idxSyntax = 1:size(strSyntaxes, 1)
                charObjPath = fullfile(charFixtureRoot, strSyntaxes(idxSyntax, 1) + ".obj");
                testLoadShapeMesh.WriteTextFile_(charObjPath, [strHeader; strSyntaxes(idxSyntax, 2:3).']);

                strMesh = LoadShapeMesh(char(charObjPath), bRepairMesh=false, bReadAuxiliary=true);

                self.verifyEqual(strMesh.ui32FaceVertexIds, uint32([1, 2, 3; 1, 3, 4]));
                self.verifyEqual(strMesh.dVerticesPos, [0, 0, 0; 1, 0, 0; 1, 1, 0; 0, 1, 0]);
                self.verifyEqual(strMesh.dTexCoords, [0, 0; 1, 0; 1, 1; 0, 1]);
                self.verifyEqual(strMesh.dNormals, [0, 0, 1]);
                if bHasTexCoordIds(idxSyntax)
                    self.verifyEqual(strMesh.ui32FaceTexCoordIds, uint32([1, 2, 3; 1, 3, 4]));
                else
                    self.verifyEqual(strMesh.ui32FaceTexCoordIds, zeros(0, 3, 'uint32'));
                end
                if bHasNormalIds(idxSyntax)
                    self.verifyEqual(strMesh.ui32FaceNormalIds, ones(2, 3, 'uint32'));
                else
                    self.verifyEqual(strMesh.ui32FaceNormalIds, zeros(0, 3, 'uint32'));
                end
            end
        end

        function TestCrlfFileWithVertexColoursLoadsEveryFace(self)
            % CRLF line endings and extra vertex values must not drop records.
            [charFixtureRoot, objCleanup] = testLoadShapeMesh.MakeFixtureRoot_(); %#ok<ASGLU>
            charObjPath = fullfile(charFixtureRoot, 'crlf_colours.obj');
            testLoadShapeMesh.WriteTextFile_(charObjPath, [ ...
                "v 0 0 0 0.5 0.5 0.5"; ...
                "v 1 0 0 0.5 0.5 0.5"; ...
                "v 1 1 0 0.5 0.5 0.5"; ...
                "v 0 1 0 0.5 0.5 0.5"; ...
                "f  1  2  3 "; ...
                "  f 1 3 4"], sprintf('\r\n'));

            [ui32Faces, dVertices] = CShapeModel.LoadModelFromObj(charObjPath, true);

            self.verifyEqual(ui32Faces, uint32([1, 1; 2, 3; 3, 4]));
            self.verifyEqual(dVertices, [0, 1, 1, 0; 0, 0, 1, 1; 0, 0, 0, 0]);
        end

        function TestInterleavedObjectsKeepEveryVertexGroup(self)
            % Objects that each carry their own vertices must all be read.
            [charFixtureRoot, objCleanup] = testLoadShapeMesh.MakeFixtureRoot_(); %#ok<ASGLU>
            charObjPath = fullfile(charFixtureRoot, 'interleaved.obj');
            testLoadShapeMesh.WriteTextFile_(charObjPath, [ ...
                "o first"; "v 0 0 0"; "v 1 0 0"; "v 0 1 0"; "vt 0 0"; "f 1/1 2/1 3/1"; ...
                "o second"; "v 0 0 1"; "v 1 0 1"; "v 0 1 1"; "vt 1 1"; "f 4/2 5/2 6/2"]);

            [ui32Faces, dVertices, dTexCoords, ui32TexIds] = ...
                CShapeModel.LoadModelFromObj(charObjPath, false);

            self.verifyEqual(ui32Faces, uint32([1, 4; 2, 5; 3, 6]));
            self.verifyEqual(dVertices(3, :), [0, 0, 0, 1, 1, 1]);
            self.verifyEqual(dTexCoords, [0, 1; 0, 1]);
            self.verifyEqual(ui32TexIds, uint32([1, 2; 1, 2; 1, 2]));
        end

        function TestInvalidAuxiliaryRequestsAreRejected(self)
            % Requests that cannot keep the texture and normal indices valid fail clearly.
            [charFixtureRoot, objCleanup] = testLoadShapeMesh.MakeFixtureRoot_(); %#ok<ASGLU>
            cellCases = { ...
                ["v 0 0 0"; "v 1 0 0"; "v 1 1 0"; "v 0 1 0"; "f 1 2 3 4"], 'AuxiliaryDataRequiresTriangles'; ...
                ["v 0 0 0"; "v 1 0 0"; "v 0 1 0"; "f +1 +2 +3"], 'AuxiliaryDataRequiresTriangles'; ...
                ["v 0 0 0"; "v 1 0 0"; "v 0 1 0"; "vt 0 0"; "f 1/1 2/1 3/2"], 'BadAuxiliaryIndex'; ...
                ["v 0 0 0"; "v 1 0 0"; "v 0 1 0"; "vt 0 0"; "vt nan 0"; "vt 0 1"; "f 1/1 2/2 3/3"], ...
                'BadObjAuxiliaryRecord'};
            for dCase = 1:height(cellCases)
                charObjPath = fullfile(charFixtureRoot, sprintf('invalid_%d.obj', dCase));
                testLoadShapeMesh.WriteTextFile_(charObjPath, cellCases{dCase, 1});
                self.verifyError(@() LoadShapeMesh(charObjPath, bRepairMesh=false, bReadAuxiliary=true), ...
                    ['LoadShapeMesh:', cellCases{dCase, 2}]);
            end
            self.verifyError(@() LoadShapeMesh(charObjPath, bRepairMesh=true, bReadAuxiliary=true), ...
                'LoadShapeMesh:RepairWithAuxiliaryDataUnsupported');
            self.verifyError(@() CShapeModel.LoadModelFromObj(charObjPath, false, bRepairMesh=true), ...
                'CShapeModel:RepairWithAuxiliaryDataUnsupported');

            charStlPath = fullfile(charFixtureRoot, 'binary.stl');
            testLoadShapeMesh.WriteBinaryStl_(charStlPath, 'binary');
            self.verifyError(@() LoadShapeMesh(charStlPath, bRepairMesh=false, ...
                bReadAuxiliary=true), 'LoadShapeMesh:AuxiliaryDataRequiresObj');
        end

        function TestTrailingFaceCommentAndSignedIndices(self)
            % A trailing comment and "+" signs leave the same triangle as plain indices.
            [charFixtureRoot, objCleanup] = testLoadShapeMesh.MakeFixtureRoot_(); %#ok<ASGLU>
            strVertices = ["v 0 0 0"; "v 1 0 0"; "v 0 1 0"];
            charCommentPath = fullfile(charFixtureRoot, 'comment.obj');
            testLoadShapeMesh.WriteTextFile_(charCommentPath, [strVertices; "f 1 2 3 # first face"]);
            charSignedPath = fullfile(charFixtureRoot, 'signed.obj');
            testLoadShapeMesh.WriteTextFile_(charSignedPath, [strVertices; "f +1 +2 +3"]);

            strComment = LoadShapeMesh(charCommentPath, bRepairMesh=false);
            strSigned = LoadShapeMesh(charSignedPath, bRepairMesh=false);

            self.verifyEqual(strComment.ui32FaceVertexIds, uint32([1, 2, 3]));
            self.verifyEqual(strSigned.ui32FaceVertexIds, uint32([1, 2, 3]));
        end

        function TestAuxiliaryDataWithManyFaceGroups(self)
            % 10001 faces, each in its own material group, keep their texture indices.
            [charFixtureRoot, objCleanup] = testLoadShapeMesh.MakeFixtureRoot_(); %#ok<ASGLU>
            dNumFaces = 10001;
            strGroupedFaces = repmat(["usemtl grey"; "f 1/1 2/2 3/3"], dNumFaces, 1);
            charObjPath = fullfile(charFixtureRoot, 'groups.obj');
            testLoadShapeMesh.WriteTextFile_(charObjPath, [ ...
                "v 0 0 0"; "v 1 0 0"; "v 0 1 0"; "vt 0 0"; "vt 1 0"; "vt 0 1"; strGroupedFaces]);

            strMesh = LoadShapeMesh(charObjPath, bRepairMesh=false, bReadAuxiliary=true);

            self.verifyEqual(strMesh.ui32FaceVertexIds, repmat(uint32([1, 2, 3]), dNumFaces, 1));
            self.verifyEqual(strMesh.ui32FaceTexCoordIds, repmat(uint32([1, 2, 3]), dNumFaces, 1));
            self.verifyEqual(strMesh.dTexCoords, [0, 0; 1, 0; 0, 1]);
        end

    end

    methods (Static, Access = private)
        function [charFixtureRoot, objCleanup] = MakeFixtureRoot_()
            charFixtureRoot = tempname;
            mkdir(charFixtureRoot);
            objCleanup = onCleanup(@() rmdir(charFixtureRoot, 's'));
        end

        function WriteTextFile_(charFilePath, strLines, charLineEnd)
            % charLineEnd defaults to LF; pass CR LF to write Windows line endings.
            if nargin < 3
                charLineEnd = newline;
            end
            i32FileId = fopen(charFilePath, 'w');
            assert(i32FileId > 0, 'testLoadShapeMesh:OpenFailed', ...
                'Could not create test fixture: %s', charFilePath);
            objCleanup = onCleanup(@() fclose(i32FileId));
            fprintf(i32FileId, '%s', join(strLines, string(charLineEnd)) + string(charLineEnd));
            clear objCleanup
        end

        function WriteBinaryStl_(charFilePath, charHeaderText)
            i32FileId = fopen(charFilePath, 'w', 'ieee-le');
            assert(i32FileId > 0, 'testLoadShapeMesh:OpenFailed', ...
                'Could not create test fixture: %s', charFilePath);
            objCleanup = onCleanup(@() fclose(i32FileId));

            ui8Header = zeros(80, 1, 'uint8');
            ui8HeaderText = uint8(charHeaderText);
            ui8Header(1:numel(ui8HeaderText)) = ui8HeaderText;
            fwrite(i32FileId, ui8Header, 'uint8');
            fwrite(i32FileId, uint32(1), 'uint32');
            fwrite(i32FileId, single([0; 0; 1]), 'float32');
            fwrite(i32FileId, single([0; 0; 0; 1; 0; 0; 0; 1; 0]), 'float32');
            fwrite(i32FileId, uint16(0), 'uint16');
            clear objCleanup
        end

        function dTriangleArea = ComputeTriangleAreas_(strMesh)
            ui32Faces = strMesh.ui32FaceVertexIds;
            dVertices = strMesh.dVerticesPos;
            dEdge1 = dVertices(double(ui32Faces(:, 2)), :) - ...
                dVertices(double(ui32Faces(:, 1)), :);
            dEdge2 = dVertices(double(ui32Faces(:, 3)), :) - ...
                dVertices(double(ui32Faces(:, 1)), :);
            dTriangleArea = 0.5 .* vecnorm(cross(dEdge1, dEdge2, 2), 2, 2);
        end
    end
end
