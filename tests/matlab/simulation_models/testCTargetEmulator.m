classdef testCTargetEmulator < matlab.unittest.TestCase
    %% DESCRIPTION
    % Check that CTargetEmulator samples mesh vertices and returns them by ID or by column.
    % The shape is a unit octahedron, so every expected point is a known vertex.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 15-12-2026  Pietro Califano, Claude (Opus 5.5)  Add the header and the test comments.
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Test the pose and the data structure.
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Give the pose to the constructor.
    % -------------------------------------------------------------------------------------------------------------

    properties (Constant)
        % Octahedron vertices as columns, in metres.
        dVertices_m = [1, -1, 0, 0, 0, 0; ...
                       0, 0, 1, -1, 0, 0; ...
                       0, 0, 0, 0, 1, -1];
        ui32Faces = uint32([1, 3, 5; 3, 2, 5; 2, 4, 5; 4, 1, 5; ...
                            3, 1, 6; 2, 3, 6; 4, 2, 6; 1, 4, 6]);
    end

    methods (TestMethodSetup)
        function fixRandomStream_(testCase)
            % Sampling draws from the global stream; restore the caller's state afterwards.
            strRngState = rng;
            testCase.addTeardown(@rng, strRngState);
            rng(7, "twister");
        end
    end

    methods (Test)
        function testSampledPointsAreMeshVertices(testCase)
            % Four sampled IDs are distinct vertex IDs, and each point is the vertex with that ID.
            objEmulator = CTargetEmulator(testCase.buildShapeModel_(), uint32(4));

            [dPoints_m, i32Ids] = objEmulator.GetPointsInTargetFrame();

            testCase.verifySize(i32Ids, [1, 4]);
            testCase.verifyEqual(numel(unique(i32Ids)), 4);
            testCase.verifyTrue(all(i32Ids >= 1 & i32Ids <= 6));
            testCase.verifyEqual(dPoints_m, testCase.dVertices_m(:, double(i32Ids)));
        end

        function testIdAndColumnQueriesReturnSamePoints(testCase)
            % Querying by sample column and by the returned vertex IDs gives the same points.
            objEmulator = CTargetEmulator(testCase.buildShapeModel_(), uint32(4));

            [dPointsByColumn_m, i32Ids] = objEmulator.GetPointsInTargetFrame(int32([3, 1]), true);
            [dPointsById_m, i32IdsCheck] = objEmulator.GetPointsInTargetFrame(i32Ids, false);

            testCase.verifyEqual(i32IdsCheck, i32Ids);
            testCase.verifyEqual(dPointsById_m, dPointsByColumn_m);
            testCase.verifyEqual(dPointsById_m, testCase.dVertices_m(:, double(i32Ids)));
        end

        function testUnsampledIdIsRejected(testCase)
            % A vertex ID that was not sampled raises an error.
            objEmulator = CTargetEmulator(testCase.buildShapeModel_(), uint32(4));
            [~, i32Ids] = objEmulator.GetPointsInTargetFrame();
            i32MissingId = int32(setdiff(1:6, double(i32Ids)));

            testCase.verifyError(@() objEmulator.GetPointsInTargetFrame(i32MissingId(1), false), ...
                ?MException);
        end

        function testRequestAboveVertexCountReturnsEveryVertex(testCase)
            % Requesting more points than vertices returns each of the six vertices once.
            objEmulator = CTargetEmulator(testCase.buildShapeModel_(), uint32(10));

            [dPoints_m, i32Ids] = objEmulator.GetPointsInTargetFrame();

            testCase.verifyEqual(sort(i32Ids), int32(1:6));
            testCase.verifyEqual(dPoints_m, testCase.dVertices_m(:, double(i32Ids)));
        end

        function testPoseIsReturnedInEveryForm(testCase)
            % A quarter turn about Z, set as a matrix, as a pose object or in the constructor. The quaternion
            % has its vector part first and gives the frame rotation (JPL): it is [0; 0; -1; 1] / sqrt(2) or its
            % negative.
            dPosition_W = [1; 2; 3];
            dDCM_WfromTB = [0, -1, 0; 1, 0, 0; 0, 0, 1];
            objEmulator = CTargetEmulator(testCase.buildShapeModel_(), uint32(0));
            cellPosed = {objEmulator.SetPose(dPosition_W, dDCM_WfromTB), ...
                objEmulator.SetPose3(SPose3(dPosition_W, dDCM_WfromTB)), ...
                CTargetEmulator(testCase.buildShapeModel_(), uint32(0), SPose3(dPosition_W, dDCM_WfromTB))};
            for dCase = 1:3
                [dPositionOut_W, dQuat_WfromTB] = cellPosed{dCase}.GetPose(EnumRotParams.QUAT_VSRPplus);
                testCase.verifyEqual(dPositionOut_W, dPosition_W);
                testCase.verifyEqual(abs(dot(dQuat_WfromTB, [0; 0; -1; 1] / sqrt(2))), 1, 'AbsTol', 1e-15);
                testCase.verifyEqual(cellPosed{dCase}.rotation(), dDCM_WfromTB);

                strTarget = cellPosed{dCase}.getTargetStruct();
                testCase.verifyEqual(strTarget.dTargetPos_IN, dPosition_W);
                testCase.verifyEqual(strTarget.dQuat_INfromTB, dQuat_WfromTB);
                testCase.verifyEqual(strTarget.strShapeModel.dVerticesPos, testCase.dVertices_m);
            end
        end
    end

    methods (Access = private)
        function objShapeModel = buildShapeModel_(testCase)
            strShape = struct( ...
                'ui32triangVertexPtr', testCase.ui32Faces.', ...
                'dVerticesPos', testCase.dVertices_m);
            objShapeModel = CShapeModel("struct", strShape, "m", "m", true, 'octahedron', true);
        end
    end
end
