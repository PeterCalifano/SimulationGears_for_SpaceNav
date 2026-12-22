classdef testRayTracePointVisibilityEllipsLocalPA < matlab.unittest.TestCase
    %% DESCRIPTION
    % Check which triangles hide a point in RayTracePointVisibility_EllipsLocalPA. The point is at [0; 0; 2], on
    % the lit side. The camera looks down at it from [0; 0; 10]. The camera ray crosses the horizontal triangles
    % at z = 1 and z = 5 behind and in front of the point.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  First version.
    % -------------------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % RayTracePointVisibility_EllipsLocalPA.
    % -------------------------------------------------------------------------------------------------------------

    properties (Constant)
        % Vertices 1 to 3: triangle with the point as its first vertex; 4 to 6: behind; 7 to 9: in front
        dVertices_TB = [0, 1, 0, -3, 3, 0, -3, 3, 0; ...
                        0, 0, 1, -3, -3, 3, -3, -3, 3; ...
                        2, 2, 2, 1, 1, 1, 5, 5, 5]
        ui32Own    = uint32([1; 2; 3])
        ui32Behind = uint32([4; 5; 6])
        ui32Front  = uint32([7; 8; 9])
    end

    properties (TestParameter)
        % The own triangle of the point is left out of the search, or it is searched like the others
        bPointsAreMeshVertices = {true, false}
    end

    methods (Test)
        function testNearerTriangleHidesInEveryOrder(self, bPointsAreMeshVertices)
            for ui32Order = perms(uint32(1:3)).'
                ui32Faces = [self.ui32Own, self.ui32Behind, self.ui32Front];
                [bVisible, dPixels] = self.checkVertices_(uint32(1), ui32Faces(:, ui32Order), bPointsAreMeshVertices);
                self.verifyFalse(bVisible, mat2str(ui32Order.'));
                self.verifySize(dPixels, [2, 0]);
            end
        end

        function testFartherTriangleDoesNotHide(self, bPointsAreMeshVertices)
            for ui32Order = perms(uint32(1:2)).'
                ui32Faces = [self.ui32Own, self.ui32Behind];
                [bVisible, dPixels] = self.checkVertices_(uint32(1), ui32Faces(:, ui32Order), bPointsAreMeshVertices);
                self.verifyTrue(bVisible, mat2str(ui32Order.'));
                self.verifyEqual(dPixels, [320; 240], 'AbsTol', 1e-9);  % Principal point
            end
        end

        function testRejectedPointKeepsTheOccluderOfTheNext(self)
            % Vertex 7 is out of the field of view and belongs to the triangle in front of the point. The search
            % for the point leaves out the triangles of the point, not those of the rejected vertex.
            bVisible = self.checkVertices_(uint32([7, 1]), [self.ui32Own, self.ui32Front], true);
            self.verifyEqual(bVisible(:), [false; false]);
        end
    end

    methods (Access = private)
        function [bVisible, dPixels] = checkVertices_(self, ui32Points, ui32Faces, bPointsAreMeshVertices)
            % Run the function for some vertices with the given triangles.
            strCamera = struct('dKcam', [800, 0, 320; 0, 800, 240; 0, 0, 1], 'dResX', 640, 'dResY', 480, ...
                'dPosition_IN', [0; 0; 10], 'dDCM_INfromCAM', diag([1, -1, -1]));
            strTarget = struct('dDCM_INfromTB', eye(3), 'strShapeModel', ...
                struct('ui32triangVertexPtr', ui32Faces, 'dVerticesPos', self.dVertices_TB));

            [bVisible, dPixels] = RayTracePointVisibility_EllipsLocalPA(ui32Points, ...
                self.dVertices_TB(:, ui32Points), strTarget, strCamera, [0; 0; 1.5e11], ...
                struct('bPointsAreMeshVertices', bPointsAreMeshVertices));
        end
    end
end
