classdef testRayTriangleIntersection < matlab.unittest.TestCase
    %% DESCRIPTION
    % Check the Moller-Trumbore ray/triangle functions on random triangles with known barycentric
    % coordinates, at edges and vertices, for misses and for the one-sided test.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Merge the repeated hit and miss cases; add the
    %                                              signed-range function.
    % -------------------------------------------------------------------------------------------------------------

    properties (Constant)
        dVertices = [0, 1, 0; 0, 0, 1; 0, 0, 0];  % Triangle in the plane z = 0, normal +Z
    end

    methods (Test)
        function testRandomHitsRecoverKnownPoint(testCase)
            % The ray starts at a known distance from a point with chosen barycentric coordinates.
            strInitialRng = rng(99, 'twister');
            testCase.addTeardown(@() rng(strInitialRng));
            for idT = 1:30
                dTriangle = 4 * randn(3, 1) + [zeros(3, 1), randn(3, 2)];
                dU = 0.05 + 0.4 * rand();
                dV = 0.05 + (0.9 - dU) * rand();
                dTarget = dTriangle * [1 - dU - dV; dU; dV];
                dNormal = cross(dTriangle(:, 2) - dTriangle(:, 1), dTriangle(:, 3) - dTriangle(:, 1));
                dDirection = -dNormal / norm(dNormal) + 0.2 * randn(3, 1);
                dDirection = dDirection / norm(dDirection);
                dDistance = 1 + rand();
                [bHit, dUhit, dVhit, dRange, dPoint] = RayTriangleIntersection_MollerTrumbore( ...
                    dTarget - dDistance * dDirection, dDirection, ...
                    dTriangle(:, 1), dTriangle(:, 2), dTriangle(:, 3));
                testCase.verifyTrue(bHit);
                testCase.verifyEqual([dUhit, dVhit, dRange], [dU, dV, dDistance], 'AbsTol', 1e-10);
                testCase.verifyEqual(dPoint, dTarget, 'AbsTol', 1e-10);
            end
        end

        function testEdgesAndVerticesBelongToTriangle(testCase)
            % Edge midpoints and vertices are hits; a point just outside each edge is a miss.
            dInside = [0.5, 0, 0.5, 0, 1, 0; 0, 0.5, 0.5, 0, 0, 1];
            dOutside = [0.5, -1e-9, 0.5 + 1e-9; -1e-9, 0.5, 0.5 + 1e-9];
            for dPoint = dInside
                [bHit, dU, dV] = Trace_(testCase, [dPoint; 3], [0; 0; -1]);
                testCase.verifyTrue(bHit);
                testCase.verifyEqual([dU; dV], dPoint, 'AbsTol', 1e-15);
            end
            for dPoint = dOutside
                testCase.verifyFalse(Trace_(testCase, [dPoint; 3], [0; 0; -1]));
            end
        end

        function testMissGivesZeroOutputs(testCase)
            % Ray parallel to the plane, and triangle behind the origin from both sides.
            dOrigins = [0.3, 0.2, 0.2; 0.3, 0.2, 0.2; 1, 5, -5];
            dDirections = [1, 0, 0; 0, 0, 0; 0, 1, -1];
            for idC = 1:3
                for bTwoSided = [false, true]
                    [bHit, dU, dV, dRange, dPoint] = ...
                        Trace_(testCase, dOrigins(:, idC), dDirections(:, idC), bTwoSided);
                    testCase.verifyFalse(bHit);
                    testCase.verifyEqual([dU; dV; dRange; dPoint], zeros(6, 1));
                end
            end
        end

        function testOneSidedModeCullsBackFace(testCase)
            % The normal is +Z: a ray along -Z sees the front face, a ray along +Z the back face.
            testCase.verifyTrue(Trace_(testCase, [0.2; 0.2; 5], [0; 0; -1], false));
            testCase.verifyFalse(Trace_(testCase, [0.2; 0.2; -5], [0; 0; 1], false));
            testCase.verifyTrue(Trace_(testCase, [0.2; 0.2; -5], [0; 0; 1], true));
        end

        function testLineFunctionReturnsSignedRange(testCase)
            % RayTwoSidedTriangleIntersection_MollerTrembore also accepts a triangle behind the origin
            % and reports it with a negative range.
            [bHit, dU, dV, dRange, dPoint] = RayTwoSidedTriangleIntersection_MollerTrembore( ...
                [0.2; 0.3; 9], [0; 0; 1], testCase.dVertices(:, 1), ...
                testCase.dVertices(:, 2), testCase.dVertices(:, 3));
            testCase.verifyTrue(bHit);
            testCase.verifyEqual([dU, dV, dRange], [0.2, 0.3, -9], 'AbsTol', 1e-15);
            testCase.verifyEqual(dPoint, [0.2; 0.3; 0], 'AbsTol', 1e-15);
        end
    end
end

function [bHit, dU, dV, dRange, dPoint] = Trace_(testCase, dOrigin, dDirection, bTwoSided)
%% DESCRIPTION
% Intersect one ray with the triangle of the test class.
% -------------------------------------------------------------------------------------------------------------
if nargin < 4
    bTwoSided = true;
end
[bHit, dU, dV, dRange, dPoint] = RayTriangleIntersection_MollerTrumbore(dOrigin, dDirection, ...
    testCase.dVertices(:, 1), testCase.dVertices(:, 2), testCase.dVertices(:, 3), bTwoSided);
end
