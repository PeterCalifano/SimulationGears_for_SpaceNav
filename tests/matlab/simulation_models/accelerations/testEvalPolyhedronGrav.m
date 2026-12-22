classdef testEvalPolyhedronGrav < matlab.unittest.TestCase
    %% DESCRIPTION
    % Check the constant-density polyhedron potential, acceleration, Jacobian and Laplacian against the
    % closed form at the centre of a cube, the point-mass limit and finite differences.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Replace size, sign and timing checks by the cube
    %                                                 centre reference and interior points.
    % -------------------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % EvalPolyhedronGrav, ComputePolyhedronFaceEdgeData, BuildCubeMeshFixture,
    % ComputeFiniteDiffJacobian.
    % -------------------------------------------------------------------------------------------------------------

    properties (Constant)
        dGravConst = 6.67430e-11;  % [m^3/(kg s^2)]
        dDensity   = 2000.0;       % [kg/m^3]
    end

    methods (Test)
        function testCubeCentreMatchesClosedForm(self)
            % At the centre of a cube with side a: U = G rho a^2 (6 asinh(1/sqrt(2)) - pi/2). The
            % acceleration vanishes, and symmetry gives the Hessian -4 pi G rho / 3 on each axis.
            [ui32Faces, dVerts] = BuildCubeMeshFixture();
            [dAccel, dJacobian, dPotential, dLaplacian] = self.EvaluateMesh_(zeros(3, 1), ui32Faces, dVerts);

            dGRho = self.dGravConst * self.dDensity;
            self.verifyEqual(dPotential, dGRho * 4.0 * (6.0 * asinh(1.0 / sqrt(2.0)) - pi / 2), 'RelTol', 1e-13);
            self.verifyEqual(dAccel, zeros(3, 1), 'AbsTol', 1e-14 * dGRho);
            self.verifyEqual(dLaplacian, -4.0 * pi * dGRho, 'RelTol', 1e-13);
            self.verifyEqual(dJacobian, -4.0 / 3.0 * pi * dGRho * eye(3), 'AbsTol', 1e-13 * dGRho);
        end

        function testFarFieldIsPointMass(self)
            % The cube has no quadrupole, so 130 half-sides away the point-mass error is below 1e-8.
            [ui32Faces, dVerts] = BuildCubeMeshFixture();
            dFieldPoint = [100.0; 50.0; 70.0];
            dAccel = self.EvaluateMesh_(dFieldPoint, ui32Faces, dVerts);

            dPointMass = -self.dGravConst * self.dDensity * 8.0 * dFieldPoint / norm(dFieldPoint)^3;
            self.verifyEqual(dAccel, dPointMass, 'AbsTol', 1e-7 * norm(dPointMass));
        end

        function testFieldDerivativesAgree(self)
            % Differentiate the potential and the acceleration outside, in the plane of a face, and inside.
            [ui32CubeFaces, dCubeVerts] = BuildCubeMeshFixture();
            dTetraVerts = [1, 1, 1; 1, -1, -1; -1, 1, -1; -1, -1, 1];
            ui32TetraFaces = uint32([1, 2, 3; 1, 4, 2; 1, 3, 4; 2, 4, 3]);
            dGRho = self.dGravConst * self.dDensity;
            cellCases = {[1.5; 3.0; 2.5], ui32CubeFaces, dCubeVerts, 0.0; ...
                         [1.0; 3.0; 0.5], ui32CubeFaces, dCubeVerts, 0.0; ...
                         [2.0; -1.5; 0.7], ui32TetraFaces, dTetraVerts, 0.0; ...
                         [0.2; -0.3; 0.1], ui32TetraFaces, dTetraVerts, -4.0 * pi * dGRho};

            for ui32Case = uint32(1):uint32(size(cellCases, 1))
                [dPoint, ui32Faces, dVerts, dExpectedLaplacian] = cellCases{ui32Case, :};
                [dAccel, dJacobian, ~, dLaplacian] = self.EvaluateMesh_(dPoint, ui32Faces, dVerts);

                dStep = 1e-5;
                fcnField = @(dPos) self.EvaluateMesh_(dPos, ui32Faces, dVerts);
                dGradientFD = ComputeFiniteDiffJacobian(fcnField, dPoint, dStep, 3, 3).';
                dJacobianFD = ComputeFiniteDiffJacobian(fcnField, dPoint, dStep);

                charCase = sprintf('Case %u differs.', ui32Case);
                self.verifyEqual(dAccel, dGradientFD, 'AbsTol', 1e-8 * dGRho, charCase);
                self.verifyEqual(dJacobian, dJacobianFD, 'AbsTol', 1e-8 * dGRho, charCase);
                self.verifyEqual(dLaplacian, dExpectedLaplacian, 'AbsTol', 1e-12 * dGRho, charCase);
                self.verifyEqual(trace(dJacobian), dExpectedLaplacian, 'AbsTol', 1e-12 * dGRho, charCase);
            end
        end

        function testInvalidMeshesAreRejected(self)
            % Reject inward normals, an open surface and one reversed face.
            [ui32Faces, dVerts] = BuildCubeMeshFixture();
            self.verifyError(@() ComputePolyhedronFaceEdgeData(ui32Faces(:, [1, 3, 2]), dVerts), ...
                'ComputePolyhedronFaceEdgeData:InvalidFaceOrientation');
            self.verifyError(@() ComputePolyhedronFaceEdgeData(ui32Faces(1:end-1, :), dVerts), ...
                'ComputePolyhedronFaceEdgeData:NonManifoldMesh');

            ui32Reversed = ui32Faces;
            ui32Reversed(1, :) = ui32Reversed(1, [1, 3, 2]);
            self.verifyError(@() ComputePolyhedronFaceEdgeData(ui32Reversed, dVerts), ...
                'ComputePolyhedronFaceEdgeData:InconsistentFaceWinding');
        end
    end

    methods (Access = private)
        function [dAccel, dJacobian, dPotential, dLaplacian] = EvaluateMesh_(self, dPoint, ui32Faces, dVerts)
            % Prepare the face and edge data and evaluate the field at one point.
            [ui32Edges, dEdgeDyadics, dFaceDyadics] = ComputePolyhedronFaceEdgeData(ui32Faces, dVerts);
            [dAccel, dJacobian, dPotential, dLaplacian] = EvalPolyhedronGrav(dPoint, ui32Faces, dVerts, ...
                self.dDensity, ui32Edges, dEdgeDyadics, dFaceDyadics, self.dGravConst);
        end
    end
end
