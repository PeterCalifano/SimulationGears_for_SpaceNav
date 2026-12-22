classdef testFitSpherHarmCoeffToPolyhedrGrav < matlab.unittest.TestCase
    %% DESCRIPTION
    % Check the spherical-harmonic fit of a gravity field: recovery of known coefficients, the closed-form
    % degree-four terms of a cube, and the path from an OBJ file to cached coefficients.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Add closed-form cube coefficients; replace repeated
    %                                                 cache and smoke cases by one OBJ workflow.
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Fit samples on the polar axis and beside it.
    % -------------------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % FitGravityFieldExtSHEcoefficients, FitSpherHarmCoeffToPolyhedrGrav, CShapeModel,
    % RunFitSpherHarmonicsToPolyhedronGravityFromObj, BuildCubeMeshFixture.
    % -------------------------------------------------------------------------------------------------------------

    properties (Constant)
        dGravConst = 6.67430e-11;  % [m^3/(kg s^2)]
    end

    methods (Test)
        function testKnownCoefficientsAreRecovered(self)
            % Sample a random degree-six field on shells, on the polar axis and just beside it, and solve for
            % its coefficients.
            ui32Degree = uint32(6);
            dCoefficients = BuildRandomCoefficients_(ui32Degree, 16);
            dGravParam = 3.986004418e5;
            dBodyRadius = 6378.137;
            dSamplePos_TB = GenerateShellPointSet( ...
                dBodyRadius * [1.20, 1.45, 1.90, 2.60], uint32([140, 140, 140, 140]), 0.0);
            dSamplePos_TB = [dSamplePos_TB, 1.3 * dBodyRadius * [0, 0, 1e-9, 3e-5; 0, 0, 2e-9, -4e-5; 1, -1, 1, -1]];
            [dPotential, dAccel_TB] = EvalExtSphHarmSamplesInTargetFrame( ...
                dSamplePos_TB, ui32Degree, dCoefficients, dGravParam, dBodyRadius);

            [dFitted, strFitInfo] = FitGravityFieldExtSHEcoefficients( ...
                dSamplePos_TB, dPotential, dAccel_TB, ui32Degree, dGravParam, dBodyRadius);
            self.verifyEqual(dFitted, dCoefficients, 'AbsTol', 1e-15);
            self.verifyLessThan(strFitInfo.dAccRMSrel, 1e-12);  % The samples are exact
            self.verifyEqual(strFitInfo.ui32Rank, uint32(45));  % (6 + 1)^2 - 4 coefficients
            self.verifyFalse(strFitInfo.bUsedLeastNorm);
        end

        function testCubeCoefficientsMatchClosedForm(self)
            % For a cube with its corners on the reference sphere, C40 = -7/270 and C44 = C40/168.
            % Cubic symmetry removes the degrees two and three.
            [ui32Faces, dVerts] = BuildCubeMeshFixture();
            strGravityData = FitSpherHarmCoeffToPolyhedrGrav(ui32Faces, dVerts, uint32(6), ...
                NaN, 2000.0, self.dGravConst, NaN, uint32(1));

            dFitted = strGravityData.dCSlmCoeffCols;
            self.verifyEqual(strGravityData.dBodyRadiusRef, sqrt(3.0), 'RelTol', 1e-14);
            self.verifyEqual(strGravityData.dGravParam, self.dGravConst * 2000.0 * 8.0, 'RelTol', 1e-14);
            self.verifyEqual(dFitted(9, 1), -7.0 / 270.0, 'RelTol', 1e-2);
            self.verifyEqual(dFitted(13, 1), -7.0 / 270.0 / 168.0, 'RelTol', 1e-2);
            self.verifyEqual(dFitted(2:8, :), zeros(7, 2), 'AbsTol', 1e-5);
        end

        function testObjFileToCachedCoefficients(self)
            % Fit a tetrahedron read in kilometres, cache the result, and compare it with the polyhedron.
            objFolder = self.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            charObjPath = fullfile(objFolder.Folder, 'tetrahedron.obj');
            writelines(["v 1 1 1"; "v 1 -1 -1"; "v -1 1 -1"; "v -1 -1 1"; ...
                        "f 1 2 3"; "f 1 4 2"; "f 1 3 4"; "f 2 4 3"], charObjPath);

            strOutputs = RunFitSpherHarmonicsToPolyhedronGravityFromObj(charObjPath, uint32(4), ...
                charInputUnit="km", ...
                charTargetUnitOutput="km", ...
                dDensity=2500.0e9, ...
                ui32MaxFitIterations=uint32(2), ...
                ui32NumHoldoutShells=uint32(3), ...
                ui32HoldoutPtsPerShell=uint32(48), ...
                bCacheOnShapeModel=true, ...
                bShowMeshFigure=true, ...
                bShowConvergenceFigure=true, ...
                bShowHoldoutFigure=true, ...
                bVerbose=false);
            self.addTeardown(@() close(struct2array(strOutputs.strFigureHandles)));

            % The tetrahedron volume is 8/3; G is 6.6743e-20 km^3/(kg s^2) without an explicit value.
            strCached = strOutputs.objShapeModel.getSphericalHarmonicsGravityData();
            self.verifyEqual(strCached.dGravParam, 6.67430e-20 * 2500.0e9 * 8.0 / 3.0, 'RelTol', 1e-12);
            self.verifyEqual(strCached.dCSlmCoeffCols, strOutputs.strSHgravityData.dCSlmCoeffCols);
            self.verifyLessThan(strOutputs.strDiagnostics.strMetrics.dAccRMSrel, 0.25);
            self.verifyLessThan(strOutputs.strDiagnostics.strMetrics.dPotentialRMSrel, 0.20);
            self.verifyTrue(all(isgraphics(struct2array(strOutputs.strFigureHandles), 'figure')));

            % The omitted degrees are largest near the body, so only the inner shells get more samples.
            ui32Points = strOutputs.strSHgravityData.strFitStats.ui32TrainPtsPerShellHistory;
            self.verifyGreaterThan(ui32Points(2, 1), ui32Points(1, 1));
            self.verifyEqual(ui32Points(2, end), ui32Points(1, end));
        end

        function testInvalidBodiesAreRejected(self)
            % Reject a mesh away from its centre of mass and a mass that contradicts the density.
            [ui32Faces, dVerts] = BuildCubeMeshFixture();
            self.verifyError(@() FitSpherHarmCoeffToPolyhedrGrav(ui32Faces, dVerts + [0.1, 0, 0], ...
                uint32(4), NaN, 2500.0, self.dGravConst, NaN, uint32(1)), ...
                'FitSpherHarmCoeffToPolyhedrGrav:NonCenteredMesh');
            self.verifyError(@() FitSpherHarmCoeffToPolyhedrGrav(ui32Faces, dVerts, ...
                uint32(4), 1.0, 2000.0, self.dGravConst, NaN, uint32(1)), ...
                'FitSpherHarmCoeffToPolyhedrGrav:InconsistentMassInputs');
        end
    end
end

function dCoefficients = BuildRandomCoefficients_(ui32MaxDegree, dSeed)
% Draw unnormalized [C, S] coefficients that decrease with degree. The first row stays zero.
arguments (Input)
    ui32MaxDegree (1, 1) uint32
    dSeed         (1, 1) double
end

arguments (Output)
    dCoefficients (:, 2) double
end

objStream = RandStream('mt19937ar', 'Seed', dSeed);
dMaxDegree = double(ui32MaxDegree);
dCoefficients = zeros((dMaxDegree + 1) * (dMaxDegree + 2) / 2 - 2, 2);
for dDegree = 2:dMaxDegree
    dRows = dDegree * (dDegree + 1) / 2 - 1 + (0:dDegree);
    dCoefficients(dRows, :) = 1e-4 / dDegree^2 * randn(objStream, dDegree + 1, 2);
    dCoefficients(dRows(1), 2) = 0;
end
end
