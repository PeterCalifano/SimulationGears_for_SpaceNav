classdef testSrpResponseLut < matlab.unittest.TestCase
    %% DESCRIPTION
    % Check the solar-pressure response table: nodal values, bilinear interpolation, convergence to the
    % panel model, derivatives, behaviour at the seam and the poles, and rejection of malformed tables.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Merge the Jacobian, pole and transverse scripts into
    %                                                 one unit-test class.
    % -------------------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % EvaluateSrpResponseLut, EvalJac_SrpResponseLut, ValidateSrpResponseLut, PackSrpResponseLut,
    % GenerateSrpLutDirections, ComputeQuadsModelSRP, ComputeFiniteDiffJacobian, BuildSrpLutTestFixture.
    % -------------------------------------------------------------------------------------------------------------

    properties (TestParameter)
        bTransverse = struct('radial_only', false, 'with_transverse', true)
    end

    methods (Test)
        function testNodesReproducePanelForce(self)
            % The pole nodes use a direction tilted by 1e-8 rad, so their tolerance is larger.
            [strLut, strHost] = BuildSrpLutTestFixture(false, true, 30);
            for ui32Elevation = uint32(1):uint32(numel(strHost.dElevation))
                dTolerance = 1e-12;
                if abs(strHost.dElevation(ui32Elevation)) == 90
                    dTolerance = 1e-7;
                end
                for ui32Azimuth = uint32(1):uint32(numel(strHost.dAzimuth))
                    dForce = EvaluateSrpResponseLut(SunDirection_(strHost.dAzimuth(ui32Azimuth), ...
                        strHost.dElevation(ui32Elevation)), strLut, true);
                    self.verifyEqual(dForce, ...
                        strHost.dForcePerPressure(:, ui32Elevation, ui32Azimuth), 'AbsTol', dTolerance);
                end
            end
        end

        function testInterpolationIsBilinear(self)
            % Interpolate the raw nodes with MATLAB; the evaluator then removes the part along the Sun line.
            [strLut, strHost] = BuildSrpLutTestFixture(false, true, 30);
            cellAxes = {strHost.dElevation, strHost.dAzimuth};
            objCoefficient = griddedInterpolant(cellAxes, strHost.dEffectiveCr);
            objTransverse = griddedInterpolant(cellAxes, ...
                permute(strHost.dTransverseForcePerPressure, [2, 3, 1]));
            for dSunDir_SCB = GenerateSrpLutDirections(uint32(96))
                dAzimuth = atan2d(dSunDir_SCB(2), dSunDir_SCB(1));
                dElevation = asind(dSunDir_SCB(3));
                dCoefficient = objCoefficient(dElevation, dAzimuth);
                dRawTransverse = squeeze(objTransverse(dElevation, dAzimuth));
                dTransverse = dRawTransverse - dSunDir_SCB * dot(dSunDir_SCB, dRawTransverse);

                [dForce, dActualCoeff, dActualTransverse] = EvaluateSrpResponseLut(dSunDir_SCB, strLut, true);
                self.verifyEqual(dActualCoeff, dCoefficient, 'AbsTol', 1e-12);
                self.verifyEqual(dActualTransverse, dTransverse, 'AbsTol', 1e-12);
                self.verifyEqual(dForce, dTransverse - 0.5 * dCoefficient * dSunDir_SCB, 'AbsTol', 1e-12);
                self.verifyEqual(EvaluateSrpResponseLut(dSunDir_SCB, strLut, false), ...
                    -0.5 * dCoefficient * dSunDir_SCB, 'AbsTol', 1e-12);
            end
        end

        function testTableConvergesToPanelModel(self)
            % Halving the grid step must reduce the RMS force error by more than two.
            dDirections = GenerateSrpLutDirections(uint32(256));
            dGridSteps = [12, 6, 3];
            dRmsError = zeros(1, 3);
            for ui32Grid = uint32(1):uint32(3)
                [strLut, ~, strPanel] = BuildSrpLutTestFixture(false, true, dGridSteps(ui32Grid));
                dErrors = zeros(1, size(dDirections, 2));
                for ui32Query = uint32(1):uint32(size(dDirections, 2))
                    dSunDir_SCB = dDirections(:, ui32Query);
                    dPanelForce = ComputeQuadsModelSRP(dSunDir_SCB, [1; 0; 0; 0], 1.0, zeros(3, 1), 1.0, ...
                        strPanel.dSCquadsArea, strPanel.dDiffSpecQuadsCoeffs, ...
                        strPanel.dQuadsNormals_SCB, strPanel.dQuadsPressCentre_SCB);
                    dErrors(ui32Query) = norm( ...
                        EvaluateSrpResponseLut(dSunDir_SCB, strLut, true) - dPanelForce);
                end
                dRmsError(ui32Grid) = rms(dErrors);
            end
            self.verifyLessThan(dRmsError(2:3), dRmsError(1:2) / 2.0);
            self.verifyLessThan(dRmsError(3), 1e-3);
        end

        function testJacobianMatchesFiniteDifferences(self, bTransverse)
            % The response depends on direction only: its Jacobian annihilates the query vector.
            strLut = BuildSrpLutTestFixture(false);
            ui32RegularCount = uint32(0);
            for dSunDir_SCB = GenerateSrpLutDirections(uint32(100))
                dQuery = 2.7 * dSunDir_SCB;
                [dJacobian, dCoeffGradient, dTransverseJac, dForce, ~, ~, bRegular] = ...
                    EvalJac_SrpResponseLut(dQuery, strLut, bTransverse);
                if ~bRegular
                    continue
                end
                ui32RegularCount = ui32RegularCount + 1;
                cellAnalytic = {dJacobian, dCoeffGradient, dTransverseJac};
                for ui32Output = uint32(1):uint32(3)
                    dNumeric = ComputeFiniteDiffJacobian( ...
                        @(dPos) EvaluateSrpResponseLut(dPos, strLut, bTransverse), dQuery, 1e-6, ui32Output, 3);
                    self.verifyEqual(cellAnalytic{ui32Output}, dNumeric, 'AbsTol', 2e-8);
                end
                self.verifyEqual(dForce, EvaluateSrpResponseLut(dQuery, strLut, bTransverse), 'AbsTol', 1e-13);
                self.verifyEqual(dJacobian * dQuery, zeros(3, 1), 'AbsTol', 1e-12);
                self.verifyEqual(EvalJac_SrpResponseLut(10 * dQuery, strLut, bTransverse), ...
                    dJacobian / 10, 'AbsTol', 1e-13);
            end
            self.verifyGreaterThan(ui32RegularCount, 90);
        end

        function testPolesHaveFiniteDerivatives(self, bTransverse)
            % Near a pole the table uses one tilted direction. Its derivative must match the force there,
            % and the force must not jump where the tilt starts.
            strLut = BuildSrpLutTestFixture(false);
            for dPoleSign = [-1, 1]
                for dOffset = [[0; 0], [1e-10; -2e-10]]
                    dQuery = [dOffset; dPoleSign];
                    [dJacobian, ~, ~, ~, ~, ~, bRegular] = EvalJac_SrpResponseLut(dQuery, strLut, bTransverse);
                    dForceFD = ComputeFiniteDiffJacobian( ...
                        @(dPos) EvaluateSrpResponseLut(dPos, strLut, bTransverse), dQuery, 2e-11);
                    self.verifyFalse(bRegular);
                    self.verifyEqual(dJacobian, dForceFD, 'AbsTol', 5e-4 * norm(dJacobian, 'fro'));
                end
                dInside = EvaluateSrpResponseLut([2.4999e-9; 0; dPoleSign], strLut, bTransverse);
                dOutside = EvaluateSrpResponseLut([2.5001e-9; 0; dPoleSign], strLut, bTransverse);
                self.verifyEqual(dInside, dOutside, 'AbsTol', 1e-7);
            end
        end

        function testSeamAndMagnitude(self)
            % The force is continuous across +/-180 deg and does not depend on the length of the query.
            strLut = BuildSrpLutTestFixture(false);
            self.verifyEqual(EvaluateSrpResponseLut(SunDirection_(-180 + 1e-7, 71), strLut, true), ...
                EvaluateSrpResponseLut(SunDirection_(180 - 1e-7, 71), strLut, true), 'AbsTol', 1e-8);
            dQuery = [0.5; 0.4; 0.7];
            dForce = EvaluateSrpResponseLut(dQuery, strLut, true);
            for dScale = [1e-300, 1e300]
                self.verifyEqual(EvaluateSrpResponseLut(dScale * dQuery, strLut, true), dForce, 'AbsTol', 1e-14);
            end
        end

        function testUnusedCapacityHasNoEffect(self)
            [strLut, strHost] = BuildSrpLutTestFixture(false, true, 30);
            strPadded = PackSrpResponseLut(strHost, ...
                ui32Capacity=uint32([361, 181]), ...
                bIncludeTransverse=true);
            for dQuery = [[0.3; -0.2; 0.8], [0; 0; -1]]
                [cellActual{1:3}] = EvaluateSrpResponseLut(dQuery, strPadded, true);
                [cellExpected{1:3}] = EvaluateSrpResponseLut(dQuery, strLut, true);
                self.verifyEqual(cellActual, cellExpected);
            end
        end

        function testInvalidTablesAreRejected(self)
            % Apply one change at a time to a valid table with spare capacity.
            [~, strHost] = BuildSrpLutTestFixture(false, true, 30);
            strLut = PackSrpResponseLut(strHost, ...
                ui32Capacity=uint32([20, 10]), ...
                bIncludeTransverse=true);
            cellChanges = {
                'MissingField',           @(strTmp) rmfield(strTmp, 'dEffectiveCr')
                'InvalidSchema',          @(strTmp) setfield(strTmp, 'charMetadata', 'host only')
                'InvalidSchema',          @(strTmp) setfield(strTmp, 'dEffectiveCr', single(strTmp.dEffectiveCr))
                'InvalidSchema',          @(strTmp) setfield(strTmp, 'dAzimuth', sparse(strTmp.dAzimuth))
                'CapacityExceeded',       @(strTmp) setfield(strTmp, 'ui32AzimuthCount', uint32(21))
                'InvalidAxes',            @(strTmp) setfield(strTmp, 'dAzimuth', {1}, -179)
                'InvalidAxes',            @(strTmp) setfield(strTmp, 'dElevation', {3}, -29)
                'InvalidUnits',           @(strTmp) setfield(strTmp, 'dReferenceArea_m2', -1)
                'InvalidValues',          @(strTmp) setfield(strTmp, 'dEffectiveCr', {2, 2}, -0.1)
                'InvalidValues',          @(strTmp) setfield(strTmp, 'dTransverseForcePerPressure', {2, 2, 2}, NaN)
                'InvalidBoundary',        @(strTmp) setfield(strTmp, 'dEffectiveCr', {3, 1}, 5)
                'InvalidBoundary',        @(strTmp) setfield(strTmp, 'dTransverseForcePerPressure', {1, 1, 2}, 1)
                'InconsistentProjection', @(strTmp) setfield(strTmp, 'dTransverseForcePerPressure', {3, 3, 2}, 1)
                'InvalidPadding',         @(strTmp) setfield(strTmp, 'dEffectiveCr', {10, 20}, 1)};
            for ui32Change = uint32(1):uint32(size(cellChanges, 1))
                strInvalid = cellChanges{ui32Change, 2}(strLut);
                self.verifyError(@() ValidateSrpResponseLut(strInvalid), ...
                    ['ValidateSrpResponseLut:', cellChanges{ui32Change, 1}], ...
                    func2str(cellChanges{ui32Change, 2}));
            end
            self.verifyError(@() EvaluateSrpResponseLut(zeros(3, 1), strLut, true), ...
                'EvaluateSrpResponseLut:ZeroDirection');
            self.verifyError(@() EvaluateSrpResponseLut([1; NaN; 0], strLut, true), ...
                'EvaluateSrpResponseLut:InvalidDirection');
        end
    end
end

function dSunDir_SCB = SunDirection_(dAzimuth, dElevation)
% Convert azimuth and elevation in degrees to a unit vector.
arguments (Input)
    dAzimuth   (1, 1) double
    dElevation (1, 1) double
end

arguments (Output)
    dSunDir_SCB (3, 1) double
end

dSunDir_SCB = [cosd(dElevation) * cosd(dAzimuth); cosd(dElevation) * sind(dAzimuth); sind(dElevation)];
end
