classdef testExtSHE_CrossValidation < matlab.unittest.TestCase
    %% DESCRIPTION
    % Check the exterior spherical-harmonic field: potential against MATLAB Legendre functions, the
    % closed-form J2 acceleration, polar limits, derivatives, unit scaling and compiled parity.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Replace the comparison with the deprecated evaluator
    %                                                 by Legendre sums; build one MEX for all entry points.
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Reject the spherical gradient on the polar axis.
    % -------------------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % EvalExtSphHarmExpInTargetFrame, EvalExtSphericalHarmExpCore,
    % EvalJac_ExtSphHarmExpInTargetFrame, EvalExtSphHarmExpInWorldFrame, MapSphericalGradientToCartesian,
    % ComputeFiniteDiffJacobian, MATLAB Coder.
    % -------------------------------------------------------------------------------------------------------------

    properties (Constant)
        dMuEarth     = 398600.4418;  % [km^3/s^2]
        dRadiusEarth = 6378.137;     % [km]
    end

    properties (TestParameter)
        dTestPosition = struct( ...
            'equatorial', [6800; 0; 0], ...
            'north_pole', [0; 0; 6800], ...
            'near_south_pole', [1e-8; 2e-8; -6800], ...
            'mid_latitude', [4000; -3000; 4500], ...
            'high_latitude', [-1000; 500; 6500]);
    end

    methods (Test)
        function testPotentialAndGradientMatchLegendreSum(self)
            % Differentiate the Legendre sum in range, latitude and longitude for random coefficients.
            ui32Degree = uint32(10);
            dCoefficients = BuildRandomCoefficients_(ui32Degree, 42);
            for dSpherical = [[7300.0; 0.43; -1.27], [9000.0; -1.1; 2.6]]
                fcnPotential = @(dCoords) LegendreSum_(dCoords, ui32Degree, dCoefficients, ...
                                                       self.dMuEarth, self.dRadiusEarth);
                dExpected = fcnPotential(dSpherical);
                dSteps = [1e-2; 1e-6; 1e-6];  % [km; rad; rad]
                dGradientFD = ComputeFiniteDiffJacobian( ...
                    @(dScaled) fcnPotential(dSpherical + dSteps .* dScaled), zeros(3, 1), 1.0).' ./ dSteps;

                [dCorePotential, dCoreGradient] = EvalExtSphericalHarmExpCore( ...
                    dSpherical(1), dSpherical(2), dSpherical(3), ui32Degree, dCoefficients, ...
                    self.dMuEarth, self.dRadiusEarth);
                self.verifyEqual(dCorePotential, dExpected, 'RelTol', 1e-12);
                self.verifyEqual(dCoreGradient, dGradientFD, 'RelTol', 1e-7);

                % The Cartesian evaluator uses a separate recursion for the same field.
                dPosition = dSpherical(1) * [cos(dSpherical(2)) * cos(dSpherical(3)); ...
                                             cos(dSpherical(2)) * sin(dSpherical(3)); ...
                                             sin(dSpherical(2))];
                [dPotential, dAccel] = EvalExtSphHarmExpInTargetFrame( ...
                    dPosition, ui32Degree, dCoefficients, self.dMuEarth, self.dRadiusEarth);
                self.verifyEqual(dPotential, dExpected, 'RelTol', 1e-12);
                self.verifyEqual(dAccel, MapSphericalGradientToCartesian(dPosition, dCoreGradient), ...
                    'AbsTol', 1e-12 * norm(dAccel));
            end
        end

        function testJ2AccelerationMatchesClosedForm(self, dTestPosition)
            dJ2 = 1.08263e-3;
            dCoefficients = zeros(4, 2);
            dCoefficients(2, 1) = -dJ2;  % Unnormalized C20
            [~, dAccel] = EvalExtSphHarmExpInTargetFrame( ...
                dTestPosition, uint32(2), dCoefficients, self.dMuEarth, self.dRadiusEarth);

            dRange = norm(dTestPosition);
            dSinLatSq = (dTestPosition(3) / dRange)^2;
            dExpected = -1.5 * dJ2 * self.dMuEarth * self.dRadiusEarth^2 / dRange^5 * ...
                (dTestPosition .* [1 - 5 * dSinLatSq; 1 - 5 * dSinLatSq; 3 - 5 * dSinLatSq]);
            self.verifyEqual(dAccel, dExpected, 'AbsTol', 1e-12 * norm(dExpected));
        end

        function testDegree16DerivativesAndUnits(self, dTestPosition)
            % Differentiate potential and acceleration, then repeat the evaluation in metres.
            ui32Degree = uint32(16);
            dCoefficients = BuildRandomCoefficients_(ui32Degree, 27);
            fcnField = @(dPos) EvalExtSphHarmExpInTargetFrame( ...
                dPos, ui32Degree, dCoefficients, self.dMuEarth, self.dRadiusEarth);
            [~, dAccel] = fcnField(dTestPosition);
            dJacobian = EvalJac_ExtSphHarmExpInTargetFrame( ...
                dTestPosition, ui32Degree, dCoefficients, self.dMuEarth, self.dRadiusEarth);

            dGradientFD = ComputeFiniteDiffJacobian(fcnField, dTestPosition, 7e-3).';
            dJacobianFD = ComputeFiniteDiffJacobian(fcnField, dTestPosition, 7e-3, 2, 2);
            dJacobianNorm = norm(dJacobian, 'fro');
            self.verifyEqual(dAccel, dGradientFD, 'AbsTol', 2e-7 * norm(dAccel));
            self.verifyEqual(dJacobian, dJacobianFD, 'AbsTol', 2e-7 * dJacobianNorm);
            self.verifyEqual(dJacobian, dJacobian.', 'AbsTol', 2e-13 * dJacobianNorm);
            self.verifyEqual(trace(dJacobian), 0.0, 'AbsTol', 2e-13 * dJacobianNorm);

            [~, dMetreAccel] = EvalExtSphHarmExpInTargetFrame( ...
                1e3 * dTestPosition, ui32Degree, dCoefficients, 1e9 * self.dMuEarth, 1e3 * self.dRadiusEarth);
            dMetreJacobian = EvalJac_ExtSphHarmExpInTargetFrame( ...
                1e3 * dTestPosition, ui32Degree, dCoefficients, 1e9 * self.dMuEarth, 1e3 * self.dRadiusEarth);
            self.verifyEqual(dMetreAccel, 1e3 * dAccel, 'RelTol', 2e-12, 'AbsTol', 1e-20);
            self.verifyEqual(dMetreJacobian, dJacobian, 'RelTol', 2e-12, 'AbsTol', 1e-24);
        end

        function testPolesMatchAxisExpansion(self)
            % On the axis, only the orders 0, 1 and 2 contribute to the first and second derivatives.
            ui32Degree = uint32(16);
            dCoefficients = BuildRandomCoefficients_(ui32Degree, 31);
            for dRange = [-6800, 6800]
                [dExpectedAccel, dExpectedJacobian] = EvaluatePoleField_( ...
                    dRange, ui32Degree, dCoefficients, self.dMuEarth, self.dRadiusEarth);
                [~, dAccel] = EvalExtSphHarmExpInTargetFrame( ...
                    [0; 0; dRange], ui32Degree, dCoefficients, self.dMuEarth, self.dRadiusEarth);
                dJacobian = EvalJac_ExtSphHarmExpInTargetFrame( ...
                    [0; 0; dRange], ui32Degree, dCoefficients, self.dMuEarth, self.dRadiusEarth);
                self.verifyEqual(dAccel, dExpectedAccel, 'RelTol', 2e-12, 'AbsTol', 1e-20);
                self.verifyEqual(dJacobian, dExpectedJacobian, 'RelTol', 2e-12, 'AbsTol', 1e-24);
            end
        end

        function testWorldFrameFieldFollowsBodyRotation(self)
            % Rotate the body and differentiate the potential along the world axes.
            ui32Degree = uint32(4);
            dCoefficients = BuildRandomCoefficients_(ui32Degree, 5);
            dDCM_WfromTB = [cosd(35), -sind(35), 0; sind(35), cosd(35), 0; 0, 0, 1] * ...
                [1, 0, 0; 0, cosd(50), -sind(50); 0, sind(50), cosd(50)];
            dPosition_TB = [4000; -3000; 4500];
            dPosition_W = dDCM_WfromTB * dPosition_TB;
            fcnField = @(dPos_W) EvalExtSphHarmExpInWorldFrame( ...
                dPos_W, dDCM_WfromTB, ui32Degree, dCoefficients, self.dMuEarth, self.dRadiusEarth);
            [dPotential, dAccel_W, ~, dMappedPosition_TB] = fcnField(dPosition_W);

            dGradientFD = ComputeFiniteDiffJacobian(fcnField, dPosition_W, 1e-2).';
            self.verifyEqual(dPotential, EvalExtSphHarmExpInTargetFrame( ...
                dPosition_TB, ui32Degree, dCoefficients, self.dMuEarth, self.dRadiusEarth), 'RelTol', 1e-12);
            self.verifyEqual(dMappedPosition_TB, dPosition_TB, 'AbsTol', 1e-11);
            self.verifyEqual(dAccel_W, dGradientFD, 'AbsTol', 2e-7 * norm(dAccel_W));
        end

        function testCompiledEvaluatorsMatchMatlab(self)
            % Compiled code uses its own recursion loop. Change the active degree and coefficient rows.
            self.assumeTrue(license('test', 'MATLAB_Coder') == 1, 'MATLAB Coder is not available.');
            objFolder = self.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            dCoefficients = BuildRandomCoefficients_(uint32(16), 33);
            objCoeffType = coder.typeof(0, size(dCoefficients), [true, false]);
            cellFieldTypes = {zeros(3, 1), uint32(0), objCoeffType, 0, 0};
            codegen('-config', coder.config('mex'), '-d', fullfile(objFolder.Folder, 'build'), ...
                '-o', fullfile(objFolder.Folder, 'ExtSphHarm_mex'), ...
                'EvalExtSphHarmExpInTargetFrame', '-args', cellFieldTypes, '-nargout', '2', ...
                'EvalJac_ExtSphHarmExpInTargetFrame', '-args', cellFieldTypes, ...
                'EvalExtSphericalHarmExpCore', '-args', [{0, 0, 0}, cellFieldTypes(2:5)]);
            self.applyFixture(matlab.unittest.fixtures.PathFixture(objFolder.Folder));
            self.addTeardown(@() clear('ExtSphHarm_mex'));
            fcnMex = str2func('ExtSphHarm_mex');

            for ui32Degree = uint32([0, 2, 16])
                dActiveRows = max(0, (double(ui32Degree) + 1) * (double(ui32Degree) + 2) / 2 - 2);
                cellField = {ui32Degree, dCoefficients(1:dActiveRows, :), self.dMuEarth, self.dRadiusEarth};
                for dPosition = [[0; 0; 6800], [4000; -3000; 4500]]
                    [dPotential, dAccel] = EvalExtSphHarmExpInTargetFrame(dPosition, cellField{:});
                    [dMexPotential, dMexAccel] = fcnMex( ...
                        'EvalExtSphHarmExpInTargetFrame', dPosition, cellField{:});
                    dJacobian = EvalJac_ExtSphHarmExpInTargetFrame(dPosition, cellField{:});
                    dMexJacobian = fcnMex('EvalJac_ExtSphHarmExpInTargetFrame', dPosition, cellField{:});
                    self.verifyEqual(dMexPotential, dPotential, 'RelTol', 2e-12);
                    self.verifyEqual(dMexAccel, dAccel, 'AbsTol', 2e-12 * norm(dAccel));
                    self.verifyEqual(dMexJacobian, dJacobian, 'AbsTol', 2e-12 * norm(dJacobian));
                end
            end
            [dPotential, dGradient] = EvalExtSphericalHarmExpCore(7300, 0.4, -1.2, cellField{:});
            [dMexPotential, dMexGradient] = fcnMex('EvalExtSphericalHarmExpCore', 7300, 0.4, -1.2, cellField{:});
            self.verifyEqual([dMexPotential; dMexGradient], [dPotential; dGradient], 'RelTol', 1e-12);
        end

        function testInvalidInputsAreRejected(self)
            % Reject the origin, a table with fewer rows than the requested degree needs, and a spherical
            % gradient on the polar axis, where it does not define the horizontal components.
            dPosition = [4000; 3000; 4500];
            cellConstants = {self.dMuEarth, self.dRadiusEarth};
            self.verifyError(@() EvalJac_ExtSphHarmExpInTargetFrame( ...
                zeros(3, 1), uint32(4), zeros(13, 2), cellConstants{:}), ...
                'EvalJac_ExtSphHarmExpInTargetFrame:ZeroPosition');
            self.verifyError(@() EvalJac_ExtSphHarmExpInTargetFrame( ...
                dPosition, uint32(4), zeros(3, 2), cellConstants{:}), ...
                'EvalJac_ExtSphHarmExpInTargetFrame:InsufficientCoefficients');
            self.verifyError(@() EvalExtSphHarmExpInTargetFrame( ...
                zeros(3, 1), uint32(4), zeros(13, 2), cellConstants{:}), ...
                'EvalExtSphHarmExpInTargetFrame:ZeroPosition');
            self.verifyError(@() EvalExtSphHarmExpInTargetFrame( ...
                dPosition, uint32(4), zeros(3, 2), cellConstants{:}), ...
                'EvalExtSphHarmExpInTargetFrame:InsufficientCoefficients');
            self.verifyError(@() EvalExtSphericalHarmExpCore( ...
                7000, 0, 0, uint32(4), zeros(3, 2), cellConstants{:}), ...
                'EvalExtSphericalHarmExpCore:InsufficientCoefficients');
            self.verifyError(@() MapSphericalGradientToCartesian([0; 0; -7000], [1; 2; 0]), ...
                'MapSphericalGradientToCartesian:PolarAxis');
        end
    end
end

function dCoefficients = BuildRandomCoefficients_(ui32MaxDegree, dSeed)
% Draw normalized [C, S] coefficients of size 1e-6 and remove the normalization.
% Rows run over degree and order; the first row is the unused degree-one term.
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
    for dOrder = 0:dDegree
        dScale = sqrt((2 - (dOrder == 0)) * (2 * dDegree + 1) * ...
            factorial(dDegree - dOrder) / factorial(dDegree + dOrder));
        dCoefficients(dDegree * (dDegree + 1) / 2 - 1 + dOrder, :) = ...
            1e-6 * dScale * randn(objStream, 1, 2) .* [1, dOrder > 0];
    end
end
end

function dPotential = LegendreSum_(dSpherical, ui32MaxDegree, dCoefficients, dGravParam, dBodyRadius)
% Sum the exterior expansion with MATLAB Legendre functions, without the central term.
arguments (Input)
    dSpherical    (3, 1) double  % [range; latitude; longitude]
    ui32MaxDegree (1, 1) uint32
    dCoefficients (:, 2) double
    dGravParam    (1, 1) double
    dBodyRadius   (1, 1) double
end

arguments (Output)
    dPotential (1, 1) double
end

dPotential = 0;
for dDegree = 2:double(ui32MaxDegree)
    dOrders = 0:dDegree;

    % MATLAB includes the Condon-Shortley phase, which geodesy leaves out.
    dLegendre = legendre(dDegree, sin(dSpherical(2))) .* (-1).^dOrders.';
    dRows = dDegree * (dDegree + 1) / 2 - 1 + dOrders;
    dLongitudeTerm = dCoefficients(dRows, 1) .* cos(dOrders.' * dSpherical(3)) + ...
        dCoefficients(dRows, 2) .* sin(dOrders.' * dSpherical(3));
    dPotential = dPotential + dGravParam / dSpherical(1) * (dBodyRadius / dSpherical(1))^dDegree * ...
        sum(dLegendre .* dLongitudeTerm);
end
end

function [dAccel, dHessian] = EvaluatePoleField_(dAxialPos, ui32MaxDegree, dCoefficients, dGravParam, dBodyRadius)
% Expand the field about the polar axis: zonal terms, then orders one and two.
arguments (Input)
    dAxialPos     (1, 1) double
    ui32MaxDegree (1, 1) uint32
    dCoefficients (:, 2) double
    dGravParam    (1, 1) double
    dBodyRadius   (1, 1) double
end

arguments (Output)
    dAccel   (3, 1) double
    dHessian (3, 3) double
end

dAccel = zeros(3, 1);
dHessian = zeros(3);
dRange = abs(dAxialPos);
dSign = sign(dAxialPos);
for dDegree = 2:double(ui32MaxDegree)
    dRow = dDegree * (dDegree + 1) / 2 - 1;
    dFactor = dGravParam * dBodyRadius^dDegree / dRange^(dDegree + 2);
    dZonal = dFactor * dCoefficients(dRow, 1) * dSign^dDegree;
    dAccel(3) = dAccel(3) - dSign * (dDegree + 1) * dZonal;
    dHessian = dHessian + diag([-0.5, -0.5, 1]) * (dDegree + 1) * (dDegree + 2) * dZonal / dRange;

    dTransverse = dFactor * dDegree * (dDegree + 1) / 2 * dSign^(dDegree + 1) * ...
        dCoefficients(dRow + 1, :).';
    dAccel(1:2) = dAccel(1:2) + dTransverse;
    dMixed = -dSign * (dDegree + 2) * dTransverse / dRange;
    dHessian(1:2, 3) = dHessian(1:2, 3) + dMixed;
    dHessian(3, 1:2) = dHessian(3, 1:2) + dMixed.';

    dSecond = dFactor / dRange * dSign^dDegree * (dDegree - 1) * dDegree * (dDegree + 1) * (dDegree + 2) / 4;
    dPair = dCoefficients(dRow + 2, :);
    dHessian(1:2, 1:2) = dHessian(1:2, 1:2) + dSecond * [dPair(1), dPair(2); dPair(2), -dPair(1)];
end
end
