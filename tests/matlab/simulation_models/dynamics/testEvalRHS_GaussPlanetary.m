classdef testEvalRHS_GaussPlanetary < matlab.unittest.TestCase
    %% DESCRIPTION
    % Check the Gauss planetary equations against Cartesian dynamics with J2 and drag.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Replace size and magnitude checks by a comparison with
    %                                                 the Cartesian acceleration.
    % -------------------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % EvalRHS_GaussPlanetary, ComputeAeroDrag_Gauss, ComputeFiniteDiffJacobian.
    % -------------------------------------------------------------------------------------------------------------

    properties (TestParameter)
        % Perturbation codes: 0 none, 1 J2, 2 J2 and drag, 3 drag.
        ui8Perturbation = {uint8(0), uint8(1), uint8(2), uint8(3)}
    end

    methods (Test)
        function testElementRatesMatchCartesianDynamics(self, ui8Perturbation)
            % Map the element rates to a Cartesian rate with the derivative of the orbital state.
            dGravParam = 398600.4418;  % [km^3/s^2]
            dBodyRadius = 6378.137;    % [km]
            dJ2coeff = 1.08263e-3;
            dTime = 50.0;
            dDragPoly = [1e-4; 0.01];  % Ballistic coefficient 0.015 m^2/kg at 50 s
            dElements = [6900; 0.02; deg2rad([51.6; 40; 70; 130])];
            dElementRate = EvalRHS_GaussPlanetary(dTime, dElements, dGravParam, dBodyRadius, ...
                dJ2coeff, dDragPoly, ui8Perturbation);
            dScale = [dElements(1); ones(5, 1)];
            dStateJacobian = ComputeFiniteDiffJacobian( ...
                @(dOffset) ElementsToState_(dElements + dScale .* dOffset, dGravParam), ...
                zeros(6, 1), 1e-5) ./ dScale.';
            dCartesianRate = dStateJacobian * dElementRate;

            dxState = ElementsToState_(dElements, dGravParam);
            dPosition = dxState(1:3);
            dRadius = norm(dPosition);
            dJ2accel = zeros(3, 1);
            if any(ui8Perturbation == [1, 2])
                dSinLatSq = (dPosition(3) / dRadius)^2;
                dJ2accel = -1.5 * dJ2coeff * dGravParam * dBodyRadius^2 / dRadius^5 * ...
                    (dPosition .* [1 - 5 * dSinLatSq; 1 - 5 * dSinLatSq; 3 - 5 * dSinLatSq]);
            end
            dDragAccel = zeros(3, 1);
            if any(ui8Perturbation == [2, 3])
                dRadialDir = dPosition / dRadius;
                dNormalDir = cross(dPosition, dxState(4:6)) / norm(cross(dPosition, dxState(4:6)));
                dDragAccel = [dRadialDir, cross(dNormalDir, dRadialDir), dNormalDir] * ...
                    ComputeAeroDrag_Gauss(dElements(1), dElements(2), dElements(3), dElements(4), ...
                                          dElements(5), dElements(6), dGravParam, 0.015, dBodyRadius);
            end

            % Compare the perturbations alone, because drag is far smaller than central gravity.
            dCentralRate = [dxState(4:6); -dGravParam * dPosition / dRadius^3];
            dUnperturbed = EvalRHS_GaussPlanetary(dTime, dElements, dGravParam, dBodyRadius, ...
                dJ2coeff, dDragPoly, uint8(0));
            self.verifyEqual(dStateJacobian * dUnperturbed, dCentralRate, 'AbsTol', 1e-8);
            dExpected = [zeros(3, 1); dJ2accel + dDragAccel];
            self.verifyEqual(dCartesianRate - dStateJacobian * dUnperturbed, dExpected, ...
                'AbsTol', 1e-6 * max(norm(dExpected), 1e-9));
        end
    end
end

function dxState = ElementsToState_(dElements, dGravParam)
% Convert [a; e; i; RAAN; argument of periapsis; true anomaly] to position and velocity.
arguments (Input)
    dElements  (6, 1) double
    dGravParam (1, 1) double
end

arguments (Output)
    dxState (6, 1) double
end

dSemiLatRect = dElements(1) * (1 - dElements(2)^2);
dCosNu = cos(dElements(6));
dSinNu = sin(dElements(6));
fcnRotZ = @(dAngle) [cos(dAngle), -sin(dAngle), 0; sin(dAngle), cos(dAngle), 0; 0, 0, 1];
dRotX = [1, 0, 0; 0, cos(dElements(3)), -sin(dElements(3)); 0, sin(dElements(3)), cos(dElements(3))];
dPerifocal = fcnRotZ(dElements(4)) * dRotX * fcnRotZ(dElements(5));
dxState = [dPerifocal * [dCosNu; dSinNu; 0] * dSemiLatRect / (1 + dElements(2) * dCosNu); ...
           dPerifocal * [-dSinNu; dElements(2) + dCosNu; 0] * sqrt(dGravParam / dSemiLatRect)];
end
