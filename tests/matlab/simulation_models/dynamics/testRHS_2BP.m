classdef testRHS_2BP < matlab.unittest.TestCase
    %% DESCRIPTION
    % Check the two-body dynamics on an eccentric orbit and the Jacobian of the right-hand side.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Replace energy trends by a Kepler reference and add the
    %                                                 Jacobian cases of testEvalJac_2BP.
    % -------------------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % RHS_2BP, EvalJac_2BP, ComputeFiniteDiffJacobian.
    % -------------------------------------------------------------------------------------------------------------

    methods (Test)
        function testHalfOrbitReachesApoapsis(self)
            % Propagate from periapsis for half a period of an inclined orbit with eccentricity 0.4.
            strDynParams.dGravParam = 398600.4418;  % [km^3/s^2]
            dSma = 12000.0;
            dEcc = 0.4;
            dPeriapsisSpeed = sqrt(strDynParams.dGravParam / dSma * (1.0 + dEcc) / (1.0 - dEcc));
            dPosDir = [0.6; 0.0; 0.8];
            dVelDir = [-0.48; 0.8; 0.36];
            dxInitial = [dSma * (1.0 - dEcc) * dPosDir; dPeriapsisSpeed * dVelDir];
            dHalfPeriod = pi * sqrt(dSma^3 / strDynParams.dGravParam);

            [~, dxHistory] = ode113(@(dTime, dxState) RHS_2BP(dTime, dxState, strDynParams), ...
                [0.0, dHalfPeriod], dxInitial, odeset('RelTol', 1e-12, 'AbsTol', 1e-12));
            dxExpected = [-dSma * (1.0 + dEcc) * dPosDir; ...
                          -dPeriapsisSpeed * (1.0 - dEcc) / (1.0 + dEcc) * dVelDir];
            self.verifyEqual(dxHistory(end, 1:3).', dxExpected(1:3), 'AbsTol', 1e-5);
            self.verifyEqual(dxHistory(end, 4:6).', dxExpected(4:6), 'AbsTol', 1e-8);
        end

        function testJacobianMatchesFiniteDifferences(self)
            strDynParams.dGravParam = 398600.4418;
            dxState = [7200; -450; 220; 0.4; 7.1; -0.2];
            dJacobianFD = ComputeFiniteDiffJacobian(@(dxTmp) RHS_2BP(0, dxTmp, strDynParams), dxState, 1e-2);
            self.verifyEqual(EvalJac_2BP(dxState, strDynParams.dGravParam), dJacobianFD, 'AbsTol', 1e-11);
        end
    end
end
