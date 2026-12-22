classdef testFiniteBurnThrustModel < matlab.unittest.TestCase
    %% DESCRIPTION
    % Check the constant-thrust burn built from an impulse and its acceleration history.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Replace copied rocket-equation formulas by an
    %                                                 integrated burn and reference values.
    % -------------------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % ComputeFiniteBurnFromDeltaV, EvalFiniteBurnAccel.
    % -------------------------------------------------------------------------------------------------------------

    methods (Test)
        function testIntegratedBurnDeliversDeltaV(self)
            % Integrate the thrust acceleration over the burn and recover the requested impulse.
            dDeltaV_IN = [0.003; -0.012; 0.004];  % [km/s], norm 0.013 km/s
            strBurnData = ComputeFiniteBurnFromDeltaV(dDeltaV_IN, 500.0, 0.25, 230.0, ...
                                                      'dStartTime', 120.0, ...
                                                      'charLengthUnits', EnumLengthUnits.km);

            % Reference values for 500 kg, 0.25 N and 230 s with g0 = 9.80665 m/s^2.
            self.verifyEqual(strBurnData.dMassFlowRate, 1.108387188019e-4, 'RelTol', 1e-12);
            self.verifyEqual(strBurnData.dPropellantMass, 2.873517811333, 'RelTol', 1e-11);
            self.verifyEqual(strBurnData.dEndTime, 120.0 + 25925.216768947, 'RelTol', 1e-11);

            dDelivered_IN = integral(@(dTime) EvalFiniteBurnAccel(dTime, strBurnData), ...
                                     strBurnData.dStartTime, ...
                                     strBurnData.dEndTime, ...
                                     'ArrayValued', true, ...
                                     'RelTol', 1e-12, ...
                                     'AbsTol', 1e-15);
            self.verifyEqual(dDelivered_IN, dDeltaV_IN, 'RelTol', 1e-11);
        end

        function testBurnIsActiveFromStartToEnd(self)
            % Thrust acts in [start, end); the mass is the initial mass before and the final mass after.
            strBurnData = ComputeFiniteBurnFromDeltaV([0.0; 0.012; 0.0], 500.0, 0.25, 230.0, ...
                                                      'dStartTime', 120.0, ...
                                                      'charLengthUnits', EnumLengthUnits.km);
            dBurnEnd = strBurnData.dEndTime;

            [dAccBefore_IN, dMassBefore, bBeforeActive] = EvalFiniteBurnAccel(119.9, strBurnData);
            [dAccStart_IN, dMassStart, bStartActive] = EvalFiniteBurnAccel(120.0, strBurnData);
            [~, dMassMid, bMidActive] = EvalFiniteBurnAccel(0.5 * (120.0 + dBurnEnd), strBurnData);
            [dAccEnd_IN, dMassEnd, bEndActive] = EvalFiniteBurnAccel(dBurnEnd, strBurnData);

            self.verifyEqual([bBeforeActive, bStartActive, bMidActive, bEndActive], ...
                             [false, true, true, false]);
            self.verifyEqual([dAccBefore_IN, dAccEnd_IN], zeros(3, 2));
            self.verifyEqual(dAccStart_IN, [0.0; 5.0e-7; 0.0], 'RelTol', 1e-14);  % 0.25 N / 500 kg
            self.verifyEqual([dMassBefore, dMassStart], [500.0, 500.0]);
            self.verifyEqual(dMassEnd, 500.0 - strBurnData.dPropellantMass, 'RelTol', 1e-14);
            self.verifyEqual(dMassMid, 0.5 * (500.0 + dMassEnd), 'RelTol', 1e-14);
        end

        function testMetreAndKilometreBurnsAgree(self)
            % The same impulse in m/s and km/s gives the same burn and accelerations 1000 apart.
            dDeltaV_IN = [0.0; 0.012; -0.005];
            strBurnKm = ComputeFiniteBurnFromDeltaV(dDeltaV_IN, 500.0, 0.25, 230.0, ...
                                                    'dStartTime', 0.0, ...
                                                    'charLengthUnits', EnumLengthUnits.km);
            strBurnM = ComputeFiniteBurnFromDeltaV(1000.0 * dDeltaV_IN, 500.0, 0.25, 230.0, ...
                                                   'dStartTime', 0.0, ...
                                                   'charLengthUnits', EnumLengthUnits.m);

            self.verifyEqual(strBurnM.dBurnDuration, strBurnKm.dBurnDuration, 'RelTol', 1e-12);
            [dAccKm_IN, dMassKm] = EvalFiniteBurnAccel(5000.0, strBurnKm);
            [dAccM_IN, dMassM] = EvalFiniteBurnAccel(5000.0, strBurnM);
            self.verifyEqual(dMassM, dMassKm, 'RelTol', 1e-14);
            self.verifyEqual(dAccM_IN, 1000.0 * dAccKm_IN, 'RelTol', 1e-13);
        end

        function testZeroDeltaVNeedsNoThrust(self)
            % A zero impulse gives an inactive burn without thrust; a nonzero one is rejected.
            strBurnData = ComputeFiniteBurnFromDeltaV(zeros(3, 1), 500.0, 0.0, 220.0);
            [dAcc_IN, dMass, bIsActive] = EvalFiniteBurnAccel(10.0, strBurnData);
            self.verifyFalse(bIsActive);
            self.verifyEqual(dAcc_IN, zeros(3, 1));
            self.verifyEqual(dMass, 500.0);

            self.verifyError(@() ComputeFiniteBurnFromDeltaV([0.0; 0.012; 0.0], 500.0, 0.0, 220.0), ...
                             'ComputeFiniteBurnFromDeltaV:InvalidThrust');
        end
    end
end
