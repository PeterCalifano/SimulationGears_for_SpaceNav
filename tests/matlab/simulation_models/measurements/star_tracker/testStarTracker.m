classdef testStarTracker < matlab.unittest.TestCase
    %% DESCRIPTION
    % Check the behavioural star tracker error model: published HYDRA and AA-STR statistics,
    % the angular and piecewise-time correlation laws, fixed alignment, bias and thermal terms,
    % gain table lookups, WHITE control against the legacy white model, checkpoint and input
    % rejection, and a hand-derived multi-epoch replay. Statistical checks use exact chi-square
    % bounds with a 1% familywise error budget.
    % -----------------------------------------------------------------------------------------
    %% CHANGELOG
    % 13-12-2026  Pietro Califano, Codex GPT-6  Add focused star tracker tests.
    % 13-12-2026  Pietro Califano, Codex GPT-6  Add review regressions and published-law checks.
    % 13-12-2026  Pietro Califano, Claude Opus 5.5  Readability pass.
    % 13-12-2026  Codex, GPT-6  Replay the roll-aware C++ fixture in MATLAB.
    % 15-12-2026  Pietro Califano, Claude (Opus 5.5)  Replace the C++ fixture replay with a hand-derived one.
    % 15-12-2026  Pietro Califano, Claude (Opus 5.5)  Use the sample-based motion interface.
    % -----------------------------------------------------------------------------------------

    methods (Test)
        function hydraMarginals(self)
            % Compare independent head realizations in arcseconds with Piot Tables 1–3.
            objModel = SStarTrackerModel('HYDRA_SPOT6_SPECTRAL', 1, 1, zeros(3, 1));
            objModel.ui8CorrLaw = uint8(0);
            strModel = objModel.resolve();
            strInput = MakeFirstEpoch_();
            dRadPerArcsec = pi/648000;
            dNumSamples = 3000;

            % Run one first epoch per trial. The trial's drive draws set its initial H and L
            % states; at the first epoch the drive itself has zero weight.
            [strInitial, strDraws] = MakeStarTrackerDrivers(100, 1, uint64((1:dNumSamples).'));
            dErrors = zeros(3, 4, dNumSamples);
            for dTrial = 1:dNumSamples
                strInitial.dHUnit = strDraws(dTrial).dHUnit;
                strInitial.dLUnit = strDraws(dTrial).dLUnit;
                strState = InitStarTrackerState(strModel, strInitial);
                [strPacket, ~, strTruth] = StarTrackerStep( ...
                    strModel, strState, strInput, strDraws(dTrial));
                dErrors(:, :, dTrial) = [strTruth.dWhiteRad, strTruth.dHighRad, ...
                    strTruth.dLowRad, LogMap_SO3toR3(strPacket.dDCM_INfromST)] / dRadPerArcsec;
            end

            % Use a familywise 1% chi-square interval for the 12 independent-axis marginals.
            % Reference variances are the published 3-sigma values squared over 9; the measured
            % total is the sum of the three published variances.
            dRefVar = [[2.1; 2.1; 18.8].^2, [2.1; 2.8; 15.8].^2, ...
                [0.5; 0.7; 3.3].^2, [9.07; 12.74; 613.97]] / 9;
            dDof = dNumSamples - 1;
            dTail = 0.01/(2*numel(dRefVar));
            dRatio = var(dErrors, 0, 3) ./ dRefVar;
            self.verifyGreaterThan(dRatio, 2*gammaincinv(dTail, dDof/2)/dDof);
            self.verifyLessThan(dRatio, 2*gammaincinv(1-dTail, dDof/2)/dDof);
            self.verifyEqual(strPacket.dCovST_Rad2/dRadPerArcsec^2, diag(dRefVar(:, 4)), ...
                'AbsTol', 1e-12);
        end

        function angularCorrelation(self)
            % Identical endpoints can conceal travel. Supply the integrated field motion.
            objModel = SStarTrackerModel('CUSTOM', 1, 1, zeros(3, 1));
            objModel.ui8CorrLaw = uint8(1);
            objModel.dSigmaH_Rad = [1e-5; 0; 0];
            objModel.dSigmaL_Rad = [0; 0; 2e-5];
            objModel.dDecorrAngleHL_Rad = [0.01; 0.04];
            strModel = objModel.resolve();
            strInput = MakeFirstEpoch_();
            strLater = strInput;
            strLater.i64TagNs = int64(1e9);
            strLater.ui64AttemptId = uint64(2);
            strLater.dFieldTravelRad = 0.01;

            % After 0.01 rad of travel the lag correlation is exp(-1) for H (0.01 rad angle)
            % and exp(-0.25) for L (0.04 rad angle). The recovered innovations, divided by
            % sqrt(1 - rho^2), must be unit-variance and uncorrelated with the first state.
            dErrors = SampleStarTrials_(strModel, [strInput, strLater], 210, 2200);
            dScale = [1e-5, 2e-5];
            dFirst = [dErrors(:, 1, 1, 1), dErrors(:, 3, 1, 2)] ./ dScale;
            dLater = [dErrors(:, 1, 2, 1), dErrors(:, 3, 2, 2)] ./ dScale;
            dRho = [0.36787944117144233, 0.7788007830714049];
            dInnovation = (dLater - dFirst.*dRho) ./ [0.9298734950321937, 0.6272713450233213];
            VerifyVariance_(self, [dLater, dInnovation]);
            for dBand = 1:2
                VerifyLagMoment_(self, dFirst(:, dBand), dLater(:, dBand), dRho(dBand));
                VerifyLagMoment_(self, dFirst(:, dBand), dInnovation(:, dBand), 0);
            end

            % Longer elapsed time with the same travel gives exactly the same state.
            [strInitial, strDraw] = MakeStarTrackerDrivers(212, 1, 1);
            strState = InitStarTrackerState(strModel, strInitial);
            [~, strState] = StarTrackerStep(strModel, strState, strInput, strDraw);
            [~, ~, strShort] = StarTrackerStep(strModel, strState, strLater, strDraw);
            strLater.i64TagNs = int64(5e9);
            [~, strNext, strLong] = StarTrackerStep(strModel, strState, strLater, strDraw);
            self.verifyEqual(strShort.dHighRad, strLong.dHighRad);
            self.verifyEqual(strShort.dLowRad, strLong.dLowRad);

            % A reversal already included in the travel is followed by a fixed field.
            strLater.i64TagNs = int64(20e9);
            strLater.ui64AttemptId = uint64(3);
            strLater.dFieldTravelRad = 0;
            [~, ~, strHold] = StarTrackerStep(strModel, strNext, strLater, strDraw);
            self.verifyEqual(strHold.dHighRad, strLong.dHighRad);
            self.verifyEqual(strHold.dLowRad, strLong.dLowRad);
        end

        function nonzeroSpatialInnovation(self)
            % At log(2) decorrelation lengths the old state has coefficient 1/2 and the
            % innovation sqrt(3)/2: H gives 0.5*2 + sqrt(3), L gives 0.5*4 - sqrt(3).
            objModel = SStarTrackerModel('CUSTOM', 1, 1, zeros(3, 1));
            objModel.ui8CorrLaw = uint8(1);
            objModel.dSigmaH_Rad = [1e-5; 0; 0];
            objModel.dSigmaL_Rad = [0; 0; 2e-5];
            objModel.dDecorrAngleHL_Rad = [0.01; 0.01];
            strModel = objModel.resolve();
            strInitial = struct( ...
                'dAlignUnit', zeros(3, 1), ...
                'dHUnit', [2; 0; 0], ...
                'dLUnit', [0; 0; 4]);
            strState = InitStarTrackerState(strModel, strInitial);
            strInput = MakeFirstEpoch_();
            [~, strState] = StarTrackerStep(strModel, strState, strInput, MakeZeroDraw_());

            strInput.i64TagNs = int64(1e9);
            strInput.ui64AttemptId = uint64(2);
            strInput.dFieldTravelRad = 0.01*log(2);
            strDraw = MakeZeroDraw_();
            strDraw.dHUnit = [2; 0; 0];
            strDraw.dLUnit = [0; 0; -2];
            [~, ~, strTruth] = StarTrackerStep(strModel, strState, strInput, strDraw);
            self.verifyEqual(strTruth.dHighRad(1)/1e-5, 1+sqrt(3), 'AbsTol', 1e-14);
            self.verifyEqual(strTruth.dLowRad(3)/2e-5, 2-sqrt(3), 'AbsTol', 1e-14);
        end

        function pureRollDecorrelation(self)
            % For this cone cos(theta_m)=1/2, so the RMS sine is sqrt(5/12).
            dAngleRad = 0.6;
            dExpectedTravel = dAngleRad*sqrt(5/12);
            dEndDCM = RotationVectorToDCM([0; 0; dAngleRad]);
            objModel = SStarTrackerModel('CUSTOM', 1, 1, zeros(3, 1));
            objModel.ui8CorrLaw = uint8(1);
            objModel.dFovHalfAngleRad = pi/3;
            objModel.dDecorrAngleHL_Rad = dExpectedTravel*[1; 2];
            objModel.dSigmaT_Rad = zeros(3, 1);
            objModel.dSigmaH_Rad = [0; 0; 2e-6];
            objModel.dSigmaL_Rad = [0; 0; 3e-6];
            strModel = objModel.resolve();

            % A zero cone sees no travel from pure roll; the rate does not depend on the cone.
            dSamples = cat(3, eye(3), dEndDCM);
            strCone = EvalSimulatedAttitudeMotion('SLERP', [0, 2], dSamples, [0, 2], ...
                dFovHalfAngleRad=strModel.dFovHalfAngleRad);
            strPoint = EvalSimulatedAttitudeMotion('SLERP', [0, 2], dSamples, [0, 2], dFovHalfAngleRad=0);
            dRate = strCone.dOmegaS_RadPerSec;
            dTravel = strCone.dFieldTravelRad;
            dZeroTravel = strPoint.dFieldTravelRad;
            self.verifyEqual(dTravel, [0, dExpectedTravel], 'AbsTol', 1e-13);
            self.verifyEqual(strPoint.dFieldTravelRad, [0, 0]);
            self.verifyEqual(strCone.dOmegaS_RadPerSec, [zeros(2, 2); 0.3, 0.3], 'AbsTol', 1e-14);
            self.verifyEqual(strPoint.dOmegaS_RadPerSec, strCone.dOmegaS_RadPerSec);

            % Zero innovation isolates the expected one- and half-length attenuation.
            strInitial = struct('dAlignUnit', zeros(3, 1), ...
                'dHUnit', [0; 0; 1], 'dLUnit', [0; 0; 1]);
            strState = InitStarTrackerState(strModel, strInitial);
            strDraw = MakeZeroDraw_();
            strInput = MakeFirstEpoch_();
            strInput.dOmegaST_RadPerSec = dRate(:, 1);
            [~, strState, strFirst] = StarTrackerStep(strModel, strState, strInput, strDraw);
            strInput.i64TagNs = int64(2e9);
            strInput.ui64AttemptId = uint64(2);
            strInput.dOmegaST_RadPerSec = dRate(:, 2);
            strInput.dDCM_INfromST = dEndDCM;
            strInput.dFieldTravelRad = dTravel(2);
            [~, ~, strRoll] = StarTrackerStep(strModel, strState, strInput, strDraw);
            self.verifyEqual(strRoll.dHighRad(3)/strFirst.dHighRad(3), exp(-1), ...
                'AbsTol', 1e-13);
            self.verifyEqual(strRoll.dLowRad(3)/strFirst.dLowRad(3), exp(-0.5), ...
                'AbsTol', 1e-13);
            strInput.dFieldTravelRad = dZeroTravel(2);
            [~, ~, strFixed] = StarTrackerStep(strModel, strState, strInput, strDraw);
            self.verifyEqual(strFixed.dHighRad, strFirst.dHighRad);
            self.verifyEqual(strFixed.dLowRad, strFirst.dLowRad);
        end

        function timeCorrelation(self)
            % Check each AA-STR roll fit at lags tau and 2*tau (design Sec. 7, item 3): H has
            % correlation exp(-lag/tau), white has none, and the measured roll has
            % exp(-lag/tau)*sigma_H^2/sigma^2.
            objModel = SStarTrackerModel('AA_STR_PSP_ST1_ROLL', 1, 1, zeros(3, 1));
            strModel = objModel.resolve();
            strInput = MakeFirstEpoch_();
            strInput.dRegimeDwellSec = [0, 0];
            dRadPerArcsec = pi/648000;

            % Rows are the two regimes. dSigmas columns: sigma_H, sigma_T and the total
            % hypot(sigma_H, sigma_T) [arcsec] (Miller et al., pp. 9-12).
            dTauSec = [161, 27.5];
            dSigmas = [5.06, 7.43, 8.989354815558233; 5.22, 9.37, 10.72591721019699];
            dRhoHigh = [0.36787944117144233, 0.1353352832366127];
            dRhoMeasured = [0.11655999133726204, 0.04288002447610012; ...
                            0.08713199204848812, 0.03205406854295237];
            dNumSamples = 8000;
            for dRegime = 1:2
                % Space three epochs one time constant apart, all dwell in this regime.
                strInput.ui32Regime = uint32(dRegime);
                strEpochs = repmat(strInput, 1, 3);
                for dLag = 1:2
                    strEpochs(dLag+1).i64TagNs = int64(dLag*dTauSec(dRegime)*1e9);
                    strEpochs(dLag+1).ui64AttemptId = uint64(dLag+1);
                    strEpochs(dLag+1).dRegimeDwellSec(dRegime) = dTauSec(dRegime);
                end

                % Compare the two diagnostic components and the measured roll at three epochs.
                dErrors = SampleStarTrials_(strModel, strEpochs, 311+dRegime, dNumSamples);
                dRoll = reshape(dErrors(:, 3, :, [1, 3, 4]), dNumSamples, 3, 3) ./ ...
                    reshape(dSigmas(dRegime, :)*dRadPerArcsec, 1, 1, 3);
                VerifyVariance_(self, reshape(dRoll, dNumSamples, []));
                for dLag = 1:2
                    dRho = [dRhoHigh(dLag), 0, dRhoMeasured(dRegime, dLag)];
                    for dComponent = 1:3
                        VerifyLagMoment_(self, ...
                            dRoll(:, 1, dComponent), ...
                            dRoll(:, dLag+1, dComponent), ...
                            dRho(dComponent));
                    end
                end
            end
        end

        function lagConfidenceBudget(self)
            % Independent chi-square quantiles evaluated in SciPy for 2200 draws.
            self.verifyEqual(ComputeLagMomentBounds_(1, 2200), ...
                [0.8949313360565091, 1.1123365342897356], 'AbsTol', 1e-12);
            self.verifyEqual(ComputeLagMomentBounds_(0.36787944117144233, 2200), ...
                [0.26051369209557057, 0.477918890328797], 'AbsTol', 1e-12);
            self.verifyEqual(ComputeLagMomentBounds_(0.7788007830714049, 2200), ...
                [0.6729282955132502, 0.8903334937464765], 'AbsTol', 1e-12);
        end

        function regimeTransition(self)
            % Two one-time-constant dwells retain exp(-2) of the original latent roll.
            objModel = SStarTrackerModel('AA_STR_PSP_ST1_ROLL', 1, 1, zeros(3, 1));
            strModel = objModel.resolve();
            strState = InitStarTrackerState(strModel, struct( ...
                'dAlignUnit', zeros(3, 1), ...
                'dHUnit', [0; 0; 1], ...
                'dLUnit', zeros(3, 1)));
            strDraw = MakeZeroDraw_();
            strInput = MakeFirstEpoch_();
            strInput.dRegimeDwellSec = [0, 0];
            [~, strState, strFirst] = StarTrackerStep(strModel, strState, strInput, strDraw);

            % Dwell 161 s in regime 1, then 27.5 s in regime 2, and report with regime 2 roots.
            strInput.ui32Regime = uint32(2);
            strInput.ui64AttemptId = uint64(2);
            strInput.i64TagNs = int64(188.5e9);
            strInput.dRegimeDwellSec = [161, 27.5];
            [strPacket, strNext, strLater] = StarTrackerStep(strModel, strState, strInput, strDraw);
            strRollInput = strInput;
            strRollInput.dFieldTravelRad = 0.1;
            [strRollPacket, strRollNext] = StarTrackerStep( ...
                strModel, strState, strRollInput, strDraw);
            self.verifyEqual(strRollPacket, strPacket);
            self.verifyEqual(strRollNext, strNext);

            % Expected: 5.22*exp(-2) = 0.706450178 arcsec and 5.22^2 + 9.37^2 = 115.0453 arcsec^2.
            dRadPerArcsec = pi/648000;
            self.verifyEqual(strFirst.dHighRad/dRadPerArcsec, [0; 0; 5.06], 'AbsTol', 1e-12);
            self.verifyEqual(strLater.dHighRad/dRadPerArcsec, [0; 0; 0.706450178], ...
                'AbsTol', 1e-7);
            self.verifyEqual(strPacket.dCovST_Rad2/dRadPerArcsec^2, diag([0, 0, 115.0453]), ...
                'AbsTol', 1e-10);

            % Splitting a zero-innovation interval preserves the final realized spatial error.
            strSplit = strInput;
            strSplit.ui32Regime = uint32(1);
            strSplit.i64TagNs = int64(161e9);
            strSplit.dRegimeDwellSec = [161, 0];
            [~, strMid] = StarTrackerStep(strModel, strState, strSplit, strDraw);
            strSplit = strInput;
            strSplit.ui64AttemptId = uint64(3);
            strSplit.dRegimeDwellSec = [0, 27.5];
            [~, ~, strEnd] = StarTrackerStep(strModel, strMid, strSplit, strDraw);
            self.verifyEqual(strEnd.dHighRad, strLater.dHighRad, 'AbsTol', 1e-16);

            % A dwell inconsistent with the physical interval cannot change the prior.
            strInput.dRegimeDwellSec = [162, 27.5];
            self.verifyError(@() StarTrackerStep(strModel, strState, strInput, strDraw), ...
                'StarTrackerStep:RegimeDwell');
            strInput.dRegimeDwellSec = [161, 27.5];
            [~, strReplay] = StarTrackerStep(strModel, strState, strInput, strDraw);
            self.verifyEqual(strReplay, strNext);
        end

        function fixedAlignmentAndBias(self)
            % Keep the alignment (bound times unit draw) and bias fixed across epochs, and
            % compose a thermal rotation on their right.
            objModel = SStarTrackerModel('CUSTOM', 1, 1, [0.02; 0; 0.01]);
            objModel.ui8CorrLaw = uint8(0);
            objModel.dSigmaT_Rad = zeros(3, 1);
            objModel.dSigmaH_Rad = zeros(3, 1);
            objModel.dSigmaL_Rad = zeros(3, 1);
            objModel.dBiasST_Rad = [0; 0.003; 0];
            strModel = objModel.resolve();
            strState = InitStarTrackerState(strModel, struct( ...
                'dAlignUnit', [-0.5; 0; 0.25], ...
                'dHUnit', zeros(3, 1), ...
                'dLUnit', zeros(3, 1)));
            strInput = MakeFirstEpoch_();
            [strFirst, strState, strTruth] = StarTrackerStep( ...
                strModel, strState, strInput, MakeZeroDraw_());
            strInput.i64TagNs = int64(30e9);
            strInput.ui64AttemptId = uint64(2);
            [strLater, strNext, strLaterTruth] = StarTrackerStep( ...
                strModel, strState, strInput, MakeZeroDraw_());
            self.verifyEqual(strTruth.dAlignRad, [-0.01; 0; 0.0025]);
            self.verifyEqual(strTruth.dBiasST_Rad, [0; 0.003; 0]);
            self.verifyEqual(strLaterTruth.dAlignRad, strTruth.dAlignRad);
            self.verifyEqual(strLaterTruth.dBiasST_Rad, strTruth.dBiasST_Rad);
            self.verifyEqual(strLater.dDCM_INfromST, strFirst.dDCM_INfromST);
            self.verifyGreaterThan(norm(strLaterTruth.dTotalRad), 0.01);
            self.verifyEqual(strLater.dCovST_Rad2, zeros(3));

            % The host can vary the thermal term while the fixed errors persist.
            strInput.i64TagNs = int64(31e9);
            strInput.ui64AttemptId = uint64(3);
            strInput.dThermalRad = [0; 0; pi/2];
            [strWarm, ~, strWarmTruth] = StarTrackerStep( ...
                strModel, strNext, strInput, MakeZeroDraw_());
            dQuarterTurn = [0, -1, 0; 1, 0, 0; 0, 0, 1];
            self.verifyEqual(strLater.dDCM_INfromST.'*strWarm.dDCM_INfromST, dQuarterTurn, ...
                'AbsTol', 1e-14);
            self.verifyEqual(strWarmTruth.dAlignRad, strTruth.dAlignRad);
            self.verifyEqual(strWarmTruth.dBiasST_Rad, strTruth.dBiasST_Rad);
        end

        function rejectsCorruptCheckpoint(self)
            % Reject a restored state with an alignment beyond its bounds, a changed bias, or
            % latent states of wrong size, NaN or complex values.
            objModel = SStarTrackerModel('CUSTOM', 1, 1, zeros(3, 1));
            objModel.ui8CorrLaw = uint8(0);
            objModel.dBiasST_Rad = [0; 0.003; 0];
            strModel = objModel.resolve();
            [strInitial, strDraw] = MakeStarTrackerDrivers(700, 1, uint64(1));
            strState = InitStarTrackerState(strModel, strInitial);
            strInput = MakeFirstEpoch_();
            [~, strState] = StarTrackerStep(strModel, strState, strInput, strDraw);
            strInput.ui64AttemptId = uint64(2);
            strInput.i64TagNs = int64(1e9);

            strBad = strState;
            strBad.dAlignRad = [0.1; 0; 0];
            self.verifyError(@() StarTrackerStep(strModel, strBad, strInput, strDraw), ...
                'StarTrackerStep:CheckpointAlignment');
            strBad = strState;
            strBad.dBiasST_Rad = zeros(3, 1);
            self.verifyError(@() StarTrackerStep(strModel, strBad, strInput, strDraw), ...
                'StarTrackerStep:CheckpointBias');
            strBad = strState;
            strBad.dHUnit = 1;
            self.verifyError(@() StarTrackerStep(strModel, strBad, strInput, strDraw), ...
                'MATLAB:incorrectSize');
            strBad = strState;
            strBad.dLUnit = [0; 0; NaN];
            self.verifyError(@() StarTrackerStep(strModel, strBad, strInput, strDraw), ...
                'MATLAB:expectedFinite');
            strBad = strState;
            strBad.dHUnit = [0; 1i; 0];
            self.verifyError(@() StarTrackerStep(strModel, strBad, strInput, strDraw), ...
                'MATLAB:expectedReal');
        end

        function curveLookup(self)
            % The gain table is linear in each coordinate, [1; 2; 3] + A*[t; r; e] at the
            % corners, so interpolation is exact. The base query sits at fractions 1/4
            % (transverse), 1/2 (roll), 3/4 (exposure) and 1/2 (count).
            objModel = SStarTrackerModel('CUSTOM', 1, 1, zeros(3, 1));
            objModel.ui8CorrLaw = uint8(0);
            objModel.dSigmaT_Rad = 1e-6*[1; 2; 3];
            objModel.dSigmaH_Rad = 1e-6*[2; 3; 4];
            objModel.dTransRateKnots = [0, 1];
            objModel.dRollRateKnots = [0, 2];
            objModel.dExposureKnotsSec = [0.0625, 0.1875];
            [dTrans, dRoll, dExposure] = ndgrid([0, 1], [0, 1], [0, 1]);
            dGains = [1; 2; 3] + ...
                [2, 4, 8; 3, 5, 7; 5, 2, 4]*[dTrans(:).'; dRoll(:).'; dExposure(:).'];
            objModel.dRateGainXYZ = reshape(dGains, 3, 2, 2, 2);
            objModel.dCountKnots = [5, 15];
            objModel.dCountGainXYZ = [3, 1; 5, 1; 7, 1];
            strModel = objModel.resolve();
            strInput = MakeFirstEpoch_();
            strInput.dOmegaST_RadPerSec = [0.15; 0.2; -1];
            strInput.dExposureSec = 0.15625;
            strInput.ui32StarCount = uint32(10);
            strInitial = struct( ...
                'dAlignUnit', zeros(3, 1), ...
                'dHUnit', ones(3, 1), ...
                'dLUnit', zeros(3, 1));
            strState = InitStarTrackerState(strModel, strInitial);
            strDraw = MakeZeroDraw_();
            strDraw.dWhiteUnit = ones(3, 1);
            [strPacket, ~, strTruth] = StarTrackerStep(strModel, strState, strInput, strDraw);
            self.verifyEqual(strTruth.dWhiteRad/1e-6, [19; 63; 99], 'AbsTol', 1e-12);
            self.verifyEqual(strTruth.dHighRad/1e-6, [2; 3; 4], 'AbsTol', 1e-12);
            self.verifyEqual(strPacket.dCovST_Rad2/1e-12, diag([365, 3978, 9817]), 'AbsTol', 1e-10);

            % Move one lookup coordinate at a time from fractions 1/4, 1/2, 3/4.
            strQuery = strInput;
            strQuery.dOmegaST_RadPerSec = [0.45; 0.6; -1];
            [~, dSigma] = ComputeStarTrackerCovariance(strModel, strQuery);
            self.verifyEqual(dSigma/1e-6, [21; 72; 129], 'AbsTol', 1e-12);
            strQuery = strInput;
            strQuery.dOmegaST_RadPerSec(3) = -0.5;
            [~, dSigma] = ComputeStarTrackerCovariance(strModel, strQuery);
            self.verifyEqual(dSigma/1e-6, [17; 55.5; 93], 'AbsTol', 1e-12);
            strQuery = strInput;
            strQuery.dExposureSec = 0.09375;
            [~, dSigma] = ComputeStarTrackerCovariance(strModel, strQuery);
            self.verifyEqual(dSigma/1e-6, [11; 42; 75], 'AbsTol', 1e-12);

            % The upper knots are valid. Beyond the rate or count domain, reject the query.
            strInput.dOmegaST_RadPerSec = [0.6; 0.8; -2];
            strInput.dExposureSec = 0.1875;
            strInput.ui32StarCount = uint32(15);
            [~, dSigma] = ComputeStarTrackerCovariance(strModel, strInput);
            self.verifyEqual(dSigma/1e-6, [15; 34; 42], 'AbsTol', 1e-12);
            strInput.dOmegaST_RadPerSec(3) = -2.01;
            self.verifyError(@() ComputeStarTrackerCovariance(strModel, strInput), ...
                'ComputeStarTrackerCovariance:CurveDomain');
            strInput.dOmegaST_RadPerSec(3) = -2;
            strInput.ui32StarCount = uint32(16);
            self.verifyError(@() ComputeStarTrackerCovariance(strModel, strInput), ...
                'ComputeStarTrackerCovariance:CurveDomain');
        end

        function positiveRightPerturbation(self)
            % A +90 deg alignment about tracker +Z maps the measured X axis onto the nominal
            % Y axis. This fixes the sign of the active right perturbation.
            objModel = SStarTrackerModel('CUSTOM', 1, 1, [0; 0; pi/2]);
            objModel.ui8CorrLaw = uint8(0);
            strModel = objModel.resolve();
            strInput = MakeFirstEpoch_();
            strInput.dDCM_INfromST = [1, 0, 0; 0, 0, -1; 0, 1, 0];
            strState = InitStarTrackerState(strModel, struct( ...
                'dAlignUnit', [0; 0; 1], ...
                'dHUnit', zeros(3, 1), ...
                'dLUnit', zeros(3, 1)));
            [strPacket, ~, strTruth] = StarTrackerStep( ...
                strModel, strState, strInput, MakeZeroDraw_());
            self.verifyEqual(strPacket.dDCM_INfromST, [0, -1, 0; 0, 0, -1; 1, 0, 0], ...
                'AbsTol', 1e-14);
            self.verifyEqual(strTruth.dTotalRad, [0; 0; pi/2], 'AbsTol', 1e-14);
        end

        function singletonCountGain(self)
            % A singleton count knot gives a constant gain for every positive count. A
            % two-knot curve rejects counts outside its knots.
            objModel = SStarTrackerModel('CUSTOM', 1, 1, zeros(3, 1));
            objModel.ui8CorrLaw = uint8(0);
            objModel.dSigmaT_Rad = 1e-6*ones(3, 1);
            objModel.dCountKnots = 15;
            objModel.dCountGainXYZ = [2; 3; 4];
            strModel = objModel.resolve();
            strInput = MakeFirstEpoch_();
            for ui32Count = uint32([5, 15, 20])
                strInput.ui32StarCount = ui32Count;
                [~, dSigma] = ComputeStarTrackerCovariance(strModel, strInput);
                self.verifyEqual(dSigma/1e-6, [2; 3; 4], 'AbsTol', 1e-12);
            end

            objModel.dCountKnots = [5, 15];
            objModel.dCountGainXYZ = [2, 1; 3, 1; 4, 1];
            strModel = objModel.resolve();
            for ui32Count = uint32([4, 16])
                strInput.ui32StarCount = ui32Count;
                self.verifyError(@() ComputeStarTrackerCovariance(strModel, strInput), ...
                    'ComputeStarTrackerCovariance:CurveDomain');
            end
        end

        function whiteControl(self)
            % Match an isotropic normal rotation vector at a known three-axis draw. The draw
            % [1; 2; 2] with sigma pi/6 is a pi/2 rotation about [1; 2; 2]/3.
            dSigma = pi/6;
            objModel = SStarTrackerModel('WHITE', 1, 1, zeros(3, 1));
            self.verifyError(@() objModel.resolve(), 'SStarTrackerModel:WhiteSigma');
            objModel.dSigmaT_Rad = dSigma*ones(3, 1);
            strModel = objModel.resolve();
            strInput = MakeFirstEpoch_();
            strInput.ui32StarCount = uint32(0);
            strInput.dDCM_INfromST = [1, 0, 0; 0, 0, -1; 0, 1, 0];
            [strInitial, strDraw] = MakeStarTrackerDrivers(33, 1, 1);
            strDraw.dWhiteUnit = [1; 2; 2];
            strState = InitStarTrackerState(strModel, strInitial);
            [strPacket, ~, strTruth] = StarTrackerStep(strModel, strState, strInput, strDraw);
            dExpected = [1, -4, 8; 4, -7, -4; 8, 4, 1]/9;
            self.verifyEqual(strPacket.dDCM_INfromST, dExpected, 'AbsTol', 1e-14);
            self.verifyEqual(strPacket.dCovST_Rad2, dSigma^2*eye(3));
            self.verifyEqual(strTruth.dTotalRad, dSigma*[1; 2; 2], 'AbsTol', 1e-14);
            self.verifyTrue(strPacket.bHasPacket && strPacket.bValid && strPacket.bHasCovariance);
        end

        function legacyWhiteSchedule(self)
            % Recorded from an earlier isotropic white-noise simulator with the same sigma and the
            % 0/1/11 s white-control schedule. Preserve the global stream afterwards.
            strRestore = rng();
            objRestore = onCleanup(@() rng(strRestore));
            dInputs = [-0.08734269466416575, -0.31546390499452687, 1.4874988806693008; ...
                        0.24983680898204499, -0.56246682268537529, -1.4200493267763634; ...
                       -0.84542836898905172, -0.98041960958341945, -0.44623298109071641];
            dLegacy = cat(3, ...
                [0.99999998816306124, 0.00014755475333909509, 0.00004360587359824219; ...
                -0.00013595143076910622, 0.98006959624747447, -0.19865439342868996; ...
                -0.00007204919095354219, 0.19865438514894912, 0.98006960470673055], ...
                [0.98004705466901387, 0.00017864406613114485, -0.19876553705531708; ...
                -0.00017111279865214522, 0.99999998384400468, 0.000055067236865711445; ...
                 0.19876554368149707, -0.000019957155977871717, 0.98004706940366437], ...
                [0.7648923553845034, -0.64415812047654997, -0.000022326333689635171; ...
                 0.64415807318703744, 0.76489231164775595, -0.00035823192974599588; ...
                 0.00024783524754633962, 0.00025962717642651664, 0.99999993558570754]);
            dTruth = cat(3, RotationVectorToDCM([0.2; 0; 0]), ...
                RotationVectorToDCM([0; -0.2; 0]), RotationVectorToDCM([0; 0; 0.7]));
            i64Tags = int64([0, 1e9, 11e9]);
            ui64Ids = uint64((1:3).');
            objWhite = SStarTrackerModel('WHITE', 1, 1, zeros(3, 1));
            objWhite.dSigmaT_Rad = deg2rad(0.01)*ones(3, 1);
            strWhite = objWhite.resolve();
            strZero = MakeZeroDraw_();
            strInitial = struct( ...
                'dAlignUnit', zeros(3, 1), ...
                'dHUnit', zeros(3, 1), ...
                'dLUnit', zeros(3, 1));

            % Interleave behavioural simulation with each legacy draw under two configurations.
            % The white packets must still match the record, so the behavioural head does not
            % consume the global stream.
            for dCase = 1:2
                rng(20261212, 'twister');
                objOther = SStarTrackerModel.Behavioural(uint32(2), uint32(1), ...
                    dCase*1e-5*ones(3, 1));
                objOther.ui8CorrLaw = uint8(1);
                objOther.dDecorrAngleHL_Rad = dCase*[0.001; 0.02];
                strOther = objOther.resolve();
                [strOtherInitial, strOtherDraws] = MakeStarTrackerDrivers(500, 2, ui64Ids);
                strOtherState = InitStarTrackerState(strOther, strOtherInitial);
                strWhiteState = InitStarTrackerState(strWhite, strInitial);
                strInput = MakeFirstEpoch_();
                for dEpoch = 1:3
                    strInput.i64TagNs = i64Tags(dEpoch);
                    strInput.ui64AttemptId = ui64Ids(dEpoch);
                    strInput.dDCM_INfromST = dTruth(:, :, dEpoch);
                    strInput.dFieldTravelRad = 0.02*double(dEpoch > 1);
                    [~, strOtherState] = StarTrackerStep( ...
                        strOther, strOtherState, strInput, strOtherDraws(dEpoch));
                    strDraw = strZero;
                    strDraw.dWhiteUnit = randn(3, 1);
                    self.verifyEqual(strDraw.dWhiteUnit, dInputs(:, dEpoch), 'AbsTol', 2e-15);
                    [strPacket, strWhiteState] = StarTrackerStep( ...
                        strWhite, strWhiteState, strInput, strDraw);
                    self.verifyEqual(strPacket.dDCM_INfromST, dLegacy(:, :, dEpoch), ...
                        'AbsTol', 2e-15);
                    self.verifyEqual(strPacket.i64TagNs, i64Tags(dEpoch));
                end
            end
        end

        function rejectsWhiteThermal(self)
            % WHITE control rejects a nonzero thermal rotation and accepts a zero one.
            objModel = SStarTrackerModel('WHITE', 1, 1, zeros(3, 1));
            objModel.dSigmaT_Rad = 1e-5*ones(3, 1);
            strModel = objModel.resolve();
            [strInitial, strDraw] = MakeStarTrackerDrivers(700, 1, uint64(1));
            strState = InitStarTrackerState(strModel, strInitial);
            strInput = MakeFirstEpoch_();
            strInput.dThermalRad = [0; 0; 0.01];
            self.verifyError(@() StarTrackerStep(strModel, strState, strInput, strDraw), ...
                'StarTrackerStep:WhiteThermal');
            strInput.dThermalRad(:) = 0;
            strPacket = StarTrackerStep(strModel, strState, strInput, strDraw);
            self.verifyTrue(strPacket.bValid);
        end

        function seededReplay(self)
            % Drivers depend only on seed, head, purpose and attempt ID, and leave the global
            % RNG unchanged. A step resumed from a checkpoint with prefix drivers reproduces
            % the full run; a repeated ID or a non-increasing epoch is rejected.
            strGlobal = rng();
            ui64Schedule = uint64([17; 3; 7]);
            [strInitial, strDraws] = MakeStarTrackerDrivers(511, 7, ui64Schedule);
            [strSame, strPrefix] = MakeStarTrackerDrivers(511, 7, ui64Schedule(1:2));
            [strOther, strOtherDraw] = MakeStarTrackerDrivers(511, 8, ui64Schedule(1:2));
            [strOtherSeed, strOtherSeedDraw] = MakeStarTrackerDrivers(512, 7, ui64Schedule(1:2));
            self.verifyError(@() MakeStarTrackerDrivers(511, 7, uint64([17; 3; 17])), ...
                'MakeStarTrackerDrivers:AttemptIds');
            self.verifyEqual(rng(), strGlobal);
            self.verifyEqual(strSame, strInitial);
            self.verifyEqual(strPrefix, strDraws(1:2));
            self.verifyNotEqual(strOther.dAlignUnit, strInitial.dAlignUnit);
            self.verifyNotEqual(strOtherSeed.dAlignUnit, strInitial.dAlignUnit);
            self.verifyNotEqual(strOtherDraw(1).dWhiteUnit, strDraws(1).dWhiteUnit);
            self.verifyNotEqual(strOtherSeedDraw(1).dWhiteUnit, strDraws(1).dWhiteUnit);
            self.verifyGreaterThanOrEqual(min(strInitial.dAlignUnit), -1);
            self.verifyLessThanOrEqual(max(strInitial.dAlignUnit), 1);

            % Resume the second attempt from the first checkpoint with the prefix drivers.
            objModel = SStarTrackerModel('HYDRA_SPOT6_SPECTRAL', 7, 1, 1e-5*ones(3, 1));
            objModel.ui8CorrLaw = uint8(1);
            objModel.dDecorrAngleHL_Rad = [0.01; 0.04];
            strModel = objModel.resolve();
            strState = InitStarTrackerState(strModel, strInitial);
            strInput = MakeFirstEpoch_();
            strInput.ui64AttemptId = ui64Schedule(1);
            [~, strCheckpoint] = StarTrackerStep(strModel, strState, strInput, strDraws(1));
            strInput.ui64AttemptId = ui64Schedule(2);
            strInput.i64TagNs = int64(1e9);
            strInput.dFieldTravelRad = 0.003;
            [strFull, strNext, strFullTruth] = StarTrackerStep( ...
                strModel, strCheckpoint, strInput, strDraws(2));
            [strReplay, strResume, strReplayTruth] = StarTrackerStep( ...
                strModel, strCheckpoint, strInput, strPrefix(2));
            self.verifyEqual(strReplay, strFull);
            self.verifyEqual(strResume, strNext);
            self.verifyEqual(strReplayTruth, strFullTruth);
            self.verifyEqual(rng(), strGlobal);
            self.verifyError(@() StarTrackerStep(strModel, strNext, strInput, strDraws(2)), ...
                'StarTrackerStep:AttemptId');
            strInput.ui64AttemptId = ui64Schedule(3);
            self.verifyError(@() StarTrackerStep(strModel, strNext, strInput, strDraws(2)), ...
                'StarTrackerStep:EpochOrder');
        end

        function keyedDriversSurviveInsertion(self)
            % Exercise equal low bits in different streams, neighboring IDs above flintmax,
            % and the last representable uint64 ID with the last uint32 head.
            ui64High = bitshift(uint64(1), 63);
            ui64Ids = [ui64High+uint64(1); uint64(1); intmax('uint64'); ui64High+uint64(2)];
            ui32Head = intmax('uint32');
            [strInitial, strDraws] = MakeStarTrackerDrivers(511, ui32Head, ui64Ids);
            ui64Inserted = [ui64Ids(1); uint64(31); ui64Ids(2:end)];
            [strAfterInsertion, strInserted] = MakeStarTrackerDrivers(511, ui32Head, ui64Inserted);
            self.verifyEqual(strAfterInsertion, strInitial);
            self.verifyEqual(strInserted([1; 3; 4; 5]), strDraws);
            [~, strReordered] = MakeStarTrackerDrivers(511, ui32Head, ui64Ids([4; 2; 1; 3]));
            self.verifyEqual(strReordered, strDraws([4; 2; 1; 3]));
            self.verifyNotEqual(strDraws(1).dWhiteUnit, strDraws(2).dWhiteUnit);
            self.verifyNotEqual(strDraws(1).dHUnit, strDraws(4).dHUnit);
            self.verifyNotEqual(strDraws(1).dLUnit, strDraws(4).dLUnit);
            self.verifyNotEqual(strDraws(1).dWhiteUnit, strDraws(4).dWhiteUnit);
        end

        function rejectsMissingHydraScales(self)
            % HYDRA publishes no correlation law or decorrelation angle, so resolve rejects
            % the profile until both are set.
            objModel = SStarTrackerModel('HYDRA_SPOT6_SPECTRAL', 1, 1, zeros(3, 1));
            self.verifyError(@() objModel.resolve(), 'SStarTrackerModel:CorrelationLaw');
            objModel.ui8CorrLaw = uint8(1);
            self.verifyError(@() objModel.resolve(), 'SStarTrackerModel:DecorrAngle');
        end

        function hydraDecorrelationOrder(self)
            % HYDRA rejects an HFSE angle longer than the LFSE angle unless a nonblank
            % sensitivity label names the case. Equal angles pass.
            objModel = SStarTrackerModel.Behavioural(uint32(1), uint32(1), zeros(3, 1));
            objModel.ui8CorrLaw = uint8(1);
            objModel.dDecorrAngleHL_Rad = [0.02; 0.001];
            self.verifyError(@() objModel.resolve(), 'SStarTrackerModel:DecorrOrder');
            objModel.charDecorrSensitivity = '   ';
            self.verifyError(@() objModel.resolve(), 'SStarTrackerModel:DecorrOrder');
            objModel.charDecorrSensitivity = 'reverse spatial persistence';
            strOverride = objModel.resolve();
            self.verifyEqual(strOverride.dDecorrAngleHL_Rad, [0.02; 0.001]);

            objModel.charDecorrSensitivity = '';
            objModel.dDecorrAngleHL_Rad = [0.01; 0.01];
            strEqual = objModel.resolve();
            self.verifyEqual(strEqual.dDecorrAngleHL_Rad, [0.01; 0.01]);
        end

        function handDerivedReplay(self)
            % Three epochs with every error term about the tracker Z axis, so the rotations commute
            % and the total error is the sum of the terms. The H and L angles 0.004 and 0.008 rad
            % give lag coefficients 1/2 and 1/sqrt(2) after 0.004*log(2) rad of travel.
            dSigmaH_Rad = 1e-5;
            dSigmaL_Rad = 2e-5;
            dSigmaT_Rad = 3e-6;
            objModel = SStarTrackerModel('CUSTOM', 4, 9, [0; 0; 0.02]);
            objModel.ui8CorrLaw = uint8(1);
            objModel.dSigmaH_Rad = [0; 0; dSigmaH_Rad];
            objModel.dSigmaL_Rad = [0; 0; dSigmaL_Rad];
            objModel.dSigmaT_Rad = [0; 0; dSigmaT_Rad];
            objModel.dDecorrAngleHL_Rad = [0.004; 0.008];
            objModel.dBiasST_Rad = [0; 0; 0.001];
            strModel = objModel.resolve();
            strState = InitStarTrackerState(strModel, struct( ...
                'dAlignUnit', [0; 0; 0.5], ...
                'dHUnit', [0; 0; 2], ...
                'dLUnit', [0; 0; 4]));

            % Truth: a quarter turn about the inertial X axis
            dTruthDCM = [1, 0, 0; 0, 0, -1; 0, 1, 0];
            dFixedRad = 0.02*0.5 + 0.001 + 0.002;

            % Epoch 1 keeps the initial latent states (2 and 4) and draws no white noise.
            % Epoch 2 advances them: H = 2/2 + sqrt(3)/2*2, L = 4/sqrt(2) - 2/sqrt(2); white 1.
            % Epoch 3 has no travel, so H and L hold and only the white draw (-2) changes.
            dTravelRad = [0, 0.004*log(2), 0];
            dHDraw = [0, 2, 5];
            dLDraw = [0, -2, 7];
            dWhiteDraw = [0, 1, -2];
            dExpectedH = [2, 1 + sqrt(3), 1 + sqrt(3)];
            dExpectedL = [4, sqrt(2), sqrt(2)];

            for dEpoch = 1:3
                strInput = MakeFirstEpoch_();
                strInput.dDCM_INfromST = dTruthDCM;
                strInput.i64TagNs = int64(dEpoch - 1)*int64(1e9);
                strInput.ui64AttemptId = uint64(dEpoch);
                strInput.dThermalRad = [0; 0; 0.002];
                strInput.dFieldTravelRad = dTravelRad(dEpoch);
                strDraw = MakeZeroDraw_();
                strDraw.dHUnit = [0; 0; dHDraw(dEpoch)];
                strDraw.dLUnit = [0; 0; dLDraw(dEpoch)];
                strDraw.dWhiteUnit = [0; 0; dWhiteDraw(dEpoch)];

                [strPacket, strState, strTruth] = StarTrackerStep(strModel, strState, strInput, strDraw);

                % Sum the hand-derived terms and build the expected rotation about Z
                dTotalRad = dFixedRad + dSigmaH_Rad*dExpectedH(dEpoch) + ...
                    dSigmaL_Rad*dExpectedL(dEpoch) + dSigmaT_Rad*dWhiteDraw(dEpoch);
                dRotZ = [cos(dTotalRad), -sin(dTotalRad), 0; sin(dTotalRad), cos(dTotalRad), 0; 0, 0, 1];

                self.verifyEqual(strTruth.dHighRad, [0; 0; dSigmaH_Rad*dExpectedH(dEpoch)], 'AbsTol', 1e-19);
                self.verifyEqual(strTruth.dLowRad, [0; 0; dSigmaL_Rad*dExpectedL(dEpoch)], 'AbsTol', 1e-19);
                self.verifyEqual(strTruth.dWhiteRad, [0; 0; dSigmaT_Rad*dWhiteDraw(dEpoch)], 'AbsTol', 1e-19);
                self.verifyEqual(strTruth.dTotalRad, [0; 0; dTotalRad], 'AbsTol', 1e-15);
                self.verifyEqual(strPacket.dDCM_INfromST, dTruthDCM*dRotZ, 'AbsTol', 1e-15);
                self.verifyEqual(strPacket.dCovST_Rad2(3, 3), ...
                    dSigmaH_Rad^2 + dSigmaL_Rad^2 + dSigmaT_Rad^2, 'RelTol', 1e-14);
                self.verifyEqual(strPacket.i64TagNs, strInput.i64TagNs);
                self.verifyEqual(strPacket.ui64AttemptId, uint64(dEpoch));
                self.verifyEqual(strPacket.ui32HeadId, uint32(4));
                self.verifyEqual(strPacket.ui32CalibrationId, uint32(9));
            end
        end
    end
end

function strInput = MakeFirstEpoch_()
%% SIGNATURE
% strInput = MakeFirstEpoch_()
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Build the first epoch of a run: identity truth, zero rate, 0.1 s exposure, 15 stars, tag 0,
% attempt 1, regime 1, zero thermal rotation and zero motion integrals.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% None.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% strInput    StarTrackerStep epoch record with all fields, including both motion integrals.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 13-12-2026  Pietro Califano, Codex GPT-6  Add a base exposure for the tests.
% 13-12-2026  Pietro Califano, Claude Opus 5.5  Readability pass.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% [-]
% -------------------------------------------------------------------------------------------------------------
arguments (Input)
end

arguments (Output)
    strInput (1,1) struct
end

%% Function code
strInput = struct( ...
    'dDCM_INfromST', eye(3), ...
    'dOmegaST_RadPerSec', zeros(3, 1), ...
    'dExposureSec', 0.1, ...
    'ui32StarCount', uint32(15), ...
    'i64TagNs', int64(0), ...
    'ui64AttemptId', uint64(1), ...
    'ui32Regime', uint32(1), ...
    'dThermalRad', zeros(3, 1), ...
    'dFieldTravelRad', 0, ...
    'dRegimeDwellSec', 0);
end

function strDraw = MakeZeroDraw_()
%% SIGNATURE
% strDraw = MakeZeroDraw_()
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Hold the H, L and white drivers at zero for a deterministic check.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% None.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% strDraw    Driver record with zero dHUnit, dLUnit and dWhiteUnit [3x1].
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 13-12-2026  Pietro Califano, Codex GPT-6  Add deterministic test drivers.
% 13-12-2026  Pietro Califano, Claude Opus 5.5  Readability pass.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% [-]
% -------------------------------------------------------------------------------------------------------------
arguments (Input)
end

arguments (Output)
    strDraw (1,1) struct
end

%% Function code
strDraw = struct( ...
    'dHUnit', zeros(3, 1), ...
    'dLUnit', zeros(3, 1), ...
    'dWhiteUnit', zeros(3, 1));
end

function dErrors = SampleStarTrials_(strModel, strEpochs, ui32Seed, dNumSamples)
%% SIGNATURE
% dErrors = SampleStarTrials_(strModel, strEpochs, ui32Seed, dNumSamples)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Sample independent head realizations across a fixed schedule. The first dNumSamples driver
% records set the initial H and L states of each trial; their drive has zero weight at the
% first epoch. Records dNumSamples + 1 onward drive the later epochs, so every innovation is
% independent of the initial state.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% strModel      Resolved SStarTrackerModel settings.
% strEpochs     [1xE] epoch records of the schedule.
% ui32Seed      Driver seed.
% dNumSamples   Number of independent runs.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% dErrors       [dNumSamples x 3 x E x 4] errors [rad] by trial, axis, epoch and component.
%               Components: H, L, white and the measured total Log(T' * M).
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 13-12-2026  Pietro Califano, Codex GPT-6  Sample diagnostic components and measured rotations.
% 13-12-2026  Pietro Califano, Claude Opus 5.5  Readability pass.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% MakeStarTrackerDrivers, InitStarTrackerState, StarTrackerStep, LogMap_SO3toR3.
% -------------------------------------------------------------------------------------------------------------
arguments (Input)
    strModel    (1,1) struct
    strEpochs   (1,:) struct
    ui32Seed    (1,1) uint32
    dNumSamples (1,1) double
end

arguments (Output)
    dErrors (:,3,:,4) double
end

%% Function code
dNumEpochs = numel(strEpochs);
ui64DriverIds = uint64((1:dNumEpochs*dNumSamples).');
[strInitial, strDraws] = MakeStarTrackerDrivers(ui32Seed, strModel.ui32HeadId, ui64DriverIds);
dErrors = zeros(dNumSamples, 3, dNumEpochs, 4);
for dTrial = 1:dNumSamples
    strInitial.dHUnit = strDraws(dTrial).dHUnit;
    strInitial.dLUnit = strDraws(dTrial).dLUnit;
    strState = InitStarTrackerState(strModel, strInitial);
    for dEpoch = 1:dNumEpochs
        strInput = strEpochs(dEpoch);
        dDrawIdx = (dEpoch-1)*dNumSamples + dTrial;
        [strPacket, strState, strTruth] = StarTrackerStep( ...
            strModel, strState, strInput, strDraws(dDrawIdx));
        dRelative = strInput.dDCM_INfromST.' * strPacket.dDCM_INfromST;
        dErrors(dTrial, :, dEpoch, :) = reshape([strTruth.dHighRad, strTruth.dLowRad, ...
            strTruth.dWhiteRad, LogMap_SO3toR3(dRelative)], 1, 3, 1, 4);
    end
end
end

function VerifyVariance_(objTest, dTrials)
%% SIGNATURE
% VerifyVariance_(objTest, dTrials)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Check the mean square of known-zero-mean, standardized Gaussian samples against an exact
% chi-square interval. The 1% familywise error budget covers 22 variance comparisons: 4 in
% angularCorrelation and 18 in timeCorrelation.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% objTest   Test case.
% dTrials   One column per comparison, one row per independent trial.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% None.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 13-12-2026  Pietro Califano, Codex GPT-6  Verify spatial diffusion and AA-STR variances.
% 13-12-2026  Pietro Califano, Claude Opus 5.5  Readability pass.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% [-]
% -------------------------------------------------------------------------------------------------------------
arguments (Input)
    objTest (1,1) matlab.unittest.TestCase
    dTrials (:,:) double
end

%% Function code
dTail = 0.01/(2*22);
dNumTrials = size(dTrials, 1);
dEnergy = mean(dTrials.^2, 1);
objTest.verifyGreaterThan(dEnergy, 2*gammaincinv(dTail, dNumTrials/2)/dNumTrials);
objTest.verifyLessThan(dEnergy, 2*gammaincinv(1-dTail, dNumTrials/2)/dNumTrials);
end

function VerifyLagMoment_(objTest, dFirst, dLater, dRho)
%% SIGNATURE
% VerifyLagMoment_(objTest, dFirst, dLater, dRho)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Check the product moment of known-zero-mean, unit-variance Gaussian pairs against the bounds
% of ComputeLagMomentBounds_.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% objTest          Test case.
% dFirst, dLater   [Nx1] first and second member of each independent pair.
% dRho             Declared population correlation.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% None.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 13-12-2026  Pietro Califano, Codex GPT-6  Verify nonzero lag and prior/innovation independence.
% 13-12-2026  Pietro Califano, Claude Opus 5.5  Readability pass.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% ComputeLagMomentBounds_.
% -------------------------------------------------------------------------------------------------------------
arguments (Input)
    objTest (1,1) matlab.unittest.TestCase
    dFirst  (:,1) double
    dLater  (:,1) double
    dRho    (1,1) double
end

%% Function code
dBounds = ComputeLagMomentBounds_(dRho, numel(dFirst));
dMoment = mean(dFirst.*dLater);
objTest.verifyGreaterThan(dMoment, dBounds(1));
objTest.verifyLessThan(dMoment, dBounds(2));
end

function dBounds = ComputeLagMomentBounds_(dRho, dNumTrials)
%% SIGNATURE
% dBounds = ComputeLagMomentBounds_(dRho, dNumTrials)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Bound the product moment mean(x.*y) of standardized pairs with correlation dRho. It equals
% (S - D)/4, with S = mean((x + y).^2) and D = mean((x - y).^2). S/(2*(1 + dRho)) and
% D/(2*(1 - dRho)) are chi-square over dNumTrials degrees of freedom, divided by dNumTrials.
% Allocate four tails per comparison across 16 lag checks (4 in angularCorrelation, 12 in
% timeCorrelation) for at least 99% simultaneous coverage under the declared Gaussian laws.
% The union bound allows dependence between checks.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% dRho         Population correlation for the standardized pair.
% dNumTrials   Number of independent pairs in the comparison.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% dBounds      [1x2] lower and upper product moment bounds.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 13-12-2026  Pietro Califano, Codex GPT-6  Replace the approximate lag confidence statement.
% 13-12-2026  Pietro Califano, Claude Opus 5.5  Readability pass.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% [-]
% -------------------------------------------------------------------------------------------------------------
arguments (Input)
    dRho       (1,1) double
    dNumTrials (1,1) double
end

arguments (Output)
    dBounds (1,2) double
end

%% Function code
dTail = 0.01/(4*16);
dEnergy = 2*gammaincinv([dTail, 1-dTail], dNumTrials/2)/dNumTrials;
dBounds = ((1+dRho)*dEnergy - (1-dRho)*fliplr(dEnergy))/2;
end
