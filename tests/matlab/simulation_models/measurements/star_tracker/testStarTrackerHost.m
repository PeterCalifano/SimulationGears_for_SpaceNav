classdef testStarTrackerHost < matlab.unittest.TestCase
    %% DESCRIPTION
    % Check tracker-frame trajectory sampling and labelled configuration examples.
    %% CHANGELOG
    % 13-12-2026  Codex, GPT-6  Add host integration and configuration regressions.
    % 15-12-2026  Pietro Califano, Claude (Opus 5.5)  Set the HYDRA angle pair in the test, not
    %                                             from a sweep function; cite Miller et al. for
    %                                             the AA-STR field of view.
    % 15-12-2026  Pietro Califano, Claude (Opus 5.5)  Check the per-axis sigma of the new profiles.
    % 15-12-2026  Pietro Califano, Claude (Opus 5.5)  Fit the motion from samples; add the spline
    %                                             fallback and trapezoid reversal checks.

    methods (Test)
        function sampledMrpReversal(self)
            % An oscillating pitch 0.4*sin(pi*t) has rate 0.4*pi at 0 and 2 and turns at 0.5 and
            % 1.5 s, so the travel between the queries is 0.4, 0.8 and 0.4 rad.
            dTimes = 0:0.05:2;
            dPitch = 0.4*sin(pi*dTimes);
            dAttitudes = zeros(3,3,numel(dTimes));
            for dIdx = 1:numel(dTimes)
                dAttitudes(:,:,dIdx) = RotationVectorToDCM([0;dPitch(dIdx);0]);
            end
            strMotion = EvalSimulatedAttitudeMotion('MRP_BSPLINE',dTimes,dAttitudes,[0,0.5,1.5,2]);
            self.verifyEqual(strMotion.charSource,'MRP_BSPLINE');
            self.verifyEqual(strMotion.dOmegaS_RadPerSec,[zeros(1,4);0.4*pi,0,0,0.4*pi;zeros(1,4)], ...
                'AbsTol',3e-4);
            self.verifyEqual(strMotion.dFieldTravelRad,[0,0.4,0.8,0.4],'AbsTol',2e-6);
        end

        function splineFallsBackToSlerp(self)
            % Three samples are too few for the spline: the slerp of a 0.2 rad turn about X in
            % 2 s gives 0.1 rad/s and 0.2 rad of travel on the last interval.
            dSamples = cat(3,eye(3),RotationVectorToDCM([0.1;0;0]),RotationVectorToDCM([0.3;0;0]));
            strMotion = EvalSimulatedAttitudeMotion('MRP_BSPLINE',[0,1,3],dSamples,[1,3]);
            self.verifyEqual(strMotion.charSource,'SLERP');
            self.verifyEqual(strMotion.dOmegaS_RadPerSec(:,2),[0.1;0;0],'AbsTol',1e-14);
            self.verifyEqual(strMotion.dFieldTravelRad,[0,0.2],'AbsTol',1e-12);
        end

        function generatedTrapezoid(self)
            % A 2 rad yaw in exactly 5 s at 0.5 rad/s^2 coasts at 0.5 rad/s after 1 s ramps. The
            % mount puts body Z on tracker X, so the travel is the slew angle; the slew ends at rest.
            dTarget = RotationVectorToDCM([0;0;2]);
            dTrackerFromBody = [0,0,1;0,1,0;-1,0,0];
            strMotion = EvalSimulatedAttitudeMotion('TRAPEZOID',[10,15],cat(3,eye(3),dTarget), ...
                [10,10.5,12,15],dDCM_SfromB=dTrackerFromBody,dMaxSlewRateRadPerSec=1, ...
                dMaxSlewAccelRadPerSec2=0.5);
            self.verifyEqual(strMotion.dOmegaS_RadPerSec,[0,0.25,0.5,0;zeros(2,4)],'AbsTol',1e-14);
            self.verifyEqual(strMotion.dFieldTravelRad,[0,0.0625,0.6875,1.25],'AbsTol',1e-12);
            self.verifyEqual(sum(strMotion.dFieldTravelRad),2,'AbsTol',1e-12);
            self.verifyEqual(strMotion.dPeakRateRadPerSec,0.5,'AbsTol',1e-15);
            self.verifyFalse(strMotion.bSaturated);

            % The same body slew is pure roll for an aligned tracker: no boresight travel.
            strRoll = EvalSimulatedAttitudeMotion('TRAPEZOID',[10,15],cat(3,eye(3),dTarget), ...
                [10,12,15],dMaxSlewRateRadPerSec=1,dMaxSlewAccelRadPerSec2=0.5);
            self.verifyEqual(strRoll.dOmegaS_RadPerSec,[zeros(2,3);0,0.5,0],'AbsTol',1e-14);
            self.verifyEqual(strRoll.dFieldTravelRad,zeros(1,3));
        end

        function trapezoidReversal(self)
            % 1 rad out and back in two 4 s slews: each ends at rest, and the travel counts both
            % legs (2 rad) although the end attitude equals the start.
            dSamples = cat(3,eye(3),RotationVectorToDCM([1;0;0]),eye(3));
            strMotion = EvalSimulatedAttitudeMotion('TRAPEZOID',[0,4,8],dSamples,[0,4,8], ...
                dMaxSlewRateRadPerSec=1,dMaxSlewAccelRadPerSec2=0.5);
            self.verifyEqual(strMotion.dOmegaS_RadPerSec,zeros(3,3),'AbsTol',1e-15);
            self.verifyEqual(strMotion.dFieldTravelRad,[0,1,1],'AbsTol',1e-12);
            self.verifyEqual(strMotion.dPeakRateRadPerSec,(1-1/sqrt(2))*[1,1],'AbsTol',1e-15);

            % Without the limits TRAPEZOID cannot plan, and epochs outside the samples are rejected.
            self.verifyError(@() EvalSimulatedAttitudeMotion('TRAPEZOID',[0,4,8],dSamples,[0,8]), ...
                'EvalSimulatedAttitudeMotion:SlewLimits');
            self.verifyError(@() EvalSimulatedAttitudeMotion('SLERP',[0,4,8],dSamples,[0,9]), ...
                'EvalSimulatedAttitudeMotion:EpochSpan');
        end

        function slerpReversal(self)
            % 0.6 rad about body X in 1 s, then back in 2 s. The mount puts body X on tracker Y.
            dTurn = RotationVectorToDCM([0.6;0;0]);
            dSamples = cat(3,eye(3),dTurn,eye(3));
            dTrackerFromBody = [0,-1,0;1,0,0;0,0,1];
            strMotion = EvalSimulatedAttitudeMotion('SLERP',[0,1,3],dSamples,[0,1,3], ...
                dDCM_SfromB=dTrackerFromBody);
            self.verifyEqual(strMotion.dOmegaS_RadPerSec(:,[1,3]),[0,0;0.6,-0.3;0,0],'AbsTol',1e-14);
            self.verifyEqual(strMotion.dFieldTravelRad,[0,0.6,0.6],'AbsTol',1e-12);

            % The sparse query spans the change in direction and returns to its first pose.
            strSparse = EvalSimulatedAttitudeMotion('SLERP',[0,1,3],dSamples,[0,3], ...
                dDCM_SfromB=dTrackerFromBody);
            self.verifyEqual(strSparse.dFieldTravelRad,[0,1.2],'AbsTol',1e-12);
        end

        function conicalFieldTravel(self)
            % With cos(theta_m)=1/2, a 0.45 rad transverse and 0.6 rad roll increment contribute
            % 0.45^2 and 0.6^2*(5/12) to squared travel; a zero cone keeps only the 0.45 rad.
            dEnd = RotationVectorToDCM([0.45; 0; 0.6]);
            strCone = EvalSimulatedAttitudeMotion('SLERP',[0,2],cat(3,eye(3),dEnd),[0,2], ...
                dFovHalfAngleRad=pi/3);
            strPoint = EvalSimulatedAttitudeMotion('SLERP',[0,2],cat(3,eye(3),dEnd),[0,2], ...
                dFovHalfAngleRad=0);
            self.verifyEqual(strCone.dFieldTravelRad,[0,sqrt(0.3525)],'AbsTol',1e-13);
            self.verifyEqual(strPoint.dFieldTravelRad,[0,0.45],'AbsTol',1e-13);
            self.verifyEqual(strCone.dOmegaS_RadPerSec(:,2),[0.225;0;0.3],'AbsTol',1e-14);
            self.verifyError(@() EvalSimulatedAttitudeMotion('SLERP',[0,2],cat(3,eye(3),dEnd), ...
                [0,2],dFovHalfAngleRad=2*pi), 'MATLAB:validators:mustBeLessThanOrEqual');
        end

        function hydraAngularLawKeepsPublishedRoots(self)
            % A chosen angle pair with the angular law keeps the HYDRA roots: the X white root is
            % the 2.1 arcsec 3-sigma value of Piot et al. Table 1 over 3, and Z is 18.8/3 arcsec.
            objModel = SStarTrackerModel.Behavioural(uint32(1),uint32(1),zeros(3,1));
            objModel.ui8CorrLaw = uint8(1);
            objModel.dDecorrAngleHL_Rad = [0.001;0.02];
            strModel = objModel.resolve();
            self.verifyEqual(strModel.dDecorrAngleHL_Rad,[0.001;0.02]);
            self.verifyEqual(strModel.dSigmaT_Rad*648000/pi,[0.7;0.7;18.8/3],'AbsTol',1e-12);
            self.verifyEqual(rad2deg(strModel.dFovHalfAngleRad),11.5,'AbsTol',1e-14);
        end

        function aaStrFieldOfViewProxy(self)
            % Miller et al. 2023, Table 1, p. 9, gives a 20 x 20 degree square field of view.
            objModel = SStarTrackerModel('AA_STR_PSP_ST1_ROLL',1,1,zeros(3,1));
            strModel = objModel.resolve();
            self.verifyEqual(rad2deg(strModel.dFovHalfAngleRad),10,'AbsTol',1e-14);
        end

        function aaStrFullDeclaresPerAxisSigma(self)
            % X and Y carry the 6 arcsec 3-sigma NEA of Miller et al. Table 1 as 2 arcsec. Z carries
            % the roll fits: sqrt(7.43^2 + 5.06^2) and sqrt(9.37^2 + 5.22^2) arcsec in regimes 1, 2.
            strModel = SStarTrackerModel('AA_STR_PSP_FULL',1,1,zeros(3,1)).resolve();
            dExpected = [2, 2, sqrt(7.43^2 + 5.06^2); 2, 2, sqrt(9.37^2 + 5.22^2)];
            for ui32Regime = uint32(1):uint32(2)
                dCov = ComputeStarTrackerCovariance(strModel,MakeEpochInput_(ui32Regime));
                self.verifyEqual(sqrt(diag(dCov)).'*648000/pi,dExpected(ui32Regime,:),'AbsTol',1e-12);
            end
        end

        function hydraFusedAndBaselineDeclarePerAxisSigma(self)
            % Each axis sums the T, H and L variances of its 3-sigma table values over 3: Piot et al.
            % Tables 4-6 for the fused quaternion and the Sodern Baseline sheet for end of life.
            dFused = sqrt([1.3^2 + 1.4^2 + 0.4^2, 0.9^2 + 2.0^2 + 0.5^2, 1.3^2 + 1.7^2 + 0.5^2])/3;
            dBaseline = sqrt([2.3^2 + 3.4^2 + 0.6^2, 2.3^2 + 3.4^2 + 0.6^2, 18^2 + 27^2 + 4.6^2])/3;
            cellProfiles = {'HYDRA_SPOT6_FUSED', 'HYDRA_BASELINE_EOL'};
            dExpected = [dFused; dBaseline];
            for idProfile = 1:2
                objModel = SStarTrackerModel(cellProfiles{idProfile},1,1,zeros(3,1));
                objModel.ui8CorrLaw = uint8(1);
                objModel.dDecorrAngleHL_Rad = [0.001;0.02];
                dCov = ComputeStarTrackerCovariance(objModel.resolve(),MakeEpochInput_(uint32(1)));
                self.verifyEqual(sqrt(diag(dCov)).'*648000/pi,dExpected(idProfile,:),'AbsTol',1e-12);
            end
        end

        function otherUnitCurveExamples(self)
            strExamples = StarTrackerCurveExamples();
            strRate = strExamples.strPst3s;
            strCount = strExamples.strCount;
            self.verifySubstring(strRate.charSource,'TYS-PST3S-H5-IDS');
            self.verifySubstring(strCount.charSource,'NASA/TM-2013-208641');
            self.verifySubstring(strRate.charLabel,'not HYDRA');
            self.verifySubstring(strCount.charLabel,'not HYDRA');
            self.verifyEqual(rad2deg(strRate.dRateKnots_RadPerSec),[0.1,0.5,1], ...
                'AbsTol',1e-15);
            self.verifyEqual(strRate.dPointing3SigmaArcsec,[3,5,10]);
            self.verifyEqual(strRate.dRoll3SigmaArcsec,[30,50,100]);

            % For a pure transverse test, the transverse coordinate equals the sheet's speed.
            % Compare the roll total as its own one-axis model.
            dRadPerArcsec = pi/648000;
            objRate = SStarTrackerModel('CUSTOM',1,1,zeros(3,1));
            objRate.ui8CorrLaw = uint8(0);
            objRate.dSigmaT_Rad = [0;0;strRate.dRoll3SigmaArcsec(1)*dRadPerArcsec/3];
            objRate.dTransRateKnots = strRate.dRateKnots_RadPerSec;
            objRate.dRollRateKnots = 0;
            objRate.dExposureKnotsSec = 0.1;
            objRate.dRateGainXYZ = [ones(2,3);strRate.dRoll3SigmaArcsec/strRate.dRoll3SigmaArcsec(1)];
            strRateModel = objRate.resolve();
            strInput = struct( ...
                'ui32Regime',uint32(1), ...
                'dOmegaST_RadPerSec',[strRate.dRateKnots_RadPerSec(2);0;0], ...
                'dExposureSec',0.1, ...
                'ui32StarCount',uint32(4));
            [~,dSigma] = ComputeStarTrackerCovariance(strRateModel,strInput);
            self.verifyEqual(dSigma/dRadPerArcsec,[0;0;50/3],'AbsTol',1e-12);

            % The HD-1003 approximation scales the two pointing coordinates only.
            objCount = SStarTrackerModel('CUSTOM',1,1,zeros(3,1));
            objCount.ui8CorrLaw = uint8(0);
            objCount.dSigmaT_Rad = dRadPerArcsec*ones(3,1);
            objCount.dCountKnots = strCount.dCountKnots;
            objCount.dCountGainXYZ = strCount.dCountGainXYZ;
            strCountModel = objCount.resolve();
            [~,dSigma] = ComputeStarTrackerCovariance(strCountModel,strInput);
            self.verifyEqual(dSigma/dRadPerArcsec,[0.5;0.5;1],'AbsTol',1e-12);
            strInput.ui32StarCount = uint32(9);
            [~,dSigma] = ComputeStarTrackerCovariance(strCountModel,strInput);
            self.verifyEqual(dSigma/dRadPerArcsec,[1/3;1/3;1],'AbsTol',1e-12);
        end
    end
end

function strInput = MakeEpochInput_(ui32Regime)
%% DESCRIPTION
% Return a still epoch record of the given regime for ComputeStarTrackerCovariance.
% -------------------------------------------------------------------------------------------------------------
strInput = struct('ui32Regime', ui32Regime, 'dOmegaST_RadPerSec', zeros(3, 1), 'dExposureSec', 0.1, ...
                  'ui32StarCount', uint32(10));
end
