classdef SStarTrackerModel < CBaseDatastruct
    %% DESCRIPTION
    % Host settings of one star tracker head for the behavioural error model of StarTrackerStep.
    % Select a named reference profile, then declare the motion and calibration settings that the
    % profile leaves open. Call resolve once per run to validate the settings and build the
    % fixed-shape numeric struct that InitStarTrackerState, StarTrackerStep and
    % ComputeStarTrackerCovariance take. Behavioural returns the default profile, with the HYDRA
    % amplitudes; select its motion law explicitly.
    % Profiles: HYDRA_SPOT6_SPECTRAL and HYDRA_SPOT6_FUSED (Piot et al.), HYDRA_BASELINE_EOL
    % (Sodern HYDRA Baseline), AA_STR_PSP_ST1_ROLL and AA_STR_PSP_FULL (Miller et al.), WHITE
    % (the legacy isotropic white model) and CUSTOM (caller-owned calibration). Profiles from
    % different units stay separate. The HYDRA profiles publish no correlation scale.
    % Units: rad, s and rad/s. Rotation vectors and roots are in ST axes (X, Y cross-boresight,
    % Z roll about the boresight).
    % Design: gtsam-space-nav doc/developments/star_tracker_error_model_proposal.md.
    % -----------------------------------------------------------------------------------------
    %% REFERENCES
    % Piot et al., Data fusion with Hydra Star Tracker on Spot6, EUCASS 2013, Tables 1-6, pp. 5-7.
    % Sodern, HYDRA Baseline product sheet, p. 2.
    % Miller et al., In-Orbit Assessment of a Physics-based Star Tracker Model Using DART and PSP
    % Flight Data, ESA GNC 2023, Table 1 p. 9 and pp. 9-12,
    % https://www.esa-gnc.eu/papers-open/sopot2023/5.pdf.
    % Boldrini et al., Autonomous Star Tracker performance approaching Dimorphos Asteroid in DART
    % Mission, ESA GNC 2023, Eq. 2.
    % -----------------------------------------------------------------------------------------
    %% CHANGELOG
    % 13-12-2026  Pietro Califano, Codex GPT-6  Add star tracker surrogate settings.
    % 13-12-2026  Pietro Califano, Codex GPT-6  Define behavioural default and validate HYDRA
    %                                            angular ordering.
    % 13-12-2026  Pietro Califano, Claude Opus 5.5  Readability pass.
    % 13-12-2026  Codex, GPT-6  Add cone half-angle settings for roll travel.
    % 15-12-2026  Pietro Califano, Claude (Opus 5.5)  Name no sweep function in the Behavioural note;
    %                                             cite Miller et al. for the AA-STR field of view.
    % 15-12-2026  Pietro Califano, Claude (Opus 5.5)  Add AA_STR_PSP_FULL, HYDRA_SPOT6_FUSED and
    %                                             HYDRA_BASELINE_EOL.
    % -----------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % CBaseDatastruct.
    % -----------------------------------------------------------------------------------------

    properties (SetAccess = private)
        charProfile (1,:) char
        ui32HeadId (1,1) uint32
        ui32CalibrationId (1,1) uint32
    end

    properties
        % XYZ standard deviations [rad] of the white (T), HFSE (H) and LFSE (L) terms, one column
        % per output regime. H and L are the stationary standard deviations of their
        % Gauss-Markov processes.
        dSigmaT_Rad (3,:) double {mustBeReal, mustBeFinite, mustBeNonnegative} = zeros(3, 1)
        dSigmaH_Rad (3,:) double {mustBeReal, mustBeFinite, mustBeNonnegative} = zeros(3, 1)
        dSigmaL_Rad (3,:) double {mustBeReal, mustBeFinite, mustBeNonnegative} = zeros(3, 1)

        % Correlation law of H and L. 0: frozen field, 1: decorrelation angle, 2: piecewise time
        % constants per regime, 255: unresolved (resolve rejects it).
        % Angles [rad] and time constants [s] have rows H and L.
        ui8CorrLaw (1,1) uint8 = uint8(255)
        dDecorrAngleHL_Rad (2,1) double {mustBeReal, mustBeFinite, mustBeNonnegative} = [0; 0]
        dTauHL_Sec (2,:) double {mustBeReal, mustBeFinite, mustBeNonnegative} = zeros(2, 1)
        % Circular field-of-view cone half-angle [rad] for law 1. Zero means unset and
        % uses boresight-only travel. Pass this field to EvalSimulatedAttitudeMotion.
        dFovHalfAngleRad (1,1) double {MustBeStarFovHalfAngle} = 0
        % Name a sensitivity case that intentionally reverses HYDRA's nominal scale ordering.
        charDecorrSensitivity (1,:) char = ''

        % Fixed errors. The alignment residual is uniform on [-bound, bound] per axis, drawn
        % independently, with variance bound^2/3 [rad]. The internal bias is a separate
        % supplied rotation vector [rad].
        dAlignBoundRad (3,1) double {mustBeReal, mustBeFinite, mustBeNonnegative}
        dBiasST_Rad (3,1) double {mustBeReal, mustBeFinite} = zeros(3, 1)

        % Optional XYZ gains on the white term only, tabulated over transverse rate [rad/s],
        % absolute roll rate [rad/s] and exposure [s]: dRateGainXYZ is
        % [3 x nTrans x nRoll x nExposure]. An empty table disables the gain. A singleton knot
        % axis makes the gain constant in that coordinate.
        dTransRateKnots (1,:) double {mustBeReal, mustBeFinite, mustBeNonnegative} = zeros(1, 0)
        dRollRateKnots (1,:) double {mustBeReal, mustBeFinite, mustBeNonnegative} = zeros(1, 0)
        dExposureKnotsSec (1,:) double {mustBeReal, mustBeFinite, mustBePositive} = zeros(1, 0)
        dRateGainXYZ double {mustBeReal, mustBeFinite, mustBePositive} = zeros(3, 0)

        % Optional independent XYZ gain over star count, one column per count knot. A singleton
        % knot makes the gain constant for all positive counts. Rate and count gains multiply,
        % so supply separate, non-overlapping calibrations.
        dCountKnots (1,:) double ...
            {mustBeReal, mustBeFinite, mustBePositive, mustBeInteger} = zeros(1, 0)
        dCountGainXYZ (3,:) double {mustBeReal, mustBeFinite, mustBePositive} = zeros(3, 0)
    end

    methods
        function self = SStarTrackerModel(charProfile, ui32HeadId, ui32CalibrationId, ...
                                          dAlignBoundRad)
            %% SIGNATURE
            % self = SStarTrackerModel(charProfile, ui32HeadId, ui32CalibrationId, dAlignBoundRad)
            % -------------------------------------------------------------------------------------
            %% DESCRIPTION
            % Select one published reference, the isotropic white control, or a caller-owned
            % calibration, and fill the amplitudes and scales that the reference publishes.
            % -------------------------------------------------------------------------------------
            %% INPUT
            % charProfile        HYDRA_SPOT6_SPECTRAL, HYDRA_SPOT6_FUSED, HYDRA_BASELINE_EOL,
            %                    AA_STR_PSP_ST1_ROLL, AA_STR_PSP_FULL, WHITE or CUSTOM.
            % ui32HeadId         Head identity within the run.
            % ui32CalibrationId  Calibration identity.
            % dAlignBoundRad     [3x1] explicit XYZ alignment residual half-widths [rad].
            % -------------------------------------------------------------------------------------
            %% OUTPUT
            % self               Host settings. For WHITE, set dSigmaT_Rad to the scalar white
            %                    sigma on all three axes before resolve.
            % -------------------------------------------------------------------------------------
            %% CHANGELOG
            % 13-12-2026  Pietro Califano, Codex GPT-6  Add named and separate reference profiles.
            % 13-12-2026  Pietro Califano, Claude Opus 5.5  Readability pass.
            % -------------------------------------------------------------------------------------
            %% DEPENDENCIES
            % CBaseDatastruct.
            % -------------------------------------------------------------------------------------
            arguments (Input)
                charProfile (1,:) char {mustBeMember(charProfile, ...
                    {'HYDRA_SPOT6_SPECTRAL', 'HYDRA_SPOT6_FUSED', 'HYDRA_BASELINE_EOL', ...
                     'AA_STR_PSP_ST1_ROLL', 'AA_STR_PSP_FULL', 'WHITE', 'CUSTOM'})}
                ui32HeadId (1,1) uint32
                ui32CalibrationId (1,1) uint32
                dAlignBoundRad (3,1) double {mustBeReal, mustBeFinite, mustBeNonnegative}
            end

            %% Function code
            self = self@CBaseDatastruct();
            self.charProfile = charProfile;
            self.ui32HeadId = ui32HeadId;
            self.ui32CalibrationId = ui32CalibrationId;
            self.dAlignBoundRad = dAlignBoundRad;
            dRadPerArcsec = pi / 648000;

            % Fill the published values of the selected profile. CUSTOM keeps the defaults.
            switch charProfile
                case 'HYDRA_SPOT6_SPECTRAL'
                    % Piot et al., Data fusion with Hydra Star Tracker on Spot6, Tables 1–3.
                    % Use single-head 3-sigma values [arcsec], divided by 3: T from the 10 Hz
                    % equivalent column of Table 1, H from Table 2, L from the spectral
                    % estimate of Table 3. No correlation time or angle is published.
                    self.dSigmaT_Rad = (dRadPerArcsec/3) * [2.1; 2.1; 18.8];
                    self.dSigmaH_Rad = (dRadPerArcsec/3) * [2.1; 2.8; 15.8];
                    self.dSigmaL_Rad = (dRadPerArcsec/3) * [0.5; 0.7; 3.3];
                    % Sodern, ADCSS 2017, HYDRA Family, slide 7 (PDF p. 8):
                    % the 23-degree optical head used by the SPOT-6 baseline.
                    % https://indico.esa.int/event/182/contributions/1504/attachments/1482/1708/1620_-_Colmon.pdf
                    self.dFovHalfAngleRad = deg2rad(11.5);
                case 'HYDRA_SPOT6_FUSED'
                    % Piot et al., Tables 4-6: the fused three-head quaternion in satellite axes.
                    % Use the 3-sigma values [arcsec], divided by 3: T from the 10 Hz column of
                    % Table 4, H from Table 5, L from the spectral estimate of Table 6. Flight data.
                    % A three-head solution has no single cone, so the travel stays boresight-only.
                    self.dSigmaT_Rad = (dRadPerArcsec/3) * [1.3; 0.9; 1.3];
                    self.dSigmaH_Rad = (dRadPerArcsec/3) * [1.4; 2.0; 1.7];
                    self.dSigmaL_Rad = (dRadPerArcsec/3) * [0.4; 0.5; 0.5];
                case 'HYDRA_BASELINE_EOL'
                    % Sodern, HYDRA Baseline product sheet, p. 2: end-of-life worst-case
                    % specification at 3 sigma [arcsec], divided by 3, XY | Z. The output rate of
                    % the temporal noise is not stated. Bias (<11 arcsec) and thermo-elastic error
                    % (<0.055 arcsec/degC) are left to the host.
                    % https://sodern.com/sk/uploads/HYDRA_BASELINE_762a952db4.pdf
                    self.dSigmaT_Rad = (dRadPerArcsec/3) * [2.3; 2.3; 18];
                    self.dSigmaH_Rad = (dRadPerArcsec/3) * [3.4; 3.4; 27];
                    self.dSigmaL_Rad = (dRadPerArcsec/3) * [0.6; 0.6; 4.6];
                    % The 23-degree baseline optical head of the Sodern ADCSS 2017 slide above.
                    self.dFovHalfAngleRad = deg2rad(11.5);
                case 'AA_STR_PSP_ST1_ROLL'
                    % Miller et al., In-Orbit Assessment of a Physics-based Star Tracker
                    % Model Using DART and PSP Flight Data, pp. 9–12. Use the 1-sigma roll fits
                    % [arcsec] and H time constants [s]. Regime 1 is the slow-drift fit
                    % (pp. 9–10), regime 2 the calibration-maneuver fit (pp. 10–12).
                    % This roll-only comparison disables XY and L.
                    self.dSigmaT_Rad = dRadPerArcsec * [0, 0; 0, 0; 7.43, 9.37];
                    self.dSigmaH_Rad = dRadPerArcsec * [0, 0; 0, 0; 5.06, 5.22];
                    self.dSigmaL_Rad = zeros(3, 2);
                    self.dTauHL_Sec = [161, 27.5; 0, 0];
                    self.ui8CorrLaw = uint8(2);
                    % Miller et al., Table 1, p. 9 (AA-STR values provided by Leonardo): 20 x 20 deg.
                    % The cone uses the inscribed 10-deg half-angle as a square-FOV proxy.
                    % The published time-constant law does not use this angle.
                    self.dFovHalfAngleRad = deg2rad(10);
                case 'AA_STR_PSP_FULL'
                    % Three-axis AA-STR profile. Z keeps the two roll fits of AA_STR_PSP_ST1_ROLL
                    % (Miller et al., pp. 9-12, flight). X and Y take the cross-axis temporal
                    % NEA, 6 arcsec 3-sigma at 0.1 deg/s, of Miller et al., Table 1, p. 9
                    % (specification provided by Leonardo), as white noise in both regimes.
                    % The DART flight fit of Boldrini et al. 2023 (pixel spatial error and
                    % temporal noise below 1.2 arcsec 1-sigma over 10 s windows) is lower but
                    % leaves out the slower error. The cross-axis HFSE and LFSE amplitudes have
                    % no published correlation scale and are left out, as are the bias values.
                    self.dSigmaT_Rad = dRadPerArcsec * [6/3, 6/3; 6/3, 6/3; 7.43, 9.37];
                    self.dSigmaH_Rad = dRadPerArcsec * [0, 0; 0, 0; 5.06, 5.22];
                    self.dSigmaL_Rad = zeros(3, 2);
                    self.dTauHL_Sec = [161, 27.5; 0, 0];
                    self.ui8CorrLaw = uint8(2);
                    % Miller et al., Table 1, p. 9: 20 x 20 deg; the inscribed 10 deg half-angle.
                    self.dFovHalfAngleRad = deg2rad(10);
                case 'WHITE'
                    % The host supplies the same isotropic sigma as its existing white model.
                    % Leave the root empty so that resolve rejects a missing sigma.
                    self.dSigmaT_Rad = zeros(3, 0);
                    self.ui8CorrLaw = uint8(0);
            end
        end

        function strModel = resolve(self)
            %% SIGNATURE
            % strModel = self.resolve()
            % -------------------------------------------------------------------------------------
            %% DESCRIPTION
            % Validate the calibration and build the fixed-shape numeric runtime settings.
            % Keep the resolved settings constant for the duration of a head run.
            % -------------------------------------------------------------------------------------
            %% INPUT
            % self        Host settings with an explicit correlation law and alignment bound.
            % -------------------------------------------------------------------------------------
            %% OUTPUT
            % strModel    Numeric settings: bWhiteControl, bBandEnabled [2x1] (H, L) and the
            %             property values, with shapes fixed by the selected calibration tables.
            % -------------------------------------------------------------------------------------
            %% CHANGELOG
            % 13-12-2026  Pietro Califano, Codex GPT-6  Validate and resolve the profile for
            %                                            simulation.
            % 13-12-2026  Pietro Califano, Claude Opus 5.5  Readability pass.
            % -------------------------------------------------------------------------------------
            %% DEPENDENCIES
            % [-]
            % -------------------------------------------------------------------------------------
            arguments (Input)
                self (1,1) SStarTrackerModel
            end

            arguments (Output)
                strModel (1,1) struct
            end

            %% Function code

            % WHITE needs the host's isotropic sigma.
            bWhiteControl = strcmp(self.charProfile, 'WHITE');
            assert(~bWhiteControl || ~isempty(self.dSigmaT_Rad), ...
                'SStarTrackerModel:WhiteSigma', ...
                'Supply the existing isotropic white sigma on XYZ.');

            % Each instantaneous regime has one complete set of output roots.
            dNumRegimes = size(self.dSigmaT_Rad, 2);
            assert(dNumRegimes > 0 && size(self.dSigmaH_Rad, 2) == dNumRegimes && ...
                size(self.dSigmaL_Rad, 2) == dNumRegimes, ...
                'SStarTrackerModel:RegimeShape', ...
                'T, H and L require equal, nonempty regime counts.');
            assert(self.ui8CorrLaw <= 2, 'SStarTrackerModel:CorrelationLaw', ...
                'Declare frozen (0), angular (1), or piecewise time (2) correlation.');

            % A disabled band needs no scale. An enabled band keeps one latent state across
            % regimes. HYDRA keeps the HFSE angle at most the LFSE angle unless a named
            % sensitivity case reverses it.
            bBandEnabled = [any(self.dSigmaH_Rad(:) > 0); any(self.dSigmaL_Rad(:) > 0)];
            if self.ui8CorrLaw == 1
                assert(all(self.dDecorrAngleHL_Rad(bBandEnabled) > 0), ...
                    'SStarTrackerModel:DecorrAngle', ...
                    'Supply a positive angle for each enabled band.');
                if startsWith(self.charProfile, 'HYDRA_') && all(bBandEnabled)
                    assert(self.dDecorrAngleHL_Rad(1) <= self.dDecorrAngleHL_Rad(2) || ...
                        ~isempty(strtrim(self.charDecorrSensitivity)), ...
                        'SStarTrackerModel:DecorrOrder', ...
                        'HYDRA requires HFSE angle <= LFSE angle or a named sensitivity case.');
                end
            elseif self.ui8CorrLaw == 2
                assert(size(self.dTauHL_Sec, 2) == dNumRegimes && ...
                    all(all(self.dTauHL_Sec(bBandEnabled, :) > 0)), ...
                    'SStarTrackerModel:TimeScale', 'Supply positive time scales in every regime.');
            end

            % Require complete gain tables with strictly increasing knots. Lookups outside the
            % knots fail at run time; there is no extrapolation.
            dRateKnotCounts = [numel(self.dTransRateKnots), numel(self.dRollRateKnots), ...
                numel(self.dExposureKnotsSec)];
            if isempty(self.dRateGainXYZ)
                assert(all(dRateKnotCounts == 0), ...
                    'SStarTrackerModel:RateCurve', 'Supply both rate knots and XYZ gains.');
            else
                assert(all(dRateKnotCounts > 0) && ndims(self.dRateGainXYZ) <= 4 && ...
                    isequal([size(self.dRateGainXYZ, 1), size(self.dRateGainXYZ, 2), ...
                             size(self.dRateGainXYZ, 3), size(self.dRateGainXYZ, 4)], ...
                            [3, dRateKnotCounts]) && ...
                    all(diff(self.dTransRateKnots) > 0) && ...
                    all(diff(self.dRollRateKnots) > 0) && ...
                    all(diff(self.dExposureKnotsSec) > 0), ...
                    'SStarTrackerModel:RateCurve', ...
                    'Rate gains must match strictly increasing transverse, roll and exposure knots.');
            end
            assert(size(self.dCountGainXYZ, 2) == numel(self.dCountKnots) && ...
                all(diff(self.dCountKnots) > 0) && ...
                all(self.dCountKnots <= double(intmax('uint32'))), ...
                'SStarTrackerModel:CountCurve', ...
                'Count gains must match increasing uint32 count knots.');

            % Keep existing white-control semantics and reject ignored calibrations.
            if bWhiteControl
                assert(dNumRegimes == 1 && all(self.dSigmaT_Rad == self.dSigmaT_Rad(1)) && ...
                    ~any(bBandEnabled) && ~any(self.dAlignBoundRad) && ...
                    ~any(self.dBiasST_Rad) && isempty(self.dCountKnots) && ...
                    isempty(self.dRateGainXYZ) && self.ui8CorrLaw == 0, ...
                    'SStarTrackerModel:WhiteControl', ...
                    'WHITE uses only an isotropic temporal root.');
            end

            strModel = struct( ...
                'bWhiteControl', bWhiteControl, ...
                'ui32HeadId', self.ui32HeadId, ...
                'ui32CalibrationId', self.ui32CalibrationId, ...
                'dSigmaT_Rad', self.dSigmaT_Rad, ...
                'dSigmaH_Rad', self.dSigmaH_Rad, ...
                'dSigmaL_Rad', self.dSigmaL_Rad, ...
                'ui8CorrLaw', self.ui8CorrLaw, ...
                'dDecorrAngleHL_Rad', self.dDecorrAngleHL_Rad, ...
                'dTauHL_Sec', self.dTauHL_Sec, ...
                'bBandEnabled', bBandEnabled, ...
                'dAlignBoundRad', self.dAlignBoundRad, ...
                'dBiasST_Rad', self.dBiasST_Rad, ...
                'dTransRateKnots', self.dTransRateKnots, ...
                'dRollRateKnots', self.dRollRateKnots, ...
                'dExposureKnotsSec', self.dExposureKnotsSec, ...
                'dRateGainXYZ', self.dRateGainXYZ, ...
                'dCountKnots', self.dCountKnots, ...
                'dCountGainXYZ', self.dCountGainXYZ, ...
                'dFovHalfAngleRad', self.dFovHalfAngleRad);
        end
    end

    methods (Static)
        function objModel = Behavioural(ui32HeadId, ui32CalibrationId, dAlignBoundRad)
            %% SIGNATURE
            % objModel = SStarTrackerModel.Behavioural(ui32HeadId, ui32CalibrationId, ...
            %                                          dAlignBoundRad)
            % -------------------------------------------------------------------------------------
            %% DESCRIPTION
            % Start the default behavioural configuration, with the HYDRA SPOT-6 spectral
            % amplitudes. The host still selects the motion law and the decorrelation angles,
            % which HYDRA does not publish, before resolving.
            % -------------------------------------------------------------------------------------
            %% INPUT
            % ui32HeadId         Head identity within the run.
            % ui32CalibrationId  Calibration identity.
            % dAlignBoundRad     [3x1] declared XYZ alignment residual half-widths [rad].
            % -------------------------------------------------------------------------------------
            %% OUTPUT
            % objModel           HYDRA_SPOT6_SPECTRAL host settings.
            % -------------------------------------------------------------------------------------
            %% CHANGELOG
            % 13-12-2026  Pietro Califano, Codex GPT-6  Add the default behavioural profile
            %                                            constructor.
            % 13-12-2026  Pietro Califano, Claude Opus 5.5  Readability pass.
            % -------------------------------------------------------------------------------------
            %% DEPENDENCIES
            % SStarTrackerModel.
            % -------------------------------------------------------------------------------------
            arguments (Input)
                ui32HeadId (1,1) uint32
                ui32CalibrationId (1,1) uint32
                dAlignBoundRad (3,1) double {mustBeReal, mustBeFinite, mustBeNonnegative}
            end

            arguments (Output)
                objModel (1,1) SStarTrackerModel
            end

            %% Function code
            objModel = SStarTrackerModel('HYDRA_SPOT6_SPECTRAL', ...
                ui32HeadId, ui32CalibrationId, dAlignBoundRad);
        end
    end
end
