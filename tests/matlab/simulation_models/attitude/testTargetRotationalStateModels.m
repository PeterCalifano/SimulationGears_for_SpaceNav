classdef testTargetRotationalStateModels < matlab.unittest.TestCase
    %% DESCRIPTION
    % Check the target rotation configuration, the histories of the source-provided, constant-rate and
    % torque-free models against closed forms, sampled perturbations, and rejected input.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 22-08-2026  Pietro Califano, Codex     First implementation.
    % 23-08-2026  Pietro Califano, Codex     Enforce the declared body-to-inertial attitude direction.
    % 24-08-2026  Pietro Califano, Codex     Verify explicit backend selection and fail-fast MEX behavior.
    % 11-11-2026  Pietro Califano, Claude Opus 5.5   Readability pass.
    % 12-11-2026  Pietro Califano, Claude Opus 5.5   Add the axisymmetric and Jacobi elliptic torque-free tests;
    %                                                expect the shared realization and inertia error identifiers.
    % 13-11-2026  Pietro Califano, Claude Opus 5.5   Prefix the target rate and spin-axis fields with Target.
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Convert to a class, use rotating attitudes for source
    %                                                 rates, and remove cases that the closed forms include.
    % -------------------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % STargetRotationalStateConfig, BuildTargetRotationalStateHistory, RunTorqueFreeBodyHistory,
    % PropagateTorqueFreeBodyHistory, ApplyTargetRotationalStatePerturbation, PerturbInertiaTensor.
    % -------------------------------------------------------------------------------------------------------------

    methods (Test)
        function testConfigRoundTrip(self)
            % A perturbed configuration also carries its realization.
            objConfig = STargetRotationalStateConfig.FromConfigStruct(BuildTorqueFreeConfig_());
            objPerturbed = ApplyTargetRotationalStatePerturbation(objConfig, BuildRealization_());
            objSource = STargetRotationalStateConfig.FromConfigStruct( ...
                struct('source', 'spice', 'dynamics_model', 'source_provided'));
            objConstantRate = STargetRotationalStateConfig.FromConfigStruct(BuildConstantRateConfig_());
            for cellConfig = {objConfig, objPerturbed, objSource, objConstantRate}
                objRead = STargetRotationalStateConfig.FromConfigStruct(cellConfig{1}.toConfigStruct());
                self.verifyEqual(objRead, cellConfig{1});
            end
            self.verifyEqual(objConfig.enumDynamicsModel, EnumTargetRotationalDynamicsModel.RIGID_BODY_TORQUE_FREE);
            self.verifyEqual(objConfig.dInitialAngVel_TB, [0.11; -0.07; 0.24]);
        end

        function testInvalidConfigIsRejected(self)
            strValid = BuildTorqueFreeConfig_();
            strSource = struct('source', 'dataset', 'dynamics_model', 'source_provided');
            objPerturbed = ApplyTargetRotationalStatePerturbation( ...
                STargetRotationalStateConfig.FromConfigStruct(strValid), BuildRealization_());
            strPerturbed = objPerturbed.toConfigStruct();
            strOtherSeed = strPerturbed;
            strOtherSeed.perturbation_provenance.ui32Seed = uint32(1235);
            strZeroSeed = strPerturbed;
            strZeroSeed.realization_seed = uint32(0);
            strMissingError = strPerturbed;
            strMissingError.perturbation_provenance = ...
                rmfield(strMissingError.perturbation_provenance, 'dInertiaChartError');
            strUnknownError = strPerturbed;
            strUnknownError.perturbation_provenance.dUndocumentedError = zeros(3, 1);
            strInertiaErrorForConstantRate = BuildConstantRateConfig_();
            strInertiaErrorForConstantRate.realization_seed = uint32(1234);
            strInertiaErrorForConstantRate.perturbation_provenance = BuildRealization_();

            cellCases = { ...
                'UnknownField', setfield(strValid, 'unowned_policy', true); ...
                'InvalidSourceModel', setfield(strSource, 'dynamics_model', 'rigid_body_torque_free'); ...
                'UnexpectedGeneratedField', setfield(strSource, 'initial_quaternion_INfromTB', [1, 0, 0, 0]); ...
                'MissingGeneratedField', rmfield(strValid, 'initial_angular_velocity_TB_rad_s'); ...
                'InvalidQuaternion', setfield(strValid, 'initial_quaternion_INfromTB', zeros(1, 4)); ...
                'InvalidMaxIntegrationStep', setfield(strValid, 'max_integration_step_s', '1'); ...
                'InvalidPerturbationProvenance', strOtherSeed; ...
                'InvalidPerturbationProvenance', strZeroSeed; ...
                'InvalidPerturbationProvenance', strMissingError; ...
                'InvalidPerturbationProvenance', strUnknownError; ...
                'InvalidPerturbationProvenance', strInertiaErrorForConstantRate; ...
                'InvalidPerturbationProvenance', setfield(strValid, 'realization_seed', uint32(1234))}; %#ok<SFLD>
            for ui32Case = uint32(1):uint32(size(cellCases, 1))
                self.verifyError(@() STargetRotationalStateConfig.FromConfigStruct(cellCases{ui32Case, 2}), ...
                    ['STargetRotationalStateConfig:', cellCases{ui32Case, 1}]);
            end

            % A property set after construction is checked when the object is written.
            objSource = STargetRotationalStateConfig.FromConfigStruct(strSource);
            objSource.dMaxIntegrationStep = 0.25;
            self.verifyError(@() objSource.toConfigStruct(), 'STargetRotationalStateConfig:UnexpectedGeneratedField');
        end

        function testConstantInertialRate(self)
            % The attitude rotates about the inertial rate from the first time, not from time zero.
            strConfig = BuildConstantRateConfig_();
            dInitialDCM_INfromTB = expm(Skew_([0.21; -0.14; 0.08]));
            dAngVel_IN = [0.012; -0.017; 0.023];
            strConfig.initial_quaternion_INfromTB = DCM2quatSeq(dInitialDCM_INfromTB, false).';
            strConfig.initial_angular_velocity_IN_rad_s = dAngVel_IN.';
            dTimegrid = [100.0, 108.0, 121.0, 145.0];
            strHistory = BuildTargetRotationalStateHistory( ...
                STargetRotationalStateConfig.FromConfigStruct(strConfig), dTimegrid);

            dAngVel_TB = dInitialDCM_INfromTB.' * dAngVel_IN;
            for ui32Time = uint32(1):uint32(4)
                dExpected = expm(Skew_((dTimegrid(ui32Time) - 100.0) * dAngVel_IN)) * dInitialDCM_INfromTB;
                self.verifyEqual(strHistory.dDCM_INfromTB(:, :, ui32Time), dExpected, 'AbsTol', 1e-13);
            end
            self.verifyEqual(strHistory.dTargetAngVel_IN, repmat(dAngVel_IN, 1, 4), 'AbsTol', 1e-15);
            self.verifyEqual(strHistory.dTargetAngVel_TB, repmat(dAngVel_TB, 1, 4), 'AbsTol', 1e-14);
            self.verifyEqual(strHistory.dTargetSpinAxis_TB, dAngVel_TB / norm(dAngVel_TB), 'AbsTol', 1e-13);
            self.verifyEqual(strHistory.enumTargetAngularVelocityRegime, ...
                EnumTargetAngularVelocityRegime.CONSTANT_INERTIAL);
        end

        function testSourceRatesFollowAttitude(self)
            % The target turns by 90 deg about Z at each time. Rates may come in either frame.
            [objConfig, dTimegrid, dDCM_INfromTB] = BuildSourceCase_();
            dAngVel_TB = [0.01, 0.012, 0.009; 0.02, 0.018, 0.022; -0.03, -0.028, -0.031];
            dAngVel_IN = [0.01, -0.018, -0.009; 0.02, 0.012, -0.022; -0.03, -0.028, -0.031];
            cellRates = {{'dTargetAngVel_TB', dAngVel_TB}, {'dTargetAngVel_IN', dAngVel_IN}, ...
                         {'dTargetAngVel_TB', dAngVel_TB, 'dTargetAngVel_IN', dAngVel_IN}};
            for cellRate = cellRates
                strHistory = BuildTargetRotationalStateHistory(objConfig, dTimegrid, ...
                    struct('dDCM_INfromTB', dDCM_INfromTB, cellRate{1}{:}));
                self.verifyEqual(strHistory.dDCM_INfromTB, dDCM_INfromTB, 'AbsTol', 1e-15);
                self.verifyEqual(strHistory.dTargetAngVel_IN, dAngVel_IN, 'AbsTol', 1e-15);
                self.verifyEqual(strHistory.dTargetAngVel_TB, dAngVel_TB, 'AbsTol', 1e-15);
                self.verifyEqual(strHistory.enumTargetAngularVelocityRegime, ...
                    EnumTargetAngularVelocityRegime.TIME_VARYING);
            end
        end

        function testSourceRateRegimeAndSpinAxis(self)
            % A rate that is constant in the inertial frame differs in the body frame.
            [objConfig, dTimegrid, dDCM_INfromTB] = BuildSourceCase_();
            strSource = struct('dDCM_INfromTB', dDCM_INfromTB);
            strHistory = BuildTargetRotationalStateHistory(objConfig, dTimegrid, strSource);
            self.verifyEqual(strHistory.enumTargetAngularVelocityRegime, EnumTargetAngularVelocityRegime.UNAVAILABLE);

            strSource.dTargetAngVel_IN = repmat([0.01; -0.02; 0.03], 1, 3);
            strSource.dTargetSpinAxis_TB = [0.0; 0.6; 0.8];
            strSource.charTargetSpinAxisSource = "SOURCE_DECLARED";
            strHistory = BuildTargetRotationalStateHistory(objConfig, dTimegrid, strSource);
            self.verifyEqual(strHistory.enumTargetAngularVelocityRegime, ...
                EnumTargetAngularVelocityRegime.CONSTANT_INERTIAL);
            self.verifyEqual(strHistory.dTargetSpinAxis_TB, [0.0; 0.6; 0.8]);
            self.verifyEqual(strHistory.charTargetSpinAxisSource, "SOURCE_DECLARED");
        end

        function testInvalidSourceHistoryIsRejected(self)
            [objConfig, dTimegrid, dDCM_INfromTB] = BuildSourceCase_();
            dAngVel_IN = [0.01, 0.02, 0.03; 0.0, 0.0, 0.0; 0.05, 0.06, 0.07];
            strValid = struct('dDCM_INfromTB', dDCM_INfromTB, 'dTargetAngVel_IN', dAngVel_IN);
            strAxis = strValid;
            strAxis.dTargetSpinAxis_TB = [0.0; 0.0; 1.0];
            strAxis.charTargetSpinAxisSource = "SOURCE_DECLARED";
            cellCases = { ...
                'MissingSourceAttitude', rmfield(strValid, 'dDCM_INfromTB'); ...
                'InvalidDcmHistory', setfield(strValid, 'dDCM_INfromTB', dDCM_INfromTB(:, :, 1:2)); ...
                'InvalidDcmHistory', setfield(strValid, 'dDCM_INfromTB', -dDCM_INfromTB); ...
                'InvalidAngularVelocity', setfield(strValid, 'dTargetAngVel_IN', dAngVel_IN(:, 1:2)); ...
                'InconsistentAngularVelocity', setfield(strValid, 'dTargetAngVel_TB', dAngVel_IN); ...
                'UnsupportedNominalAngularVelocityField', setfield(strValid, 'dNominalAngVel_IN', zeros(3, 1)); ...
                'IncompleteSpinAxisMetadata', rmfield(strAxis, 'charTargetSpinAxisSource'); ...
                'InvalidSpinAxisMetadata', setfield(strAxis, 'dTargetSpinAxis_TB', [0.0; 0.0; 2.0]); ...
                'InvalidSpinAxisMetadata', setfield(strAxis, 'charTargetSpinAxisSource', 42); ...
                'InvalidSpinAxisMetadata', setfield(strAxis, 'charTargetSpinAxisSource', "   ")}; %#ok<SFLD>
            for ui32Case = uint32(1):uint32(size(cellCases, 1))
                self.verifyError( ...
                    @() BuildTargetRotationalStateHistory(objConfig, dTimegrid, cellCases{ui32Case, 2}), ...
                    ['BuildTargetRotationalStateHistory:', cellCases{ui32Case, 1}]);
            end
            self.verifyError(@() BuildTargetRotationalStateHistory(objConfig, [0, 1, 1], strValid), ...
                'BuildTargetRotationalStateHistory:InvalidTimegrid');
        end

        function testMomentumAndEnergyAreConserved(self)
            % Use a full inertia tensor, a rotated start and output times between the integration steps.
            strConfig = BuildTorqueFreeConfig_();
            strConfig.inertia_tensor_TB_kg_m2 = [2.1, 0.08, -0.03; 0.08, 2.7, 0.05; -0.03, 0.05, 3.4];
            strConfig.initial_quaternion_INfromTB = DCM2quatSeq(expm(Skew_([0.29; -0.17; 0.23])), false).';
            dTimegrid = 500.0 + [0, 0.17, 0.53, 1.2, 5.111, 20.0];
            strHistory = BuildTargetRotationalStateHistory( ...
                STargetRotationalStateConfig.FromConfigStruct(strConfig), dTimegrid);
            dMomentum_TB = strConfig.inertia_tensor_TB_kg_m2 * strHistory.dTargetAngVel_TB;
            dEnergy = 0.5 * sum(strHistory.dTargetAngVel_TB .* dMomentum_TB);
            dMomentum_IN = squeeze(pagemtimes(strHistory.dDCM_INfromTB, reshape(dMomentum_TB, 3, 1, 6)));
            dAngVel_IN = squeeze(pagemtimes(strHistory.dDCM_INfromTB, reshape(strHistory.dTargetAngVel_TB, 3, 1, 6)));
            self.verifyEqual(dEnergy, repmat(dEnergy(1), 1, 6), 'AbsTol', 1e-11);
            self.verifyEqual(dMomentum_IN, repmat(dMomentum_IN(:, 1), 1, 6), 'AbsTol', 1e-10);
            self.verifyEqual(strHistory.dTargetAngVel_IN, dAngVel_IN, 'AbsTol', 1e-14);
            self.verifyGreaterThan(norm(dMomentum_TB(:, end) - dMomentum_TB(:, 1)), 0.01);
            self.verifyEqual(strHistory.enumTargetAngularVelocityRegime, EnumTargetAngularVelocityRegime.TIME_VARYING);
        end

        function testAxisymmetricClosedForm(self)
            % With moments I1 = I2 = 2 and I3 = 3, the body rate turns about the symmetry axis with
            % (I3 - I1) / I1 * 0.2 = 0.1 rad/s. The symmetry axis turns about the angular momentum H with |H| / I1.
            strConfig = BuildTorqueFreeConfig_();
            dInertia = diag([2.0, 2.0, 3.0]);
            dInitialDCM_INfromTB = expm(Skew_([0.37; -0.24; 0.19]));
            dInitialAngVel_TB = [0.05; -0.03; 0.2];
            strConfig.initial_quaternion_INfromTB = DCM2quatSeq(dInitialDCM_INfromTB, false).';
            strConfig.initial_angular_velocity_TB_rad_s = dInitialAngVel_TB.';
            strConfig.inertia_tensor_TB_kg_m2 = dInertia;
            dTimegrid = [0.0, 0.137, 5.555, 47.3, 120.0, 200.0];  % Not multiples of the integration step
            strHistory = BuildTargetRotationalStateHistory( ...
                STargetRotationalStateConfig.FromConfigStruct(strConfig), dTimegrid);

            dPrecession_IN = dInitialDCM_INfromTB * dInertia * dInitialAngVel_TB / 2.0;
            for ui32Time = uint32(1):uint32(numel(dTimegrid))
                dBodyRotation = expm(Skew_([0.0; 0.0; 0.1 * dTimegrid(ui32Time)]));
                dExpectedDCM = expm(Skew_(dTimegrid(ui32Time) * dPrecession_IN)) * ...
                    dInitialDCM_INfromTB * dBodyRotation.';
                self.verifyEqual(strHistory.dTargetAngVel_TB(:, ui32Time), dBodyRotation * dInitialAngVel_TB, ...
                    'AbsTol', 1e-9);
                self.verifyEqual(strHistory.dDCM_INfromTB(:, :, ui32Time), dExpectedDCM, 'AbsTol', 1e-9);
            end
        end

        function testTriaxialRateMatchesJacobiEllipticSolution(self)
            % Three different moments. The rate follows cn, sn and dn over more than three full periods.
            % Reference: Landau and Lifshitz, Mechanics, section 37.
            dMoments = [1.8; 2.3; 3.1];
            dInitialAngVel_TB = [0.1; 0.0; 0.25];
            strConfig = BuildTorqueFreeConfig_();
            strConfig.initial_angular_velocity_TB_rad_s = dInitialAngVel_TB.';
            strConfig.inertia_tensor_TB_kg_m2 = diag(dMoments);
            dTimegrid = 0.0:2.0:200.0;
            strHistory = BuildTargetRotationalStateHistory( ...
                STargetRotationalStateConfig.FromConfigStruct(strConfig), dTimegrid);

            dTwiceEnergy = sum(dMoments .* dInitialAngVel_TB.^2);
            dMomentumSq = sum((dMoments .* dInitialAngVel_TB).^2);
            dLowTerm = dTwiceEnergy * dMoments(3) - dMomentumSq;
            dHighTerm = dMomentumSq - dTwiceEnergy * dMoments(1);
            dTimeScale = sqrt((dMoments(3) - dMoments(2)) * dHighTerm / prod(dMoments));
            dParameter = (dMoments(2) - dMoments(1)) * dLowTerm / ((dMoments(3) - dMoments(2)) * dHighTerm);
            [dSn, dCn, dDn] = ellipj(dTimeScale * dTimegrid, dParameter);
            dExpected = [sqrt(dLowTerm / (dMoments(1) * (dMoments(3) - dMoments(1)))) * dCn; ...
                         sqrt(dLowTerm / (dMoments(2) * (dMoments(3) - dMoments(2)))) * dSn; ...
                         sqrt(dHighTerm / (dMoments(3) * (dMoments(3) - dMoments(1)))) * dDn];
            self.verifyGreaterThan(dTimeScale * dTimegrid(end), 12.0 * ellipke(dParameter));
            self.verifyEqual(strHistory.dTargetAngVel_TB, dExpected, 'AbsTol', 1e-9);
        end

        function testPerturbationChangesInitialState(self)
            % The attitude error is an inertial rotation. The rate error uses the frame of the model.
            strRealization = BuildRealization_();
            strConfig = BuildTorqueFreeConfig_();
            dInitialDCM_INfromTB = expm(Skew_([0.4; 0.5; -0.3]));
            strConfig.initial_quaternion_INfromTB = DCM2quatSeq(dInitialDCM_INfromTB, false).';
            objPerturbed = ApplyTargetRotationalStatePerturbation( ...
                STargetRotationalStateConfig.FromConfigStruct(strConfig), strRealization);
            self.verifyEqual(QuatSeq2DCM(objPerturbed.dInitialQuat_INfromTB, false), ...
                expm(Skew_([0.01; -0.02; 0.03])) * dInitialDCM_INfromTB, 'AbsTol', 1e-14);
            self.verifyEqual(objPerturbed.dInitialAngVel_TB, [0.111; -0.072; 0.243], 'AbsTol', 1e-15);
            self.verifyEqual(objPerturbed.dInertiaTensor_TB, PerturbInertiaTensor( ...
                diag([1.8, 2.3, 3.1]), strRealization.dInertiaChartError), 'AbsTol', 1e-14);

            strRealization.dInertiaChartError = zeros(6, 1);
            objPerturbed = ApplyTargetRotationalStatePerturbation( ...
                STargetRotationalStateConfig.FromConfigStruct(BuildConstantRateConfig_()), strRealization);
            self.verifyEqual(objPerturbed.dInitialAngVel_IN, [0.011; 0.018; 0.033], 'AbsTol', 1e-15);
        end

        function testInvalidPerturbationIsRejected(self)
            strRealization = BuildRealization_();
            objConfig = STargetRotationalStateConfig.FromConfigStruct(BuildTorqueFreeConfig_());
            objSource = STargetRotationalStateConfig.FromConfigStruct( ...
                struct('source', 'spice', 'dynamics_model', 'source_provided'));
            cellCases = { ...
                'STargetRotationalStateConfig:InvalidPerturbationProvenance', objConfig, ...
                    setfield(strRealization, 'bApplied', false); ...
                'STargetRotationalStateConfig:InvalidPerturbationProvenance', objConfig, ...
                    setfield(strRealization, 'ui32Seed', uint32(0)); ...
                'PerturbInertiaTensor:ChartOutOfRange', objConfig, ...
                    setfield(strRealization, 'dInertiaChartError', [1000; zeros(5, 1)]); ...
                'ApplyTargetRotationalStatePerturbation:UnsupportedSource', objSource, strRealization}; %#ok<SFLD>
            for ui32Case = uint32(1):uint32(4)
                self.verifyError(@() ApplyTargetRotationalStatePerturbation( ...
                    cellCases{ui32Case, 2}, cellCases{ui32Case, 3}), cellCases{ui32Case, 1});
            end
        end

        function testInvalidPropagationInputIsRejected(self)
            fcnPropagate = @(dTimegrid, dQuaternion, dInertia, dStep) PropagateTorqueFreeBodyHistory( ...
                dTimegrid, dQuaternion, [0.1; -0.2; 0.3], dInertia, dStep);
            dQuaternion = [1; 0; 0; 0];
            dInertia = diag([1.8, 2.3, 3.1]);
            self.verifyError(@() fcnPropagate([0, 1, 1], dQuaternion, dInertia, 0.1), ...
                'PropagateTorqueFreeBodyHistory:InvalidTimegrid');
            self.verifyError(@() fcnPropagate([0, 1], zeros(4, 1), dInertia, 0.1), ...
                'PropagateTorqueFreeBodyHistory:InvalidQuaternion');
            self.verifyError(@() fcnPropagate([0, 1], dQuaternion, diag([1, 1, 3]), 0.1), ...
                'ValidatePhysicalInertia:InvalidInertiaTensor');
            self.verifyError(@() fcnPropagate([0, 1], dQuaternion, dInertia, 1e-12), ...
                'PropagateTorqueFreeBodyHistory:TooManyInternalSteps');
        end

        function testMexBackendDoesNotFallBack(self)
            % A file in place of the output folder makes the build fail. The call must not use MATLAB code.
            objFolder = self.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            charBlockedRoot = fullfile(objFolder.Folder, 'blocked');
            writelines("not a folder", charBlockedRoot);
            objConfig = STargetRotationalStateConfig.FromConfigStruct(BuildTorqueFreeConfig_());
            fcnBuild = @(objSelected, charRoot) BuildTargetRotationalStateHistory(objSelected, [0, 0.2], struct(), ...
                'enumBackend', EnumTargetRotationalStateBackend.MEX, ...
                'charMexOutputRoot', charRoot);
            self.verifyError(@() fcnBuild(objConfig, charBlockedRoot), 'RunTorqueFreeBodyHistory:MexBuildFailed');

            % The constant-rate model has no compiled version.
            objConstantRate = STargetRotationalStateConfig.FromConfigStruct(BuildConstantRateConfig_());
            self.verifyError(@() fcnBuild(objConstantRate, objFolder.Folder), ...
                'BuildTargetRotationalStateHistory:BackendUnsupportedForModel');
        end
    end
end

function strConfig = BuildTorqueFreeConfig_()
% Return a generated torque-free configuration with three different principal moments.
arguments (Output)
    strConfig (1, 1) struct
end

strConfig = struct('source', 'generated', ...
                   'dynamics_model', 'rigid_body_torque_free', ...
                   'initial_quaternion_INfromTB', [1.0, 0.0, 0.0, 0.0], ...
                   'initial_angular_velocity_TB_rad_s', [0.11, -0.07, 0.24], ...
                   'inertia_tensor_TB_kg_m2', diag([1.8, 2.3, 3.1]), ...
                   'max_integration_step_s', 0.01);
end

function strConfig = BuildConstantRateConfig_()
% Return a generated configuration with a constant inertial rate.
arguments (Output)
    strConfig (1, 1) struct
end

strConfig = struct('source', 'generated', ...
                   'dynamics_model', 'kinematic_constant_inertial_rate', ...
                   'initial_quaternion_INfromTB', [1.0, 0.0, 0.0, 0.0], ...
                   'initial_angular_velocity_IN_rad_s', [0.01, 0.02, 0.03]);
end

function [objConfig, dTimegrid, dDCM_INfromTB] = BuildSourceCase_()
% Return a source-provided configuration and a target that turns by 90 deg about Z at each time.
arguments (Output)
    objConfig     (1, 1) STargetRotationalStateConfig
    dTimegrid     (1, 3) double
    dDCM_INfromTB (3, 3, 3) double
end

objConfig = STargetRotationalStateConfig.FromConfigStruct( ...
    struct('source', 'dataset', 'dynamics_model', 'source_provided'));
dTimegrid = [0.0, 4.0, 11.0];
dQuarterTurn = [0, -1, 0; 1, 0, 0; 0, 0, 1];
dDCM_INfromTB = cat(3, eye(3), dQuarterTurn, dQuarterTurn^2);
end

function strRealization = BuildRealization_()
% Return one sampled perturbation of attitude, rate and inertia.
arguments (Output)
    strRealization (1, 1) struct
end

strRealization = struct('bApplied', true, ...
                        'ui32Seed', uint32(1234), ...
                        'dInitialAttitudeTangent_IN', [0.01; -0.02; 0.03], ...
                        'dAngularVelocityError', [1e-3; -2e-3; 3e-3], ...
                        'dInertiaChartError', [0.01; -0.015; 0.02; -0.02; 0.01; 0.015], ...
                        'strSamplingProvenance', struct());
end

function dSkew = Skew_(dVector)
% Return the cross-product matrix.
arguments (Input)
    dVector (3, 1) double
end

arguments (Output)
    dSkew (3, 3) double
end

dSkew = [0, -dVector(3), dVector(2); dVector(3), 0, -dVector(1); -dVector(2), dVector(1), 0];
end
