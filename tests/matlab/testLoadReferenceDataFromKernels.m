classdef testLoadReferenceDataFromKernels < matlab.unittest.TestCase
    %% DESCRIPTION
    % Check LoadReferenceDataFromKernels on synthetic SPICE kernels written by the test. A spacecraft
    % (-100001) moves at constant velocity about Eros. Eros and the Earth are fixed relative to the Sun.
    % Eros turns about the J2000 +Z axis at 0.09 deg/s, so that its angle is 90 deg at 1000 s and
    % 180 deg at 2000 s. All expected values follow from these numbers.
    % MICE is required. No kernel file is needed.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Replace the script on external kernels with synthetic
    %                                                 kernels and checks.
    % -------------------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % LoadReferenceDataFromKernels, MICE.
    % -------------------------------------------------------------------------------------------------------------

    properties (Constant)
        dSunPosition_km = [-2e8; -1e7; 0]   % from Eros
        dEarthPosition_km = [-2e8; 1.4e8; 0]  % from Eros
        dVelocitySC_kmps = [1e-3; 2e-3; 0]  % relative to Eros
    end

    properties
        charFolder (1,:) char
    end

    methods (TestClassSetup)
        function writeKernel(self)
            self.assumeNotEmpty(which('cspice_spkw09'), 'Needs the MICE toolbox on the path.');
            objFixture = self.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            self.charFolder = objFixture.Folder;

            % Each segment holds the states of one body relative to its centre at the two end epochs
            dEpochs = [1000; 2000];
            dStartSC_km = [5; 0; 0];
            dStatesSC = [dStartSC_km, dStartSC_km + 1000 * self.dVelocitySC_kmps; ...
                         self.dVelocitySC_kmps, self.dVelocitySC_kmps];
            dStatesEros = repmat([-self.dSunPosition_km; zeros(3, 1)], 1, 2);
            dStatesEarth = repmat([self.dEarthPosition_km - self.dSunPosition_km; zeros(3, 1)], 1, 2);

            i32Handle = cspice_spkopn(fullfile(self.charFolder, 'synthetic.bsp'), 'test', int32(0));
            cspice_spkw09(i32Handle, int32(-100001), int32(2000433), 'J2000', 1000, 2000, 'sc', ...
                int32(1), dStatesSC, dEpochs);
            cspice_spkw09(i32Handle, int32(2000433), int32(10), 'J2000', 1000, 2000, 'eros', ...
                int32(1), dStatesEros, dEpochs);
            cspice_spkw09(i32Handle, int32(399), int32(10), 'J2000', 1000, 2000, 'earth', ...
                int32(1), dStatesEarth, dEpochs);
            cspice_spkcls(i32Handle);
        end
    end

    methods (TestMethodSetup)
        function loadPool(self)
            self.addTeardown(@cspice_kclear);
            cspice_kclear();

            % Rotation of Eros: pole along J2000 +Z, prime meridian on +X at the epoch, 0.09 deg/s
            cspice_pdpool('BODY2000433_POLE_RA', [270; 0; 0]);
            cspice_pdpool('BODY2000433_POLE_DEC', [90; 0; 0]);
            cspice_pdpool('BODY2000433_PM', [0; 0.09 * 86400; 0]);

            % Time constants of the public NAIF leap second kernel, which cspice_unitim reads
            cspice_pdpool('DELTET/DELTA_T_A', 32.184);
            cspice_pdpool('DELTET/K', 1.657e-3);
            cspice_pdpool('DELTET/EB', 1.671e-2);
            cspice_pdpool('DELTET/M', [6.239996; 1.99096871e-7]);
        end
    end

    methods (Test)
        function relativeGridStartsAtTheKernel(self)
            [objData, dStateSC_TB, dSunPosition_TB] = self.loadSynthetic([0, 500, 1000], ...
                bUseKernelInitialTimestamp=true);

            self.verifyEqual(objData.dTimestamps, [1000, 1500, 2000], 'AbsTol', 1e-6);
            self.verifyEqual(objData.dRelativeTimestamps, [0, 500, 1000]);
            self.verifyEqual(objData.dPosSC_W, [5, 5.5, 6; 0, 1, 2; 0, 0, 0], 'AbsTol', 1e-9);
            self.verifyEqual(objData.dVelSC_W, repmat(self.dVelocitySC_kmps, 1, 3), 'AbsTol', 1e-12);
            self.verifyEqual(objData.dTargetPosition_W, zeros(3, 3));
            self.verifyEqual(objData.dSunPosition_W, repmat(self.dSunPosition_km, 1, 3), 'RelTol', 1e-12);
            self.verifyEqual(objData.dEarthPosition_W, repmat(self.dEarthPosition_km, 1, 3), 'RelTol', 1e-12);

            % The body axes at 90 and 180 deg: +X of the body is +Y, then -X of the world
            self.verifyEqual(objData.dDCM_TBfromW(:, :, 1), [0, 1, 0; -1, 0, 0; 0, 0, 1], 'AbsTol', 1e-9);
            self.verifyEqual(objData.dDCM_TBfromW(:, :, 3), diag([-1, -1, 1]), 'AbsTol', 1e-9);

            % In the turning frame the spacecraft at 5 km also moves at 5 km * pi/2000 rad/s
            self.verifyEqual(dStateSC_TB(:, 1), [0; -5; 0; 2e-3 - pi/400; -1e-3; 0], 'AbsTol', 1e-9);
            self.verifyEqual(dSunPosition_TB(:, 1), [-1e7; 2e8; 0], 'AbsTol', 1);
        end

        function absoluteGridAndMetres(self)
            objData = self.loadSynthetic([1200, 1700], bIsTimeGridRelative=false, charOutputLengthUnits="m");

            self.verifyEqual(objData.dTimestamps, [1200, 1700]);
            self.verifyEqual(objData.dRelativeTimestamps, [0, 500]);
            self.verifyEqual(objData.dPosSC_W, [5200, 5700; 400, 1400; 0, 0], 'AbsTol', 1e-6);
            self.verifyEqual(objData.dVelSC_W, repmat([1; 2; 0], 1, 2), 'AbsTol', 1e-9);
            self.verifyEqual(objData.dSunPosition_W(:, 1), 1000 * self.dSunPosition_km, 'RelTol', 1e-12);
            self.verifyEqual(string(objData.charLengthUnits), "m");
        end

        function additionalBodyWithAttitude(self)
            objData = self.loadSynthetic([1000, 2000], bIsTimeGridRelative=false, ...
                cellAdditionalTargetsID={"EARTH"}, cellAdditionalTargetFrames={"IAU_EROS"}, ...
                bAdditionalBodiesRequireAttitude=true);

            self.verifyEqual(string(objData.cellAdditionalBodiesTags), "EARTH");
            self.verifyEqual(objData.cellAdditionalBodiesPos_W{1}, repmat(self.dEarthPosition_km, 1, 2), ...
                'RelTol', 1e-12);
            self.verifyEqual(objData.cellAdditionalBodiesDCM_TBfromW{1}(:, :, 2), diag([-1, -1, 1]), ...
                'AbsTol', 1e-9);
        end
    end

    methods (Access = private)
        function [objData, dStateSC_TB, dSunPosition_TB] = loadSynthetic(self, dTimegrid, varargin)
            [objData, dStateSC_TB, dSunPosition_TB] = LoadReferenceDataFromKernels(int32(-100001), ...
                "synthetic", dTimegrid, "J2000", "EROS", "IAU_EROS", ...
                "charTrajKernelFolderPath", self.charFolder, "bLoadManoeuvres", false, varargin{:});
        end
    end
end
