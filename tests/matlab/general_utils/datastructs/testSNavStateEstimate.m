classdef testSNavStateEstimate < matlab.unittest.TestCase
    %% DESCRIPTION
    % Check the uncertainty contract of SNavStateEstimate: the layout and attitude convention that belong
    % together, the strict matrix checks, the conversion between the six stored forms and the frame change.
    % The frame change uses a rotation that permutes the axes, so the expected matrices are reorderings.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 11-08-2026  Pietro Califano, Codex     First navigation-state estimate contract tests.
    % 11-08-2026  Pietro Califano, Codex     Cover trusted and strict construction policies.
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Merge the rejection cases; check frame changes by axis
    %                                                 permutation; drop stored-value checks.
    % -------------------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % SNavStateEstimate, SNavState, uncertainty/layout/convention enums.
    % -------------------------------------------------------------------------------------------------------------

    properties (Constant, Access = private)
        % Rotation that takes the old axes 2, 3 and 1 as the new axes 1, 2 and 3
        dDCM_NewFromOld = [0, 1, 0; 0, 0, 1; 1, 0, 0]
    end

    methods (Test)
        function testLayoutConventionAndSizeMustAgree(self)
            % Six states have no attitude convention, nine states need one, and the matrix has that size.
            enumLayouts = [EnumNavStateUncertaintyLayout.POSITION_VELOCITY, ...
                           EnumNavStateUncertaintyLayout.POSITION_VELOCITY_ATTITUDE_ERROR];
            enumLeft = EnumAttitudeErrorConvention.LEFT_FRAME;
            enumNone = EnumAttitudeErrorConvention.NONE;
            cellCases = { ...
                6, enumLayouts(1), enumLeft, "SNavStateEstimate:InvalidAttitudeErrorConvention"; ...
                9, enumLayouts(2), enumNone, "SNavStateEstimate:InvalidAttitudeErrorConvention"; ...
                9, enumLayouts(1), enumNone, "SNavStateEstimate:InvalidMatrixSize"; ...
                6, enumLayouts(2), enumLeft, "SNavStateEstimate:InvalidMatrixSize"};

            for ui32Case = uint32(1):uint32(height(cellCases))
                self.verifyError(@() SNavStateEstimate(CreateNavState_(), eye(cellCases{ui32Case, 1}), ...
                    EnumStateUncertaintyRepresentation.COVARIANCE, cellCases{ui32Case, 2:3}), ...
                    cellCases{ui32Case, 4});
            end
        end

        function testStrictValidationRejectsInvalidMatrices(self)
            % Strict validation names what is wrong with each stored form.
            dNonFinite = diag([1, NaN, 1, 1, 1, 1]);
            dUpper = eye(6) + 0.2 * [zeros(6, 1), eye(6, 5)];
            dSingular = diag([1, 2, 3, 4, 5, 0]);
            dIndefinite = diag([1, 2, 3, 4, 5, -1]);
            cellCases = { ...
                dNonFinite, "COVARIANCE", "NonFiniteUncertaintyMatrix"; ...
                dNonFinite, "SQRT_INFORMATION_UPPER", "NonFiniteUncertaintyMatrix"; ...
                dUpper, "COVARIANCE", "AsymmetricUncertaintyMatrix"; ...
                dUpper, "INFORMATION", "AsymmetricUncertaintyMatrix"; ...
                dSingular, "COVARIANCE", "UncertaintyMatrixNotPositiveDefinite"; ...
                dIndefinite, "INFORMATION", "UncertaintyMatrixNotPositiveDefinite"; ...
                dUpper', "SQRT_COVARIANCE_UPPER", "UncertaintyFactorNotUpperTriangular"; ...
                dUpper, "SQRT_COVARIANCE_LOWER", "UncertaintyFactorNotLowerTriangular"; ...
                dUpper, "SQRT_INFORMATION_LOWER", "UncertaintyFactorNotLowerTriangular"; ...
                dSingular, "SQRT_COVARIANCE_UPPER", "UncertaintyFactorNonPositiveDiagonal"; ...
                dIndefinite, "SQRT_INFORMATION_LOWER", "UncertaintyFactorNonPositiveDiagonal"};

            for ui32Case = uint32(1):uint32(height(cellCases))
                self.verifyError(@() CreateSixStateEstimate_(cellCases{ui32Case, 1:2}, true), ...
                    "SNavStateEstimate:" + cellCases{ui32Case, 3}, cellCases{ui32Case, 2});
            end

            % Without strict validation the same matrix is stored unchecked
            objEstimate = CreateSixStateEstimate_(dSingular, "COVARIANCE", false);
            self.verifyEqual(objEstimate.dUncertaintyMatrix, dSingular);
        end

        function testAllFormsConvertToSameCovarianceAndInformation(self)
            % Every form uses its own factor orientation and gives the same covariance and information.
            [dCovariance, dInformation, charForms, cellMatrices] = CreateStoredForms_();
            for ui32Form = uint32(1):uint32(6)
                objEstimate = CreateSixStateEstimate_(cellMatrices{ui32Form}, charForms(ui32Form), true);
                self.verifyEqual(objEstimate.getCovariance(), dCovariance, 'AbsTol', 1e-12, charForms(ui32Form));
                self.verifyEqual(objEstimate.getInformation(), dInformation, 'AbsTol', 1e-12, charForms(ui32Form));
            end
        end

        function testIllConditionedInverseMatchesExactHilbertInverse(self)
            % The inverse of the 6x6 Hilbert matrix (condition 1.5e7) has known integer entries.
            dInverse = invhilb(6);
            dFromCovariance = CreateSixStateEstimate_(hilb(6), "COVARIANCE", true).getInformation();
            dFromInformation = CreateSixStateEstimate_(dInverse, "INFORMATION", true).getCovariance();
            self.verifyEqual(dFromCovariance, dInverse, 'RelTol', 5e-8);
            self.verifyEqual(dFromInformation, hilb(6), 'RelTol', 5e-8);
        end

        function testFrameChangeReordersEveryForm(self)
            % The new covariance is the old one with reordered axes, still stored in the declared form.
            [dCovariance, ~, charForms, cellMatrices] = CreateStoredForms_();
            dNewOrder = [2, 3, 1, 5, 6, 4];
            for ui32Form = uint32(1):uint32(6)
                objEstimate = CreateSixStateEstimate_(cellMatrices{ui32Form}, charForms(ui32Form), true);
                objChanged = objEstimate.changeReferenceFrame(self.dDCM_NewFromOld);

                self.verifyEqual(objChanged.getCovariance(), dCovariance(dNewOrder, dNewOrder), ...
                    'AbsTol', 1e-12, charForms(ui32Form));
                self.verifyEqual(string(objChanged.enumUncertaintyRepresentation), charForms(ui32Form));
                self.verifyWarningFree(@() CreateSixStateEstimate_(objChanged.dUncertaintyMatrix, ...
                    charForms(ui32Form), true));

                % The mean turns with it and keeps its epoch
                self.verifyEqual(objChanged.objNavState.dPosition_Frame, [-4; 2; 10]);
                self.verifyEqual(objChanged.objNavState.dVelocity_Frame, [-0.1; 0.05; 0.2]);
                self.verifyEqual(objChanged.objNavState.dTimestamp, 42.5);
            end
        end

        function testAttitudeConventionSelectsFrameJacobian(self)
            % An attitude error in the changed frame turns with it. One in the pose frame does not.
            dFactor = tril(0.1 * magic(9)) + 5 * eye(9);
            dCovariance = dFactor * dFactor';
            cellCases = {EnumAttitudeErrorConvention.LEFT_FRAME, [2, 3, 1, 5, 6, 4, 8, 9, 7]; ...
                         EnumAttitudeErrorConvention.RIGHT_POSE, [2, 3, 1, 5, 6, 4, 7, 8, 9]};
            for ui32Case = uint32(1):uint32(2)
                objEstimate = SNavStateEstimate(CreateNavState_(), dCovariance, ...
                    EnumStateUncertaintyRepresentation.COVARIANCE, ...
                    EnumNavStateUncertaintyLayout.POSITION_VELOCITY_ATTITUDE_ERROR, cellCases{ui32Case, 1}, true);
                objChanged = objEstimate.changeReferenceFrame(self.dDCM_NewFromOld);
                dNewOrder = cellCases{ui32Case, 2};
                self.verifyEqual(objChanged.getCovariance(), dCovariance(dNewOrder, dNewOrder), 'AbsTol', 1e-10);
            end
        end
    end
end

function objNavState = CreateNavState_()
% Build a state with a nonzero epoch and mean.
objNavState = SNavState(42.5, [10; -4; 2], [0.2; -0.1; 0.05], eye(3));
end

function objEstimate = CreateSixStateEstimate_(dMatrix, charForm, bStrictValidation)
% Build a position and velocity estimate from the matrix in the named stored form.
objEstimate = SNavStateEstimate(CreateNavState_(), dMatrix, EnumStateUncertaintyRepresentation.(charForm), ...
    EnumNavStateUncertaintyLayout.POSITION_VELOCITY, EnumAttitudeErrorConvention.NONE, bStrictValidation);
end

function [dCovariance, dInformation, charForms, cellMatrices] = CreateStoredForms_()
% Build one full covariance, its inverse and the matrices of the six stored forms.
dUpper = [2.0, 0.3, -0.2, 0.1, 0.0, 0.4; 0.0, 1.5, 0.1, -0.3, 0.2, 0.0; ...
          0.0, 0.0, 1.2, 0.0, 0.1, -0.2; 0.0, 0.0, 0.0, 0.8, 0.2, 0.1; ...
          0.0, 0.0, 0.0, 0.0, 0.6, -0.1; 0.0, 0.0, 0.0, 0.0, 0.0, 0.5];
dCovariance = dUpper' * dUpper;
dInformation = inv(dCovariance);
dInformation = 0.5 * (dInformation + dInformation');
charForms = ["COVARIANCE", "SQRT_COVARIANCE_UPPER", "SQRT_COVARIANCE_LOWER", ...
             "INFORMATION", "SQRT_INFORMATION_UPPER", "SQRT_INFORMATION_LOWER"];
cellMatrices = {dCovariance, dUpper, dUpper', dInformation, chol(dInformation), chol(dInformation, "lower")};
end
