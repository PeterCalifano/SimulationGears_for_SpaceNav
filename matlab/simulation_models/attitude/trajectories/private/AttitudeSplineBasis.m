function dBasis = AttitudeSplineBasis(dKnots, dSpan, dParam, dDegree) %#codegen
%% SIGNATURE
% dBasis = AttitudeSplineBasis(dKnots, dSpan, dParam, dDegree)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Evaluate the nonzero B-spline basis functions of one knot span by the Cox-de Boor recurrence
% (Piegl and Tiller, The NURBS Book (1997), Algorithm A2.2, doi:10.1007/978-3-642-59223-2).
% Degrees one and two below the original give the derivative spline weights on the same span.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% dKnots    [1, M] clamped knot vector with simple interior knots.
% dSpan     Knot span index, with dKnots(dSpan) <= dParam < dKnots(dSpan+1); the last span
%           also accepts dParam equal to its right knot.
% dParam    Query parameter, in the units of dKnots.
% dDegree   Basis degree, 1 to 5.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% dBasis    [6, 1] weights of control points dSpan-dDegree:dSpan, zero-padded after dDegree+1.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 13-12-2026  Pietro Califano, Codex GPT-6  Share local weights between fitting and evaluation.
% 13-12-2026  Pietro Califano, Claude Opus 5.5  Readability pass.
% 13-12-2026  Codex, GPT-6  Evaluate local quintic spans.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% [-]
% -------------------------------------------------------------------------------------------------------------

arguments (Input)
    dKnots  (1,:) double
    dSpan   (1,1) double
    dParam  (1,1) double
    dDegree (1,1) double
end

arguments (Output)
    dBasis (6,1) double
end

%% Function code

% Raise the degree one step at a time, starting from the degree-0 weight 1. dLeft and dRight
% hold the distances from dParam to the knots on each side; dSaved carries the partial sum to
% the next weight. Names follow Algorithm A2.2.
dBasis = [1; 0; 0; 0; 0; 0];
dLeft = zeros(5, 1);
dRight = zeros(5, 1);

for dOrder = 1:dDegree
    dLeft(dOrder) = dParam - dKnots(dSpan+1-dOrder);
    dRight(dOrder) = dKnots(dSpan+dOrder) - dParam;
    dSaved = 0;

    for dIndex = 1:dOrder
        dKnotIndex = dOrder+1-dIndex;
        dWeight = dBasis(dIndex)/(dRight(dIndex) + dLeft(dKnotIndex));
        dBasis(dIndex) = dSaved + dRight(dIndex)*dWeight;
        dSaved = dLeft(dKnotIndex)*dWeight;
    end
    dBasis(dOrder+1) = dSaved;
end
end
