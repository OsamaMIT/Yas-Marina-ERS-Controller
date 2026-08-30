function [gradientInput, costate] = discreteAdjoint(cache)
%DISCRETEADJOINT Reverse sweep for lap-time sensitivity at every metre.

    numberOfSteps = size(cache.B, 2);
    numberOfStates = size(cache.A, 1);
    costate = zeros(numberOfStates, numberOfSteps + 1);
    gradientInput = zeros(numberOfSteps, 1);

    for k = numberOfSteps:-1:1
        gradientInput(k) = cache.costInputGradient(k) + ...
            cache.B(:, k)' * costate(:, k+1);
        costate(:, k) = cache.costStateGradient(:, k) + ...
            cache.A(:, :, k)' * costate(:, k+1);
    end
end
