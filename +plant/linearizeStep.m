function [A, B, costStateGradient, costInputGradient] = linearizeStep( ...
        state, inputPower_W, local, cfg)
%LINEARIZESTEP Local finite-difference Jacobians of the exact discrete step.
%
% These are only local derivatives of a three-state update. The adjoint then
% obtains the entire lap-wide command gradient in one reverse sweep.

    numberOfStates = numel(state);
    A = zeros(numberOfStates);
    costStateGradient = zeros(numberOfStates, 1);
    relativeStep = cfg.simulation.fdRelativeStep;

    for stateIndex = 1:numberOfStates
        perturbation = relativeStep * max(abs(state(stateIndex)), ...
            cfg.simulation.fdStateScale(stateIndex));
        plusState = state;
        minusState = state;
        plusState(stateIndex) = plusState(stateIndex) + perturbation;
        minusState(stateIndex) = minusState(stateIndex) - perturbation;

        [plusNext, plusCost] = plant.step( ...
            plusState, inputPower_W, local, cfg);
        [minusNext, minusCost] = plant.step( ...
            minusState, inputPower_W, local, cfg);
        A(:, stateIndex) = (plusNext - minusNext) ./ (2 * perturbation);
        costStateGradient(stateIndex) = ...
            (plusCost - minusCost) ./ (2 * perturbation);
    end

    inputPerturbation = relativeStep * max(abs(inputPower_W), ...
        cfg.simulation.fdInputScale_W);
    [plusNext, plusCost] = plant.step( ...
        state, inputPower_W + inputPerturbation, local, cfg);
    [minusNext, minusCost] = plant.step( ...
        state, inputPower_W - inputPerturbation, local, cfg);
    B = (plusNext - minusNext) ./ (2 * inputPerturbation);
    costInputGradient = ...
        (plusCost - minusCost) ./ (2 * inputPerturbation);
end
