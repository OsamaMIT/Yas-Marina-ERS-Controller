function [power, result] = refineCyclicSchedule(targetPower, controlS, ...
        reference, track, cfg)
%REFINECYCLICSCHEDULE Correct linearized planning against the nonlinear lap.

    correction = 0;
    power = strategy.projectSchedule(targetPower, controlS, reference, ...
        track, cfg, [], correction);
    result = plant.simulateLap(power, controlS, track, cfg, false);

    for pass = 1:cfg.optimization.cyclicCorrectionPasses
        if abs(result.terminalEnergyError_J) <= ...
                0.25 * cfg.ers.terminalTolerance_J
            break;
        end
        correction = result.terminalEnergyError_J;
        power = strategy.projectSchedule(power, controlS, result, ...
            track, cfg, [], correction);
        result = plant.simulateLap(power, controlS, track, cfg, false);
    end
end
