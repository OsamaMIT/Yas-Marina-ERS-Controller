function [optimalPower, history, finalGradient, gradientCheck] = optimizeAdjoint( ...
        initialPower, controlS, track, cfg)
%OPTIMIZEADJOINT Sequential QP refinement using a discrete lap adjoint.

    scale = cfg.control.powerScale_W;
    currentPower = initialPower;
    maximumIterations = cfg.optimization.maximumIterations;
    history.iteration = zeros(maximumIterations + 1, 1);
    history.lapTime_s = nan(maximumIterations + 1, 1);
    history.terminalEnergyError_J = nan(maximumIterations + 1, 1);
    history.acceptedStep = nan(maximumIterations + 1, 1);

    current = plant.simulateLap(currentPower, controlS, track, cfg, true);
    history.lapTime_s(1) = current.lapTime_s;
    history.terminalEnergyError_J(1) = current.terminalEnergyError_J;
    history.acceptedStep(1) = 0;

    fprintf('\nAdjoint optimization\n');
    fprintf('iter       lap time (s)       improvement (ms)       step\n');
    fprintf('%4d       %12.6f       %16s       %4.2f\n', ...
        0, current.lapTime_s, '-', 0);
    acceptedCount = 0;

    for iteration = 1:maximumIterations
        [gradientPlant, ~] = sensitivity.discreteAdjoint(current.cache);
        gradientControl_W = current.cache.interpolation' * gradientPlant;
        gradientControl_z = scale .* gradientControl_W;
        problem = strategy.buildConstraints(controlS, current, track, cfg, ...
            current.terminalEnergyError_J);
        n = numel(controlS);
        D = util.differenceMatrix(n);
        zCurrent = currentPower ./ scale;

        mu = cfg.optimization.trustCurvature;
        H = mu .* speye(n) + 2 .* ...
            cfg.optimization.smoothnessWeight .* (D' * D);
        H = 0.5 .* (H + H');
        f = gradientControl_z - mu .* zCurrent;
        radius = cfg.optimization.trustRegionFraction;
        lowerBound = max(problem.lowerBound, zCurrent - radius);
        upperBound = min(problem.upperBound, zCurrent + radius);
        inconsistent = lowerBound > upperBound;
        lowerBound(inconsistent) = upperBound(inconsistent);

        options = optimoptions('quadprog', 'Display', ...
            cfg.optimization.display, 'Algorithm', 'interior-point-convex');
        [zProposal, ~, exitFlag] = quadprog(H, f, problem.A, problem.b, ...
            problem.Aeq, problem.beq, lowerBound, upperBound, ...
            zCurrent, options);
        if exitFlag <= 0
            warning('ERS:OptimizationQP', ...
                'Adjoint QP was infeasible at iteration %d.', iteration);
            break;
        end

        proposalPower = scale .* zProposal;
        accepted = false;
        acceptedAlpha = 0;
        previousTime = current.lapTime_s;
        for alpha = cfg.optimization.lineSearch
            candidatePower = currentPower + alpha .* ...
                (proposalPower - currentPower);
            candidate = plant.simulateLap( ...
                candidatePower, controlS, track, cfg, false);
            energyOkay = abs(candidate.terminalEnergyError_J) <= ...
                max(2 * cfg.ers.terminalTolerance_J, ...
                abs(current.terminalEnergyError_J) + 5e3);
            if candidate.lapTime_s < current.lapTime_s - ...
                    cfg.optimization.minimumImprovement_s && energyOkay
                currentPower = candidatePower;
                current = plant.simulateLap( ...
                    currentPower, controlS, track, cfg, true);
                accepted = true;
                acceptedAlpha = alpha;
                break;
            end
        end

        if ~accepted
            fprintf('%4d       %12.6f       %16s       %4.2f\n', ...
                iteration, current.lapTime_s, 'no accepted step', 0);
            break;
        end

        acceptedCount = acceptedCount + 1;
        history.iteration(acceptedCount + 1) = iteration;
        history.lapTime_s(acceptedCount + 1) = current.lapTime_s;
        history.terminalEnergyError_J(acceptedCount + 1) = ...
            current.terminalEnergyError_J;
        history.acceptedStep(acceptedCount + 1) = acceptedAlpha;
        improvement_ms = 1000 * (previousTime - current.lapTime_s);
        fprintf('%4d       %12.6f       %16.3f       %4.2f\n', ...
            iteration, current.lapTime_s, improvement_ms, acceptedAlpha);

        if previousTime - current.lapTime_s < ...
                5 * cfg.optimization.minimumImprovement_s
            break;
        end
    end

    used = 1:(acceptedCount + 1);
    fields = fieldnames(history);
    for k = 1:numel(fields)
        history.(fields{k}) = history.(fields{k})(used);
    end
    optimalPower = currentPower;
    [gradientPlant, ~] = sensitivity.discreteAdjoint(current.cache);
    finalGradient = [gradientPlant; gradientPlant(end)];
    gradientCheck = sensitivity.checkGradient( ...
        currentPower, controlS, current, track, cfg);
end
