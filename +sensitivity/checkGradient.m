function report = checkGradient(power, controlS, resultWithCache, track, cfg)
%CHECKGRADIENT Compare adjoint entries with independent full-lap differences.
%
% Points near braking, saturation and command clipping are excluded because
% the hard-constrained plant is nondifferentiable at active-set switches.

    [gradientPlant, ~] = sensitivity.discreteAdjoint(resultWithCache.cache);
    gradientControl = resultWithCache.cache.interpolation' * gradientPlant;
    actual = interp1(track.s_m, resultWithCache.actualPower_W, ...
        controlS, 'linear');
    cap = interp1(track.s_m, resultWithCache.physicalPowerCap_W, ...
        controlS, 'linear');
    corner = interp1(track.s_m, double(track.cornerZone), ...
        controlS, 'nearest') > 0.5;

    margin = cfg.validation.activeSetPowerMargin_W;
    candidates = find(~corner & power > 10e3 & power < cap - margin & ...
        abs(power - actual) < 5e3);
    candidates = candidates(candidates > 2 & ...
        candidates < numel(power) - 1);
    if isempty(candidates)
        warning('ERS:GradientCheckSkipped', ...
            'Gradient check skipped: no smooth nonsaturated knot exists.');
        report = table();
        return;
    end

    count = min(cfg.validation.gradientPoints, numel(candidates));
    selection = unique(round(linspace(1, numel(candidates), count)));
    indices = candidates(selection);
    perturbation = cfg.validation.gradientPerturbation_W;
    finiteDifference = zeros(numel(indices), 1);
    adjointValue = gradientControl(indices);
    relativeError = zeros(numel(indices), 1);

    for j = 1:numel(indices)
        index = indices(j);
        plusPower = power;
        minusPower = power;
        plusPower(index) = plusPower(index) + perturbation;
        minusPower(index) = minusPower(index) - perturbation;
        plusResult = plant.simulateLap(plusPower, controlS, track, cfg, false);
        minusResult = plant.simulateLap(minusPower, controlS, track, cfg, false);
        finiteDifference(j) = ...
            (plusResult.lapTime_s - minusResult.lapTime_s) / ...
            (2 * perturbation);
        relativeError(j) = abs(adjointValue(j) - finiteDifference(j)) / ...
            max([1e-12, abs(adjointValue(j)), abs(finiteDifference(j))]);
    end

    report = table(controlS(indices), adjointValue, finiteDifference, ...
        relativeError, 'VariableNames', {'Distance_m', 'Adjoint_sPerW', ...
        'FiniteDifference_sPerW', 'RelativeError'});
    fprintf('Adjoint check: median relative error %.3e across %d smooth knots\n', ...
        median(relativeError), numel(indices));
    if median(relativeError) > cfg.validation.gradientRelativeTolerance
        warning('ERS:GradientCheck', [ ...
            'Median adjoint check error is above tolerance. Inspect the ', ...
            'reported knots for a nearby active-set change.']);
    end
end
