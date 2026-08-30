function problem = buildConstraints(controlS, reference, track, cfg, ...
        terminalCorrection_J)
%BUILDCONSTRAINTS Linearized energy, power and time-based ramp constraints.

    if nargin < 5, terminalCorrection_J = 0; end
    n = numel(controlS);
    nIntervals = n - 1;
    blockLength = diff(controlS);
    if max(abs(blockLength - blockLength(1))) > 1e-12
        error('ERS:ControlGrid', 'Control knots must be uniformly spaced.');
    end
    du = blockLength(1);
    scale = cfg.control.powerScale_W;

    speed = interp1(track.s_m, reference.speed_mps, controlS, 'linear');
    physicalCap = interp1(track.s_m, reference.physicalPowerCap_W, ...
        controlS, 'linear');
    upperPower = max(0, min(physicalCap, ...
        rules.legalDeployPower(speed, cfg)));
    upperPower([1, end]) = 0;
    lowerBound = zeros(n, 1);
    upperBound = util.clip(upperPower ./ scale, 0, 1);

    row = [(1:nIntervals)'; (1:nIntervals)'];
    column = [(1:nIntervals)'; (2:n)'];
    value = [0.5 .* du ./ speed(1:end-1); ...
        0.5 .* du ./ speed(2:end)];
    intervalEnergyMap = sparse(row, column, value, nIntervals, n);
    cumulativeDeploymentMap = tril(ones(nIntervals)) * intervalEnergyMap;

    stepsPerBlock = round(du / cfg.simulation.plantStep_m);
    if stepsPerBlock * nIntervals ~= numel(track.harvestPotential_J)
        error('ERS:GridClosure', ...
            'Control interval must divide the track and plant grids.');
    end
    harvestByBlock = sum(reshape(track.harvestPotential_J, ...
        stepsPerBlock, nIntervals), 1)';
    cumulativeHarvest = cumsum(harvestByBlock);

    AenergyLower = scale .* cumulativeDeploymentMap;
    benergyLower = cfg.ers.initialEnergy_J + cumulativeHarvest - ...
        cfg.ers.minimumEnergy_J;
    AenergyUpper = -scale .* cumulativeDeploymentMap;
    benergyUpper = cfg.ers.maximumEnergy_J - ...
        cfg.ers.initialEnergy_J - cumulativeHarvest;

    D = util.differenceMatrix(n);
    meanSpeed = 0.5 .* (speed(1:end-1) + speed(2:end));
    intervalTime = du ./ meanSpeed;
    ArampUp = scale .* D;
    brampUp = cfg.control.rampUp_Wps .* intervalTime;
    normalDownRamp = upperPower(2:end) > 1;
    ArampDown = -scale .* D(normalDownRamp, :);
    brampDown = cfg.control.rampDown_Wps .* ...
        intervalTime(normalDownRamp);

    problem.A = [AenergyLower; AenergyUpper; ArampUp; ArampDown];
    problem.b = [benergyLower; benergyUpper; brampUp; brampDown];
    problem.Aeq = scale .* cumulativeDeploymentMap(end, :);
    problem.beq = cfg.ers.initialEnergy_J + cumulativeHarvest(end) - ...
        cfg.ers.targetTerminalEnergy_J + terminalCorrection_J;
    problem.lowerBound = lowerBound;
    problem.upperBound = upperBound;
end
