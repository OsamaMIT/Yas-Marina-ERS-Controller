function result = simulateLap(powerAtControlKnots_W, controlS, track, cfg, ...
        calculateJacobians)
%SIMULATELAP Forward nonlinear plant simulation on the spatial grid.

    interpolation = util.interpolationMatrix(track.s_m, controlS);
    commandedPower_W = interpolation * powerAtControlKnots_W;
    numberOfSteps = track.numberOfSteps;
    numberOfPoints = track.numberOfPoints;
    numberOfStates = 3;

    state = zeros(numberOfStates, numberOfPoints);
    state(:, 1) = [0.5 * cfg.vehicle.mass_kg * ...
        track.initialSpeed_mps^2; cfg.ers.initialEnergy_J; 0];
    dt = zeros(numberOfSteps, 1);
    actualPower = zeros(numberOfSteps, 1);
    physicalPowerCap = zeros(numberOfPoints, 1);
    brakeWork = zeros(numberOfSteps, 1);
    harvest = zeros(numberOfSteps, 1);
    emergencyRampOverride = false(numberOfSteps, 1);

    if calculateJacobians
        A = zeros(numberOfStates, numberOfStates, numberOfSteps);
        B = zeros(numberOfStates, numberOfSteps);
        costStateGradient = zeros(numberOfStates, numberOfSteps);
        costInputGradient = zeros(numberOfSteps, 1);
    end

    for k = 1:numberOfSteps
        local.ds_m = cfg.simulation.plantStep_m;
        local.speedCeilingNext_mps = track.speedCeiling_mps(k+1);
        local.harvestPotential_J = track.harvestPotential_J(k);
        [state(:, k+1), dt(k), diagnostics] = plant.step( ...
            state(:, k), commandedPower_W(k), local, cfg);

        actualPower(k) = diagnostics.actualPower_W;
        physicalPowerCap(k) = diagnostics.physicalPowerCap_W;
        brakeWork(k) = diagnostics.brakeWork_J;
        harvest(k) = diagnostics.harvest_J;
        emergencyRampOverride(k) = diagnostics.emergencyRampOverride;

        if calculateJacobians
            [A(:, :, k), B(:, k), costStateGradient(:, k), ...
                costInputGradient(k)] = plant.linearizeStep( ...
                state(:, k), commandedPower_W(k), local, cfg);
        end
    end

    physicalPowerCap(end) = physicalPowerCap(end-1);
    speed = sqrt(max(0, 2 .* state(1, :)' ./ cfg.vehicle.mass_kg));
    time = [0; cumsum(dt)];
    acceleration = [diff(speed.^2) ./ ...
        (2 .* cfg.simulation.plantStep_m); 0];
    legalPower = rules.legalDeployPower(speed(1:end-1), cfg);
    deploymentEnergy = actualPower .* dt;

    result.controlS_m = controlS;
    result.controlPower_W = powerAtControlKnots_W;
    result.commandedPower_W = commandedPower_W;
    result.actualPower_W = [actualPower; actualPower(end)];
    result.physicalPowerCap_W = physicalPowerCap;
    result.legalPower_W = [legalPower; legalPower(end)];
    result.speed_mps = speed;
    result.acceleration_mps2 = acceleration;
    result.energy_J = state(2, :)';
    result.previousPowerState_W = state(3, :)';
    result.time_s = time;
    result.dt_s = dt;
    result.brakeWork_J = brakeWork;
    result.harvest_J = harvest;
    result.deploymentEnergy_J = deploymentEnergy;
    result.lapTime_s = time(end);
    result.terminalEnergyError_J = state(2, end) - ...
        cfg.ers.targetTerminalEnergy_J;
    result.energyBalanceError_J = state(2, end) - ...
        (cfg.ers.initialEnergy_J - sum(deploymentEnergy) + sum(harvest));
    result.maxLegalViolation_W = max([0; actualPower - legalPower]);
    result.maximumEnergy_J = max(state(2, :));
    result.minimumEnergy_J = min(state(2, :));
    result.emergencyRampOverride = emergencyRampOverride;

    if calculateJacobians
        cache.A = A;
        cache.B = B;
        cache.costStateGradient = costStateGradient;
        cache.costInputGradient = costInputGradient;
        cache.interpolation = interpolation(1:end-1, :);
        result.cache = cache;
    end
end
