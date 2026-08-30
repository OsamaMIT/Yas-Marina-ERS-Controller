function [nextState, dt, diagnostics] = step( ...
        state, commandedPower_W, local, cfg)
%STEP One hard-constrained distance-domain vehicle and ERS update.

    mass = cfg.vehicle.mass_kg;
    kineticEnergy = max(state(1), ...
        0.5 * mass * cfg.simulation.minimumSpeed_mps^2);
    batteryEnergy = util.clip(state(2), ...
        cfg.ers.minimumEnergy_J, cfg.ers.maximumEnergy_J);
    previousPower = max(0, state(3));

    speed = sqrt(2 * kineticEnergy / mass);
    dt = local.ds_m / max(speed, cfg.simulation.minimumSpeed_mps);
    speedCeilingEnergy = 0.5 * mass * local.speedCeilingNext_mps^2;

    dragForce = 0.5 * cfg.vehicle.rho_kgpm3 * ...
        cfg.vehicle.CdA_m2 * speed^2;
    rollingForce = cfg.vehicle.rollingCoefficient * mass * 9.81;
    resistanceForce = dragForce + rollingForce;

    coastingEnergy = kineticEnergy - resistanceForce * local.ds_m;
    brakeWork = max(0, coastingEnergy - speedCeilingEnergy);
    actualPower = 0;
    physicalPowerCap = 0;
    emergencyOverride = false;

    if brakeWork > 1e-6
        nextKineticEnergy = speedCeilingEnergy;
        emergencyOverride = previousPower > ...
            cfg.control.rampDown_Wps * dt;
    else
        normalForce = mass * 9.81 + 0.5 * cfg.vehicle.rho_kgpm3 * ...
            cfg.vehicle.ClA_m2 * speed^2;
        tractionForceLimit = cfg.vehicle.longitudinalMu * normalForce;
        iceForce = min(cfg.vehicle.maximumIceWheelPower_W / ...
            max(speed, cfg.simulation.minimumSpeed_mps), ...
            tractionForceLimit);
        iceOnlyEnergy = kineticEnergy + ...
            (iceForce - resistanceForce) * local.ds_m;

        if iceOnlyEnergy >= speedCeilingEnergy
            nextKineticEnergy = speedCeilingEnergy;
            emergencyOverride = previousPower > ...
                cfg.control.rampDown_Wps * dt;
        else
            trackPowerCap = (speedCeilingEnergy - iceOnlyEnergy) / ...
                (cfg.ers.motoringEfficiency * dt);
            tractionPowerCap = max(0, ...
                (tractionForceLimit - iceForce) * speed / ...
                cfg.ers.motoringEfficiency);
            batteryPowerCap = max(0, ...
                (batteryEnergy - cfg.ers.minimumEnergy_J) / dt);
            legalPowerCap = rules.legalDeployPower(speed, cfg);

            physicalPowerCap = max(0, min([ ...
                cfg.ers.maximumDeployPower_W, trackPowerCap, ...
                tractionPowerCap, legalPowerCap]));
            rampUpper = previousPower + cfg.control.rampUp_Wps * dt;
            rampLower = max(0, previousPower - ...
                cfg.control.rampDown_Wps * dt);
            upper = min([physicalPowerCap, batteryPowerCap, rampUpper]);

            if rampLower <= upper
                actualPower = util.clip(commandedPower_W, rampLower, upper);
            else
                actualPower = upper;
                emergencyOverride = true;
            end

            nextKineticEnergy = iceOnlyEnergy + ...
                cfg.ers.motoringEfficiency * actualPower * dt;
            nextKineticEnergy = min(nextKineticEnergy, speedCeilingEnergy);
        end
    end

    harvest = min(local.harvestPotential_J, ...
        cfg.ers.regenEfficiency * cfg.ers.rearRegenWorkFraction * brakeWork);
    harvest = min(harvest, ...
        cfg.ers.maximumEnergy_J - (batteryEnergy - actualPower * dt));
    harvest = max(0, harvest);

    nextBatteryEnergy = util.clip( ...
        batteryEnergy - actualPower * dt + harvest, ...
        cfg.ers.minimumEnergy_J, cfg.ers.maximumEnergy_J);
    nextState = [max(nextKineticEnergy, ...
        0.5 * mass * cfg.simulation.minimumSpeed_mps^2); ...
        nextBatteryEnergy; actualPower];

    diagnostics.actualPower_W = actualPower;
    diagnostics.physicalPowerCap_W = physicalPowerCap;
    diagnostics.brakeWork_J = brakeWork;
    diagnostics.harvest_J = harvest;
    diagnostics.emergencyRampOverride = emergencyOverride;
end
