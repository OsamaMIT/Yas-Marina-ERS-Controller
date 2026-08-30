function harvest = buildHarvestProfile(unpowered, track, cfg)
%BUILDHARVESTPROFILE Convert braking work into a capped recharge profile.

    rawHarvest = cfg.ers.regenEfficiency .* ...
        cfg.ers.rearRegenWorkFraction .* unpowered.brakeWork_J;
    rawHarvest(~track.telemetryBrake(1:end-1)) = 0;
    rawHarvest = min(rawHarvest, ...
        cfg.ers.maximumRegenPower_W .* unpowered.dt_s);

    lapLimit = min(cfg.ers.regulatoryRechargeLimit_J, ...
        cfg.ers.scenarioHarvestCap_J);
    harvest = zeros(size(rawHarvest));
    remaining = lapLimit;
    for k = 1:numel(rawHarvest)
        harvest(k) = min(max(rawHarvest(k), 0), remaining);
        remaining = remaining - harvest(k);
        if remaining <= 0, break; end
    end
end
