function targetPower = fixedDeratingTarget(controlS, reference, track, cfg)
%FIXEDDERATINGTARGET Smooth speed-based derating benchmark.

    speed = interp1(track.s_m, reference.speed_mps, controlS, 'linear');
    acceleration = interp1(track.s_m, reference.acceleration_mps2, ...
        controlS, 'linear');
    physicalCap = interp1(track.s_m, reference.physicalPowerCap_W, ...
        controlS, 'linear');
    legalCap = rules.legalDeployPower(speed, cfg);
    availableCap = max(0, min(physicalCap, legalCap));

    tractionDemand = util.clip(acceleration ./ 8, 0, 1);
    demand = max(cfg.control.minimumCruiseDemand, tractionDemand);
    speed_kph = speed .* 3.6;
    derateFraction = (cfg.control.derateEnd_kph - speed_kph) ./ ...
        (cfg.control.derateEnd_kph - cfg.control.derateStart_kph);
    derateFraction = util.clip(derateFraction, 0, 1);
    targetPower = availableCap .* demand .* derateFraction;
    targetPower([1, end]) = 0;
end
