function targetPower = greedyTarget(controlS, reference, track, cfg)
%GREEDYTARGET Request every physically useful watt without energy planning.

    speed = interp1(track.s_m, reference.speed_mps, controlS, 'linear');
    physicalCap = interp1(track.s_m, reference.physicalPowerCap_W, ...
        controlS, 'linear');
    targetPower = max(0, min(physicalCap, ...
        rules.legalDeployPower(speed, cfg)));
    targetPower([1, end]) = 0;
end
