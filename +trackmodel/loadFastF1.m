function track = loadFastF1(cfg)
%LOADFASTF1 Build a periodic Yas Marina track model from FastF1 telemetry.
%
% The fastest-lap CSV supplies reference speed, throttle and braking. The
% spatial origin is rotated to the slowest point of the lap, and distance is
% changed by less than half a coarse block so every numerical grid closes.

    csvFile = cfg.telemetry.csvFile;
    if exist(csvFile, 'file') ~= 2
        relativeOutput = fullfile('data', 'yas_marina_2025_Q_fastest.csv');
        error('ERS:MissingTelemetry', [ ...
            'FastF1 telemetry was not found at:\n  %s\n\n', ...
            'From the project folder, run:\n', ...
            '  python -m pip install fastf1==3.8.3\n', ...
            '  python tools/export_fastf1_yas_marina.py ', ...
            '--year 2025 --session Q --output %s\n'], ...
            csvFile, relativeOutput);
    end

    raw = readtable(csvFile, 'VariableNamingRule', 'preserve');
    required = {'Distance_m', 'Speed_kph', 'Throttle_pct', 'Brake'};
    missing = required(~ismember(required, raw.Properties.VariableNames));
    if ~isempty(missing)
        error('ERS:TelemetrySchema', ...
            'Telemetry CSV is missing: %s.', strjoin(missing, ', '));
    end

    distance = double(raw.Distance_m(:));
    speed = double(raw.Speed_kph(:)) ./ 3.6;
    throttle = double(raw.Throttle_pct(:));
    brake = double(raw.Brake(:)) > 0;
    valid = isfinite(distance) & isfinite(speed) & isfinite(throttle);
    distance = distance(valid);
    speed = speed(valid);
    throttle = throttle(valid);
    brake = brake(valid);

    [distance, order] = sort(distance);
    speed = speed(order);
    throttle = throttle(order);
    brake = brake(order);
    [distance, uniqueIndex] = unique(distance, 'stable');
    speed = speed(uniqueIndex);
    throttle = throttle(uniqueIndex);
    brake = brake(uniqueIndex);
    distance = distance - distance(1);

    if numel(distance) < 100 || distance(end) < 4000
        error('ERS:TelemetryLength', ...
            'Telemetry does not contain a complete Yas Marina lap.');
    end

    smoothingSamples = max(3, round(cfg.track.smoothingDistance_m / ...
        median(diff(distance))));
    referenceSpeed = movmean(movmedian(speed, smoothingSamples), ...
        smoothingSamples);
    [~, slowestIndex] = min(referenceSpeed);
    originOffset = distance(slowestIndex);

    % The last recorded sample is normally just before the timing line. Make
    % the interpolation seam explicitly periodic before rotating the lap.
    referenceSpeed(end) = referenceSpeed(1);
    throttle(end) = throttle(1);
    brake(end) = brake(1);

    sourceLength = distance(end);
    closureBlock = lcm(round(cfg.control.coarseBlock_m), ...
        round(cfg.control.finalBlock_m));
    targetLength = closureBlock * round(sourceLength / closureBlock);
    ds = cfg.simulation.plantStep_m;
    numberOfSteps = round(targetLength / ds);
    targetLength = numberOfSteps * ds;
    s = (0:numberOfSteps)' .* ds;

    distanceExtended = [distance; distance(2:end) + sourceLength];
    speedExtended = [referenceSpeed; referenceSpeed(2:end)];
    throttleExtended = [throttle; throttle(2:end)];
    brakeExtended = [double(brake); double(brake(2:end))];
    queryDistance = originOffset + s .* sourceLength ./ targetLength;

    telemetrySpeed = interp1(distanceExtended, speedExtended, ...
        queryDistance, 'pchip', 'extrap');
    telemetryThrottle = interp1(distanceExtended, throttleExtended, ...
        queryDistance, 'linear', 'extrap');
    telemetryBrake = interp1(distanceExtended, brakeExtended, ...
        queryDistance, 'nearest', 'extrap') > 0.5;
    telemetrySpeed(end) = telemetrySpeed(1);
    telemetryThrottle(end) = telemetryThrottle(1);
    telemetryBrake(end) = telemetryBrake(1);

    rawCornerZone = telemetryBrake | ...
        telemetryThrottle < cfg.track.cornerThrottleThreshold_pct;
    cornerZone = periodicDilate(rawCornerZone, ...
        round(cfg.track.cornerPadding_m / ds));

    maximumSpeed = cfg.track.maximumSpeed_kph / 3.6;
    curveLimit = maximumSpeed .* ones(size(s));
    curveLimit(cornerZone) = min(maximumSpeed, ...
        cfg.track.telemetrySpeedMargin .* telemetrySpeed(cornerZone));
    curveLimit(1) = telemetrySpeed(1);
    curveLimit(end) = curveLimit(1);

    speedCeiling = curveLimit;
    for k = numel(s)-1:-1:1
        reachable = sqrt(max(0, speedCeiling(k+1)^2 + ...
            2 * cfg.vehicle.maximumBrakeDecel_mps2 * ds));
        speedCeiling(k) = min(speedCeiling(k), reachable);
    end
    speedCeiling(end) = speedCeiling(1);

    track.s_m = s;
    track.length_m = targetLength;
    track.sourceLength_m = sourceLength;
    track.originOffset_m = originOffset;
    track.numberOfPoints = numel(s);
    track.numberOfSteps = numel(s) - 1;
    track.telemetrySpeed_mps = telemetrySpeed;
    track.telemetryThrottle_pct = telemetryThrottle;
    track.telemetryBrake = telemetryBrake;
    track.cornerZone = cornerZone;
    track.curveLimit_mps = curveLimit;
    track.speedCeiling_mps = speedCeiling;
    track.initialSpeed_mps = min(telemetrySpeed(1), speedCeiling(1));
    track.harvestPotential_J = zeros(track.numberOfSteps, 1);
    track.metadata = extractMetadata(raw, cfg);
end


function dilated = periodicDilate(mask, radius)
%PERIODICDILATE Dilate a logical vector while respecting lap closure.

    mask = logical(mask(:));
    if radius <= 0
        dilated = mask;
        return;
    end
    radius = min(radius, numel(mask) - 1);
    extended = [mask(end-radius+1:end); mask; mask(1:radius)];
    expanded = conv(double(extended), ones(2 * radius + 1, 1), ...
        'same') > 0;
    dilated = expanded(radius + (1:numel(mask)));
end


function metadata = extractMetadata(raw, cfg)
%EXTRACTMETADATA Read constant provenance columns when available.

    metadata.year = cfg.telemetry.year;
    metadata.event = cfg.telemetry.event;
    metadata.session = cfg.telemetry.session;
    metadata.driver = 'session fastest';
    metadata.referenceLapTime_s = NaN;

    names = raw.Properties.VariableNames;
    if ismember('Year', names), metadata.year = raw.Year(1); end
    if ismember('Event', names), metadata.event = string(raw.Event(1)); end
    if ismember('Session', names), metadata.session = string(raw.Session(1)); end
    if ismember('Driver', names), metadata.driver = string(raw.Driver(1)); end
    if ismember('LapTime_s', names)
        metadata.referenceLapTime_s = double(raw.LapTime_s(1));
    end
end
