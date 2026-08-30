function metrics = compareStrategies(names, results, cfg)
%COMPARESTRATEGIES Build the final strategy-comparison table.
% Lap times are displayed using the F1 convention M:SS.mmm. The underlying
% result structures retain their numeric lapTime_s values for calculations.

    if nargin == 0
        error('ERS:CompareStrategiesInputs', [ ...
            'analysis.compareStrategies is called by main.m and is not a ', ...
            'standalone script. Run "main" to rebuild the final table.']);
    end
    narginchk(3, 3);

    numberOfStrategies = numel(results);
    if numel(names) ~= numberOfStrategies
        error('ERS:StrategyCount', ...
            'The number of strategy names must match the number of results.');
    end

    lapTime_s = zeros(numberOfStrategies, 1);
    lapTimeF1 = strings(numberOfStrategies, 1);
    gain_ms = zeros(numberOfStrategies, 1);
    deployed_MJ = zeros(numberOfStrategies, 1);
    harvested_MJ = zeros(numberOfStrategies, 1);
    finalEnergy_MJ = zeros(numberOfStrategies, 1);
    baselineTime_s = results{1}.lapTime_s;

    for k = 1:numberOfStrategies
        current = results{k};
        lapTime_s(k) = current.lapTime_s;
        lapTimeF1(k) = formatLapTimeF1(lapTime_s(k));
        gain_ms(k) = 1000 * (baselineTime_s - lapTime_s(k));
        deployed_MJ(k) = sum(current.deploymentEnergy_J) / 1e6;
        harvested_MJ(k) = sum(current.harvest_J) / 1e6;
        finalEnergy_MJ(k) = current.energy_J(end) / 1e6;
    end

    metrics = table(string(names(:)), lapTimeF1, gain_ms, deployed_MJ, ...
        harvested_MJ, finalEnergy_MJ, ...
        'VariableNames', {'Strategy', 'LapTime', 'Gain_ms', ...
        'Deployed_MJ', 'Harvested_MJ', 'FinalEnergy_MJ'});
end


function formatted = formatLapTimeF1(totalSeconds)
%FORMATLAPTIMEF1 Convert numeric seconds to M:SS.mmm.

    if ~isscalar(totalSeconds) || ~isfinite(totalSeconds) || totalSeconds < 0
        error('ERS:InvalidLapTime', ...
            'Lap time must be one finite, nonnegative value in seconds.');
    end

    % Round first so 59.9996 becomes 1:00.000 instead of displaying 0:60.000.
    totalMilliseconds = round(1000 * totalSeconds);
    minutes = floor(totalMilliseconds / 60000);
    remainingMilliseconds = mod(totalMilliseconds, 60000);
    seconds = floor(remainingMilliseconds / 1000);
    milliseconds = mod(remainingMilliseconds, 1000);

    formatted = string(sprintf('%d:%02d.%03d', ...
        minutes, seconds, milliseconds));
end
