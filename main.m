%% YAS MARINA F1 ERS PREVIEW DEPLOYMENT CONTROLLER
% Run this file from the project root after exporting FastF1 telemetry.

clear;
clc;
close all;

fprintf('Yas Marina F1 ERS preview controller\n');
fprintf('=====================================\n');

cfg = config.yasMarina();
validation.requireToolboxes();
validation.runSelfTests(cfg);
track = trackmodel.loadFastF1(cfg);

fineControlS = (0:cfg.control.finalBlock_m:track.length_m)';
coarseControlS = (0:cfg.control.coarseBlock_m:track.length_m)';
zeroPower = zeros(size(fineControlS));

% First pass discovers mechanical braking work. The second includes the
% fixed, telemetry-gated harvest opportunities in every strategy.
unpoweredDry = plant.simulateLap( ...
    zeroPower, fineControlS, track, cfg, false);
track.harvestPotential_J = trackmodel.buildHarvestProfile( ...
    unpoweredDry, track, cfg);
unpowered = plant.simulateLap( ...
    zeroPower, fineControlS, track, cfg, false);

fprintf('FastF1 source:                  %d %s %s, %s\n', ...
    track.metadata.year, char(string(track.metadata.event)), ...
    char(string(track.metadata.session)), char(string(track.metadata.driver)));
fprintf('Raw telemetry distance:        %.3f km\n', ...
    track.sourceLength_m / 1000);
fprintf('Closed simulation distance:    %.3f km\n', track.length_m / 1000);
fprintf('Spatial origin offset:         %.0f m (slowest apex)\n', ...
    track.originOffset_m);
fprintf('Plant integration interval:    %.1f m\n', ...
    cfg.simulation.plantStep_m);
fprintf('Final control interval:        %.1f m\n', ...
    cfg.control.finalBlock_m);
fprintf('Available harvested energy:    %.3f MJ\n', ...
    sum(track.harvestPotential_J) / 1e6);

% Fixed derating starts on a 20 m grid, then transfers to the final 5 m grid.
coarseTarget = strategy.fixedDeratingTarget( ...
    coarseControlS, unpowered, track, cfg);
[coarsePower, coarseResult] = strategy.refineCyclicSchedule( ...
    coarseTarget, coarseControlS, unpowered, track, cfg);
fineTarget = interp1(coarseControlS, coarsePower, fineControlS, ...
    'linear', 'extrap');
[fixedPower, fixedResult] = strategy.refineCyclicSchedule( ...
    fineTarget, fineControlS, coarseResult, track, cfg);

% The depleting result is an upper-bound comparison, not a repeatable lap.
greedyTarget = strategy.greedyTarget(fineControlS, unpowered, track, cfg);
greedyDepleting = plant.simulateLap( ...
    greedyTarget, fineControlS, track, cfg, false);
[greedyCyclicPower, greedyCyclic] = strategy.refineCyclicSchedule( ...
    greedyTarget, fineControlS, unpowered, track, cfg);

[optimalPower, optimizationHistory, finalGradient, gradientCheck] = ...
    strategy.optimizeAdjoint(fixedPower, fineControlS, track, cfg);
optimalResult = plant.simulateLap( ...
    optimalPower, fineControlS, track, cfg, false);
validation.checkResult(optimalResult, cfg);

names = [
    "No deployment"
    "Greedy depleting"
    "Fixed derating"
    "Adjoint optimized"
];

resultList = {
    unpowered
    greedyDepleting
    fixedResult
    optimalResult
};

metrics = analysis.compareStrategies(names, resultList, cfg);
disp(metrics);

fprintf('\nFixed-derating lap time:        %.6f s\n', fixedResult.lapTime_s);
fprintf('Optimized lap time:             %.6f s\n', optimalResult.lapTime_s);
fprintf('Improvement over fixed:         %.3f ms\n', ...
    1000 * (fixedResult.lapTime_s - optimalResult.lapTime_s));
fprintf('Optimized terminal error:       %+.3f kJ\n', ...
    optimalResult.terminalEnergyError_J / 1000);
fprintf('Maximum legal-power violation:  %.6f kW\n', ...
    optimalResult.maxLegalViolation_W / 1000);

results.unpowered = unpowered;
results.greedyDepleting = greedyDepleting;
results.greedyCyclic = greedyCyclic;
results.greedyCyclicPower_W = greedyCyclicPower;
results.fixed = fixedResult;
results.fixedPower_W = fixedPower;
results.optimal = optimalResult;
results.optimalPower_W = optimalPower;
results.metrics = metrics;
results.gradientCheck = gradientCheck;
results.track = track;
results.config = cfg;

analysis.plotResults(results, optimizationHistory, finalGradient, ...
    optimalPower, fineControlS, track, cfg);
