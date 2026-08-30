function plotResults(results, history, gradient, optimalPower, controlS, ...
        track, cfg)
%PLOTRESULTS Engineering dashboard for strategy interpretation.

    fixed = results.fixed;
    optimal = results.optimal;
    distance_km = track.s_m / 1000;
    roi_sPerJ = zeros(size(gradient));
    roi_sPerJ(1:end-1) = -gradient(1:end-1) ./ ...
        max(optimal.dt_s, 1e-9);
    roi_sPerJ(end) = roi_sPerJ(end-1);

    figure('Name', 'Yas Marina ERS Preview Controller', 'Color', 'w');
    tiledlayout(5, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

    nexttile;
    plot(distance_km, track.telemetrySpeed_mps * 3.6, ':', ...
        'Color', [0.45 0.45 0.45], 'LineWidth', 1.0);
    hold on;
    plot(distance_km, track.speedCeiling_mps * 3.6, '--', ...
        'Color', [0.25 0.25 0.25], 'LineWidth', 1.0);
    plot(distance_km, fixed.speed_mps * 3.6, 'LineWidth', 1.1);
    plot(distance_km, optimal.speed_mps * 3.6, 'LineWidth', 1.35);
    ylabel('Speed (km/h)');
    title('FastF1 reference, model ceiling and simulated speed');
    legend('FastF1 reference', 'Model ceiling', 'Fixed', 'Optimized', ...
        'Location', 'best');
    grid on;

    nexttile;
    plot(distance_km, optimal.legalPower_W / 1000, '--', ...
        'Color', [0.25 0.25 0.25], 'LineWidth', 1.0);
    hold on;
    plot(distance_km, results.greedyDepleting.actualPower_W / 1000, ...
        'Color', [0.75 0.75 0.75], 'LineWidth', 0.9);
    plot(distance_km, results.greedyCyclic.actualPower_W / 1000, ...
        'LineWidth', 1.0);
    plot(distance_km, fixed.actualPower_W / 1000, 'LineWidth', 1.1);
    plot(distance_km, optimal.actualPower_W / 1000, 'LineWidth', 1.35);
    ylabel('Power (kW)');
    title('ERS-K deployment');
    legend('Legal limit', 'Greedy depleting', 'Greedy cyclic', ...
        'Fixed', 'Optimized', 'Location', 'best');
    grid on;

    nexttile;
    plot(distance_km, results.greedyCyclic.energy_J / 1e6, ...
        'LineWidth', 1.0);
    hold on;
    plot(distance_km, fixed.energy_J / 1e6, 'LineWidth', 1.1);
    plot(distance_km, optimal.energy_J / 1e6, 'LineWidth', 1.35);
    yline(cfg.ers.minimumEnergy_J / 1e6, ':r', 'Minimum');
    yline(cfg.ers.maximumEnergy_J / 1e6, ':r', 'Maximum');
    ylabel('Energy (MJ)');
    title('Repeatable-lap energy trajectories');
    legend('Greedy cyclic', 'Fixed', 'Optimized', 'Location', 'best');
    grid on;

    nexttile;
    yyaxis left;
    plot(distance_km, roi_sPerJ * 1e6, 'LineWidth', 1.15);
    ylabel('ROI (s/MJ)');
    yyaxis right;
    plot(controlS / 1000, optimalPower / 1000, ...
        'Color', [0.75 0.25 0.15], 'LineWidth', 0.75);
    ylabel('Command (kW)');
    title('Adjoint marginal time value and 5 m commands');
    grid on;

    nexttile;
    plot(distance_km, 1000 .* (fixed.time_s - optimal.time_s), ...
        'LineWidth', 1.35);
    xlabel('Rotated lap distance (km)');
    ylabel('Gain (ms)');
    title(sprintf('Cumulative optimized gain; %d accepted QP steps', ...
        numel(history.lapTime_s) - 1));
    grid on;

    figure('Name', 'ERS Optimization Convergence', 'Color', 'w');
    plot(history.iteration, 1000 .* ...
        (history.lapTime_s(1) - history.lapTime_s), '-o', ...
        'LineWidth', 1.4, 'MarkerFaceColor', [0.2 0.45 0.8]);
    xlabel('Accepted optimization iteration');
    ylabel('Gain from fixed schedule (ms)');
    title('Adjoint-QP convergence');
    grid on;
end
