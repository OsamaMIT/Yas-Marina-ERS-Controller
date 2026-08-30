function projectedPower = projectSchedule(targetPower, controlS, reference, ...
        track, cfg, trustCentrePower, terminalCorrection_J)
%PROJECTSCHEDULE Project a target onto energy, power and slew constraints.

    if nargin < 6, trustCentrePower = []; end
    if nargin < 7, terminalCorrection_J = 0; end
    problem = strategy.buildConstraints(controlS, reference, track, cfg, ...
        terminalCorrection_J);
    scale = cfg.control.powerScale_W;
    target = util.clip(targetPower ./ scale, problem.lowerBound, ...
        problem.upperBound);
    n = numel(controlS);
    D = util.differenceMatrix(n);
    H = 2 * speye(n) + 2 * cfg.optimization.projectionSmoothness .* ...
        (D' * D);
    f = -2 * target;

    lowerBound = problem.lowerBound;
    upperBound = problem.upperBound;
    if ~isempty(trustCentrePower)
        centre = trustCentrePower ./ scale;
        radius = cfg.optimization.trustRegionFraction;
        lowerBound = max(lowerBound, centre - radius);
        upperBound = min(upperBound, centre + radius);
    end

    options = optimoptions('quadprog', 'Display', ...
        cfg.optimization.display, 'Algorithm', 'interior-point-convex');
    [z, ~, exitFlag] = quadprog(H, f, problem.A, problem.b, ...
        problem.Aeq, problem.beq, lowerBound, upperBound, target, options);
    if exitFlag <= 0
        error('ERS:InfeasibleSchedule', [ ...
            'Unable to construct a feasible cyclic schedule. Reduce the ', ...
            'harvest cap or relax the ramp limits.']);
    end
    projectedPower = scale .* z;
end
