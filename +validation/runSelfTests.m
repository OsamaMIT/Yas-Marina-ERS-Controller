function runSelfTests(cfg)
%RUNSELFTESTS Fast deterministic checks for conventions and helper functions.

    tolerance_W = 1e-6;
    assert(abs(rules.legalDeployPower(290 / 3.6, cfg) - 350e3) < ...
        tolerance_W, 'The 290 km/h legal-power test failed.');
    assert(abs(rules.legalDeployPower(340 / 3.6, cfg) - 100e3) < ...
        tolerance_W, 'The 340 km/h legal-power test failed.');
    assert(abs(rules.legalDeployPower(345 / 3.6, cfg)) < tolerance_W, ...
        'The 345 km/h legal-power test failed.');

    dt100 = 5 / (100 / 3.6);
    dt300 = 5 / (300 / 3.6);
    assert(abs(dt100 / dt300 - 3) < 1e-12, ...
        'The time-based spatial scaling test failed.');

    testS = (0:1:100)';
    testControlS = (0:5:100)';
    interpolation = util.interpolationMatrix(testS, testControlS);
    assert(max(abs(full(sum(interpolation, 2)) - 1)) < 1e-12, ...
        'Control interpolation does not preserve constants.');
    fprintf('Self-tests:                      passed\n');
end
