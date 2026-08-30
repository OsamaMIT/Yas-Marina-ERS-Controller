function cfg = yasMarina()
%YASMARINA Configuration for the Yas Marina ERS preview controller.
%
% The track zones come from a 2025 FastF1 qualifying lap. The power envelope
% is a configurable 2026-style engineering scenario; this is not presented
% as a reconstruction of an actual team strategy.

    packageDirectory = fileparts(mfilename('fullpath'));
    cfg.projectRoot = fileparts(packageDirectory);

    cfg.telemetry.year = 2025;
    cfg.telemetry.event = 'Abu Dhabi';
    cfg.telemetry.session = 'Q';
    cfg.telemetry.driver = '';
    cfg.telemetry.csvFile = fullfile(cfg.projectRoot, 'data', ...
        'yas_marina_2025_Q_fastest.csv');

    cfg.simulation.plantStep_m = 1.0;
    cfg.simulation.minimumSpeed_mps = 5.0;
    cfg.simulation.fdRelativeStep = 1e-5;
    cfg.simulation.fdStateScale = [1.0e6; 1.0e6; 350e3];
    cfg.simulation.fdInputScale_W = 350e3;

    cfg.control.finalBlock_m = 5.0;
    cfg.control.coarseBlock_m = 20.0;
    cfg.control.powerScale_W = 350e3;
    cfg.control.rampUp_Wps = 100e3;
    cfg.control.rampDown_Wps = 100e3;
    cfg.control.derateStart_kph = 245;
    cfg.control.derateEnd_kph = 290;
    cfg.control.minimumCruiseDemand = 0.20;

    cfg.optimization.maximumIterations = 15;
    cfg.optimization.minimumImprovement_s = 1e-5;
    cfg.optimization.trustRegionFraction = 0.18;
    cfg.optimization.trustCurvature = 0.015;
    cfg.optimization.smoothnessWeight = 0.010;
    cfg.optimization.projectionSmoothness = 0.025;
    cfg.optimization.lineSearch = [1.0, 0.5, 0.25, 0.10];
    cfg.optimization.cyclicCorrectionPasses = 12;
    cfg.optimization.display = 'off';

    cfg.vehicle.mass_kg = 800;
    cfg.vehicle.rho_kgpm3 = 1.225;
    cfg.vehicle.CdA_m2 = 1.15;
    cfg.vehicle.ClA_m2 = 3.6;
    cfg.vehicle.rollingCoefficient = 0.014;
    cfg.vehicle.longitudinalMu = 1.75;
    cfg.vehicle.maximumBrakeDecel_mps2 = 45;
    cfg.vehicle.maximumIceWheelPower_W = 550e3;

    cfg.ers.maximumDeployPower_W = 350e3;
    cfg.ers.maximumRegenPower_W = 350e3;
    cfg.ers.minimumEnergy_J = 0;
    cfg.ers.maximumEnergy_J = 4.0e6;
    cfg.ers.initialEnergy_J = 2.0e6;
    cfg.ers.targetTerminalEnergy_J = cfg.ers.initialEnergy_J;
    cfg.ers.terminalTolerance_J = 30e3;
    cfg.ers.motoringEfficiency = 0.95;
    cfg.ers.regenEfficiency = 0.82;
    cfg.ers.rearRegenWorkFraction = 0.55;
    cfg.ers.regulatoryRechargeLimit_J = 8.5e6;
    cfg.ers.scenarioHarvestCap_J = 3.0e6;

    cfg.track.maximumSpeed_kph = 360;
    cfg.track.cornerThrottleThreshold_pct = 97;
    cfg.track.cornerPadding_m = 12;
    cfg.track.telemetrySpeedMargin = 1.01;
    cfg.track.smoothingDistance_m = 9;

    cfg.validation.gradientPerturbation_W = 1000;
    cfg.validation.gradientRelativeTolerance = 7.5e-2;
    cfg.validation.gradientPoints = 3;
    cfg.validation.activeSetPowerMargin_W = 25e3;
end
