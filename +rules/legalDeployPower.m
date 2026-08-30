function power_W = legalDeployPower(speed_mps, cfg)
%LEGALDEPLOYPOWER Configured 2026 normal-mode ERS-K DC power envelope.
% FIA 2026 Formula 1 Technical Regulations, Section C, Article C5.2.8.

    speed_kph = speed_mps .* 3.6;
    power_kW = zeros(size(speed_kph));

    below340 = speed_kph < 340;
    between340and345 = speed_kph >= 340 & speed_kph < 345;
    power_kW(below340) = min(350, ...
        1800 - 5 .* speed_kph(below340));
    power_kW(between340and345) = ...
        6900 - 20 .* speed_kph(between340and345);
    power_W = min(cfg.ers.maximumDeployPower_W, ...
        1000 .* max(0, power_kW));
end
