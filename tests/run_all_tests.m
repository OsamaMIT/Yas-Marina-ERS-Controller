%% RUN_ALL_TESTS Deterministic tests that do not require telemetry download.

clear;
clc;
projectRoot = fileparts(fileparts(mfilename('fullpath')));
addpath(projectRoot);
cfg = config.yasMarina();
validation.requireToolboxes();
validation.runSelfTests(cfg);
fprintf('All offline tests passed.\n');
