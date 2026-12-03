function P = realistic_conditions(P, seed, on)
%REALISTIC_CONDITIONS  Real sensors and a warm motor for the fault and AGV studies.
%   P = realistic_conditions(P, seed)
%   Switches on the sensor model of plant_step (noise, offset, gain error, 12-bit ADC,
%   encoder resolution; values in default_params, P.meas) with random-number seed SEED,
%   and makes the plant resistances 5 % higher than the controller model: the error left by the
%   drive's thermal model (7 Nov 2026: a 20 % error without any compensation made the IFOC
%   with LUT flux oscillate on the 90 kW motor, which a real drive avoids by adapting Rs, Rr).
%
%   Used by the multi-motor study (6 Nov 2026) for the detector calibration, fault study,
%   fault dataset and AGV missions. Active only when run_all_motors has switched it on
%   (setappdata(0, 'EDS_REALISTIC', true)), so main_run_all and the thesis results are
%   unchanged. Tuning, flux sweeps and efficiency maps keep ideal sensors (noise_check.m
%   shows how little that changes them).
%   realistic_conditions(P, seed, true) forces it on (noise_check).
if nargin < 3
    on = isappdata(0, 'EDS_REALISTIC') && getappdata(0, 'EDS_REALISTIC');
end
if ~on, return; end
if ~isfield(P, 'meas')
    error('realistic_conditions: P has no sensor model (P.meas); use upgrade_params first');
end
P.meas.on = 1;
P.meas.seed = seed;
P.plant.kRs = 1.05;
P.plant.kRr = 1.05;
end
