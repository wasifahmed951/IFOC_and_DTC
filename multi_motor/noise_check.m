function T = noise_check(motors, engine)
%NOISE_CHECK  How much do real sensors (and a warm motor) change the ideal-sensor results?
%
%   noise_check                    3 motors: V400_4kW_ID231, V400_22kW_ID528, V400_90kW_ID724
%   noise_check({'V400_11kW_ID383'})
%   Run from the "Electrical Drive" folder after run_all_motors has finished these motors.
%
%   Tuning, flux sweeps and efficiency maps of the multi-motor study use ideal sensors;
%   the fault study, fault dataset and AGV missions use realistic_conditions. This check
%   repeats, per motor and drive, the load-step test (RQ1) at rated flux and three
%   steady efficiency points (rated and LUT flux) with
%     ideal    : ideal sensors, plant = controller model (as in steps 2-6)
%     sensors  : sensor noise, offset, gain error, ADC and encoder quantization
%     sens+warm: sensors + plant Rs, Rr 5 % above the controller model
%   and writes results_motors/noise_check.csv (about 15 min per motor).
if nargin < 1 || isempty(motors)
    motors = {'V400_4kW_ID231', 'V400_22kW_ID528', 'V400_90kW_ID724'};
end
if nargin < 2, engine = 'simulink'; end
setup_project();
L = read_motor_list(fullfile('multi_motor', 'motor_run_list.csv'));
rows = {};
for k = 1:numel(motors)
    mot = L(strcmp({L.run_id}, motors{k}));
    if isempty(mot), warning('noise_check: %s not in the run list', motors{k}); continue; end
    f = fullfile('results_motors', motors{k}, 'results', 'tuned_params.mat');
    if ~exist(f, 'file'), warning('noise_check: %s not finished', motors{k}); continue; end
    S = load(f, 'Pi_best', 'Pd_best');
    Pn = {default_params('IFOC', mot), default_params('DTC', mot)};
    Pb = {upgrade_params(S.Pi_best, Pn{1}), upgrade_params(S.Pd_best, Pn{2})};
    tags = {'IFOC', 'DTC'};
    for d = 1:2
        wr = Pb{d}.m.wm_rated;  Tr = Pb{d}.m.T_rated;
        tests = {'load step, rated flux', 'load_step', 1, NaN, NaN;
                 'steady 30 % / 25 %, rated', 'steady', 1, 0.3, 0.25;
                 'steady 30 % / 25 %, LUT',   'steady', 3, 0.3, 0.25;
                 'steady 90 % / 50 %, LUT',   'steady', 3, 0.9, 0.50};
        for t = 1:size(tests, 1)
            M = cell(1, 3);
            for v = 1:3
                P = Pb{d};  P.ctrl.flux_mode = tests{t, 3};  P.ctrl.fd_on = 0;
                if v >= 2, P = realistic_conditions(P, 7000 + 10*d + t, true); end
                if v == 2, P.plant.kRs = 1;  P.plant.kRr = 1; end
                if strcmp(tests{t, 2}, 'load_step')
                    sc = make_scenario('load_step', P);
                else
                    sc = make_scenario('steady', P, struct('w', tests{t,4}*wr, 'T', tests{t,5}*Tr, ...
                                                           'Tend', 1.2, 'scale_time', true));
                end
                M{v} = compute_metrics(run_sim(P, sc, engine));
            end
            g = @(s, f) s.(f);
            for fld = {'Te_ripple_rms', 'thd_total', 'eta_drive', 'load_dip_rpm'}
                vals = cellfun(@(s) g(s, fld{1}), M);
                if all(isnan(vals)), continue; end
                rows(end+1, :) = {motors{k}, tags{d}, tests{t,1}, fld{1}, vals(1), vals(2), vals(3)}; %#ok<AGROW>
                fprintf('%-18s %-4s %-28s %-14s ideal %9.4g  sensors %9.4g  sens+warm %9.4g\n', ...
                    motors{k}, tags{d}, tests{t,1}, fld{1}, vals(1), vals(2), vals(3));
            end
        end
    end
end
T = cell2table(rows, 'VariableNames', {'motor', 'drive', 'test', 'metric', 'ideal', 'sensors', 'sensors_warm'});
T.change_sensors_pct = 100*(T.sensors - T.ideal)./abs(T.ideal);
T.change_sens_warm_pct = 100*(T.sensors_warm - T.ideal)./abs(T.ideal);
writetable(T, fullfile('results_motors', 'noise_check.csv'));
fprintf('Wrote results_motors/noise_check.csv\n');
end
