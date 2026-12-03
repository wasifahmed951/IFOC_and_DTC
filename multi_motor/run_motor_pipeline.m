function info = run_motor_pipeline(mot, opts)
%RUN_MOTOR_PIPELINE  The whole thesis pipeline, first step to last, for one catalog motor.
%
%   info = run_motor_pipeline(mot, opts)
%
%   mot   one row of motor_run_list.csv (read_motor_list)
%   opts  set by run_all_motors.m: engine, parallel, mode ('full' | 'reduced'),
%         motor_dir, run_python, python, fault_ml_runs, run_fairness
%
%   Same order and code as main_run_all.m (sections 2-9) + the Python notebooks +
%   run_ml_flux_all.m (section 10) + fairness_checks.m + export_tables.m, with the
%   drive parameters from default_params(drive, mot). Every result goes to
%       <motor_dir>/results, <motor_dir>/dataset, <motor_dir>/python_out
%   and, like main_run_all, a step whose result file exists is skipped, so a crashed
%   or stopped run continues where it stopped when run_all_motors is started again.
%
%   mode 'full'    : exactly the thesis protocol (about 13,600 simulations per motor)
%   mode 'reduced' : PSO only with 1 seed, 8 x 6 x 9 flux sweep, 96-run fault dataset,
%                    no fairness checks (about 2,300 simulations per motor)

ENGINE = opts.engine;  PAR = opts.parallel;
is_full = strcmpi(opts.mode, 'full');
res_dir = results_dir(fullfile(opts.motor_dir, 'results'));
ds_dir  = dataset_dir(fullfile(opts.motor_dir, 'dataset'));
py_dir  = pyout_dir(fullfile(opts.motor_dir, 'python_out'));
f_done = @(f) exist(fullfile(res_dir, f), 'file') == 2;
info = struct('run_id', mot.run_id, 'status', 'running', 'last_step', '');
step = @(s) fprintf('\n%s  ===== %s | %s =====\n', datestr(now, 'yyyy-mm-dd HH:MM:SS'), mot.run_id, s);

% 6 Nov 2026 (realistic sensors, partial faults, detector calibration, flux guard, ZN for
% large motors): results made by the earlier code that these change are moved once to
% <motor>/old_v1, so they are made again; everything else is kept (see upgrade_results).
upgrade_results(opts.motor_dir, res_dir, ds_dir, py_dir);

%% 0. Motor parameters (both drives) and the motor file for Python
Pi = default_params('IFOC', mot);
Pd = default_params('DTC', mot);
if ~f_done('motor_params.mat')
    save(fullfile(res_dir, 'motor_params.mat'), 'mot', 'Pi', 'Pd');
end
write_motor_json(fullfile(res_dir, 'motor_info.json'), mot, Pi);
fprintf('%s: %.4g kW, %g V line, Vdc %g V, %g rpm, T_rated %.4g N m, I_N %.4g A, J %.4g kg m^2\n', ...
    mot.run_id, Pi.m.Prated/1e3, Pi.m.Vll, Pi.inv.Vdc, Pi.m.nrated, Pi.m.T_rated, mot.IN_A, Pi.m.J);
check_operating_point(Pi);

%% 1. Current-observer margin (fault detector), same margin as on the thesis motor
step('1 observer calibration');  info.last_step = '1';
if f_done('observer_cal.mat')
    load(fullfile(res_dir, 'observer_cal.mat'), 'obs_info');
    Pi.ctrl.Ko_r = obs_info.Ko_r;  Pd.ctrl.Ko_r = obs_info.Ko_r;
else
    [Pi, Pd, obs_info] = calibrate_observer(Pi, Pd, ENGINE);
    save(fullfile(res_dir, 'observer_cal.mat'), 'obs_info');
end

%% 2. Fairness: DTC bands calibrated to the IFOC switching frequency (5 kHz)
step('2 DTC band calibration');  info.last_step = '2';
if f_done('dtc_bands.mat')
    load(fullfile(res_dir, 'dtc_bands.mat'), 'band_info');
    Pd.ctrl.h_T = band_info.h_T;  Pd.ctrl.h_psi = band_info.h_psi;
else
    [Pd, band_info] = calibrate_dtc_bands(Pd, Pi.inv.fsw, ENGINE);
    save(fullfile(res_dir, 'dtc_bands.mat'), 'band_info');
end

%% 3. Ziegler-Nichols baseline (relay test)
step('3 Ziegler-Nichols');  info.last_step = '3';
if f_done('zn_params.mat')
    load(fullfile(res_dir, 'zn_params.mat'), 'Pi_zn', 'Pd_zn', 'zn_ifoc', 'zn_dtc');
else
    [Pi_zn, zn_ifoc] = run_zn_relay(Pi, ENGINE);
    [Pd_zn, zn_dtc]  = run_zn_relay(Pd, ENGINE);
    zn_ifoc = rmfield_safe(zn_ifoc, 'res');  zn_dtc = rmfield_safe(zn_dtc, 'res');   % keep the file small
    save(fullfile(res_dir, 'zn_params.mat'), 'Pi_zn', 'Pd_zn', 'zn_ifoc', 'zn_dtc');
end

%% 4. GA and PSO tuning, equal budget (600 evaluations)
step('4 GA/PSO tuning');  info.last_step = '4';
if is_full, METHODS = {'ga', 'pso'}; SEEDS = 1:5; else, METHODS = {'pso'}; SEEDS = 1; end
BUDGET = 600;  POP = 20;
if f_done('tuning_runs.mat')
    load(fullfile(res_dir, 'tuning_runs.mat'), 'tun');
else
    ck = fullfile(res_dir, 'tuning_partial.mat');
    tun = struct('drive', {}, 'method', {}, 'out', {});
    if exist(ck, 'file'), load(ck, 'tun'); fprintf('[4] resuming: %d runs already done\n', numel(tun)); end
    for drv = {'IFOC', 'DTC'}
        if strcmp(drv{1}, 'IFOC'), P0 = Pi_zn; else, P0 = Pd_zn; end
        for meth = METHODS
            for s = SEEDS
                if any(arrayfun(@(t) strcmp(t.drive, drv{1}) && strcmp(t.method, meth{1}) && t.out.seed == s, tun))
                    continue;
                end
                fprintf('\n=== %s %s %s seed %d ===\n', mot.run_id, drv{1}, upper(meth{1}), s);
                worker_setup(true);              % clear the Data Inspector (it filled the disk)
                o = run_tuning(P0, meth{1}, struct('budget', BUDGET, 'pop', POP, 'seed', s, ...
                    'engine', ENGINE, 'parallel', PAR));
                tun(end+1) = struct('drive', drv{1}, 'method', meth{1}, 'out', o); %#ok<AGROW>
                save(ck, 'tun');
            end
        end
    end
    save(fullfile(res_dir, 'tuning_runs.mat'), 'tun', 'zn_ifoc', 'zn_dtc');
end
Pi_best = pick_best(tun, 'IFOC', Pi_zn);
Pd_best = pick_best(tun, 'DTC', Pd_zn);
if ~f_done('tuned_params.mat')
    save(fullfile(res_dir, 'tuned_params.mat'), 'Pi_best', 'Pd_best', 'Pi_zn', 'Pd_zn');
end

%% 5. RQ1 + RQ2: ZN / GA / PSO gains on test cycles a-c
step('5 ZN/GA/PSO comparison');  info.last_step = '5';
if ~f_done('comparison_rq1_rq2.mat')
    cycles = {'step_rated', 'load_step', 'reversal'};
    tunings = [{'ZN'}, upper(METHODS)];
    rows = {};  M_all = {};
    for drv = {'IFOC', 'DTC'}
        for tuneby = tunings
            P = select_params(drv{1}, tuneby{1}, Pi_zn, Pd_zn, tun);
            for c = cycles
                r = run_sim(P, make_scenario(c{1}, P), ENGINE);
                M_all{end+1} = compute_metrics(r); %#ok<AGROW>
                rows(end+1, :) = {drv{1}, tuneby{1}, c{1}}; %#ok<AGROW>
                clear r
            end
        end
    end
    [Mm, names] = metrics_table(M_all);
    save(fullfile(res_dir, 'comparison_rq1_rq2.mat'), 'rows', 'Mm', 'names');
end

worker_setup(true);
%% 6. RQ3: flux sweep (data for Python), analytic look-up table, efficiency comparison
step('6 flux sweep + analytic LUT + efficiency');  info.last_step = '6';
sw = struct('engine', ENGINE, 'parallel', PAR);
if ~is_full
    sw.w   = linspace(0.1, 1.0, 8)*Pi.m.wm_rated;
    sw.T   = linspace(0.1, 0.8, 6)*Pi.m.T_rated;
    sw.psi = linspace(0.4, 1.0, 9)*Pi.m.psi_r_rated;
end
if ~f_done('flux_sweep_IFOC.csv'), run_flux_sweep(Pi_best, sw); end
if ~f_done('flux_sweep_DTC.csv'),  run_flux_sweep(Pd_best, sw); end
Pi_best = build_flux_lut(Pi_best, 'analytic');
Pd_best = build_flux_lut(Pd_best, 'analytic');
if ~f_done('efficiency_IFOC.csv'), run_efficiency_compare(Pi_best, struct('engine', ENGINE, 'parallel', PAR)); end
if ~f_done('efficiency_DTC.csv'),  run_efficiency_compare(Pd_best, struct('engine', ENGINE, 'parallel', PAR)); end

%% 6b. Fault-detector thresholds of this motor (healthy runs with sensor noise, warm motor)
step('6b detector calibration');  info.last_step = '6b';
Pi_best = upgrade_params(Pi_best, Pi);  Pd_best = upgrade_params(Pd_best, Pd);
if f_done('det_cal.mat')
    load(fullfile(res_dir, 'det_cal.mat'), 'det');
else
    worker_setup(true);
    det = calibrate_detectors(Pi_best, Pd_best, Pi, Pd, ENGINE);
    save(fullfile(res_dir, 'det_cal.mat'), 'det');
end
Pi_best = upgrade_params(Pi_best, Pi, det.IFOC);  Pd_best = upgrade_params(Pd_best, Pd, det.DTC);
Pi_zn = upgrade_params(Pi_zn, Pi, det.IFOC);  Pd_zn = upgrade_params(Pd_zn, Pd, det.DTC);
save(fullfile(res_dir, 'tuned_params.mat'), 'Pi_best', 'Pd_best', 'Pi_zn', 'Pd_zn');

%% 7. RQ4: fault study
step('7 fault study');  info.last_step = '7';
if ~f_done('fault_study.csv')
    run_fault_study(Pi_best, Pd_best, struct('engine', ENGINE, 'parallel', PAR));
end

%% 8. Fault dataset for the Python classifiers
step('8 fault dataset');  info.last_step = '8';
if ~exist(fullfile(ds_dir, 'fault_windows.mat'), 'file')
    fo = struct('engine', ENGINE, 'parallel', PAR);
    if ~is_full
        fo.speeds = [0.3 0.6 0.9]*Pi.m.wm_rated;  fo.loads = [0.2 0.6]*Pi.m.T_rated;  fo.onsets = [0.5 0.7];
    end
    export_fault_dataset(Pi_best, Pd_best, fo);
end

worker_setup(true);
%% 9. RQ6: AGV missions (both drives, rated vs analytic-LUT flux, healthy + 3 faults)
step('9 AGV missions');  info.last_step = '9';
if ~f_done('agv_results.mat')
    ck = fullfile(res_dir, 'agv_partial.mat');
    agv = cell(0, 4);
    if exist(ck, 'file'), load(ck, 'agv'); end
    for drv = {'IFOC', 'DTC'}
        if strcmp(drv{1}, 'IFOC'), P0 = Pi_best; else, P0 = Pd_best; end
        for fm = [1 3]
            for fault = [0 1 2 3]
                if ~isempty(agv) && any(strcmp(agv(:,1), drv{1}) & cell2mat(agv(:,2)) == fm & cell2mat(agv(:,3)) == fault)
                    continue;
                end
                P = P0;  P.ctrl.flux_mode = fm;  P.agv.fault_type = fault;
                d_ = 1 + strcmp(drv{1}, 'DTC');
                P = realistic_conditions(P, 300 + 10*d_ + fault);   % same noise for rated/LUT/ML
                fprintf('%s  %s AGV %s flux %d fault %d ...\n', datestr(now, 'HH:MM:SS'), mot.run_id, drv{1}, fm, fault);
                try
                    r = run_agv(P, ENGINE);
                catch err
                    fprintf(2, '%s flux %d fault %d FAILED: %s\n', drv{1}, fm, fault, err.message);
                    r.M = struct('completed', 0, 'E_Wh', NaN, 'e_cross_max_cm', NaN, 'error', err.message);
                end
                agv(end+1, :) = {drv{1}, fm, fault, r.M}; %#ok<AGROW>
                save(ck, 'agv');
                fprintf('%s flux %d fault %d: done %d, %.2f Wh, e_max %.1f cm\n', drv{1}, fm, fault, ...
                    r.M.completed, r.M.E_Wh, r.M.e_cross_max_cm);
                clear r
            end
        end
    end
    save(fullfile(res_dir, 'agv_results.mat'), 'agv');
end

%% P1. Python: flux models (01_flux_models.ipynb) -> deployed ML flux per drive
step('P1 Python flux models');  info.last_step = 'P1';
env = {'EDS_ROOT', project_root(); 'EDS_RESULTS', res_dir; 'EDS_PYOUT', py_dir; 'EDS_DATASET', ds_dir; ...
       'EDS_MOTOR_JSON', fullfile(res_dir, 'motor_info.json'); 'EDS_BATCH', '1'};
have_ml = exist(fullfile(py_dir, 'deploy_flux_model.json'), 'file') == 2;
if ~have_ml && opts.run_python
    run_notebook(opts.python, '01_flux_models.ipynb', env, py_dir);
    have_ml = exist(fullfile(py_dir, 'deploy_flux_model.json'), 'file') == 2;
end
if ~have_ml
    info.status = 'waiting for Python (01_flux_models)';
    fprintf(2, ['%s: no ML flux models yet. Run python/01_flux_models.ipynb for this motor ' ...
        '(see run_all_motors.m, PYTHON) and start run_all_motors again; it continues here.\n'], mot.run_id);
end

%% P2. Python: fault classifiers (02_fault_diagnosis.ipynb), clean and noise-augmented training
step('P2 Python fault classifiers');  info.last_step = 'P2';
if opts.run_python
    for aug = opts.fault_ml_runs
        tag = '';  if aug, tag = '_aug'; end
        if exist(fullfile(py_dir, ['table_fault_models' tag '.csv']), 'file'), continue; end
        run_notebook(opts.python, '02_fault_diagnosis.ipynb', [env; {'EDS_AUGMENT_NOISE', num2str(aug)}], py_dir, tag);
    end
end

%% 10. ML flux in both drives: steady efficiency, load step, AGV with ML flux
if have_ml
    step('10 ML flux in the drives (run_ml_flux_all)');  info.last_step = '10';
    if ~f_done('agv_all_flux.csv') || ~f_done('dynamic_ml.csv') || ~f_done('efficiency_ml_DTC.csv')
        run_ml_flux_all();
        reopen_diary(opts);
    end
end

%% 11. Fairness checks (wider tuning bounds; DTC at matched 5 kHz per cycle)
if is_full && opts.run_fairness
    step('11 fairness checks');  info.last_step = '11';
    if ~f_done('table_fsw_matched.csv')
        fairness_checks();
        reopen_diary(opts);
    end
end

%% 12. Tables (CSV) of this motor
step('12 export tables');  info.last_step = '12';
try
    export_tables();
catch err
    fprintf(2, 'export_tables: %s\n', err.message);
end
if have_ml, info.status = 'done'; end
end

% =====================================================================
function P = pick_best(tun, drv, P0)
best = Inf;  P = P0;
for k = 1:numel(tun)
    if strcmp(tun(k).drive, drv) && tun(k).out.J < best
        best = tun(k).out.J;  P = apply_gains(P0, tun(k).out.x);
    end
end
end

function P = select_params(drv, tuneby, Pi_zn, Pd_zn, tun)
if strcmp(drv, 'IFOC'), P = Pi_zn; else, P = Pd_zn; end
if strcmp(tuneby, 'ZN'), return; end
best = Inf;  x = [];
for k = 1:numel(tun)
    if strcmp(tun(k).drive, drv) && strcmpi(tun(k).method, tuneby) && tun(k).out.J < best
        best = tun(k).out.J;  x = tun(k).out.x;
    end
end
if ~isempty(x), P = apply_gains(P, x); end
end

function s = rmfield_safe(s, f)
if isfield(s, f), s = rmfield(s, f); end
end

function reopen_diary(opts)
% run_ml_flux_all and fairness_checks open and close their own diary files
if isfield(opts, 'diary_file') && ~isempty(opts.diary_file), diary(opts.diary_file); diary on; end
end

function write_motor_json(f, mot, P)
J = struct('run_id', mot.run_id, 'voltage_class', mot.voltage_class, 'base_model', mot.base_model, ...
    'Prated', P.m.Prated, 'Vll', P.m.Vll, 'Vdc', P.inv.Vdc, 'nrated', P.m.nrated, 'fn', P.m.fn, ...
    'wm_rated', P.m.wm_rated, 'T_rated', P.m.T_rated, 'psi_r_rated', P.m.psi_r_rated, ...
    'psi_min', P.ctrl.psi_min, 'lut_w', P.lut.w(:)', 'lut_T', P.lut.T(:)', 'IN', mot.IN_A);
fid = fopen(f, 'w');  fprintf(fid, '%s', jsonencode(J));  fclose(fid);
end

function check_operating_point(P)
% steady-state rated point with the loss model: current, voltage margin, efficiency
L = loss_model_ss(P.m.wm_rated, P.m.T_rated, P.m.psi_r_rated, P);
Vmax = 0.95*P.inv.Vdc/sqrt(3);
fprintf(['   rated point (loss model): I = %.3g A rms, V = %.3g V peak (limit %.3g), eta_drive = %.2f %%, ' ...
    'P_fe = %.3g W%s\n'], L.I/sqrt(2), L.V, Vmax, 100*L.P_out/L.P_in, L.P_fe, ternary(L.feasible, '', '  ** NOT FEASIBLE **'));
end

function s = ternary(c, a, b)
if c, s = a; else, s = b; end
end
