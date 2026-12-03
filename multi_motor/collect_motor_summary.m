function T = collect_motor_summary(base_dir, L)
%COLLECT_MOTOR_SUMMARY  One row per motor with the headline results of every RQ.
%   T = collect_motor_summary(base_dir, L)
%   base_dir : folder with one sub-folder per motor (results_motors)
%   L        : motor list (read_motor_list)
%   Writes <base_dir>/summary_all_motors.csv. A value that is not available yet
%   (step not run) is NaN. Ripple and THD are in % of rated torque / %, as in the
%   thesis, so motors of different rating can be compared directly.
C = {};
for k = 1:numel(L)
    mot = L(k);
    rd = fullfile(base_dir, mot.run_id, 'results');
    if ~exist(rd, 'dir'), continue; end
    r = struct();
    r.run_id = mot.run_id;  r.voltage_class = mot.voltage_class;  r.base_model = mot.base_model;
    r.nameplate_model = mot.nameplate_model;
    r.kW = mot.Prated_W/1e3;  r.Vll = mot.Vll;  r.Vdc = mot.Vdc;  r.IN_A = mot.IN_A;  r.J = mot.J;
    r.k_scale = mot.k_scale;
    % ---- section 2 / 3 / 4
    S = tryload(fullfile(rd, 'dtc_bands.mat'));
    r.h_T = getn(S, {'band_info', 'h_T'});  r.h_psi = getn(S, {'band_info', 'h_psi'});  r.fsw_cal_Hz = getn(S, {'band_info', 'fsw'});
    S = tryload(fullfile(rd, 'zn_params.mat'));
    r.ZN_Kp_IFOC = getn(S, {'Pi_zn', 'ctrl', 'Kp_w'});  r.ZN_Ki_IFOC = getn(S, {'Pi_zn', 'ctrl', 'Ki_w'});
    r.ZN_Kp_DTC  = getn(S, {'Pd_zn', 'ctrl', 'Kp_w'});  r.ZN_Ki_DTC  = getn(S, {'Pd_zn', 'ctrl', 'Ki_w'});
    S = tryload(fullfile(rd, 'tuning_runs.mat'));
    best = struct('IFOC', '', 'DTC', '');
    for d = {'IFOC', 'DTC'}
        J = NaN;  meth = '';  Js = [];
        if isfield(S, 'tun')
            for t = S.tun
                if strcmp(t.drive, d{1})
                    Js(end+1) = t.out.J; %#ok<AGROW>
                    if isnan(J) || t.out.J < J, J = t.out.J; meth = upper(t.method); end
                end
            end
        end
        r.(['J_best_' d{1}]) = J;  r.(['J_std_' d{1}]) = std_or_nan(Js);  r.(['best_method_' d{1}]) = meth;
        best.(d{1}) = meth;
    end
    % ---- section 5 (lowest-J tuning of each drive)
    S = tryload(fullfile(rd, 'comparison_rq1_rq2.mat'));
    g = @(d, tu, cy, f) cmp_get(S, d, tu, cy, f);
    for d = {'IFOC', 'DTC'}
        tb = best.(d{1});
        r.(['ripple_pp_load_' d{1}])  = g(d{1}, tb, 'load_step', 'Te_ripple_pp');
        r.(['ripple_rms_load_' d{1}]) = g(d{1}, tb, 'load_step', 'Te_ripple_rms');
        r.(['thd50_load_' d{1}])      = g(d{1}, tb, 'load_step', 'thd50');
        r.(['thd_total_load_' d{1}])  = g(d{1}, tb, 'load_step', 'thd_total');
        r.(['fsw_load_' d{1}])        = g(d{1}, tb, 'load_step', 'fsw_avg');
        r.(['overshoot_ZN_' d{1}])    = g(d{1}, 'ZN', 'step_rated', 'overshoot');
        r.(['overshoot_tuned_' d{1}]) = g(d{1}, tb, 'step_rated', 'overshoot');
        r.(['rise_time_' d{1}])       = g(d{1}, tb, 'step_rated', 'rise_time');
        r.(['load_dip_pct_' d{1}])    = g(d{1}, tb, 'load_step', 'load_dip_rpm')/mot.nrated_rpm*100;
        r.(['eta_drive_load_' d{1}])  = g(d{1}, tb, 'load_step', 'eta_drive');
    end
    r.ripple_pp_ratio_DTC_IFOC  = r.ripple_pp_load_DTC/r.ripple_pp_load_IFOC;
    r.ripple_rms_ratio_DTC_IFOC = r.ripple_rms_load_DTC/r.ripple_rms_load_IFOC;
    % ---- section 10 A: steady saving (strategy 2 = analytic LUT, 3 = ML)
    for d = {'IFOC', 'DTC'}
        E = trycsv(fullfile(rd, ['efficiency_ml_' d{1} '.csv']));
        if isempty(E)
            [r.(['saving_mean_LUT_' d{1}]), r.(['saving_mean_ML_' d{1}]), r.(['saving_10pct_LUT_' d{1}])] = deal(NaN);
        else
            Tr = E(:,2);  lo = abs(Tr - min(Tr)) < 1e-9;
            r.(['saving_mean_LUT_' d{1}])  = mean(E(E(:,3) == 2, 13));
            r.(['saving_mean_ML_' d{1}])   = mean(E(E(:,3) == 3, 13));
            r.(['saving_10pct_LUT_' d{1}]) = mean(E(E(:,3) == 2 & lo, 13));
        end
    end
    % ---- section 7: faults (rated flux)
    F = trycsv(fullfile(rd, 'fault_study.csv'));
    if isempty(F)
        r.faults_detected_ok = NaN;  r.faults_total = NaN;
        [r.t_det_current_IFOC, r.t_det_current_DTC, r.speed_err_open_IFOC_remedy, r.speed_err_open_DTC] = deal(NaN);
    else
        r.faults_detected_ok = sum(F(:,5) > 0.5);  r.faults_total = size(F, 1);
        q = @(d, f, fm, rm, col) pick(F, F(:,1) == d & F(:,2) == f & F(:,3) == fm & F(:,4) == rm, col);
        r.t_det_current_IFOC = q(1, 2, 1, 1, 6);  r.t_det_current_DTC = q(2, 2, 1, 1, 6);
        r.speed_err_open_IFOC_remedy = q(1, 3, 1, 1, 9);  r.speed_err_open_DTC = q(2, 3, 1, 1, 9);
        r.ripple_cur_fault_ratio_IFOC = q(1, 2, 1, 1, 8)/q(1, 2, 1, 1, 7);
        r.ripple_cur_fault_ratio_DTC  = q(2, 2, 1, 1, 8)/q(2, 2, 1, 1, 7);
    end
    % ---- AGV (sections 9 + 10 C)
    A = trytable(fullfile(rd, 'agv_all_flux.csv'));
    for d = {'IFOC', 'DTC'}
        for fl = {'rated', 'analytic LUT', 'ML'}
            nm = ['E_Wh_healthy_' strrep(strrep(fl{1}, 'analytic ', ''), ' ', '') '_' d{1}];
            r.(nm) = agv_get(A, d{1}, fl{1}, 'healthy', 'E_Wh');
        end
        r.(['AGV_saving_LUT_pct_' d{1}]) = 100*(1 - r.(['E_Wh_healthy_LUT_' d{1}])/r.(['E_Wh_healthy_rated_' d{1}]));
        r.(['AGV_completed_' d{1}]) = agv_count(A, d{1});
    end
    % ---- 6 Nov 2026: detector calibration, false alarms in healthy AGV missions, classifiers
    S = tryload(fullfile(rd, 'det_cal.mat'));
    for d = {'IFOC', 'DTC'}
        r.(['det_kw_' d{1}]) = getn(S, {'det', d{1}, 'kw'});
        r.(['det_ki_' d{1}]) = getn(S, {'det', d{1}, 'ki'});
        r.(['AGV_healthy_limp_' d{1}]) = NaN;
        if ~isempty(A)
            try
                h = strcmp(A.drive, d{1}) & strcmp(A.fault, 'healthy');
                r.(['AGV_healthy_limp_' d{1}]) = sum(A.limp(h) > 0.5);
            catch
            end
        end
    end
    pd_ = fullfile(base_dir, mot.run_id, 'python_out');
    for tag = {'', '_aug'}
        Tm = [];
        f = fullfile(pd_, ['table_fault_models' tag{1} '.csv']);
        if exist(f, 'file'), try, Tm = readtable(f, 'VariableNamingRule', 'preserve'); catch, end, end
        nm = ['clf' strrep(tag{1}, '_', '_') ];
        cols = {'macro_F1', 'F1_CI_low', 'F1 unseen speed/load', 'F1 unseen 30 % fault', 'recall size 30 %'};
        keys = {'F1_best', 'F1_CI_low', 'F1_unseen_op', 'F1_unseen_30pct', 'recall_30pct'};
        for c = 1:numel(cols), r.([nm '_' keys{c}]) = NaN; end
        r.([nm '_best_model']) = '';
        if ~isempty(Tm) && any(strcmp(Tm.Properties.VariableNames, 'macro_F1'))
            [~, ib] = max(Tm.macro_F1);
            if any(strcmp(Tm.Properties.VariableNames, 'model')), r.([nm '_best_model']) = char(string(Tm.model(ib))); end
            for c = 1:numel(cols)
                if any(strcmp(Tm.Properties.VariableNames, cols{c})), r.([nm '_' keys{c}]) = Tm.(cols{c})(ib); end
            end
        end
    end
    % ---- fairness CHECK 2 (DTC at matched 5 kHz, load step)
    Fm = trytable(fullfile(rd, 'table_fsw_matched.csv'));
    r.matched_rms_ratio_load = NaN;
    if ~isempty(Fm)
        try
            a = Fm.Te_ripple_rms(strcmp(Fm.cycle, 'load_step') & strcmp(Fm.drive, 'IFOC'));
            b = Fm.Te_ripple_rms(strcmp(Fm.cycle, 'load_step') & strncmp(Fm.drive, 'DTC (matched', 12));
            r.matched_rms_ratio_load = b(1)/a(1);
        catch
        end
    end
    C{end+1} = r; %#ok<AGROW>
end
if isempty(C), T = []; fprintf('collect_motor_summary: no motor folders yet\n'); return; end
% union of fields, in first-seen order
fn = {};
for k = 1:numel(C), f = fieldnames(C{k}); fn = [fn; f(~ismember(f, fn))]; end %#ok<AGROW>
out = fullfile(base_dir, 'summary_all_motors.csv');
fid = fopen(out, 'w');
fprintf(fid, '%s\n', strjoin(fn', ','));
for k = 1:numel(C)
    v = cell(1, numel(fn));
    for j = 1:numel(fn)
        if isfield(C{k}, fn{j}), x = C{k}.(fn{j}); else, x = NaN; end
        if ischar(x), v{j} = ['"' strrep(x, '"', '""') '"']; else, v{j} = sprintf('%.6g', x); end
    end
    fprintf(fid, '%s\n', strjoin(v, ','));
end
fclose(fid);
fprintf('Wrote %s (%d motors)\n', out, numel(C));
T = C;
end

% ---------------------------------------------------------------------
function S = tryload(f)
S = struct();
if exist(f, 'file'), try, S = load(f); catch, end, end
end
function D = trycsv(f)
D = [];
if exist(f, 'file'), try, D = csvread(f, 1, 0); catch, end, end
end
function T = trytable(f)
T = [];
if exist(f, 'file'), try, T = readtable(f); catch, end, end
end
function v = getn(S, path)
v = NaN;
try
    x = S;
    for k = 1:numel(path), x = x.(path{k}); end
    v = double(x);
catch
end
end
function v = std_or_nan(x)
if numel(x) > 1, v = std(x); else, v = NaN; end
end
function v = cmp_get(S, d, tu, cy, f)
v = NaN;
try
    k = find(strcmp(S.rows(:,1), d) & strcmp(S.rows(:,2), tu) & strcmp(S.rows(:,3), cy), 1);
    j = find(strcmp(cellstr(S.names), f), 1);
    v = S.Mm(k, j);
catch
end
end
function v = pick(F, sel, col)
v = NaN;  k = find(sel, 1);  if ~isempty(k), v = F(k, col); end
end
function v = agv_get(A, d, fl, fault, col)
v = NaN;
try
    k = find(strcmp(A.drive, d) & strcmp(A.flux, fl) & strcmp(A.fault, fault), 1);
    v = A.(col)(k);
catch
end
end
function n = agv_count(A, d)
n = NaN;
try, n = sum(A.completed(strcmp(A.drive, d)) > 0.5); catch, end
end
