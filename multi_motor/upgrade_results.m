function upgrade_results(motor_dir, res_dir, ds_dir, py_dir)
%UPGRADE_RESULTS  Move the results that the 6 Nov 2026 code changes to <motor>/old_v1 (once).
%
%   The changes (realistic sensors and warm motor in the fault and AGV studies, partial
%   sensor faults in the dataset, per-motor detector thresholds, torque-reserve flux guard,
%   ZN relay test for large motors, flux-model fit rule, fault-notebook evaluation) make
%   these results out of date:
%     results : fault_study.csv, AGV missions (agv_*.mat, agv_all_flux.csv, agv_ml_flux.csv),
%               ML flux in the drives (efficiency_ml_*.csv, dynamic_ml.*)
%     dataset : fault_windows.mat (+ checkpoint)
%     python  : deploy_flux_model.json and the fault-classifier tables (both notebooks run again)
%     ZN      : zn_params.mat and comparison_rq1_rq2.mat, only if the ZN Ki was NaN (large motors)
%   They are MOVED (not deleted) to <motor>/old_v1/... and the pipeline makes them again.
%   Tuning, flux sweeps, LUT and steady efficiency are kept. A file results_version.txt
%   marks the motor as done, so this runs only once per motor.
ver = 'v8 13 Nov 2026: realistic sensors, partial faults, detector calibration, flux guard, rated flux after any fault, three-sensor Kirchhoff check (switched on)';
vf = fullfile(res_dir, 'results_version.txt');
if exist(vf, 'file')
    txt = fileread(vf);
    if startsWith(strtrim(txt), 'v8'), return; end
    if startsWith(strtrim(txt), 'v6') || startsWith(strtrim(txt), 'v7')
        % v7 had the Kirchhoff check switched off by mistake (default_params order), so v7 = v6
        % v6 -> v7: new phase-a fault logic: redo detector calibration, fault study and AGV
        old = fullfile(motor_dir, ['old_' strtok(strtrim(txt))]);
        n = move_files(res_dir, {'det_cal.mat', 'fault_study.csv', 'agv_results.mat', 'agv_partial.mat', ...
            'agv_ml_results.mat', 'agv_ml_partial.mat', 'agv_all_flux.csv', 'agv_ml_flux.csv'}, fullfile(old, 'results'));
        fid = fopen(vf, 'w');  fprintf(fid, '%s\n%d files moved to %s\n', ver, n, old);  fclose(fid);
        fprintf('upgrade_results: %d files moved to %s\n', n, old);
        return;
    end
    if startsWith(strtrim(txt), 'v5')
        % v5 -> v6: rated flux also after a current-sensor or open-phase fault: redo fault study and AGV
        old = fullfile(motor_dir, 'old_v5');
        n = move_files(res_dir, {'fault_study.csv', 'agv_results.mat', 'agv_partial.mat', 'agv_ml_results.mat', ...
            'agv_ml_partial.mat', 'agv_all_flux.csv', 'agv_ml_flux.csv'}, fullfile(old, 'results'));
        fid = fopen(vf, 'w');  fprintf(fid, '%s\n%d v5 files moved to %s\n', ver, n, old);  fclose(fid);
        fprintf('upgrade_results: %d v5 files moved to %s\n', n, old);
        return;
    end
    if startsWith(strtrim(txt), 'v4')
        % v4 -> v5: motors first run with v2 kept the v2 speed noise (5x too high) in
        % tuned_params.mat (upgrade_params did not refresh it); redo their realistic parts
        n = 0;  old = fullfile(motor_dir, 'old_v4');
        tf = fullfile(res_dir, 'tuned_params.mat');
        if exist(tf, 'file')
            T = load(tf, 'Pi_best');
            if isfield(T.Pi_best, 'meas') && T.Pi_best.meas.sig_w > 2e-4*T.Pi_best.m.wm_rated
                n = n + move_files(res_dir, {'det_cal.mat', 'fault_study.csv', 'agv_results.mat', 'agv_partial.mat', ...
                    'agv_ml_results.mat', 'agv_ml_partial.mat', 'agv_all_flux.csv', 'agv_ml_flux.csv'}, fullfile(old, 'results'));
                n = n + move_files(ds_dir, {'fault_windows.mat', 'ckpt_fault_windows.mat'}, fullfile(old, 'dataset'));
                pyf = dir(fullfile(py_dir, '*'));
                pyn = {pyf(~[pyf.isdir]).name};
                n = n + move_files(py_dir, pyn(startsWith(pyn, {'table_fault', 'fault_', 'fig_fault', '02_fault'})), ...
                    fullfile(old, 'python_out'));
            end
        end
        fid = fopen(vf, 'w');  fprintf(fid, '%s\n%d v4 files (old speed noise) moved to %s\n', ver, n, old);  fclose(fid);
        if n > 0, fprintf('upgrade_results: %d files made with the old speed noise moved to %s\n', n, old); end
        return;
    end
    if startsWith(strtrim(txt), 'v3')
        % v3 -> v4: only the speed-sensor-fault behaviour changed (rated flux in limp mode)
        old = fullfile(motor_dir, 'old_v3');
        n = move_files(res_dir, {'fault_study.csv', 'agv_results.mat', 'agv_partial.mat', 'agv_ml_results.mat', ...
            'agv_ml_partial.mat', 'agv_all_flux.csv', 'agv_ml_flux.csv'}, fullfile(old, 'results'));
        fid = fopen(vf, 'w');  fprintf(fid, '%s\n%d v3 files moved to %s\n', ver, n, old);  fclose(fid);
        fprintf('upgrade_results: %d v3 files moved to %s\n', n, old);
        return;
    end
    if startsWith(strtrim(txt), 'v2')
        % made with the v2 speed noise (5 x too high): redo only what uses realistic sensors
        old = fullfile(motor_dir, 'old_v2');
        mv = @(dir_, names, sub) move_files(dir_, names, fullfile(old, sub));
        n = mv(res_dir, {'det_cal.mat', 'fault_study.csv', 'agv_results.mat', 'agv_partial.mat', ...
            'agv_ml_results.mat', 'agv_ml_partial.mat', 'agv_all_flux.csv', 'agv_ml_flux.csv'}, 'results');
        n = n + mv(ds_dir, {'fault_windows.mat', 'ckpt_fault_windows.mat'}, 'dataset');
        pyf = dir(fullfile(py_dir, '*'));
        pyn = {pyf(~[pyf.isdir]).name};
        n = n + mv(py_dir, pyn(startsWith(pyn, {'table_fault', 'fault_', 'fig_fault', '02_fault'})), 'python_out');
        fid = fopen(vf, 'w');  fprintf(fid, '%s\n%d v2 files moved to %s\n', ver, n, old);  fclose(fid);
        fprintf('upgrade_results: %d v2 files moved to %s\n', n, old);
        return;
    end
end
old = fullfile(motor_dir, 'old_v1');
mv = @(dir_, names, sub) move_files(dir_, names, fullfile(old, sub));
n = 0;
n = n + mv(res_dir, {'fault_study.csv', 'agv_results.mat', 'agv_partial.mat', 'agv_ml_results.mat', ...
    'agv_ml_partial.mat', 'agv_all_flux.csv', 'agv_ml_flux.csv', 'efficiency_ml_IFOC.csv', ...
    'efficiency_ml_DTC.csv', 'dynamic_ml.csv', 'dynamic_ml.mat', 'det_cal.mat'}, 'results');
n = n + mv(ds_dir, {'fault_windows.mat', 'ckpt_fault_windows.mat'}, 'dataset');
pyf = dir(fullfile(py_dir, '*'));
pyn = {pyf(~[pyf.isdir]).name};
pyn = pyn(startsWith(pyn, {'deploy_flux_model', 'table_fault', 'fault_', 'fig_fault', '02_fault', ...
                           '01_flux', 'best_flux_model', 'table_flux', 'flux_model_comparison'}));
n = n + mv(py_dir, pyn, 'python_out');
% ZN baseline: redo when the relay test gave no period (Ki NaN)
zf = fullfile(res_dir, 'zn_params.mat');
if exist(zf, 'file')
    Z = load(zf, 'zn_ifoc', 'zn_dtc');
    bad = @(v) isempty(v) || ~isfinite(v(1));
    if bad(Z.zn_ifoc.Ki_w) || bad(Z.zn_dtc.Ki_w)
        n = n + mv(res_dir, {'zn_params.mat', 'comparison_rq1_rq2.mat'}, 'results');
    end
end
fid = fopen(vf, 'w');  fprintf(fid, '%s\n%d out-of-date files moved to %s\n', ver, n, old);  fclose(fid);
if n > 0, fprintf('upgrade_results: %d out-of-date files moved to %s\n', n, old); end
end

function n = move_files(src, names, dst)
n = 0;
for k = 1:numel(names)
    f = fullfile(src, names{k});
    if exist(f, 'file') == 2
        if ~exist(dst, 'dir'), mkdir(dst); end
        movefile(f, fullfile(dst, names{k}), 'f');
        n = n + 1;
    end
end
end
