%RUN_ALL_MOTORS  Multi-motor study: the whole thesis pipeline, first step to last, for
%   every motor in multi_motor/motor_run_list.csv (made from Motor_Simulation_Dataset_Final_2.xlsx).
%
%   39 motors:
%     * 400 V, 50 Hz : the 9 motors of the "Sim shortlist" sheet (1.1-200 kW, catalog circuits)
%     * 3 motors for every other voltage: 24, 48, 60, 72, 80, 108/144 V DC (battery, rewound
%       catalog motors), 230 V and 690 V AC (delta/star of a 400 V catalog motor),
%       460 V and 575 V 60 Hz (catalog-fitted 460 V motors, 575 V rewound)
%
%   Per motor, in the order of main_run_all.m:
%     0 motor parameters  2 DTC bands to 5 kHz  3 Ziegler-Nichols  4 GA/PSO tuning
%     5 ZN/GA/PSO comparison  6 flux sweep + analytic LUT + efficiency  7 fault study
%     8 fault dataset  9 AGV missions  P1 Python flux models  P2 Python fault classifiers
%     10 ML flux in the drives (run_ml_flux_all)  11 fairness checks  12 tables
%   then results_motors/summary_all_motors.csv (one row per motor) is written.
%
%   RESUMABLE: every step of every motor saves its result file and is skipped when that
%   file exists. Stop MATLAB at any time and run run_all_motors again: it continues.
%   The thesis motor (results/, python_out/, dataset/) is never touched.
%
%   Run from the "Electrical Drive" folder:   run_all_motors
%   (edit the SETTINGS block below first: at least PYTHON)

function run_all_motors()
clc;
setup_project();
worker_setup(true);
%% ======================= SETTINGS =======================
ENGINE   = 'simulink';     % 'simulink' (thesis models) or 'matlab' (same code, no Simulink)
PARALLEL = false;           % parsim / parallel GA-PSO when the Parallel Computing Toolbox exists
MODE     = 'full';         % 'full'    = thesis protocol for every motor (~13,600 simulations per motor)
                           % 'reduced' = PSO 1 seed, coarser sweep, smaller fault dataset (~2,300 per motor)
                           % 'list'    = use the "mode" column of motor_run_list.csv per motor
SELECT   = 'all';          % 'all', a group: '400 V shortlist' / 'other voltage',
                           % a voltage class: e.g. '48 V DC', or a cell array of run_id values
RUN_PYTHON    = true;      % run the two notebooks automatically for each motor
PYTHON        = 'python';  % Python that has jupyter, torch, xgboost (e.g. 'C:\Users\ironman\anaconda3\python.exe')
FAULT_ML_RUNS = [0 1];     % 02_fault_diagnosis: 0 = clean training, 1 = noise-augmented (thesis ran both)
RUN_FAIRNESS  = true;      % fairness_checks per motor (full mode only)
LIST_FILE     = fullfile('multi_motor', 'motor_run_list.csv');
OUT_DIR       = fullfile(pwd, 'results_motors');
%% =========================================================

if ~exist(OUT_DIR, 'dir'), mkdir(OUT_DIR); end
L = read_motor_list(LIST_FILE);
sel = true(size(L));
if iscell(SELECT)
    sel = ismember({L.run_id}, SELECT);
elseif ~strcmpi(SELECT, 'all')
    sel = strcmp({L.group}, SELECT) | strcmp({L.voltage_class}, SELECT);
end
L = L(sel);
log_file = fullfile(OUT_DIR, sprintf('log_all_motors_%s.txt', datestr(now, 'yyyymmdd_HHMM')));
diary(log_file);  diary on;
cleanup = onCleanup(@() restore_default_dirs());   %#ok<NASGU> also after an error or Ctrl+C
% 6 Nov 2026: sensor noise + warm motor in the fault study, fault dataset and AGV missions
% (realistic_conditions); main_run_all (thesis) is not affected
setappdata(0, 'EDS_REALISTIC', true);
% old copies in the main folder would be used instead of multi_motor\ (MATLAB takes the
% current folder first) and miss the 6 Nov 2026 changes
for f = {'run_motor_pipeline.m', 'calibrate_observer.m'}
    if exist(fullfile(pwd, f{1}), 'file')
        error('run_all_motors: delete the old copy of %s in the main folder (the one in multi_motor\\ is used).', f{1});
    end
end

% Simulink models (once), as in main_run_all; rebuilt if made before 6 Nov 2026 (27-value log)
if strcmpi(ENGINE, 'simulink'), ensure_models(); end
if PARALLEL && has_toolbox('pct')
    pool = gcp();  wait(parfevalOnAll(pool, @worker_setup, 0));
end

fprintf('\n=============== MULTI-MOTOR RUN: %d motors, mode %s ===============\n', numel(L), MODE);
fprintf('%-20s %-16s %9s %8s %8s  %s\n', 'run_id', 'class', 'kW', 'V_LL', 'V_dc', 'base motor');
for k = 1:numel(L)
    fprintf('%-20s %-16s %9.4g %8.4g %8.4g  %s\n', L(k).run_id, L(k).voltage_class, L(k).Prated_W/1e3, ...
        L(k).Vll, L(k).Vdc, L(k).base_model);
end

status = cell(numel(L), 3);
for k = 1:numel(L)
    mot = L(k);
    mode_k = MODE;  if strcmpi(MODE, 'list'), mode_k = mot.mode; end
    opts = struct('engine', ENGINE, 'parallel', PARALLEL, 'mode', mode_k, ...
        'motor_dir', fullfile(OUT_DIR, mot.run_id), 'run_python', RUN_PYTHON, 'python', PYTHON, ...
        'fault_ml_runs', FAULT_ML_RUNS, 'run_fairness', RUN_FAIRNESS, 'diary_file', log_file);
    fprintf('\n\n######## [%d/%d] %s  (%s, %s) ########\n', k, numel(L), mot.run_id, mot.voltage_class, mode_k);
    t0 = tic;
    try
        info = run_motor_pipeline(mot, opts);
        status(k, :) = {mot.run_id, info.status, toc(t0)/3600};
    catch err
        % one motor must not stop the others; the error and where it happened go to the log
        fprintf(2, '\n%s FAILED: %s\n', mot.run_id, err.message);
        for s = err.stack(1:min(5, end))'
            fprintf(2, '   in %s (line %d)\n', s.name, s.line);
        end
        status(k, :) = {mot.run_id, ['FAILED: ' err.message], toc(t0)/3600};
    end
    diary(log_file);  diary on;
    try
        collect_motor_summary(OUT_DIR, read_motor_list(LIST_FILE));  % summary is updated after every motor
    catch err
        fprintf(2, 'summary not written: %s\n', err.message);
    end
end

fprintf('\n=============== STATUS ===============\n');
for k = 1:size(status, 1)
    fprintf('%-20s %6.2f h  %s\n', status{k,1}, status{k,3}, status{k,2});
end
fprintf('\nSummary table: %s\n', fullfile(OUT_DIR, 'summary_all_motors.csv'));
diary off
end

function restore_default_dirs()
% back to the thesis-motor folders, so main_run_all & co. are not redirected afterwards
results_dir('');  dataset_dir('');  pyout_dir('');
if isappdata(0, 'EDS_REALISTIC'), rmappdata(0, 'EDS_REALISTIC'); end
end

