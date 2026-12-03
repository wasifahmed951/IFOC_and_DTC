"""Run the two notebooks for every motor of the multi-motor study, outside MATLAB.

Use with RUN_PYTHON = false in run_all_motors.m. MATLAB makes the inputs (flux sweeps, fault
dataset); this script runs, for each motor in results_motors/ whose inputs are ready,
    01_flux_models.ipynb      -> python_out/deploy_flux_model.json  (ML flux for step 10)
    02_fault_diagnosis.ipynb  -> python_out/table_fault_models.csv and ..._aug.csv
exactly as run_motor_pipeline does (same EDS_* variables, same output names). Finished
notebooks are skipped, so it can be stopped and started again.

    cd "...\\Electrical Drive"
    python python\\run_python_all.py            # one pass over all motors
    python python\\run_python_all.py --watch    # keep going, every 10 min, until all are done

A motor is used only after MATLAB has upgraded it (results_version.txt starts with 'v4' or 'v5'),
otherwise old inputs could be used. When this script and MATLAB are both done, run
run_all_motors once more: it does step 10 (ML flux in the drives) and the tables.
"""
import os, sys, time, subprocess, csv
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent          # the "Electrical Drive" folder
BASE = ROOT / 'results_motors'
RUNS = [0, 1]                                          # 02 notebook: clean and noise-augmented training


def motors():
    with open(ROOT / 'multi_motor' / 'motor_run_list.csv', newline='') as f:
        return [r['run_id'] for r in csv.DictReader(f)]


def settled(p, age=120):
    """file exists and has not been written for `age` s (MATLAB may still be saving it)"""
    return p.exists() and time.time() - p.stat().st_mtime > age


def run_nb(name, out_dir, tag, env):
    cmd = [sys.executable, '-m', 'nbconvert', '--to', 'notebook', '--execute',
           '--ExecutePreprocessor.timeout=-1', '--output-dir', str(out_dir),
           '--output', f'{Path(name).stem}_executed{tag}', str(ROOT / 'python' / name)]
    print(time.strftime('%H:%M:%S'), 'running', name, tag, flush=True)
    t0 = time.time()
    r = subprocess.run(cmd, env={**os.environ, **env}, capture_output=True, text=True)
    if r.returncode == 0:
        print(f'   finished in {(time.time() - t0) / 60:.1f} min', flush=True)
    else:
        print(f'   FAILED (exit {r.returncode}):\n{r.stderr[-3000:]}', flush=True)
    return r.returncode == 0


def one_pass():
    """returns the number of notebooks still to run"""
    todo = 0
    for m in motors():
        d = BASE / m
        res, py, ds = d / 'results', d / 'python_out', d / 'dataset'
        vf = res / 'results_version.txt'
        if not vf.exists() or not vf.read_text().strip().startswith(('v4', 'v5', 'v6', 'v7', 'v8')):
            todo += 1
            continue                                   # MATLAB has not upgraded this motor yet
        py.mkdir(parents=True, exist_ok=True)
        env = {'EDS_ROOT': str(ROOT), 'EDS_RESULTS': str(res), 'EDS_PYOUT': str(py),
               'EDS_DATASET': str(ds), 'EDS_MOTOR_JSON': str(res / 'motor_info.json'), 'EDS_BATCH': '1'}
        if not (py / 'deploy_flux_model.json').exists():
            if settled(res / 'flux_opt_IFOC.csv') and settled(res / 'flux_opt_DTC.csv'):
                print(f'\n=== {m}: 01_flux_models', flush=True)
                run_nb('01_flux_models.ipynb', py, '', env)
            if not (py / 'deploy_flux_model.json').exists():
                todo += 1
        for aug in RUNS:
            tag = '_aug' if aug else ''
            if (py / f'table_fault_models{tag}.csv').exists():
                continue
            if settled(ds / 'fault_windows.mat'):
                print(f'\n=== {m}: 02_fault_diagnosis{tag}', flush=True)
                run_nb('02_fault_diagnosis.ipynb', py, tag, {**env, 'EDS_AUGMENT_NOISE': str(aug)})
            if not (py / f'table_fault_models{tag}.csv').exists():
                todo += 1
    return todo


if __name__ == '__main__':
    watch = '--watch' in sys.argv
    while True:
        left = one_pass()
        print(f'\n{time.strftime("%H:%M:%S")}  notebooks still waiting for MATLAB or failed: {left}', flush=True)
        if not watch or left == 0:
            break
        time.sleep(600)
