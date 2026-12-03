# Multi-motor study: how to run it

`run_all_motors.m` (in the `Electrical Drive` folder) runs the complete thesis pipeline, from the
first step to the last, for every motor in `multi_motor/motor_run_list.csv`. The CSV is made
from `Motor_Simulation_Dataset_Final_2.xlsx`. The same table is the **Run list** sheet of
`Motor_Simulation_Dataset_Final_3.xlsx`.

## 1. Motors (39)

| Group | Motors | Where the circuit comes from |
|---|---|---|
| 400 V, 50 Hz | 9 from the *Sim shortlist* sheet: 1.1, 2.2, 4, 7.5, 11, 22, 45, 90 and 200 kW | Catalog-fitted circuit, unchanged |
| 460 V, 60 Hz | 2.2, 11 and 90 kW Siemens 1LE1 | Catalog-fitted 460 V circuit, unchanged |
| 575 V, 60 Hz | The same three motors | 460 V circuit rewound, k = 575/460 |
| 230 V AC | 0.37, 1.5 and 3 kW (WEG W22 nameplates) | 400 V circuit in delta, k = 230/400 |
| 690 V AC | 4, 11 and 90 kW (Motovario, WEG, ABB M3BP nameplates) | 400 V circuit in star, k = 690/400 (for the ABB motor: the same model's 400 V circuit) |
| 24, 48, 60, 72 and 80 V DC | 3 battery motors per voltage (low, medium, heavy) | Nearest-kW 400 V catalog circuit rewound for V_LL = V_dc/1.5 |
| 108 and 144 V DC | The 3 motors of the survey (15 kW) | Three different 15 kW catalog circuits, rewound |

Rewinding by k scales R and L by k², I by 1/k and ψ by k. Power, speed, torque, J, core loss
and friction stay the same. In the thesis, call the battery motors **voltage-scaled catalog
variants**, not models of the real battery motors. Those have no published circuit data.

## 2. What is scaled for each motor (`default_params(drive, mot)`)

The thesis motor is unchanged: `default_params('IFOC')` gives exactly the same struct as before.

**Motor**
- Rs, Rr, Lls, Llr, Lm, J, F, p, P, n, V and f are taken from the run list.
- psi_r_rated, psi_k, the flux slope and h_psi scale with ψm / 0.9516.
- kh and ke keep the thesis hysteresis/eddy split and are scaled so the rated core loss equals the catalog-fit value.

**Current-dependent settings** (scale with I_N / 7.994 A)
- Current limit, current thresholds of the fault detector.
- Inverter conduction resistance and the switching-loss reference current.
- Observer gain Ko, which scales with the impedance base.

**Inverter**
- DC link 600 V for 400 V. For AC motors V_dc = 1.5·V_LL; for battery motors V_dc is the battery voltage.
- IGBT above 150 V (1700 V class above 900 V), MOSFET for battery voltages (no threshold voltage, 1 % conduction loss at rated current).

**Tuning bounds** (`tuning_bounds.m`) are shifted so they mean the same bandwidths:
- speed loop by J / J_thesis;
- current loop by the pole-zero design values σLs and Rs + Rr(Lm/Lr)².

**AGV**
- The gear ratio keeps v_max at the same fraction of rated speed.
- Robot and payload mass scale with rated torque, so every motor sees the same per-unit duty (about 5 % torque while cruising).

**Unchanged for every motor**
- Test cycles (per unit), torque limit 1.5·T_N, flux range 0.4–1.0, PWM 5 kHz.
- IFOC Ts 100 µs, DTC Ts 25 µs.
- Cost function, budget, seeds and fault scenarios.

**Fix in `ctrl_step.m`**
- The controller had three absolute flux constants (0.05 Wb, 1e-3 Wb² and 0.01 Wb/s). They are now multiplied by ψ_rated/0.95.
- On the 24 V motor (ψ ≈ 0.04 Wb) the old constants made the controller use a saturated Lm and flagged false faults.
- For the thesis motor the factor is exactly 1, and the results are bit-identical (checked).

**New step 1: observer calibration** (`calibrate_observer.m`)
- On motors with a long rotor time constant, the phase-a current observer used by the fault detector drifted after transients. On the 11 kW motor this flagged a healthy drive as a current-sensor fault.
- A rotor-flux correction gain Ko_r is therefore chosen per motor. It is the smallest gain that keeps the healthy residual below 40 % of the threshold, which is the margin of the thesis motor.
- Ko_r = 0 is the original observer, and the thesis motor always uses Ko_r = 0.

## 3. Order of the steps for each motor

| Step | What it does | Result file (in `results_motors/<run_id>/results`) |
|---|---|---|
| 0 | Motor parameters | `motor_params.mat`, `motor_info.json` |
| 1 | Observer calibration (new) | `observer_cal.mat` |
| 2 | DTC bands to 5 kHz | `dtc_bands.mat` |
| 3 | Ziegler–Nichols relay test | `zn_params.mat` |
| 4 | GA and PSO, 600 evaluations × 5 seeds | `tuning_runs.mat`, `tuned_params.mat` |
| 5 | ZN / GA / PSO on 3 test cycles | `comparison_rq1_rq2.mat` |
| 6 | Flux sweep, analytic LUT, efficiency | `flux_sweep_*.csv`, `efficiency_*.csv` |
| 7 | Fault study | `fault_study.csv` |
| 8 | Fault dataset | `../dataset/fault_windows.mat` |
| 9 | AGV missions (rated, LUT) | `agv_results.mat` |
| P1 | Python `01_flux_models` → deployed ML flux (lowest CV error among good-fit models) | `../python_out/deploy_flux_model.json` |
| P2 | Python `02_fault_diagnosis` (clean and noise-augmented training) | `../python_out/table_fault_models*.csv` |
| 10 | `run_ml_flux_all`: ML flux in both drives, load step, AGV | `efficiency_ml_*.csv`, `dynamic_ml.csv`, `agv_all_flux.csv` |
| 11 | `fairness_checks` (full mode) | `table_fsw_matched.csv` |
| 12 | `export_tables` | `table_rq1_rq2.csv`, `table_tuning_*.csv` |

After every motor, `results_motors/summary_all_motors.csv` is updated with one row per motor.
It holds ripple, THD, overshoot, load dip, efficiency, flux saving, fault detection, AGV energy
and the matched-5 kHz ripple ratio.

Every step is resumable. If you stop MATLAB, run `run_all_motors` again and it continues.
The thesis folders `results/`, `dataset/` and `python_out/` are not touched.

## 4. Before you start

1. In `run_all_motors.m`, set `PYTHON` to the Python that runs your notebooks, e.g.
   `'C:\Users\ironman\anaconda3\python.exe'`. It needs `nbconvert`; Anaconda has it, otherwise
   run `pip install nbconvert`. Test it first:
   `system('"C:\...\python.exe" -m nbconvert --version')`.
2. Run time with the thesis protocol (`MODE = 'full'`) is about the same as the thesis run for
   **each** motor, so 39 motors take days. Options:
   - `MODE = 'reduced'`: PSO with 1 seed, an 8×6×9 flux sweep and a 96-run fault dataset. About 1/6 of the time.
   - `MODE = 'list'`: uses the `mode` column of the CSV, e.g. full for the 9 motors at 400 V and reduced for the rest.
   - `SELECT = '400 V shortlist'` (or `'48 V DC'`, or a list of run IDs) runs a subset first.
3. If Python fails for a motor, the MATLAB steps still finish. Steps 10–12 wait until the
   notebook output exists, and the next `run_all_motors` picks them up.
