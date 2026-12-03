"""Build the multi-motor run list from Motor_Simulation_Dataset_Final_2.xlsx.

    python make_motor_run_list.py  <path to Motor_Simulation_Dataset_Final_2.xlsx>  [out_dir]

Writes  motor_run_list.csv  (read by MATLAB: run_all_motors.m) and
        Motor_Simulation_Dataset_Final_3.xlsx  (the workbook plus a "Run list" sheet).

Selection
  * 400 V, 50 Hz: the 9 motors of the "Sim shortlist" sheet (catalog circuits, k = 1).
  * Every other voltage class: 3 motors (low / medium / heavy where the survey has them).
      - 460 V 60 Hz: 3 catalog-fitted 4-pole motors (real circuits, k = 1).
      - 575 V 60 Hz: the same 3 motors rewound for 575 V (k = 575/460).
      - 230 V and 690 V AC: nameplate motors of the survey. They are the delta / star
        connection of a 400 V motor, so the fitted 400 V circuit is used with k = V/400
        (same model in the catalog if it is there, otherwise the nearest 4-pole kW).
      - Battery classes 24-144 V DC: nameplate motors of the survey (no circuit data).
        Each gets the nearest-kW fitted 4-pole 400 V catalog motor, rewound for the
        battery: line voltage V_LL = V_dc / 1.5 (same ratio as 400 V on 600 V), k = V_LL/400.
        These are "voltage-scaled catalog variants", not models of the real battery motors.
  Rewinding by k:  R, L x k^2,  I / k,  psi x k;  power, speed, torque, J, core and friction loss unchanged.
"""
import sys, math
from pathlib import Path
import pandas as pd

SRC = Path(sys.argv[1]) if len(sys.argv) > 1 else Path('Motor_Simulation_Dataset_Final_2.xlsx')
OUT = Path(sys.argv[2]) if len(sys.argv) > 2 else Path('.')
OUT.mkdir(parents=True, exist_ok=True)

fit = pd.read_excel(SRC, sheet_name='All fitted motors')
fit.columns = [c.strip() for c in fit.columns]
C = {'id': 'ID', 'src': 'Source', 'model': 'Model', 'poles': 'Poles', 'p': 'Pole pairs',
     'V': 'Rated voltage (V, line)', 'f': 'Frequency (Hz)', 'kW': 'Rated power (kW)',
     'n': 'Rated speed (rpm)', 'TN': 'Rated torque (N·m)', 'IN': 'Rated current (A)',
     'eta': 'Efficiency 100% (%)', 'pf': 'Power factor 100%', 'J': 'Inertia J (kg·m²)',
     'Rs': 'Rs (Ω)', 'Rr': "Rr' (Ω)", 'Lls': 'Lls (H)', 'Llr': "Llr' (H)", 'Lm': 'Lm (H)',
     'Pfe': 'Core loss at rated (W)', 'Pfw': 'Friction+windage (W)', 'F': 'Friction factor F (N·m·s)',
     'psim': 'Air-gap flux peak (Wb)', 'grade': 'Fit grade'}
fit = fit.rename(columns={v: k for k, v in C.items()})
fit.index = fit['id'].values

# pool of bases for the rewound variants: fitted, grade A, 400 V 50 Hz, 4-pole, J given
pool = fit[(fit.V == 400) & (fit.f == 50) & (fit.poles == 4) & (fit.grade == 'A') & fit.J.notna()]

def nearest(kW, exclude=(), model_hint=None):
    if model_hint is not None:
        hit = pool[pool.model.str.replace(' ', '').str.contains(model_hint.replace(' ', ''), regex=False)]
        hit = hit[~hit.id.isin(exclude)]
        if len(hit):
            return hit.iloc[0]
    q = pool[~pool.id.isin(exclude)].copy()
    q['d'] = (q.kW.apply(math.log) - math.log(kW)).abs()
    # prefer the same Siemens 1LE1 IE3/IE4 family as the 400 V shortlist when equally close
    q['fam'] = (~q.model.str.contains('1LE1')).astype(int)
    return q.sort_values(['d', 'fam', 'id']).iloc[0]

rows = []
def add(run_id, group, vclass, base, k, Vdc, Vll, fn, inv, note, np_model='', np_kW=None, np_V='', np_rpm='', np_I=''):
    b = base
    rows.append(dict(
        run_id=run_id, group=group, voltage_class=vclass, base_ID=int(b.id), base_model=b.model, base_source=b.src,
        nameplate_model=np_model, nameplate_kW=np_kW, nameplate_V=np_V, nameplate_rpm=np_rpm, nameplate_I=np_I,
        k_scale=k, Vll=Vll, fn=fn, Vdc=Vdc, inverter=inv,
        p=int(b.p), Prated_W=float(b.kW) * 1000, nrated_rpm=float(b.n), TN_Nm=float(b.TN),
        IN_A=float(b.IN) / k, eta_pct=float(b.eta), pf=float(b.pf), J=float(b.J), F=float(b.F),
        Rs=float(b.Rs) * k**2, Rr=float(b.Rr) * k**2, Lls=float(b.Lls) * k**2, Llr=float(b.Llr) * k**2,
        Lm=float(b.Lm) * k**2, psim_Wb=float(b.psim) * k, Pfe_W=float(b.Pfe), Pfw_W=float(b.Pfw), note=note))

# ---------------- 400 V shortlist (sheet "Sim shortlist") ----------------
sl = pd.read_excel(SRC, sheet_name='Sim shortlist', header=None)
hdr = sl.index[sl[0].astype(str).str.strip() == 'ID'][0]
ids = []
for v in sl.loc[hdr + 1:, 0]:
    if isinstance(v, (int, float)) and not pd.isna(v):
        ids.append(int(v))
    elif str(v).strip() == 'Notes':
        break
for i in ids:
    b = fit.loc[i]
    add(f'V400_{b.kW:g}kW_ID{i}'.replace('.', 'p'),
        '400 V shortlist', '400 V AC', b, 1.0, 600.0, 400.0, 50.0, 'IGBT', 'Sim shortlist sheet (catalog circuit)')

# ---------------- 460 V / 575 V 60 Hz (fitted catalog) ----------------
for i, tag in [(899, 'L'), (959, 'M'), (1060, 'H')]:
    b = fit.loc[i]
    add(f'V460_{tag}_ID{i}', 'other voltage', '460 V AC 60 Hz', b, 1.0, 1.5 * 460, 460.0, 60.0, 'IGBT',
        'catalog-fitted 460 V 60 Hz motor (real circuit)')
for i, tag in [(899, 'L'), (959, 'M'), (1060, 'H')]:
    b = fit.loc[i];  k = 575 / 460
    add(f'V575_{tag}_ID{i}', 'other voltage', '575 V AC 60 Hz', b, k, 1.5 * 575, 575.0, 60.0, 'IGBT',
        'the 460 V catalog motor rewound for 575 V (k = 575/460)')

# ---------------- AC nameplate classes mapped to fitted 400 V circuits ----------------
ac = [  # (class, V, tag, nameplate model, kW, rpm, I, model hint for the 400 V base)
    ('230 V AC', 230, 'L', 'WEG W22 IE3 4-pole 71 (12862479)', 0.37, '1385 rpm', '1.72 A', None),
    ('230 V AC', 230, 'M', 'WEG W22 IE3 4-pole 90L (12862526)', 1.5, '1445 rpm', '5.51 A', None),
    ('230 V AC', 230, 'H', 'WEG W22 IE3 4-pole 100L (12975336)', 3.0, '1440 rpm', '10.7 A', None),
    ('690 V AC', 690, 'L', 'Motovario TP112M4 4 230/400-50 (RS 205-2873)', 4.0, '1450 rpm', '', None),
    ('690 V AC', 690, 'M', 'WEG W22 IE3 4-pole 160M (12876272)', 11.0, '1470 rpm', '12.1 A', None),
    ('690 V AC', 690, 'H', 'ABB M3BP 280 SMC 4 (4-pole, IE3)', 90.0, '1485 rpm', '92.2 A', 'M3BP 280 SMC 4'),
]
for vclass, V, tag, npm, kW, rpm, I, hint in ac:
    used = [r['base_ID'] for r in rows if r['voltage_class'] == vclass]
    b = nearest(kW, used, hint)
    add(f'V{V}_{tag}_ID{int(b.id)}', 'other voltage', vclass, b, V / 400, 1.5 * V, float(V), 50.0, 'IGBT',
        f'{"same model" if hint and hint.replace(" ","") in b.model.replace(" ","") else "nearest-kW"} 400 V circuit, '
        f'{"delta" if V < 400 else "star"} connection (k = {V}/400)', npm, kW, f'{V} V', rpm, I)

# ---------------- battery classes (nameplate only) ----------------
dc = [  # (Vdc, class label, tag, nameplate model, kW, rpm, I)
    (24, '24 V DC', 'L', 'YS120HXQ1.224-RY-1 (stacker drive)', 1.2, '2300 rpm', '69 A'),
    (24, '24 V DC', 'M', 'Honest Edrive HL230-AC1600-24-22B', 1.6, '2560 rpm', '78 A'),
    (24, '24 V DC', 'H', 'Honest Edrive HL230-AC2200-24-22B', 2.2, '3352 rpm', '105 A'),
    (48, '48 V DC', 'L', 'Honest Edrive HL254-AC2500-48-24-FD-SM (AGV wheel)', 2.5, '3350 rpm', '60 A'),
    (48, '48 V DC', 'M', 'Honest Edrive HL343-AC4500-48-22 (AGV wheel)', 4.5, '2890 rpm', '107 A'),
    (48, '48 V DC', 'H', 'YS175HXD1148N4-RY (forklift traction)', 11.0, '1780 rpm', '252 A'),
    (60, '60 V DC', 'L', 'YSXQ155H2.560N10-LDY (forklift pump)', 2.5, '1820 rpm', '52 A'),
    (60, '60 V DC', 'M', 'YS155H360H2-DZWC-Z (golf cart)', 3.5, '3000 rpm', '65 A'),
    (60, '60 V DC', 'H', 'YS175HXD860N10-NJ (forklift)', 8.0, '2330 rpm', '160 A'),
    (72, '72 V DC', 'L', 'YS130H272P5-AL (lawn mower)', 2.0, '3000 rpm', '33 A'),
    (72, '72 V DC', 'M', 'YS155HXD572N10-RTZN (forklift)', 5.0, '2300 rpm', '81 A'),
    (72, '72 V DC', 'H', 'YS175HXQ1072H2-YH (forklift drive)', 10.0, '3000 rpm', '147 A'),
    (80, '80 V DC', 'L', 'YS110HZD0.6780J51-LG (stacker)', 0.67, '2170 rpm', ''),
    (80, '80 V DC', 'M', 'YS175HXQ7.780E15-BYD (forklift)', 7.7, '1709 rpm', '132 A'),
    (80, '80 V DC', 'H', 'YS210HXD13.580N10-WK (forklift traction)', 13.5, '1765 rpm', '225 A'),
    (108, '100-150 V DC', 'A', 'Shinegle SGQ-15-108 (EV)', 15.0, '4500 rpm', ''),
    (108, '100-150 V DC', 'B', 'Xinda YS210H1596H61-JT01 (EV / bus)', 15.0, '2200 rpm', ''),
    (144, '100-150 V DC', 'C', 'Xinda YS210H1596H61-JT02 (EV / bus, 144 V winding)', 15.0, '3600 rpm', ''),
]
for Vdc, vclass, tag, npm, kW, rpm, I in dc:
    used = [r['base_ID'] for r in rows if r['voltage_class'] == vclass]   # 3 different machines per class
    b = nearest(kW, used)
    Vll = Vdc / 1.5
    add(f'V{Vdc}dc_{tag}_ID{int(b.id)}', 'other voltage', vclass, b, Vll / 400, float(Vdc), Vll, 50.0, 'MOSFET',
        f'voltage-scaled variant: nearest-kW 400 V catalog motor rewound for V_LL = {Vll:.1f} V (k = {Vll/400:.4f})',
        npm, kW, f'{Vdc} V DC', rpm, I)

R = pd.DataFrame(rows)
R.insert(1, 'order', range(1, len(R) + 1))
R['mode'] = 'full'
R.to_csv(OUT / 'motor_run_list.csv', index=False, float_format='%.10g')
print(R[['run_id', 'voltage_class', 'base_ID', 'base_model', 'Prated_W', 'Vll', 'Vdc', 'IN_A', 'Rs', 'psim_Wb']].to_string())
print(len(R), 'motors ->', (OUT / 'motor_run_list.csv').resolve())

# ---------------- workbook copy with a "Run list" sheet ----------------
import openpyxl
from openpyxl.styles import Font, PatternFill, Alignment
wb = openpyxl.load_workbook(SRC)
if 'Run list' in wb.sheetnames:
    del wb['Run list']
ws = wb.create_sheet('Run list', 1)
BLUE, ORANGE, GREY = 'FF1F4E78', 'FFC55A11', 'FF595959'
cols = [  # (column, header, colour, number format)
    ('order', '#', GREY, '0'), ('run_id', 'Run ID (MATLAB folder)', GREY, '@'), ('group', 'Group', GREY, '@'),
    ('voltage_class', 'Voltage class', GREY, '@'), ('mode', 'Mode (full / reduced)', GREY, '@'),
    ('nameplate_model', 'Nameplate motor (survey)', BLUE, '@'), ('nameplate_kW', 'Nameplate kW', BLUE, '0.00'),
    ('nameplate_V', 'Nameplate voltage', BLUE, '@'), ('nameplate_rpm', 'Nameplate speed', BLUE, '@'),
    ('nameplate_I', 'Nameplate current', BLUE, '@'),
    ('base_ID', 'Base catalog ID', BLUE, '0'), ('base_model', 'Base catalog motor (fitted circuit)', BLUE, '@'),
    ('k_scale', 'Winding scale k = V_LL / V_base', ORANGE, '0.0000'), ('Vll', 'V_LL simulated (V rms)', ORANGE, '0.0'),
    ('fn', 'f (Hz)', BLUE, '0'), ('Vdc', 'DC link (V)', ORANGE, '0.0'), ('inverter', 'Inverter devices', ORANGE, '@'),
    ('p', 'Pole pairs', BLUE, '0'), ('Prated_W', 'P rated (W)', BLUE, '0'), ('nrated_rpm', 'n rated (rpm)', BLUE, '0'),
    ('TN_Nm', 'T rated (N·m)', BLUE, '0.00'), ('IN_A', 'I rated (A, scaled)', ORANGE, '0.00'),
    ('eta_pct', 'η 100 % (%)', BLUE, '0.0'), ('pf', 'pf', BLUE, '0.00'), ('J', 'J (kg·m²)', BLUE, '0.00000'),
    ('F', 'F (N·m·s)', ORANGE, '0.000000'), ('Rs', 'Rs (Ω)', ORANGE, '0.000000'), ('Rr', "Rr' (Ω)", ORANGE, '0.000000'),
    ('Lls', 'Lls (H)', ORANGE, '0.0000000'), ('Llr', "Llr' (H)", ORANGE, '0.0000000'), ('Lm', 'Lm (H)', ORANGE, '0.000000'),
    ('psim_Wb', 'ψm rated (Wb)', ORANGE, '0.0000'), ('Pfe_W', 'Core loss (W)', ORANGE, '0.0'), ('Pfw_W', 'Friction+windage (W)', ORANGE, '0.0'),
    ('note', 'How the motor was made', GREY, '@'),
]
ws.cell(1, 1, 'Multi-motor run list — read by run_all_motors.m (multi_motor/motor_run_list.csv)').font = Font(name='Arial', bold=True, size=13)
ws.cell(2, 1, ('9 motors at 400 V (Sim shortlist) + 3 per other voltage class. Battery and 230/690 V motors use a '
               'fitted 400 V catalog circuit rewound by k: R, L × k², I ÷ k, ψ × k. Blue = catalog / survey, '
               'orange = calculated for the run (by Claude). Edit the CSV "mode" column and set MODE = \'list\' '
               'in run_all_motors.m to run some motors reduced.')).font = Font(name='Arial', size=10)
ws.cell(2, 1).alignment = Alignment(wrap_text=True, vertical='top')
ws.merge_cells(start_row=2, start_column=1, end_row=2, end_column=14);  ws.row_dimensions[2].height = 42
for j, (key, h, col, fmt) in enumerate(cols, 1):
    c = ws.cell(4, j, h)
    c.font = Font(name='Arial', bold=True, color='FFFFFFFF', size=10)
    c.fill = PatternFill('solid', fgColor=col)
    c.alignment = Alignment(wrap_text=True, vertical='center')
    for i, row in enumerate(rows_df := R.to_dict('records'), 5):
        v = row[key]
        if isinstance(v, float) and v != v:
            v = None
        cell = ws.cell(i, j, v)
        cell.font = Font(name='Arial', size=10)
        cell.number_format = fmt
    ws.column_dimensions[openpyxl.utils.get_column_letter(j)].width = {'run_id': 20, 'nameplate_model': 40,
        'base_model': 32, 'note': 70, 'voltage_class': 15, 'group': 15}.get(key, 12)
ws.row_dimensions[4].height = 45
ws.freeze_panes = 'C5'
ws.auto_filter.ref = f'A4:{openpyxl.utils.get_column_letter(len(cols))}{4 + len(R)}'
rm = wb['Read me']
for r in range(1, rm.max_row + 2):
    if rm.cell(r, 1).value and str(rm.cell(r, 1).value).startswith('Nameplate survey'):
        rm.insert_rows(r + 1)
        rm.cell(r + 1, 1, ('Run list — the 39 motors of the multi-motor study (9 at 400 V + 3 for every other voltage), '
                           'with the circuit values the MATLAB run uses (run_all_motors.m). Battery, 230 V and 690 V '
                           'motors are fitted 400 V catalog circuits rewound for that voltage.')).font = Font(name='Arial', size=10)
        break
out = OUT / 'Motor_Simulation_Dataset_Final_3.xlsx'
wb.save(out)
print('wrote', out.resolve())
