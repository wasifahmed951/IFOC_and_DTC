function P = default_params(ctrl_type, mot)
%DEFAULT_PARAMS  All parameters for the induction-motor drive thesis.
%   P = default_params('IFOC')  or  P = default_params('DTC')
%
%   P = default_params('IFOC', mot)  catalog motor of the multi-motor study
%   (mot = one row of multi_motor/motor_run_list.csv, read by read_motor_list.m).
%   The motor, inverter, current-dependent controller settings and the AGV are
%   then scaled to that motor (see apply_motor below); every per-unit setting
%   (test cycles, torque limit 1.5 x rated, flux range, PWM 5 kHz, sample times)
%   stays as in the thesis. Without mot nothing changes.
%
%   Motor: 4 kW, 400 V (line, rms), 50 Hz, 4-pole squirrel-cage machine.
%   The electrical parameters are the Simscape "4 kW, 400 V, 50 Hz,
%   1430 rpm" preset values. The saturation curve and core-loss
%   coefficients are PLACEHOLDERS: replace them with values fitted to
%   your machine's no-load test (see README, section "Parameters").
%
%   Every field is numeric (no strings) so the struct can be passed to
%   MATLAB Function blocks as a Simulink parameter.

if nargin < 1, ctrl_type = 'IFOC'; end
if nargin < 2, mot = []; end

%% ---------------- Motor (per phase, referred to stator) ----------------
m.Rs   = 1.405;      % stator resistance [Ohm]
m.Rr   = 1.395;      % rotor resistance [Ohm]
m.Lls  = 0.005839;   % stator leakage [H]
m.Llr  = 0.005839;   % rotor leakage [H]
m.Lm_rated = 0.1722; % magnetizing inductance at rated flux (secant) [H]
m.p    = 2;          % pole pairs
m.J    = 0.0131;     % rotor inertia [kg m^2]
m.B    = 0.002985;   % viscous friction [N m s]
m.Prated = 4000;     % [W]
m.nrated = 1430;     % [rpm]
m.Vll    = 400;      % [V rms, line]
m.fn     = 50;       % [Hz]
th = m;              % thesis motor, reference for the scaling of a catalog motor
sc = struct('psi', 1, 'i', 1, 'z', 1);   % flux, current and impedance scale vs the thesis motor
if ~isempty(mot)
    m.Rs = mot.Rs;  m.Rr = mot.Rr;  m.Lls = mot.Lls;  m.Llr = mot.Llr;  m.Lm_rated = mot.Lm;
    m.p = mot.p;  m.J = mot.J;  m.B = mot.F;
    m.Prated = mot.Prated_W;  m.nrated = mot.nrated_rpm;  m.Vll = mot.Vll;  m.fn = mot.fn;
    sc.psi = mot.psim_Wb/0.9516;          % rated air-gap flux vs thesis motor (0.9516 Wb)
    sc.i   = mot.IN_A/7.994;              % rated current vs thesis motor (7.994 A rms)
    sc.z   = (mot.Vll/th.Vll)/sc.i;       % impedance base vs thesis motor
end

% Saturation: secant inductance  Lms(|psi_m|) = Lm0 / (1 + a*(|psi_m|/psi_k)^b)
% Lm0 is chosen so that Lms(psi_k) = Lm_rated.
m.sat_on = 1;        % 1 = saturation modelled, 0 = linear (Lm = Lm_rated)
m.sat_a  = 0.15;     % PLACEHOLDER: fit to no-load test
m.sat_b  = 6;        % PLACEHOLDER: fit to no-load test
m.psi_k  = 0.95*sc.psi; % knee = rated air-gap flux (peak, amplitude-invariant) [Wb]
m.Lm0    = m.Lm_rated * (1 + m.sat_a);

% Derived
m.Ls = m.Lls + m.Lm_rated;
m.Lr = m.Llr + m.Lm_rated;
m.sigma = 1 - m.Lm_rated^2/(m.Ls*m.Lr);
m.tau_r = m.Lr/m.Rr;
m.wm_rated = m.nrated*2*pi/60;          % [rad/s mech]
m.T_rated  = m.Prated/m.wm_rated;       % [N m]  (about 26.7)
m.psi_r_rated = 0.95*sc.psi;            % rated rotor flux (peak) [Wb]
m.I_max = 20*sc.i;                      % current limit (peak per phase) [A]

% Core loss  P_fe = (kh*fe + ke*fe^2) * |psi_m|^2   (PLACEHOLDERS, ~120 W at rated)
m.kh = 1.86;     % [W/(Hz Wb^2)]
m.ke = 0.016;    % [W/(Hz^2 Wb^2)]
if ~isempty(mot)
    % same hysteresis/eddy split as the thesis motor, scaled so that the core loss at the
    % rated point equals the catalog-fit core loss (column Pfe_W)
    kc = mot.Pfe_W/((m.kh*m.fn + m.ke*m.fn^2)*mot.psim_Wb^2);
    m.kh = kc*m.kh;  m.ke = kc*m.ke;
end
P.m = m;

%% ---------------- Inverter ----------------
inv.Vdc  = 600;      % DC link [V]
inv.fsw  = 5000;     % IFOC carrier frequency [Hz]
inv.Vce0 = 1.0;      % IGBT/diode threshold voltage [V]
inv.rce  = 0.04;     % IGBT/diode slope resistance [Ohm]
inv.Esw  = 1.2e-3;   % switching energy per transition pair at Vref, Iref [J]
inv.Vref = 600;
inv.Iref = 10;
if ~isempty(mot)
    % Devices sized for the motor current. Thesis IGBT: Esw = 0.5*Vref*Iref*t_sw with
    % t_sw = 0.4 us (1.2 mJ at 600 V, 10 A), Vce0 = 1 V, rce = 0.04 Ohm at 7.99 A rated.
    inv.Vdc = mot.Vdc;  inv.Vref = mot.Vdc;  inv.Iref = 10*sc.i;
    if strcmpi(mot.inverter, 'MOSFET')
        % low-voltage battery inverter: no threshold voltage, R_ds(on) chosen for 1 %
        % conduction loss at rated current, faster switching (0.1 us)
        inv.Vce0 = 0;  inv.rce = 0.01*m.Prated/(3*mot.IN_A^2);  t_sw = 0.1e-6;
    else
        inv.Vce0 = 1.0;  inv.rce = 0.04/sc.i;  t_sw = 0.4e-6;
        if mot.Vdc > 900, t_sw = 0.8e-6; end          % 1700 V class devices
    end
    inv.Esw = 0.5*inv.Vref*inv.Iref*t_sw;
end
P.inv = inv;

%% ---------------- Simulation ----------------
s.h_max     = 50e-6;   % max RK4 step inside a PWM segment [s]
s.sat_iter  = 3;       % fixed-point iterations for saturation
s.log_decim = 1;       % To Workspace decimation (1 = every step)
P.sim = s;

%% ---------------- Controller (common) ----------------
c.type = 1;                         % 1 = IFOC, 2 = DTC
if strcmpi(ctrl_type,'DTC'), c.type = 2; end
c.Ts_ifoc = 1/(2*inv.fsw);          % double-update PWM: 100 us
c.Ts_dtc  = 25e-6;                  % DTC sampling: 40 kHz
c.Ts = c.Ts_ifoc; if c.type == 2, c.Ts = c.Ts_dtc; end

% Speed loop (both drives). Placeholder gains; tuning replaces them.
c.Kp_w = 1.0;        % [N m / (rad/s)]
c.Ki_w = 20;         % [N m / rad]
c.Te_max = 1.5*m.T_rated;
c.speed_mode = 1;    % 1 = PI, 2 = relay (Ziegler-Nichols relay test)
c.relay_T = 0.3*m.T_rated;   % relay amplitude [N m]
c.relay_h = 0.5;             % relay hysteresis [rad/s]
c.relay_bias = 0;            % torque bias during relay test [N m]

% IFOC current loops: pole-zero cancellation at bandwidth wbw
wbw = 2*pi*500;
c.Kp_i = wbw*m.sigma*m.Ls;
c.Ki_i = wbw*(m.Rs + m.Rr*(m.Lm_rated/m.Lr)^2);
c.ctrl_sat_aware = 1;        % controller uses Lms(psi) instead of Lm_rated

% DTC hysteresis bands (calibrate with calibrate_dtc_bands.m)
c.h_psi = 0.0070;    % flux band [Wb]  (calibrated to ~5 kHz average switching)
c.h_T   = 1.05;      % torque band [N m] (calibrated to ~5 kHz average switching)
if ~isempty(mot)     % starting values for calibrate_dtc_bands, scaled to the motor
    c.h_psi = 0.0070*sc.psi;
    c.h_T   = 1.05*m.T_rated/26.7113;
end
c.wc_int = 1.0;      % (no longer used by DTC; kept for reference) [rad/s]
c.wc_cm  = 2*pi*2;   % DTC flux observer crossover: current model below ~2 Hz,
                     % voltage model above [rad/s]

% Flux reference
c.flux_mode = 1;     % 1 = rated, 2 = fixed value, 3 = look-up table, 4 = MLP
c.psi_fixed = m.psi_r_rated;
c.psi_min   = 0.35*m.psi_r_rated;
c.psi_rate  = 5.0*sc.psi; % max flux-reference slope [Wb/s]
c.trans_dw  = 0.05*m.wm_rated;   % speed error that counts as a transient [rad/s]
c.trans_dT  = 0.25*m.T_rated;    % torque-ref jump that counts as a transient [N m]
c.trans_hold = 0.15; % hold rated flux this long after a transient [s]
c.flux_guard = 0;    % torque-reserve guard of the reduced-flux modes (DTC), see ctrl_step
c.psi_db = 0;        % dead band of the flux reference [Wb] (0 = none), see ctrl_step
c.limp_flux = 0;     % 1 = rated flux after any detected fault (speed sensor, current sensor, open phase)
if ~isempty(mot)
    % 6 Nov 2026: with LUT/ML flux the 90-200 kW DTC drives were pulled out of control by a
    % load step or a start from low flux (torque asked before the rotor flux existed: 4x
    % rated current, the speed collapsed). The guard limits the DTC torque command to what
    % the present rotor flux gives at the current limit.
    c.flux_guard = 1;
    c.psi_db = 0.01*m.psi_r_rated;
    c.limp_flux = 1;
end

% Observers
c.Ko = 10*sc.z;      % current-observer correction gain [Ohm]
if ~isempty(mot)
    c.Ko_r = 0;      % rotor-flux correction of the observer [Ohm], set by calibrate_observer
end
c.mras_Kp = 400;     % MRAS PI (normalised)
c.mras_Ki = 4e4;
c.mras_wc = 2*pi*1;  % LPF in the MRAS voltage model [rad/s]

% Fault detection
c.fd_on       = 1;                 % 1 = detection and reconfiguration active
c.tdo_w_thr   = 0.2*m.wm_rated;    % third-difference threshold, speed [rad/s]
c.tdo_i_thr   = 6*sc.i;            % third-difference threshold, current [A]
c.res_w_thr   = 0.15*m.wm_rated;   % speed residual threshold [rad/s]
c.res_i_thr   = 2.5*sc.i;          % current residual threshold [A]
c.res_N       = 40;                % consecutive samples above threshold
c.open_thr    = 0.5*sc.i;          % |ia| below this [A] ...
c.open_ref    = 3.0*sc.i;          % ... while |ia_ref| above this [A]
c.open_N_time = 4e-3;              % ... for this long [s]
c.kcl_check   = double(~isempty(mot));  % 1 = three-sensor Kirchhoff check for phase a (catalog motors only;
                                   % 13 Nov 2026: set here, after the catalog block, so it is not overwritten)
c.kcl_thr     = 1.7*sc.i;          % |ia_m + ib_m + ic_m| above this [A] (~15 % of rated peak current)
c.remedy_open = 1;                 % IFOC: 1 = connect neutral + remap voltages
c.derate_open = 0.5;               % torque-limit factor after an open phase
c.derate_sensor = 1.0;             % torque-limit factor after a sensor fault
P.ctrl = c;

%% ---------------- Sensors and plant mismatch (6 Nov 2026) ----------------
% Off by default (ideal sensors, plant = controller model), as in the thesis runs.
% realistic_conditions.m switches them on for the fault study, the fault dataset and the
% AGV missions of the multi-motor study. Values: Hall-type current sensors and a
% high-resolution encoder as in industrial drives.
Ipk = sqrt(2)*7.994*sc.i;            % rated peak current [A]
meas.on       = 0;
meas.seed     = 1;
meas.sig_i    = 0.005*Ipk;           % current noise, 1 sigma (0.5 % of rated peak) [A]
meas.off_i    = 0.005*Ipk;           % offset, uniform +- (fixed per run) [A]
meas.gain_err = 0.01;                % gain error, uniform +-1 % (fixed per run, per phase)
meas.Ifs      = 1.25*m.I_max;        % ADC full scale +-Ifs [A]
meas.bits     = 12;                  % ADC resolution
% speed: high-resolution encoder with the usual ~1 ms speed filter of the drive, seen as
% white noise at the 10 kHz control rate (7 Nov 2026: 5e-4 was too high: on the 90-200 kW
% motors, Kp_w ~ 1e3 N m s/rad turned it into 15 % rated torque noise, which kept the flux
% LUT in its 'transient' hold (rated flux all the time) and raised false current alarms)
meas.sig_w    = 1e-4*m.wm_rated;     % speed noise, 1 sigma [rad/s]
meas.q_w      = 2e-5*m.wm_rated;     % speed resolution [rad/s]
P.meas = meas;
P.plant = struct('kRs', 1, 'kRr', 1);  % plant Rs, Rr = controller value x k (warm motor > 1)

%% ---------------- Flux look-up table (filled by build_flux_lut) ----------------
lut.w  = linspace(0.1, 1.0, 10) * m.wm_rated;     % [rad/s]
lut.T  = linspace(0.05, 1.0, 10) * m.T_rated;     % [N m]
lut.psi = m.psi_r_rated * ones(10,10);            % rotor flux [Wb] (rows = w, cols = T)
P.lut = lut;

%% ---------------- MLP weights (filled later from Python) ----------------
% y = W2 * tanh(W1 * x_n + b1) + b2,  x_n = (x - x_mu)./x_sd,  psi = y*y_sd + y_mu
nh = 10;
mlp.W1 = zeros(nh,2); mlp.b1 = zeros(nh,1);
mlp.W2 = zeros(1,nh); mlp.b2 = 0;
mlp.x_mu = [0.5*m.wm_rated; 0.5*m.T_rated]; mlp.x_sd = [0.3*m.wm_rated; 0.3*m.T_rated];
mlp.y_mu = m.psi_r_rated; mlp.y_sd = 0.1;
P.mlp = mlp;

%% ---------------- AGV (robotics case study) ----------------
a.m_robot   = 800;     % robot mass [kg]        PLACEHOLDER: take from a datasheet
a.m_payload = 1500;    % towed payload [kg]     PLACEHOLDER
a.r_wheel   = 0.15;    % wheel radius [m]
a.W_track   = 0.70;    % track width [m]
a.G         = 20;      % gear ratio motor:wheel
a.eta_g     = 0.95;    % gear efficiency
a.Crr       = 0.015;   % rolling-resistance coefficient
a.v_max     = 1.0;     % [m/s]
a.a_max     = 0.4;     % [m/s^2]
a.a_lat     = 0.3;     % lateral acceleration limit in corners [m/s^2]
a.L_look    = 0.8;     % pure-pursuit look-ahead [m]
a.dwell     = 3.0;     % stop time at each station [s]
a.E_batt_Wh = 10000;   % usable battery energy [Wh]
a.v_limp    = 0.4;     % speed limit in limp-home mode [m/s]
a.Lx        = 12;      % route length [m]
a.Ly        = 6;       % route width [m]
a.t_start   = 0.4;     % wait for magnetisation before moving [s]
a.Tend      = 80;      % maximum mission time [s]
a.fault_type = 0;      % 0 none, 1 speed sensor, 2 phase-a current sensor, 3 open phase a
a.fault_side = 2;      % 1 left motor, 2 right motor
a.fault_time = 20;     % [s]
a.log_decim  = 20;     % log every 20th sample in AGV runs
if ~isempty(mot)
    % Same per-unit duty for every motor: the gear keeps v_max at the same fraction of
    % rated speed, and robot + payload mass scale so the rolling and acceleration torques
    % are the same fraction of rated torque as for the 4 kW thesis motor.
    wr_th = th.nrated*2*pi/60;  Tr_th = th.Prated/wr_th;
    a.G = 20*m.wm_rated/wr_th;
    ks = (m.T_rated/Tr_th)*(a.G/20);
    a.m_robot = 800*ks;  a.m_payload = 1500*ks;
    % wait until the rotor flux exists before moving (0.4 s on the thesis motor)
    kmag = max(1, ((m.Llr + m.Lm_rated)/m.Rr)/((th.Llr + th.Lm_rated)/th.Rr));
    a.t_start = 0.4*kmag;
end
P.agv = a;
end
