function scen = make_scenario(name, P, opt)
%MAKE_SCENARIO  Test cycles used throughout the thesis.
%
%   scen = make_scenario(name, P)          or  make_scenario(name, P, opt)
%
%   name:
%     'tuning'     magnetise, speed step 0 -> 0.5 rated at 0.2 s (25% load),
%                  load step 25% -> 100% at 0.7 s, end 1.0 s   (cost function cycle)
%     'step_rated' speed step 0 -> rated at 0.2 s with 50% load, end 1.0 s   (test a)
%     'load_step'  ramp to rated speed, load 25% -> 100% at 0.8 s, end 1.3 s (test b)
%     'reversal'   +0.5 -> -0.5 rated speed at 0.7 s, 10% load, end 1.4 s    (test c)
%     'steady'     ramp to opt.w [rad/s] with load opt.T [N m], end opt.Tend (test d)
%     'fault'      0.5 rated speed, opt.T load (default 50%), fault opt.fault at
%                  opt.t_fault (default 0.8 s), end opt.Tend (default 1.3 s)   (test e)
%                  opt.fault = 'none' | 'speed' | 'current' | 'open'
%
%   scen.ref is an N x 6 matrix sampled at P.ctrl.Ts:
%     [w_ref, T_load, f_speed, f_cur, f_open, J_extra]
%   scen.win holds the time windows used by compute_metrics.

if nargin < 3, opt = struct(); end
m = P.m;  Ts = P.ctrl.Ts;
wr = m.wm_rated;  Tr = m.T_rated;
scen.name = name;
win = struct('t_step', NaN, 'step_from', 0, 'step_to', 0, 't_load', NaN, ...
             'ss', [NaN NaN], 'ss2', [NaN NaN], 'itae', [NaN NaN], 't_fault', NaN);
switch lower(name)
    case 'tuning'
        Tend = 1.0;
        wfun = @(t) (t >= 0.2)*0.5*wr;
        Tfun = @(t) (t >= 0.2)*0.25*Tr + (t >= 0.7)*0.75*Tr;
        win.t_step = 0.2; win.step_from = 0; win.step_to = 0.5*wr;
        win.t_load = 0.7; win.ss = [0.55 0.7]; win.itae = [0.2 1.0];
    case 'step_rated'
        Tend = 1.0;
        wfun = @(t) (t >= 0.2)*wr;
        Tfun = @(t) (t >= 0.2)*0.5*Tr;
        win.t_step = 0.2; win.step_from = 0; win.step_to = wr;
        win.ss = [0.8 1.0]; win.itae = [0.2 1.0];
    case 'load_step'
        Tend = 1.3;
        wfun = @(t) min(max((t - 0.2)/0.3, 0), 1)*wr;
        Tfun = @(t) (t >= 0.2)*0.25*Tr + (t >= 0.8)*0.75*Tr;
        win.t_load = 0.8; win.ss = [1.1 1.3]; win.ss2 = [0.6 0.8]; win.itae = [0.8 1.3];
    case 'reversal'
        Tend = 1.4;
        wfun = @(t) min(max((t - 0.2)/0.2, 0), 1)*0.5*wr - (t >= 0.7)*wr;
        Tfun = @(t) (t >= 0.2)*0.1*Tr*sign(wfun(t));
        win.t_step = 0.7; win.step_from = 0.5*wr; win.step_to = -0.5*wr;
        win.ss = [1.2 1.4]; win.itae = [0.7 1.4];
    case 'steady'
        w0 = getf(opt, 'w', 0.5*wr);  T0 = getf(opt, 'T', 0.25*Tr);
        Tend = getf(opt, 'Tend', 1.0);
        % opt.scale_time (multi-motor study): magnetise for 0.1 s * kmag before the load
        % and the speed ramp start, and stretch the ramp by kmech; the steady window is
        % still the last 0.25 s. kmag = kmech = 1 for the thesis motor (no change).
        [t0, kr] = time_scale(P, opt);
        tr = t0 + abs(w0)/wr*0.3*kr;
        Tend = Tend + (t0 - 0.1) + abs(w0)/wr*0.3*(kr - 1);
        if tr > t0
            wfun = @(t) min(max((t - t0)/(tr - t0), 0), 1)*w0;
        else
            wfun = @(t) 0*t;
        end
        Tfun = @(t) (t >= t0)*T0;
        win.ss = [Tend - 0.25, Tend];
    case 'fault'
        T0 = getf(opt, 'T', 0.5*Tr);
        [t0, kr] = time_scale(P, opt);
        shift = (t0 - 0.1) + 0.3*(kr - 1);
        Tend = getf(opt, 'Tend', 1.3) + shift;
        tf = getf(opt, 't_fault', 0.8) + shift;
        wfun = @(t) min(max((t - t0)/(0.3*kr), 0), 1)*0.5*wr;
        Tfun = @(t) (t >= t0)*T0;
        win.t_fault = tf; win.ss = [tf - 0.2, tf]; win.ss2 = [Tend - 0.2, Tend];
    otherwise
        error('make_scenario: unknown scenario %s', name);
end
N = round(Tend/Ts);
t = (0:N-1)'*Ts;
ref = zeros(N, 6);
for k = 1:N
    ref(k,1) = wfun(t(k));
    ref(k,2) = Tfun(t(k));
end
if strcmpi(name, 'fault')
    ftype = getf(opt, 'fault', 'none');
    col = 0;
    switch lower(ftype)
        case 'speed',   col = 3;
        case 'current', col = 4;
        case 'open',    col = 5;
    end
    if col > 0, ref(t >= win.t_fault, col) = 1; end
    scen.fault = ftype;
else
    scen.fault = 'none';
end
scen.Tend = Tend;
scen.t = t;
scen.ref = ref;
scen.win = win;
scen.sl_ref = [t, ref];          % From Workspace format for Simulink
end

function [t0, kr] = time_scale(P, opt)
% start of load/ramp and ramp stretch factor (see scenario_time_scale)
t0 = 0.1;  kr = 1;
if getf(opt, 'scale_time', false)
    [kmag, kmech] = scenario_time_scale(P);
    t0 = 0.1*kmag;  kr = kmech;
end
end

function v = getf(s, f, d)
if isfield(s, f), v = s.(f); else, v = d; end
end
