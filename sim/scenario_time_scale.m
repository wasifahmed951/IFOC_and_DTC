function [kmag, kmech] = scenario_time_scale(P)
%SCENARIO_TIME_SCALE  How much slower a motor magnetises and accelerates than the thesis motor.
%   kmag  = max(1, tau_r / tau_r_thesis)      rotor time constant Lr/Rr (flux build-up)
%   kmech = max(1, t_m / t_m_thesis)          t_m = J*w_rated/T_rated (time to rated speed
%                                             at rated torque)
%   Both are exactly 1 for the 4 kW thesis motor, so its scenarios are unchanged.
%   Used by make_scenario ('steady' and 'fault' with opt.scale_time = true) for the
%   catalog motors of the multi-motor study: on the 45-200 kW motors (t_m up to 7.9x and
%   tau_r up to 9.6x the thesis motor) the thesis timing loaded the motor before its rotor
%   flux existed and asked for more than the torque limit to follow the speed ramp, so the
%   steady-state window was reached before steady state (found 3 Nov 2026).
th = struct('Rr', 1.395, 'Llr', 0.005839, 'Lm_rated', 0.1722, 'J', 0.0131, 'Prated', 4000, 'nrated', 1430);
[tau, tm] = consts(P.m);  [tau0, tm0] = consts(th);
kmag  = max(1, tau/tau0);
kmech = max(1, tm/tm0);
end

function [tau, tm] = consts(m)
tau = (m.Llr + m.Lm_rated)/m.Rr;
wr = m.nrated*2*pi/60;
tm = m.J*wr/(m.Prated/wr);
end
