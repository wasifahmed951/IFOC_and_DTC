function [P, info] = run_zn_relay(P, engine)
%RUN_ZN_RELAY  Ziegler-Nichols speed-PI tuning from a relay-feedback test.
%   The speed PI is replaced by a relay (+/- relay_T around the load torque),
%   the speed oscillates, and from its amplitude a and period Pu:
%       Ku = 4*relay_T/(pi*a),  Kp = 0.45*Ku,  Ki = 0.54*Ku/Pu   (ZN PI rule)
%   IFOC current loops keep the pole-zero-cancellation design of default_params.
if nargin < 2, engine = 'simulink'; end
Pr = P;
Pr.ctrl.speed_mode = 2;
T_load = 0.25*P.m.T_rated;
Pr.ctrl.relay_bias = T_load + P.m.B*0.5*P.m.wm_rated;
I = log_index();
% Large motors (6 Nov 2026): magnetise and ramp with the motor's own time scale
% (scale_time; no change for the thesis motor), and analyse the last 0.7 s x kmech, so the
% 90-200 kW motors (Ki_w was NaN: no full relay period in the window) get a ZN baseline.
[~, kmech] = scenario_time_scale(P);
for Tend = [1.6 3.2]                     % second try: a longer relay test
    scen = make_scenario('steady', Pr, struct('w', 0.5*P.m.wm_rated, 'T', T_load, 'Tend', Tend + 0.7*(kmech - 1), ...
                                              'scale_time', true));
    res = run_sim(Pr, scen, engine);
    % a cut-off simulation (MATLAB stopped, crash) must not be saved as a ZN result
    if isempty(res.t) || res.t(end) < scen.Tend - 0.01
        error('run_zn_relay:aborted', 'ZN relay test ended at t = %.3f s of %.1f s (simulation cut off); nothing saved.', ...
            max([res.t(:); 0]), scen.Tend);
    end
    ix = res.t > scen.Tend - 0.7*kmech;
    w = res.lp(ix, I.p.w);  t = res.t(ix);
    a = (max(w) - min(w))/2;
    wc = w - mean(w);
    zc = find(wc(1:end-1) < 0 & wc(2:end) >= 0);
    Pu = mean(diff(t(zc)));
    if ~isempty(a) && isfinite(a) && a > 0 && numel(zc) >= 3 && isfinite(Pu) && Pu > 0, break; end
    fprintf('ZN relay test: no clean oscillation in %.1f s (a = %g, %d periods)\n', Tend, a, max(numel(zc)-1, 0));
end
if isempty(a) || ~isfinite(a) || a <= 0
    error('run_zn_relay:noosc', 'ZN relay test gave no speed oscillation; nothing saved.');
end
if ~isfinite(Pu)
    warning('ZN relay test: period not found, Ki_w will be NaN (known for very large motors).');
end
Ku = 4*Pr.ctrl.relay_T/(pi*a);
P.ctrl.Kp_w = 0.45*Ku;
P.ctrl.Ki_w = 0.54*Ku/Pu;
info = struct('a', a, 'Pu', Pu, 'Ku', Ku, 'Kp_w', P.ctrl.Kp_w, 'Ki_w', P.ctrl.Ki_w, 'res', res);
fprintf('ZN relay test: a = %.3f rad/s, Pu = %.4f s, Ku = %.3f -> Kp_w = %.4f, Ki_w = %.3f\n', ...
    a, Pu, Ku, P.ctrl.Kp_w, P.ctrl.Ki_w);
end
