function det = calibrate_detectors(Pi, Pd, Pi_new, Pd_new, engine)
%CALIBRATE_DETECTORS  Fault-detector thresholds of one catalog motor, from healthy runs.
%
%   det = calibrate_detectors(Pi_best, Pd_best, Pi_new, Pd_new, engine)
%   Pi_best/Pd_best : tuned drives with the flux LUT (upgrade_params already applied)
%   Pi_new/Pd_new   : default_params of the motor (the unscaled thresholds)
%
%   The thesis thresholds were set on the 4 kW motor with ideal sensors. On the catalog
%   motors healthy AGV missions were flagged as faulty (11, 45, 200 kW, 460/575 V M and H;
%   found 5 Nov 2026), and real sensors add noise. Here every drive runs healthy cases
%   under realistic conditions (sensor noise, 5 % resistance error; realistic_conditions):
%     AGV mission at rated and at LUT flux (stops and restarts at every station), and the
%     fault-study scenario without a fault at rated and LUT flux.
%   If a detector fires, its thresholds are raised by 30 % and all cases are run again
%   (at most 5 rounds). The speed detector (residual + third difference) and the phase-a
%   detector (current residual + third difference, also used for the open phase) are
%   scaled separately. When a scale had to be raised, 15 % margin is added at the end.
%   The seeds (9001-9004) are not used anywhere else, so the fault study and the AGV
%   missions are evaluated on other noise.
%
%   det.IFOC / det.DTC: kw, ki (threshold factors), rounds, history (text)
if nargin < 5, engine = 'simulink'; end
D = {Pi, Pd};  Dn = {Pi_new, Pd_new};  tags = {'IFOC', 'DTC'};
I = log_index();
fcol = [I.c.f_speed I.c.f_cur I.c.f_open];
step_k = 1.3;  margin = 1.15;  max_rounds = 5;   % at most x3.7 (x4.3 with margin): higher
% thresholds miss real faults (7 Nov 2026: x9.4 on the 200 kW DTC); remaining false alarms are reported
for d = 1:2
    kw = 1;  ki = 1;  hist = {};
    for round_ = 1:max_rounds
        P0 = upgrade_params(D{d}, Dn{d}, struct('kw', kw, 'ki', ki));
        P0.ctrl.fd_on = 1;
        fired = zeros(1, 3);  names = {};
        cases = {'agv', 1, 9001; 'agv', 3, 9002; 'fault', 1, 9003; 'fault', 3, 9004};
        for c = 1:size(cases, 1)
            P = P0;  P.ctrl.flux_mode = cases{c, 2};
            P = realistic_conditions(P, cases{c, 3});
            try
                switch cases{c, 1}
                    case 'agv'
                        P.agv.fault_type = 0;
                        r = run_agv(P, engine);
                        f = max([r.lcL(:, fcol); r.lcR(:, fcol)], [], 1);
                    otherwise
                        r = run_sim(P, make_scenario('fault', P, struct('fault', 'none', 'scale_time', true)), engine);
                        f = max(r.lc(:, fcol), [], 1);
                end
            catch err
                fprintf(2, '   detector calibration %s %s flux %d failed: %s\n', tags{d}, cases{c,1}, cases{c,2}, err.message);
                f = zeros(1, 3);
            end
            if any(f > 0.5)
                names{end+1} = sprintf('%s/flux %d', cases{c,1}, cases{c,2}); %#ok<AGROW>
            end
            fired = max(fired, f > 0.5);
            clear r
        end
        line = sprintf('round %d: kw %.2f ki %.2f -> false alarms: speed %d, current %d, open %d %s', ...
            round_, kw, ki, fired(1), fired(2), fired(3), strjoin(names, ', '));
        fprintf('   %s %s\n', tags{d}, line);
        hist{end+1} = line; %#ok<AGROW>
        if ~any(fired), break; end
        if fired(1), kw = kw*step_k; end
        if fired(2) || fired(3), ki = ki*step_k; end
    end
    if any(fired)
        warning('calibrate_detectors:notclean', '%s: false alarms remain after %d rounds (kw %.2f, ki %.2f)', ...
            tags{d}, max_rounds, kw, ki);
    end
    if kw > 1, kw = kw*margin; end
    if ki > 1, ki = ki*margin; end
    fprintf('   -> %s thresholds: speed x %.2f, phase a x %.2f\n', tags{d}, kw, ki);
    det.(tags{d}) = struct('kw', kw, 'ki', ki, 'rounds', round_, 'clean', ~any(fired), 'history', {hist});
end
end
