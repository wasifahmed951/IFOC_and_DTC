function [Pi, Pd, info] = calibrate_observer(Pi, Pd, engine)
%CALIBRATE_OBSERVER  Rotor-flux correction gain Ko_r of the phase-a current observer.
%
%   The fault detector compares the phase-a sensor with an observer that is corrected
%   only through the phase-b current. On the thesis motor its healthy residual peaks at
%   about 38 % of the detection threshold (0.96 A of 2.5 A on the tuning cycle). Catalog
%   motors with a longer rotor time constant (lower per-unit Rr) let observer errors decay
%   more slowly: on the 11 kW motor the healthy residual exceeded the threshold and a
%   healthy drive was flagged as a current-sensor fault (checked 1 Nov 2026).
%
%   This step runs the healthy tuning cycle (detection off) with the thesis-tuned gains
%   scaled to the motor and picks the smallest Ko_r = g*Ko, g in [0 0.5 1 2 4 8], for
%   which the residual of BOTH drives stays below 40 % of the threshold, i.e. the same
%   margin as on the thesis motor. g = 0 is the original observer.
if nargin < 3, engine = 'simulink'; end
G = [0 0.5 1 2 4 8];
lim = 0.40;
[~, ubi] = tuning_bounds(Pi);  [~, ubd] = tuning_bounds(Pd);
Ri = apply_gains(Pi, log10([9.5065 1000 17.495 50119]) + (ubi - [1 3 2.3 4.7]));
Rd = apply_gains(Pd, log10([9.8365 996.11]) + (ubd - [1 3]));
Ri.ctrl.fd_on = 0;  Rd.ctrl.fd_on = 0;
I = log_index();
frac = NaN(numel(G), 2);
for j = 1:numel(G)
    D = {Ri, Rd};
    for d = 1:2
        P = D{d};  P.ctrl.Ko_r = G(j)*P.ctrl.Ko;
        try
            r = run_sim(P, make_scenario('tuning', P), engine);
            ix = r.t > 0.3;
            e = max(abs(r.lp(ix, I.p.ia) - r.lc(ix, I.c.ia_hat)));
            if ~isfinite(e), e = Inf; end
        catch
            e = Inf;
        end
        frac(j, d) = e/P.ctrl.res_i_thr;
    end
    fprintf('   observer Ko_r = %.2g*Ko: healthy residual = %.0f %% (IFOC), %.0f %% (DTC) of the threshold\n', ...
        G(j), 100*frac(j,1), 100*frac(j,2));
    if all(frac(j,:) <= lim), break; end
end
if all(isinf(frac(~isnan(frac))))
    error('calibrate_observer:sim', 'every calibration run failed: check the engine and the model');
end
ok = find(all(frac <= lim, 2), 1);
if isempty(ok)
    % No gain reaches the margin (the DTC residual is dominated by hysteresis switching
    % and hardly depends on Ko_r): take the SMALLEST gain within 3 percentage points of
    % the best one, instead of the largest gain for a 1-point gain in margin.
    mx = max(frac, [], 2);
    ok = find(mx <= min(mx) + 0.03, 1);
    fprintf('   no Ko_r gives %.0f %% margin; using g = %g (%.0f %%, best possible %.0f %%)\n', ...
        100*lim, G(ok), 100*mx(ok), 100*min(mx));
end
Pi.ctrl.Ko_r = G(ok)*Pi.ctrl.Ko;  Pd.ctrl.Ko_r = G(ok)*Pd.ctrl.Ko;
info = struct('g', G(ok), 'Ko_r', Pi.ctrl.Ko_r, 'G_tried', G(1:size(frac,1)), 'residual_frac', frac, 'limit', lim);
fprintf('   -> Ko_r = %.3g Ohm (g = %g)\n', Pi.ctrl.Ko_r, G(ok));
end
