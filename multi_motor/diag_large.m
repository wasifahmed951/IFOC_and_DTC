function diag_large(motors)
%DIAG_LARGE  Why do healthy AGV missions of the large motors raise fault flags, and why does
%   the LUT flux not save energy on V460_H? Writes nothing; prints a few lines per case.
%
%   diag_large                      % V460_H_ID1060, V575_H_ID1060
%   diag_large({'V400_200kW_ID812'})
%   Run from the "Electrical Drive" folder after run_all_motors (needs tuned_params.mat with the
%   detector calibration). Uses the same noise seed as step 9. About 1-3 min per mission.
if nargin < 1, motors = {'V460_H_ID1060', 'V575_H_ID1060'}; end
setup_project();
I = log_index();
names = {'speed', 'current', 'open'};
for k = 1:numel(motors)
    S = load(fullfile('results_motors', motors{k}, 'results', 'tuned_params.mat'), 'Pi_best', 'Pd_best');
    D = {S.Pi_best, S.Pd_best};  tag = {'IFOC', 'DTC'};
    for d = 1:2
        for fm = [1 3]
            P = D{d};  P.ctrl.flux_mode = fm;  P.agv.fault_type = 0;  P.ctrl.fd_on = 1;
            P = realistic_conditions(P, 300 + 10*d, true);
            c = P.ctrl;  m = P.m;
            r = run_agv(P, 'simulink');
            fprintf('\n%s %s flux %d: completed %d, limp %d, %.2f Wh, %.1f s\n', motors{k}, tag{d}, fm, ...
                r.M.completed, r.M.limp, r.M.E_Wh, r.M.mission_time);
            LP = {r.lpL, r.lpR};  LC = {r.lcL, r.lcR};  side = {'left', 'right'};
            for s = 1:2
                lp = LP{s};  lc = LC{s};  t = r.t(1:size(lc, 1));
                run_ = abs(lc(:, I.c.w_ref)) > 0.1*m.wm_rated;
                ew = abs(lc(:, I.c.w_ref) - lp(:, I.p.w));
                fprintf('  %-5s psi_ref >= 95 %% rated: %4.1f %% of driving time | |e_w| > trans_dw: %4.1f %% | Te_ref at limit: %4.1f %%\n', ...
                    side{s}, 100*mean(lc(run_, I.c.psi_ref) >= 0.95*m.psi_r_rated), 100*mean(ew(run_) > c.trans_dw), ...
                    100*mean(abs(lc(run_, I.c.Te_ref)) >= 0.98*c.Te_max));
                for q = 1:3
                    i = find(lc(:, 10 + q) > 0.5, 1);
                    if isempty(i), continue; end
                    w0 = max(1, i - round(0.05/(t(2) - t(1))));
                    ri = abs(lp(w0:i, I.p.ia_m) - lc(w0:i, I.c.ia_hat));
                    rw = abs(lp(w0:i, I.p.w_m) - lc(w0:i, I.c.w_est));
                    fprintf(['  %-5s %s flag at t = %.2f s | w = %.1f, w_ref = %.1f rad/s | Te_ref %.0f N m | ' ...
                             'last 50 ms: |ia_m - ia_hat| max %.2f x res_i_thr, |w_m - w_est| max %.2f x res_w_thr | |ia| %.0f A\n'], ...
                        side{s}, names{q}, t(i), lp(i, I.p.w), lc(i, I.c.w_ref), lc(i, I.c.Te_ref), ...
                        max(ri)/c.res_i_thr, max(rw)/c.res_w_thr, max(abs(lp(w0:i, I.p.ia))));
                end
            end
            clear r
        end
    end
end
end
