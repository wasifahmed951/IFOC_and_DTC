function diag_cur(motors)
%DIAG_CUR  Why does IFOC use 4-40x the energy after a current-sensor fault at LUT/ML flux?
%   diag_cur                    % V144dc_C_ID431 and V24dc_L_ID95
%   diag_cur({'V230_L_ID32'})
%   Runs the AGV mission with a phase-a current-sensor fault (IFOC, rated and LUT flux, same
%   noise seed as step 9) and prints, for the faulty wheel: when the fault was injected and
%   flagged, the flux, the real phase-a current against the observer estimate used after the
%   fault, and the energy before and after the fault. Writes nothing. About 1 min per mission.
if nargin < 1, motors = {'V144dc_C_ID431', 'V24dc_L_ID95'}; end
setup_project();
I = log_index();
for k = 1:numel(motors)
    S = load(fullfile('results_motors', motors{k}, 'results', 'tuned_params.mat'), 'Pi_best');
    for fm = [1 3]
        P = S.Pi_best;  P.ctrl.flux_mode = fm;  P.agv.fault_type = 2;  P.ctrl.fd_on = 1;
        P = realistic_conditions(P, 300 + 10*1 + 2, true);
        r = run_agv(P, 'simulink');
        if P.agv.fault_side == 1, lp = r.lpL; lc = r.lcL; else, lp = r.lpR; lc = r.lcR; end
        t = r.t(1:size(lc, 1));  m = P.m;
        tf = P.agv.fault_time;
        i_det = find(lc(:, I.c.f_cur) > 0.5 | lc(:, I.c.f_open) > 0.5, 1);
        fprintf('\n%s IFOC flux %d: completed %d, limp %d, %.2f Wh\n', motors{k}, fm, r.M.completed, r.M.limp, r.M.E_Wh);
        if isempty(i_det)
            fprintf('   fault at %.2f s, NOT flagged\n', tf);
            continue;
        end
        fprintf('   fault at %.2f s, flagged at %.3f s (%s) | speed %.1f rad/s, |ia| peak in 20 ms %.1f A\n', tf, t(i_det), ...
            ternary(lc(i_det, I.c.f_cur) > 0.5, 'current sensor', 'open phase'), lp(i_det, I.p.w), ...
            max(abs(lp(max(1, i_det - 20):i_det, I.p.ia))));
        for tt = tf + [-0.5 0.05 0.5 2 5 10 20]
            j = find(t >= tt, 1);  if isempty(j), continue; end
            w = max(1, j - 50):j;
            fprintf(['   t %6.2f | w %6.1f ref %6.1f | psi_ref %.3f (rated %.3f) psir %.3f | ' ...
                     'rms ia %6.1f ib %6.1f A | rms(ia - ia_hat) %6.1f A | Te %6.1f\n'], tt, lp(j, I.p.w), lc(j, I.c.w_ref), ...
                lc(j, I.c.psi_ref), m.psi_r_rated, lp(j, I.p.psir), rms(lp(w, I.p.ia)), rms(lp(w, I.p.ib)), ...
                rms(lp(w, I.p.ia) - lc(w, I.c.ia_hat)), lp(j, I.p.Te));
        end
        clear r
    end
end
end

function s = ternary(c, a, b)
if c, s = a; else, s = b; end
end
