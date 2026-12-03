function res = unpack_sim_output(out, P, scen)
%UNPACK_SIM_OUTPUT  Convert Simulink To Workspace logs to the res struct used everywhere.
lp = out.get('log_plant');
lc = out.get('log_ctrl');
% 17 Oct 2026: the Simulink logs are written at the START of each control step
% ((k-1)*Ts), but they hold the plant values at the END of the step. Stamp them
% k*Ts, as the plain-MATLAB engine does (run_sim_matlab), so windows such as the
% pre-fault window [t_fault-0.2, t_fault] no longer include the first faulty step.
res.t  = lp.time(:) + P.ctrl.Ts;
res.lp = squeeze_log(lp.signals.values);
res.lc = squeeze_log(lc.signals.values);
n = min([numel(res.t), size(res.lp,1), size(res.lc,1)]);
res.t = res.t(1:n);  res.lp = res.lp(1:n,:);  res.lc = res.lc(1:n,:);
end

function M = squeeze_log(v)
% To Workspace may return N x n or n x 1 x N depending on the signal shape
if ndims(v) == 3
    M = permute(v, [3 1 2]);
    M = reshape(M, size(M,1), []);
else
    M = v;
end
end
