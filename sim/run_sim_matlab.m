function res = run_sim_matlab(P, scen)
%RUN_SIM_MATLAB  Plain-MATLAB engine: same loop structure as the Simulink model
%   (controller -> plant, measurement fed back through a one-sample delay).
N = size(scen.ref, 1);
dec = max(1, P.sim.log_decim);
nl = floor(N/dec);
lp = zeros(nl, 27);  lc = zeros(nl, 16);  tl = zeros(nl, 1);
cst = ctrl_init(P);
pst = plant_init(P);
meas = zeros(4,1);
j = 0;
for k = 1:N
    ref = scen.ref(k,:)';
    [u, logc, cst] = ctrl_step(cst, meas, ref, P);
    [meas, logp, pst] = plant_step(pst, u, ref, P);
    if mod(k, dec) == 0
        j = j + 1;
        lp(j,:) = logp';  lc(j,:) = logc';  tl(j) = k*P.ctrl.Ts;
    end
    if any(~isfinite(logp))
        lp = lp(1:j,:); lc = lc(1:j,:); tl = tl(1:j);
        warning('run_sim_matlab:diverged', 'Simulation diverged at t = %.4f s', k*P.ctrl.Ts);
        break;
    end
end
res.t = tl(1:j);  res.lp = lp(1:j,:);  res.lc = lc(1:j,:);
end
