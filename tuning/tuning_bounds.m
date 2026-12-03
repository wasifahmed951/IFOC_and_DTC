function [lb, ub, names] = tuning_bounds(P)
%TUNING_BOUNDS  Search bounds in log10 units (same for GA and PSO).
%   Thesis motor: speed loop Kp_w <= 10, Ki_w <= 1000 (speed-loop bandwidth ~ Kp_w/J
%   <= about 120 Hz, a quarter of the 500 Hz current loop); IFOC current loop
%   Kp_i <= 10^2.3, Ki_i <= 10^4.7.
%   Other motors (multi-motor study): the same bounds are shifted so that they mean
%   the same bandwidths: speed-loop gains by J/J_thesis, current-loop gains by the
%   pole-zero-cancellation design values (sigma*Ls and Rs + Rr*(Lm/Lr)^2) relative to
%   the thesis motor. For the thesis motor every shift is exactly 0.
th = struct('Rs', 1.405, 'Rr', 1.395, 'Lls', 0.005839, 'Llr', 0.005839, 'Lm_rated', 0.1722, 'J', 0.0131);
[sL, rk] = design(P.m);  [sL0, rk0] = design(th);
dJ  = log10(P.m.J/th.J);
dKp = log10(sL/sL0);
dKi = log10(rk/rk0);
if P.ctrl.type == 1
    names = {'Kp_w','Ki_w','Kp_i','Ki_i'};
    lb = [-1.5, -1.0, 0.0, 2.0];      % 0.03 N m s/rad, 0.1, 1 V/A, 100 V/(A s)
    ub = [ 1.0,  3.0, 2.3, 4.7];      % 10,             1000, 200,  50000
    sh = [dJ, dJ, dKp, dKi];
else
    names = {'Kp_w','Ki_w'};
    lb = [-1.5, -1.0];
    ub = [ 1.0,  3.0];
    sh = [dJ, dJ];
end
lb = lb + sh;  ub = ub + sh;
end

function [sL, rk] = design(m)
% sigma*Ls and Rs + Rr*(Lm/Lr)^2 of the pole-zero-cancellation current-loop design
Ls = m.Lls + m.Lm_rated;  Lr = m.Llr + m.Lm_rated;
sL = Ls - m.Lm_rated^2/Lr;
rk = m.Rs + m.Rr*(m.Lm_rated/Lr)^2;
end
