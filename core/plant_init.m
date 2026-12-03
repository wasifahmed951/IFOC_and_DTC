function pst = plant_init(P, side)
%PLANT_INIT  Initial state of the inverter + induction-motor plant (motor at rest, no flux).
%   plant_init(P, side): side 2 = right AGV wheel motor, gets its own sensor noise and errors
pst.x     = zeros(6,1);   % [lam_alpha; psi_s_beta; psi_r_alpha; psi_r_beta; w_m; theta_m]
pst.psim  = zeros(2,1);   % air-gap flux (warm start for saturation solve)
pst.mode  = 1;            % 1 healthy, 2 phase a open (isolated neutral), 3 phase a open + neutral connected
pst.legs  = zeros(3,1);   % leg states at the end of the last step
pst.half  = 0;            % PWM half-period index (0 = rising carrier, 1 = falling)
pst.ang_m = 0;            % angle of psi_m at the end of the last step
pst.x(5)  = P.m.wm_rated*0; % start at standstill
% realistic sensors (P.meas, 6 Nov 2026): random-number state and the per-run
% gain errors and offsets of the three current sensors (zero when P.meas is off)
pst.rng  = uint32(2463534242);
pst.off  = zeros(3,1);
pst.gerr = zeros(3,1);
if isfield(P, 'meas') && P.meas.on > 0.5
    sd = 1;  if nargin > 1, sd = side; end
    pst.rng = uint32(mod(floor(P.meas.seed)*7919 + (sd - 1)*104729 + 2463534242, 4294967291) + 1);
    for j = 1:3
        r = pst.rng;
        r = bitxor(r, bitshift(r, 13));  r = bitxor(r, bitshift(r, -17));  r = bitxor(r, bitshift(r, 5));
        u1 = (double(r) + 0.5)/4294967296;
        r = bitxor(r, bitshift(r, 13));  r = bitxor(r, bitshift(r, -17));  r = bitxor(r, bitshift(r, 5));
        u2 = (double(r) + 0.5)/4294967296;
        pst.rng = r;
        pst.gerr(j) = P.meas.gain_err*(2*u1 - 1);     % uniform +-gain_err
        pst.off(j)  = P.meas.off_i*(2*u2 - 1);        % uniform +-off_i [A]
    end
end
end
