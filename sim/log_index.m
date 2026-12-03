function I = log_index()
%LOG_INDEX  Column numbers of the plant (lp) and controller (lc) logs.
%   I = log_index();  speed = res.lp(:, I.p.w);
% plant log (plant_step.m)
I.p.ia = 1;  I.p.ib = 2;  I.p.ic = 3;  I.p.w = 4;
I.p.Te = 5;  I.p.Te_min = 6;  I.p.Te_max = 7;  I.p.Te2 = 8;
I.p.Pel = 9;  I.p.Pcond = 10;  I.p.Psw = 11;  I.p.Pfe = 12;
I.p.Pcus = 13;  I.p.Pcur = 14;  I.p.psir = 15;  I.p.psim = 16;
I.p.ia_avg = 17;  I.p.ia2 = 18;  I.p.nsw = 19;  I.p.mode = 20;
I.p.TL = 21;  I.p.Pout = 22;  I.p.Pfric = 23;
% measured values the controller sees (6 Nov 2026; logs made before that have 23 columns)
I.p.ia_m = 24;  I.p.ib_m = 25;  I.p.ic_m = 26;  I.p.w_m = 27;
% controller log (ctrl_step.m)
I.c.w_used = 1;  I.c.w_est = 2;  I.c.Te_ref = 3;  I.c.psi_ref = 4;  I.c.psi_est = 5;
I.c.Te_est = 6;  I.c.id_ref = 7;  I.c.iq_ref = 8;  I.c.id = 9;  I.c.iq = 10;
I.c.f_speed = 11;  I.c.f_cur = 12;  I.c.f_open = 13;  I.c.neutral = 14;
I.c.ia_hat = 15;  I.c.w_ref = 16;
end
