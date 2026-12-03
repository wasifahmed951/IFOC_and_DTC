function P = upgrade_params(P, Pnew, det)
%UPGRADE_PARAMS  Bring a saved drive struct (tuned_params.mat) up to the current code.
%   P = upgrade_params(P, Pnew)        Pnew = default_params(drive, mot) of today's code
%   P = upgrade_params(P, Pnew, det)   also apply the detector calibration det
%                                      (calibrate_detectors: det.kw, det.ki for this drive)
%   Adds the sensor model (P.meas) and plant mismatch (P.plant) if missing, takes the
%   torque-reserve flux guard from Pnew, and leaves the tuned gains, DTC bands, observer
%   gain and flux tables as they are. Detector thresholds are always rebuilt from Pnew x
%   the calibration factors, so calling it twice gives the same result.
% sensor model and plant mismatch always from today's code (10 Nov 2026: before, they were
% only added when missing, so motors first run with the v2 code kept 5x too much speed noise)
P.meas = Pnew.meas;
P.plant = Pnew.plant;
P.ctrl.flux_guard = Pnew.ctrl.flux_guard;
P.ctrl.psi_db = Pnew.ctrl.psi_db;
P.ctrl.limp_flux = Pnew.ctrl.limp_flux;
P.ctrl.kcl_check = Pnew.ctrl.kcl_check;
P.ctrl.kcl_thr = Pnew.ctrl.kcl_thr;
kw = 1;  ki = 1;
if nargin >= 3 && ~isempty(det)
    kw = det.kw;  ki = det.ki;
end
P.ctrl.res_w_thr = Pnew.ctrl.res_w_thr*kw;
P.ctrl.tdo_w_thr = Pnew.ctrl.tdo_w_thr*kw;
P.ctrl.res_i_thr = Pnew.ctrl.res_i_thr*ki;
P.ctrl.tdo_i_thr = Pnew.ctrl.tdo_i_thr*ki;
end
