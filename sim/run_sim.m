function res = run_sim(P, scen, engine)
%RUN_SIM  Run one drive scenario.
%
%   res = run_sim(P, scen)               uses the Simulink model (default)
%   res = run_sim(P, scen, 'matlab')     same functions, plain MATLAB loop
%
%   Both engines call exactly the same ctrl_step / plant_step functions,
%   so results agree; 'matlab' needs no Simulink licence and is handy for
%   debugging, 'simulink' is the thesis model.
%
%   res.t  : time [s]
%   res.lp : plant log  (columns: plant_log_names)
%   res.lc : controller log (columns: ctrl_log_names)

if nargin < 3, engine = 'simulink'; end
switch lower(engine)
    case 'matlab'
        res = run_sim_matlab(P, scen);
    case 'simulink'
        mdl = 'IM_DRIVE';
        if ~exist([mdl '.slx'], 'file')
            build_drive_model(mdl);
        end
        load_system(mdl);
        in = Simulink.SimulationInput(mdl);
        in = in.setVariable('P', P);
        in = in.setVariable('scen', scen);
        out = sim(in);
        res = unpack_sim_output(out, P, scen);
    otherwise
        error('run_sim: engine must be ''simulink'' or ''matlab''');
end
res.P = P;
res.scen = scen;
end
