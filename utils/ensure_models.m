function ensure_models()
%ENSURE_MODELS  Build simulink/IM_DRIVE.slx and AGV_MISSION.slx if missing or out of date.
%   Since 6 Nov 2026 the plant logs 27 values (24-27 = measured signals); models built
%   before log 23 and would stop with a port-width error, so they are rebuilt.
if ~is_current('IM_DRIVE', 'IM_DRIVE/Select speed torque', 'InputPortWidth', '27')
    build_drive_model('IM_DRIVE');
end
if ~is_current('AGV_MISSION', 'AGV_MISSION/Plant log delayL', 'InitialCondition', 'zeros(27,1)')
    build_agv_model('AGV_MISSION');
end
end

function ok = is_current(mdl, blk, prm, val)
ok = false;
f = fullfile(project_root(), 'simulink', [mdl '.slx']);
if ~exist(f, 'file'), return; end
try
    if bdIsLoaded(mdl), close_system(mdl, 0); end
    load_system(f);
    ok = strcmp(strtrim(get_param(blk, prm)), val);
    close_system(mdl, 0);
catch
    ok = false;
end
end
