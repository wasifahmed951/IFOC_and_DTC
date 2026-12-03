function d = results_dir(new_dir)
%RESULTS_DIR  Folder where the thesis scripts read and write their result files.
%   d = results_dir             current folder (default: <Electrical Drive>/results)
%   results_dir(folder)         switch to another folder (created if needed)
%   results_dir('')             back to the default
%   The multi-motor runner (run_all_motors.m) switches this per motor, so every
%   motor keeps its own results; the single-motor thesis scripts are unchanged.
%   Stored with setappdata(0, ...), so it survives "clear functions".
key = 'EDS_RESULTS_DIR';
if nargin > 0
    if isempty(new_dir)
        if isappdata(0, key), rmappdata(0, key); end
    else
        if ~exist(new_dir, 'dir'), mkdir(new_dir); end
        setappdata(0, key, new_dir);
    end
end
if isappdata(0, key)
    d = getappdata(0, key);
else
    d = fullfile(project_root(), 'results');
end
end
