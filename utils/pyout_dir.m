function d = pyout_dir(new_dir)
%PYOUT_DIR  Folder of the Python outputs (ML flux models, classifier tables). See results_dir.
key = 'EDS_PYOUT_DIR';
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
    d = fullfile(project_root(), 'python_out');
end
end
