function d = dataset_dir(new_dir)
%DATASET_DIR  Folder of the fault dataset (fault_windows.mat). See results_dir.
key = 'EDS_DATASET_DIR';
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
    d = fullfile(project_root(), 'dataset');
end
end
