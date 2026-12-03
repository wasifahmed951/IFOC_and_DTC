function L = read_motor_list(file)
%READ_MOTOR_LIST  Motors of the multi-motor study as a struct array.
%   L = read_motor_list                       multi_motor/motor_run_list.csv
%   L = read_motor_list(file)
%   One element per motor (CSV row); numeric columns become numbers, the rest text.
%   The CSV is made from Motor_Simulation_Dataset_Final_2.xlsx by make_motor_run_list.py
%   (the same table is the "Run list" sheet of Motor_Simulation_Dataset_Run_List.xlsx).
if nargin < 1 || isempty(file)
    file = fullfile(fileparts(mfilename('fullpath')), 'motor_run_list.csv');
end
txt = fileread(file);
lines = regexp(txt, '\r?\n', 'split');
lines = lines(~cellfun(@isempty, strtrim(lines)));
hdr = split_csv(lines{1});
L = struct([]);
for r = 2:numel(lines)
    v = split_csv(lines{r});
    if numel(v) < numel(hdr), v(end+1:numel(hdr)) = {''}; end
    s = struct();
    for c = 1:numel(hdr)
        x = str2double(v{c});
        if ~isnan(x) || strcmpi(v{c}, 'nan')
            s.(hdr{c}) = x;
        else
            s.(hdr{c}) = v{c};
        end
    end
    if isempty(L), L = s; else, L(end+1) = s; end %#ok<AGROW>
end
end

function f = split_csv(line)
% split one CSV line, honouring double quotes ("a, b" stays one field; "" -> ")
f = {};  cur = '';  q = false;  k = 1;
while k <= numel(line)
    ch = line(k);
    if q
        if ch == '"'
            if k < numel(line) && line(k+1) == '"', cur(end+1) = '"'; k = k + 1; %#ok<AGROW>
            else, q = false; end
        else
            cur(end+1) = ch; %#ok<AGROW>
        end
    else
        if ch == '"', q = true;
        elseif ch == ',', f{end+1} = cur; cur = ''; %#ok<AGROW>
        else, cur(end+1) = ch; %#ok<AGROW>
        end
    end
    k = k + 1;
end
f{end+1} = cur;
f = strtrim(f);
end
