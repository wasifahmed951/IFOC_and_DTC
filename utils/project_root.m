function r = project_root()
%PROJECT_ROOT  The "Electrical Drive" folder (parent of utils/).
r = fileparts(fileparts(mfilename('fullpath')));
end
