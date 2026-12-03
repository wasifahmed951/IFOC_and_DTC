function ok = run_notebook(python, nb, env, out_dir, tag)
%RUN_NOTEBOOK  Execute one of the thesis notebooks (python/) for the current motor.
%   ok = run_notebook(python, '01_flux_models.ipynb', env, out_dir)
%   python  : Python command that has jupyter/nbconvert, e.g. 'python' or the full path
%             'C:\Users\you\anaconda3\python.exe'
%   env     : n x 2 cell of environment variables {name, value} (EDS_RESULTS, EDS_PYOUT, ...)
%   out_dir : the executed copy of the notebook (with all printed tables and figures)
%             is saved there as <name>_executed<tag>.ipynb
%   ok      : true when the notebook ran to the end
if nargin < 5, tag = ''; end
nb_path = fullfile(project_root(), 'python', nb);
[~, base] = fileparts(nb);
old = cell(size(env, 1), 1);
for k = 1:size(env, 1)
    old{k} = getenv(env{k,1});
    setenv(env{k,1}, env{k,2});
end
cmd = sprintf(['"%s" -m nbconvert --to notebook --execute --ExecutePreprocessor.timeout=-1 ' ...
               '--output-dir "%s" --output "%s_executed%s" "%s"'], python, out_dir, base, tag, nb_path);
fprintf('%s  running %s ...\n   %s\n', datestr(now, 'HH:MM:SS'), nb, cmd);
t0 = tic;
[st, out] = system(cmd);
for k = 1:size(env, 1)
    setenv(env{k,1}, old{k});
end
ok = st == 0;
if ok
    fprintf('%s finished in %.1f min\n', nb, toc(t0)/60);
else
    fprintf(2, '%s FAILED (exit %d):\n%s\n', nb, st, out(max(1, end-3000):end));
end
end
