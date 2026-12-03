function R = run_batch(Plist, slist, engine, use_parallel, opts)
%RUN_BATCH  Run many scenarios in chunks, keeping memory small.
%
%   R = run_batch(Plist, slist, engine, use_parallel, opts)
%
%   Plist        : cell array of P structs
%   slist        : cell array of scenarios (same length), or a function handle
%                  @(i) make_scenario(...) so scenarios are only built for the
%                  chunk being run (saves several GB on big sweeps)
%   opts.reduce  : function handle @(res, i) (res.scen holds the scenario) -> anything small (e.g. a row of
%                  metrics). It is applied to each run as soon as its chunk
%                  finishes, and the full logs are dropped. Without it the full
%                  res structs are returned (only sensible for a few runs).
%   opts.chunk   : runs per parsim call (default 48)
%   opts.ckpt    : .mat checkpoint file. Finished chunks are saved there and
%                  skipped when the same batch is started again (after a crash).
%
%   A run that errors returns [] (the reducer is not called for it).
%   Simulink engine uses parsim when the Parallel Computing Toolbox exists.
if nargin < 3, engine = 'simulink'; end
if nargin < 4, use_parallel = true; end
if nargin < 5, opts = struct(); end
reduce = getf(opts, 'reduce', []);
chunk  = getf(opts, 'chunk', 48);
ckpt   = getf(opts, 'ckpt', '');
n = numel(Plist);
R = cell(n, 1);
done = false(n, 1);
if ~isempty(ckpt) && exist(ckpt, 'file')
    S = load(ckpt);
    if isfield(S, 'n') && S.n == n
        R = S.R;  done = S.done;
        fprintf('run_batch: resuming from %s (%d of %d runs already done)\n', ckpt, sum(done), n);
    end
end
todo = find(~done);
for c0 = 1:chunk:numel(todo)
    idx = todo(c0:min(c0+chunk-1, numel(todo)));
    if isa(slist, 'function_handle')
        Sc = cell(numel(idx), 1);
        for k = 1:numel(idx), Sc{k} = slist(idx(k)); end
    else
        Sc = slist(idx);
    end
    Rc = run_chunk(Plist(idx), Sc, engine, use_parallel);
    clear Sc
    for k = 1:numel(idx)
        i = idx(k);
        if isempty(reduce) || isempty(Rc{k}), R{i} = Rc{k}; else, R{i} = reduce(Rc{k}, i); end
        done(i) = true;
    end
    clear Rc
    if ~isempty(ckpt), save(ckpt, 'R', 'done', 'n', '-v7'); end
    fprintf('run_batch: %d of %d runs done\n', sum(done), n);
end
if ~isempty(ckpt) && all(done) && exist(ckpt, 'file'), delete(ckpt); end   % batch complete
end

function R = run_chunk(Pl, Sl, engine, use_parallel)
n = numel(Pl);
R = cell(n, 1);
if strcmpi(engine, 'simulink')
    mdl = 'IM_DRIVE';
    if ~exist([mdl '.slx'], 'file'), build_drive_model(mdl); end
    load_system(mdl);
    in(1:n) = Simulink.SimulationInput(mdl);
    for i = 1:n
        in(i) = in(i).setVariable('P', Pl{i});
        in(i) = in(i).setVariable('scen', Sl{i});
    end
    if use_parallel && has_toolbox('pct')
        % worker_setup(true): path + Data Inspector limit (parsim manages the caches itself)
        out = parsim(in, 'ShowProgress', 'off', 'TransferBaseWorkspaceVariables', 'off', ...
                     'SetupFcn', @() worker_setup(true));
    else
        out = sim(in, 'ShowProgress', 'off');
    end
    for i = 1:n
        R{i} = try_unpack(out(i), Pl{i}, Sl{i});
        if isempty(R{i})
            % 16 Oct 2026: a few DTC runs failed inside parsim. Retry once on
            % the client, so a worker problem does not leave a hole in the data.
            try
                Simulink.sdi.clear;
            catch
            end
            try
                o2 = sim(in(i), 'ShowProgress', 'off');
                R{i} = try_unpack(o2, Pl{i}, Sl{i});
            catch err
                warning('run_batch:failed', 'retry error: %s', err.message);
            end
            if isempty(R{i}), warning('run_batch:failed', 'run failed again on retry'); end
        end
    end
else
    if use_parallel
        parfor i = 1:n
            R{i} = run_sim(Pl{i}, Sl{i}, 'matlab');
        end
    else
        for i = 1:n
            R{i} = run_sim(Pl{i}, Sl{i}, 'matlab');
        end
    end
end
end

function r = try_unpack(o, P, sc)
% [] when the simulation failed; prints Simulink's own error message
r = [];
msg = '';
try, msg = o.ErrorMessage; catch, end
if ~isempty(msg)
    warning('run_batch:failed', 'run failed: %s', msg);
    return;
end
try
    r = unpack_sim_output(o, P, sc);
    r.P = P;  r.scen = sc;
catch err
    warning('run_batch:failed', 'run failed: %s', err.message);
    r = [];
end
end

function v = getf(s, f, d)
if isfield(s, f), v = s.(f); else, v = d; end
end
