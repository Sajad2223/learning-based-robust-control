function env = check_environment()
%CHECK_ENVIRONMENT Print MATLAB/toolbox availability and create result folders.

rootDir = fileparts(mfilename('fullpath'));
if isempty(rootDir)
    rootDir = pwd;
end

resultDirs = { ...
    fullfile(rootDir, 'results'), ...
    fullfile(rootDir, 'results', 'logs'), ...
    fullfile(rootDir, 'results', 'figures'), ...
    fullfile(rootDir, 'results', 'data')};

for i = 1:numel(resultDirs)
    if ~exist(resultDirs{i}, 'dir')
        mkdir(resultDirs{i});
    end
end

fprintf('\n=== MATLAB environment check ===\n');
fprintf('Project root: %s\n', rootDir);
fprintf('MATLAB version:\n%s\n', version);
fprintf('\nInstalled products (ver):\n');
fprintf('%s\n', evalc('ver'));

names = {'ss','tf','augw','hinfsyn','musyn','musynperf','robustperf', ...
    'robstab','mussv','ureal','ultidyn','uss','lpvss','pid','pidtune'};

env = struct();
env.rootDir = rootDir;
env.timestamp = char(datetime('now', 'TimeZone', 'local', 'Format', 'yyyy-MM-dd HH:mm:ss Z'));
env.version = version;
env.versionStruct = ver;
env.functions = struct();

fprintf('\nFunction availability:\n');
for i = 1:numel(names)
    f = names{i};
    loc = which(f);
    if isempty(loc)
        loc = '<missing>';
    end
    fprintf('which %-12s %s\n', f, loc);
    env.functions.(f) = loc;
end

env.hasControlSystem = ~strcmp(env.functions.ss, '<missing>') && ~strcmp(env.functions.tf, '<missing>');
env.hasRobustControl = ~strcmp(env.functions.ureal, '<missing>') && ~strcmp(env.functions.uss, '<missing>');
env.hasMuSynthesis = ~strcmp(env.functions.musyn, '<missing>') && ~strcmp(env.functions.augw, '<missing>');
env.hasHinfSynthesis = ~strcmp(env.functions.hinfsyn, '<missing>') && ~strcmp(env.functions.augw, '<missing>');
env.hasPID = ~strcmp(env.functions.pid, '<missing>') || ~strcmp(env.functions.pidtune, '<missing>');

fprintf('\nFolder check:\n');
for i = 1:numel(resultDirs)
    fprintf('  %s : %d\n', resultDirs{i}, exist(resultDirs{i}, 'dir') == 7);
end

save(fullfile(rootDir, 'results', 'data', 'environment.mat'), 'env');

try
    txt = jsonencode(env, PrettyPrint=true);
catch
    txt = jsonencode(env);
end
fid = fopen(fullfile(rootDir, 'results', 'data', 'environment.json'), 'w');
if fid > 0
    fprintf(fid, '%s\n', txt);
    fclose(fid);
end

fprintf('=== Environment check complete ===\n\n');
end
