function d = resolve_data_dir(data_root, dataset)
%RESOLVE_DATA_DIR 定位要分析的那一批实验数据
%
% 用法：把一次实验的**整个文件夹**放进 <本文件夹>\实验数据\ 下，例如
%       <本文件夹>\实验数据\0915_2318_标签\car1.txt、car1_step.txt …
%   然后二选一：
%     · 在脚本开头写清批次名：   dataset = '0915_2318_标签';
%     · 或者什么都不写，运行时按命令行提示把文件夹名敲进去
%       （直接回车 = 用最近修改的那一批）
%   （也兼容老放法：数据文件直接摊在「实验数据」目录里，此时 dataset 留空即可。）
%
%   d = resolve_data_dir()          自动找 <本文件夹>\实验数据
%   d = resolve_data_dir(data_root)
%   d = resolve_data_dir(data_root, '批次文件夹名')

    if nargin < 1 || isempty(data_root)
        here = fileparts(mfilename('fullpath'));
        if isempty(here)
            here = pwd;
        end
        data_root = fullfile(here, '实验数据');
    end
    if exist(data_root, 'dir') ~= 7
        error(['resolve_data_dir:找不到数据文件夹：%s\n' ...
               '请在本文件夹下建一个「实验数据」，把一次实验的整个文件夹放进去。'], data_root);
    end

    % ---- 1) 明确指定了批次名 ----
    if nargin >= 2 && ~isempty(dataset)
        d = fullfile(data_root, dataset);
        if exist(d, 'dir') == 7 && exist(fullfile(d, 'car1.txt'), 'file') == 2
            return;
        end
        if exist(dataset, 'dir') == 7 && exist(fullfile(dataset, 'car1.txt'), 'file') == 2
            d = dataset;                       % 允许直接写完整路径
            return;
        end
        warning('resolve_data_dir:指定的批次「%s」不存在或里面没有 car1.txt，改为自动选择。', dataset);
    end

    % ---- 2) 找「实验数据」下的批次子文件夹（优先用批次文件夹）----
    subs = dir(data_root);
    subs = subs([subs.isdir] & ~ismember({subs.name}, {'.', '..'}));
    hits = {}; ts = [];
    for i = 1:numel(subs)
        if exist(fullfile(data_root, subs(i).name, 'car1.txt'), 'file') == 2
            hits{end+1} = subs(i).name;                        %#ok<AGROW>
            di = dir(fullfile(data_root, subs(i).name));
            ts(end+1)  = di(1).datenum;                        %#ok<AGROW>
        end
    end
    if isempty(hits)
        % ---- 3) 没有批次文件夹时，才用"数据直接摊在「实验数据」里"的老放法 ----
        if exist(fullfile(data_root, 'car1.txt'), 'file') == 2
            d = data_root;
            fprintf('「实验数据」里没有批次文件夹，直接用摊在目录里的数据。\n');
            return;
        end
        error(['resolve_data_dir:在 %s 下没有找到任何批次（子文件夹里要有 car1.txt）。\n' ...
               '请把一次实验的整个文件夹拷进「实验数据」，再运行脚本。'], data_root);
    end
    if numel(hits) == 1
        d = fullfile(data_root, hits{1});
        fprintf('使用批次文件夹：%s\n', hits{1});
        return;
    end

    % ---- 有多个批次：列出来，让用户敲名字（无图形界面时用最近修改的那批）----
    [tsS, ord] = sort(ts);
    im = ord(end);
    if numel(ts) > 1 && (tsS(end) - tsS(end-1)) < 1/86400     % 修改时间几乎相同
        nm = sort(hits);                                      % 就用名字里带的日期时间比大小
        im = find(strcmp(hits, nm{end}), 1);
    end
    fprintf('「实验数据」下有 %d 个批次文件夹：\n', numel(hits));
    for i = 1:numel(hits)
        fprintf('   %s\n', hits{i});
    end
    pick = '';
    if usejava('desktop')
        pick = strtrim(input(sprintf(['请输入要分析的批次文件夹名（直接回车 = 最近修改的 %s）：'], ...
            hits{im}), 's'));
    end
    if ~isempty(pick)
        tf = ismember(pick, hits);
        if tf
            d = fullfile(data_root, pick);
            fprintf('使用批次文件夹：%s\n', pick);
            return;
        end
        warning('没找到批次「%s」，改用最近修改的 %s。', pick, hits{im});
    end
    d = fullfile(data_root, hits{im});
    fprintf('使用批次文件夹：%s（最近修改）\n', hits{im});
end
