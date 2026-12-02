%% 批量检查「实验数据」下每个批次的局部子网络规模
%
% 判据与 network_components.m 完全一致：
%   两车距离 <= R = Ds + comm 就算相连（λ>0 的边也计入），
%   然后看每个采样时刻连通分量里的最大车辆数。
%   R 的来历见 network_components.m 头注释（用车端 |G|² 列验证过，一致率 99.9%）。
%
% 用法：直接运行。脚本会遍历「实验数据」下的每个批次
%       （car*.txt 直接放在 实验数据 里算一个批次；放在子文件夹里则每个文件夹一个批次）。
% 输出：命令行表格 + group_summary.csv（每组一行的汇总）

clc; clear; close all;

script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir)
    script_dir = pwd;
end
addpath(script_dir);
root = fullfile(script_dir, '实验数据');

%% 找批次
dirs = {};
if exist(fullfile(root, 'car1.txt'), 'file') == 2
    dirs{end+1} = root;
end
subs = dir(root);
subs = subs([subs.isdir] & ~ismember({subs.name}, {'.', '..'}));
for i = 1:numel(subs)
    if exist(fullfile(root, subs(i).name, 'car1.txt'), 'file') == 2
        dirs{end+1} = fullfile(root, subs(i).name);      %#ok<AGROW>
    end
end
if isempty(dirs)
    error('在 %s 下没有找到任何 car1.txt。', root);
end
fprintf('共找到 %d 个批次。\n\n', numel(dirs));

%% 逐个批次统计
rows = {};
fprintf('%-24s %6s %6s %8s %20s %s\n', '批次', 'N', 'M', '采样点', '最大局部子网络', '规模分布(1~6辆占比)');
fprintf('%s\n', repmat('-', 1, 96));
for t = 1:numel(dirs)
    dirp = dirs{t};
    P = read_exp_params(dirp);
    N = P.N; MI = P.MAX_iter; R = P.R;
    raw = cell(1, N); ncyc = inf;
    for i = 1:N
        raw{i} = readmatrix(fullfile(dirp, sprintf('car%d.txt', i)), 'Delimiter', ' ');
        ncyc = min(ncyc, floor(size(raw{i},1)/MI));
    end
    idx = 2:ncyc; nn = numel(idx);
    r0 = (idx-1)*MI + 1;
    rM = (idx-1)*MI + MI;
    pos = zeros(2, N, nn);
    lam = zeros(N, N, nn);
    for i = 1:N
        pos(1,i,:) = raw{i}(r0,4).';
        pos(2,i,:) = raw{i}(r0,5).';
        for q = 1:nn
            lam(i,:,q) = raw{i}(rM(q), 8:7+N);
        end
    end
    mx = zeros(1, nn);
    for q = 1:nn
        Pq = pos(:,:,q);
        A = false(N,N);
        for i = 1:N-1
            for j = i+1:N
                if norm(Pq(:,i)-Pq(:,j)) <= R || lam(i,j,q) > 0 || lam(j,i,q) > 0
                    A(i,j) = true; A(j,i) = true;
                end
            end
        end
        mx(q) = maxcomp(A);
    end
    [~, nm] = fileparts(dirp);
    if isempty(nm), nm = '(实验数据根目录)'; end
    dist = zeros(1, N);
    for s = 1:N, dist(s) = 100*mean(mx == s); end
    dist_str = strjoin(arrayfun(@(v) sprintf('%.0f%%', v), dist, 'UniformOutput', false), ' ');
    fprintf('%-24s %6d %6d %8d %20d %s\n', nm, N, P.M, nn, max(mx), dist_str);
    rows(end+1, :) = {nm, N, P.M, nn, max(mx), mean(mx), dist}; %#ok<AGROW>
end

%% 汇总
maxsz = cell2mat(rows(:,5));
fprintf('\n结论：\n');
fprintf('  最大规模 <= 2 的批次：%d 个\n', sum(maxsz <= 2));
fprintf('  最大规模 == 3 的批次：%d 个\n', sum(maxsz == 3));
fprintf('  最大规模 >= 4 的批次：%d 个  <-- 需要改队形\n', sum(maxsz >= 4));
if any(maxsz >= 4)
    fprintf('  达到 4 及以上的批次：\n');
    for t = 1:size(rows, 1)
        if rows{t,5} >= 4
            fprintf('      %s（最大 %d）\n', rows{t,1}, rows{t,5});
        end
    end
end

%% 导出汇总
csv_path = fullfile(script_dir, 'group_summary.csv');
fid = fopen(csv_path, 'w', 'n', 'UTF-8');
if fid > 0
    fprintf(fid, 'batch,N,M,samples,max_local_size,mean_local_size,frac_1,frac_2,frac_3,frac_4\n');
    for t = 1:size(rows, 1)
        d = rows{t,7};
        fprintf(fid, '%s,%d,%d,%d,%d,%.4f,%.4f,%.4f,%.4f,%.4f\n', ...
            rows{t,1}, rows{t,2}, rows{t,3}, rows{t,4}, rows{t,5}, rows{t,6}, ...
            d(1), d(2), d(3), d(4));
    end
    fclose(fid);
    fprintf('\n汇总已写到：%s\n', csv_path);
end


function c = maxcomp(A)
    N = size(A,1); seen = false(1,N); best = 0;
    for s = 1:N
        if seen(s), continue; end
        stk = s; seen(s) = true; cnt = 0;
        while ~isempty(stk)
            v = stk(end); stk(end) = []; cnt = cnt + 1;
            nb = find(A(v,:) & ~seen);
            seen(nb) = true;
            stk = [stk, nb];          %#ok<AGROW>
        end
        best = max(best, cnt);
    end
    c = best;
end
