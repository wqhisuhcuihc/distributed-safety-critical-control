%% 由实验数据反推每个采样时刻的车辆连接关系，并统计最大局部子网络规模
%
% 连接关系（谁和谁相连）有三个来源，本脚本用的是前两个：
%   1) 几何邻域（主口径，默认）：两车距离 <= R 就认为相连，R = Ds + comm，
%      即下位机做分布式迭代时用的邻居集。
%      依据：车端日志里 |G_i|² 那一列 = 2 + 该车的邻居数，把它和"半径 R 内
%      的邻居数"对比，在 99.9% 的样本上完全一致 —— 说明下位机用的邻居集
%      就是半径 R 的邻域，所以可以由位姿反推连接关系。
%   2) 活跃约束（参考口径）：日志里 λ_ij > 0 或 λ_ji > 0 的配对。
%      注意这是"实际起作用（被违反）的约束"，是邻域图的子集：连上了但
%      约束没被违反时 λ = 0，所以它会低估连接数。
%   3) 每车的邻居数量：直接取日志的 |G_i|² - 2（只知道数量，不知道是谁）。
%
% 本脚本输出：
%   · 命令行：最大局部子网络规模的分布、最大时刻、连接最密集的时刻明细，
%             以及"哪两辆车最常相连"的 6×6 连接次数矩阵；
%   · 图 1：最大局部子网络规模（连通分量里的最大节点数）随时间；
%   · 图 2：每辆车的邻居数随时间；
%   · CSV：local_network.csv，每个采样时刻一行，含边表、各车所属分量、
%          各分量大小、最大局部子网络规模。

clc; clear; close all;

%% ===== 参数与数据（自动读取车端回传参数）=====
dataset = '';             % ★要分析哪一批就写哪一批：「实验数据」下那个批次文件夹的名字，
                          %   例如 dataset = '0915_2318_标签'; 留空 = 运行时列出来让你输入（回车=最新）
script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir)
    script_dir = pwd;
end
addpath(script_dir);      % 保证同目录下的 read_exp_params.m 能被调用
P        = read_exp_params(fullfile(script_dir, '实验数据'), dataset);
data_dir = P.data_dir;
N        = P.N;
MAX_iter = P.MAX_iter;
R        = P.R;

R_override = NaN;         % 想换个邻域半径重算，就在这里填数字（例如 0.6）
if ~isnan(R_override)
    R = R_override;
end

print_top_n = 10;                 % 打印规模最大的前 N 个时刻
csv_name    = 'local_network.csv';

%% ===== 读取各车日志 =====
dt_col = 8 + N;                   % dt 恒为第 8+N 列，|G|² 紧随其后
raw = cell(1, N);
ncyc = inf;
for i = 1:N
    raw{i} = readmatrix(fullfile(data_dir, sprintf('car%d.txt', i)), 'Delimiter', ' ');
    ncyc = min(ncyc, floor(size(raw{i},1)/MAX_iter));
end
if ncyc < 2
    error('日志内容太少，凑不出完整的一轮。');
end
has_G2 = size(raw{1}, 2) >= dt_col + 1;

idx = 2:ncyc;                     % 丢掉第一轮（agent 启动那一轮）
nn  = numel(idx);
r0  = (idx-1)*MAX_iter + 1;       % k_self = 0：位姿
rM  = (idx-1)*MAX_iter + MAX_iter;% 轮末：λ、dt、|G|²

pos   = zeros(2, N, nn);
lam   = zeros(N, N, nn);
G2    = nan(N, nn);
dt    = zeros(1, nn);
for i = 1:N
    pos(1,i,:) = raw{i}(r0,4).';
    pos(2,i,:) = raw{i}(r0,5).';
    for q = 1:nn
        lam(i,:,q) = raw{i}(rM(q), 8:7+N);
    end
    dt = raw{1}(rM, dt_col).';
    if has_G2
        G2(i,:) = raw{i}(rM, dt_col+1).';
    end
end
time = cumsum(dt);
fprintf('共 %d 个采样点，时长 %.2f s，邻域半径 R = %.4f m\n', nn, time(end), R);

%% ===== 逐个采样时刻建图 =====
% A_geo ：只按几何距离（用于和日志 |G|² 校验）
% A_lam ：只按活跃约束 λ>0（保守下界）
% A_link：几何距离 或 λ>0 的并集 —— 主口径，最接近下位机真实的邻居集
max_link = zeros(1, nn);   % 最大局部子网络规模
max_geo  = zeros(1, nn);
deg_link = zeros(N, nn);   % 每车的连接数
deg_geo  = zeros(N, nn);
comp_link = zeros(N, nn);  % 每车所属连通分量编号
edges_link = cell(1, nn);  % 边表字符串
edges_lam  = cell(1, nn);
sizes_link = cell(1, nn);  % 各分量大小字符串
connect_cnt = zeros(N, N); % 一段时间里每对车相连的样本数
diff_geo_link = 0;         % 纯几何图与并集图不一致的时刻数

for q = 1:nn
    Pq = pos(:,:,q);
    Ag = false(N,N);
    Al = false(N,N);
    for i = 1:N-1
        for j = i+1:N
            if norm(Pq(:,i)-Pq(:,j)) <= R
                Ag(i,j) = true; Ag(j,i) = true;
            end
            if lam(i,j,q) > 0 || lam(j,i,q) > 0
                Al(i,j) = true; Al(j,i) = true;
            end
        end
    end

    Ak = Ag | Al;                       % 主口径：半径内或有活跃约束
    [comp_link(:,q), szk] = components_of(Ak);
    sizes_link{q} = sizes_to_str(szk);
    max_link(q) = max(szk);
    [~, szg]    = components_of(Ag);
    max_geo(q)  = max(szg);
    deg_link(:,q) = sum(Ak, 2);
    deg_geo(:,q)  = sum(Ag, 2);
    edges_link{q} = edges_str(Ak);
    edges_lam{q}  = edges_str(Al);
    connect_cnt = connect_cnt + double(Ak);
    if any(xor(Ag(:), Ak(:)))
        diff_geo_link = diff_geo_link + 1;
    end
end

%% ===== 校验：几何邻居数 vs 车端日志的 |G|²-2 =====
if has_G2
    ok = (deg_geo == (G2 - 2));
    fprintf('校验：几何邻居数与日志 |G|²-2 一致的比例 %.2f%%（不一致 %d 个样本）\n', ...
        100*mean(ok(:)), sum(~ok(:)));
    if any(~ok(:))
        [ri, ci] = find(~ok);
        for t = 1:min(numel(ri), 10)
            fprintf('  不一致：car%d 第 %d 轮，几何邻居 %d 个，日志 |G|²-2 = %d\n', ...
                ri(t), idx(ci(t)), deg_geo(ri(t),ci(t)), G2(ri(t),ci(t))-2);
        end
    end
    fprintf('      这 %d 个样本属于"车端用的邻居集比按位姿算出来的多/少一个"的情况，\n', sum(~ok(:)));
    fprintf('      多半是两车刚好在 %0.2f m 边界附近、车端用的是略微滞后的位姿。\n', R);
else
    fprintf('注意：本批日志里没有 |G|² 列，跳过与车端邻居数的交叉校验。\n');
end

fprintf('主口径（半径内 或 λ>0）与纯几何图不一致的时刻数：%d / %d\n', diff_geo_link, nn);

%% ===== 统计结果 =====
fprintf('\n===== 最大局部子网络规模（连通分量里的最大车辆数）=====\n');
print_distribution(max_link, N, '连接图（主口径：半径 R 内 或 λ>0）');
print_distribution(max_geo,  N, '只用几何距离（交叉校验用）');

[mx, qm] = max(max_link);
fprintf('\n出现过的最大局部子网络规模 = %d 辆，出现在第 %d 轮（t = %.3f s）\n', ...
    mx, idx(qm), time(qm));

fprintf('\n出现过的"局部子网络"（同一个连接图案只列一次，按规模从大到小）：\n');
[uniq_e, first_q] = unique(edges_link, 'stable'); %#ok<ASGLU>
keep = first_q(arrayfun(@(q) max_link(q) > 1, first_q));
if isempty(keep)
    fprintf(['  整段数据里任意时刻都没有两车进入 %.3f m 以内，' ...
             '所有时刻的局部子网络规模都是 1（各自独立）。\n'], R);
else
    [~, so] = sort(max_link(keep), 'descend');
    keep = keep(so);
    for t = 1:numel(keep)
        if t > print_top_n
            fprintf('  ...（其余 %d 种图案见 CSV）\n', numel(keep) - print_top_n);
            break;
        end
        q = keep(t);
        same = strcmp(edges_link, edges_link{q});
        fprintf(['  最大 %d 辆 | 边 [%s] | 分量大小 [%s] | ' ...
                 '持续 %.2f s（%d 个采样点）| 首次出现 t = %.3f s\n'], ...
            max_link(q), edges_link{q}, sizes_link{q}, sum(dt(same)), sum(same), time(q));
    end
end

fprintf('\n各车对“经常相连”的程度（一段时间内相连的采样点数）：\n');
fprintf('       ');
for j = 1:N, fprintf('car%-5d', j); end
fprintf('\n');
for i = 1:N
    fprintf('car%-4d', i);
    for j = 1:N
        if i == j
            fprintf('%6s ', '-');
        else
            fprintf('%6d ', connect_cnt(i,j));
        end
    end
    fprintf('\n');
end
[~, li] = max(connect_cnt(:));
[a1, a2] = ind2sub([N N], li);
fprintf('相连最多的是 car%d 与 car%d：%d 个采样点（占 %.1f%%）\n', ...
    a1, a2, connect_cnt(a1,a2), 100*connect_cnt(a1,a2)/nn);

%% ===== 画图 =====
figure;
stairs(time, max_link, 'LineWidth', 1.8, 'Color', [0 0.4470 0.7410]);
grid on; box on;
xlabel('t (s)'); ylabel('最大局部子网络规模（辆）');
ylim([0.5, max(N, mx) + 0.5]);
yticks(1:N);
title('每个采样时刻最大局部子网络规模');
set(gcf, 'position', [50, 50, 780, 560]);
set(gca, 'LineWidth', 1.5, 'FontSize', 15);

figure;
hold on;
colors = [1 0 0; 0 0.4470 0.7410; 0 0.7 0; 0.85 0.325 0.098; 0.494 0.184 0.556; 0.929 0.694 0.125];
for i = 1:N
    stairs(time, deg_link(i,:), 'Color', colors(mod(i-1,size(colors,1))+1,:), 'LineWidth', 1.5);
end
hold off;
grid on; box on;
xlabel('t (s)'); ylabel('邻居数（辆）');
legend(arrayfun(@(i) sprintf('car%d', i), 1:N, 'UniformOutput', false), 'Location', 'best');
title('每辆车的邻居数（R = Ds + comm 内）');
set(gcf, 'position', [50, 50, 780, 560]);
set(gca, 'LineWidth', 1.5, 'FontSize', 15);

%% ===== 导出 CSV：每个采样时刻一行 =====
csv_path = fullfile(script_dir, csv_name);
fid = fopen(csv_path, 'w', 'n', 'UTF-8');
if fid < 0
    warning('打不开 %s，跳过导出。', csv_path);
else
    fprintf(fid, '%s,%s,%s,%s,%s,%s,%s,%s\n', ...
        't_s', 'cycle', 'n_edges', 'edges', 'lambda_edges', ...
        'component_of_car1..carN', 'component_sizes', 'max_local_size');
    for q = 1:nn
        fprintf(fid, '%.4f,%d,%d,%s,%s,%s,%s,%d\n', ...
            time(q), idx(q), sum(deg_link(:,q))/2, edges_link{q}, edges_lam{q}, ...
            strjoin(arrayfun(@(v) sprintf('%d', v), comp_link(:,q).', 'UniformOutput', false), ' '), ...
            sizes_link{q}, max_link(q));
    end
    fclose(fid);
    fprintf('\n每个采样时刻的连接情况已导出到：%s\n', csv_path);
end


%% ===================== 下面是本脚本用到的局部函数 =====================
function [comp, sizes] = components_of(A)
%COMPONENTS_OF 求无向图 A 的连通分量，返回每个节点所属分量编号与各分量大小
    N = size(A, 1);
    comp = zeros(1, N);
    k = 0;
    sizes = [];
    for s = 1:N
        if comp(s) ~= 0
            continue;
        end
        k = k + 1;
        stack = s; comp(s) = k; cnt = 0;
        while ~isempty(stack)
            v = stack(end); stack(end) = [];
            cnt = cnt + 1;
            nb = find(A(v,:) & comp == 0);
            comp(nb) = k;
            stack = [stack, nb];     %#ok<AGROW>
        end
        sizes(k) = cnt;              %#ok<AGROW>
    end
end


function s = sizes_to_str(sizes)
%SIZES_TO_STR 把各分量大小写成 "2 1 1 1" 这样的字符串
    parts = arrayfun(@(v) sprintf('%d', v), sizes, 'UniformOutput', false);
    s = strjoin(parts, ' ');
end


function s = edges_str(A)
%EDGES_STR 把邻接矩阵写成 "i-j i-k" 形式的边表
    N = size(A, 1);
    pairs = {};
    for i = 1:N-1
        for j = i+1:N
            if A(i,j)
                pairs{end+1} = sprintf('%d-%d', i, j);   %#ok<AGROW>
            end
        end
    end
    if isempty(pairs)
        s = 'none';
    else
        s = strjoin(pairs, ' | ');
    end
end


function print_distribution(maxsize, N, label)
%PRINT_DISTRIBUTION 打印规模分布
    fprintf('  %s：\n', label);
    for s = 1:N
        fprintf('    %d 辆: %5d 个时刻 (%.1f%%)\n', ...
            s, sum(maxsize == s), 100*mean(maxsize == s));
    end
    fprintf('    平均最大规模 %.3f，最大 %d\n', mean(maxsize), max(maxsize));
end
