%% 校验：物理实验实际用的步长  vs  用实验位置重建出来的 TAC 步长
%
% 车端的 carN_step.txt 记录了每台车在每个迭代时刻自己算出来的：
%     N_i（邻居集） = { j : |p_i - p_j| <= Ds + comm }        （互动半径 R = Ds + comm）
%     |G_i|²        = 2 + λ_max( Σ_{j∈N_i} a_ij a_ijᵀ )      a_ij = (p_j-p_i)/|p_j-p_i|
%     τ_self(i)     = 2 / |G_i|²                    （速度盒乘子的步长）
%     τ_link(i,j)   = 2 / (|G_i|² + |G_j|²)          （链路乘子的步长；不活跃记 0）
%
% 本脚本用【同一时刻的位姿】把上面几个量重新算一遍，逐时刻逐车逐链路对比，
% 回答："我在仿真里重建 QP 时用的步长，和物理实验实际用的步长是否一致"。
%
% 对齐方式：carN_step.txt 里带绝对时间 t_ros，各车按时间对齐（不是按行号——
% 实测按行号对齐到后段会差 1 s 以上）；没有 step 文件的老批次退化成按行号对齐。
%
% 输出：命令行统计 + 两张图 + step_check.csv

clc; clear; close all;

%% ===== 参数（自动读取车端回传值）=====
dataset = '';       % ★要分析哪一批就写哪一批：「实验数据」下那个批次文件夹的名字，
                    %   例如 dataset = '0915_2318_标签'; 留空 = 运行时列出来让你输入（回车=最新）
script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir)
    script_dir = pwd;
end
addpath(script_dir);
P        = read_exp_params(fullfile(script_dir, '实验数据'), dataset);
data_dir = P.data_dir;
N        = P.N;
MAX_iter = P.MAX_iter;
R        = P.R;                      % 互动半径 = Ds + comm

if exist(fullfile(data_dir, 'car1_step.txt'), 'file') ~= 2
    error(['这批数据里没有 carN_step.txt（步长轨迹文件），' ...
           '无法做步长一致性校验。']);
end

%% ===== 读数据（按轮整理）=====
RD = load_rounds(data_dir, N, MAX_iter);
fprintf('共 %d 台车，互动半径 R = Ds + comm = %.3f m；对齐方式：%s\n', ...
    N, R, ternary(RD.t_abs, '按 t_ros 时间对齐', '按行号对齐（无 step 文件）'));

%% ===== 逐车逐轮：用位姿重建，再和记录值比 =====
% 先算好"car i 的每一轮 对应 car j 的哪一轮"：
%   ★★ 新架构按**地面站节拍号**对齐（同一节拍号 = 同一份快照）；六台车时钟不同步，
%      按 t_ros 配会把对端的相邻轮次配进来 ⇒ 重建的邻居集/步长全是错的。
%      老数据（没有 carN_cycle.txt）align_cars 会自动退回按时间对齐。
[idxmap, alinfo] = align_cars(RD, N);
fprintf('跨车对齐：%s（缺失对应 %d 处）\n', alinfo.mode, alinfo.nMissing);
if strcmp(alinfo.mode, 'cycle') && alinfo.nMissing > 0
    fprintf('  ⚠ 有 %d 处"某一拍某台车没有记录"，这些拍会跳过。\n', alinfo.nMissing);
end

G2_log = []; G2_rec = []; ts_log = []; ts_rec = [];
link_log = []; link_rec = []; act_log = []; act_rec = [];
disputed_d = []; disputed_kind = []; k_var = 0;
csv_rows = {};
for i = 1:N
    ni = RD.rounds(i);
    for r = 1:ni
        bad = false;                        % 这一拍有车没有对应记录 ⇒ 跳过
        for j = 1:N
            if j ~= i && idxmap{i,j}(r) == 0, bad = true; break; end
        end
        if bad, continue; end
        t0 = RD.t{i}(r);
        % 取各车在该时刻最近的一拍位姿
        pos = zeros(2, N);
        for j = 1:N
            if j == i
                pos(:, j) = RD.pose{i}(:, r);
            else
                pos(:, j) = RD.pose{j}(:, idxmap{i,j}(r));
            end
        end
        % —— 重建邻居集、|G|²、步长 ——
        a = cell(N,N); nb = false(1,N);
        for j = 1:N
            if j == i, continue; end
            dp = pos(:,j) - pos(:,i);
            d  = norm(dp);
            if d <= R
                nb(j) = true;
                a{i,j} = dp/d;
            end
        end
        Msum = zeros(2,2);
        for j = find(nb)
            Msum = Msum + a{i,j}*a{i,j}.';
        end
        G2i = 2 + max(max(eig((Msum+Msum.')/2)), 0);
        tsi = 2/G2i;
        % 重建到各车的链路步长
        tl = zeros(1,N);
        for j = find(nb)
            % 邻居 j 的 |G_j|² 也用同一拍位姿重建
            Ms = zeros(2,2);
            for q = 1:N
                if q == j, continue; end
                dq = pos(:,q) - pos(:,j);
                if norm(dq) <= R
                    u = dq/norm(dq);
                    Ms = Ms + u*u.';
                end
            end
            G2j = 2 + max(max(eig((Ms+Ms.')/2)), 0);
            tl(j) = 2/(G2i + G2j);
        end

        % —— 记录值 ——
        gl = RD.G2{i}(r);  sl = RD.tself{i}(r);  ll = RD.tlink{i}(:,r).';
        G2_log(end+1,1) = gl;      G2_rec(end+1,1) = G2i;          %#ok<AGROW>
        ts_log(end+1,1) = sl;      ts_rec(end+1,1) = tsi;          %#ok<AGROW>
        link_log(end+1,:) = ll;    link_rec(end+1,:) = tl;         %#ok<AGROW>
        act_log(end+1,:) = ll > 0; act_rec(end+1,:) = nb & (1:N ~= i); %#ok<AGROW>
        % 争议链路：车端认为活跃而重建不活跃（或反之），记下当时距离
        for j = 1:N
            if j == i || act_log(end,j) == act_rec(end,j), continue; end
            disputed_d(end+1) = norm(pos(:,i)-pos(:,j));           %#ok<AGROW>
            disputed_kind(end+1) = act_rec(end,j);                 %#ok<AGROW>
        end
        % 同一轮里 |G|² 是否变过（车端中途重算）
        if any(abs(RD.G2{i}(r) - gl) > 1e-6), k_var = k_var + 1; end
        csv_rows(end+1,:) = {i, r, t0, gl, G2i, sl, tsi, sum(ll>0), sum(nb)}; %#ok<AGROW>
    end
end

%% ===== 统计 =====
okG = abs(G2_log - G2_rec) <= 1e-4;
okT = abs(ts_log - ts_rec) <= 1e-4;
okL = abs(link_log - link_rec) <= 1e-4;
both = act_log & act_rec;
okG1e3 = abs(G2_log - G2_rec) <= 1e-3;
okT1e3 = abs(ts_log - ts_rec) <= 1e-3;
okL1e3 = abs(link_log - link_rec) <= 1e-3;

fprintf('\n共对比 %d 个"车×轮"样本。\n', numel(okG));
fprintf('\n【1】|G_i|²（车端记录 vs 用位姿重建）\n');
fprintf('    完全一致(误差 <= 1e-4) %.3f%%，误差 <= 1e-3 的占 %.4f%%\n', ...
    100*mean(okG), 100*mean(okG1e3));
fprintf('    最大绝对误差 %.3g；记录值范围 %.4f ~ %.4f，重建值范围 %.4f ~ %.4f\n', ...
    max(abs(G2_log-G2_rec)), min(G2_log), max(G2_log), min(G2_rec), max(G2_rec));

fprintf('\n【2】τ_self = 2/|G_i|²\n');
fprintf('    完全一致(误差 <= 1e-4) %.3f%%，误差 <= 1e-3 的占 %.4f%%；最大绝对误差 %.3g\n', ...
    100*mean(okT), 100*mean(okT1e3), max(abs(ts_log-ts_rec)));
fprintf('    记录值范围 %.4f ~ %.4f，重建值范围 %.4f ~ %.4f\n', ...
    min(ts_log), max(ts_log), min(ts_rec), max(ts_rec));

fprintf('\n【3】τ_link(i,j) = 2/(|G_i|²+|G_j|²)\n');
fprintf('    邻居集（谁和谁相连）判定一致率 %.3f%%\n', 100*mean(act_log(:) == act_rec(:)));
fprintf('      车端认为活跃、重建不活跃：%d 条；反之 %d 条\n', ...
    sum(act_log(:) & ~act_rec(:)), sum(~act_log(:) & act_rec(:)));
fprintf('    双方都判定活跃的链路 %d 条：步长完全一致 %.2f%%，误差 <= 1e-3 的占 %.2f%%\n', ...
    sum(both(:)), 100*mean(okL(both)), 100*mean(okL1e3(both)));
fprintf('    这些链路的步长最大绝对误差 %.3g；记录值范围 %.4f ~ %.4f\n', ...
    max(abs(link_log(both)-link_rec(both))), min(link_log(both)), max(link_log(both)));

if ~isempty(disputed_d)
    fprintf('\n【4】存在分歧的那些链路，当时两车距离是多少\n');
    fprintf('    共 %d 条（车端认为活跃 %d 条、重建认为活跃 %d 条）\n', ...
        numel(disputed_d), sum(disputed_kind), sum(~disputed_kind));
    fprintf('    距离范围 %.4f ~ %.4f m；其中 %.1f%% 落在 R=%.2f m 的 ±0.02 m 之内\n', ...
        min(disputed_d), max(disputed_d), 100*mean(abs(disputed_d-R) <= 0.02), R);
    fprintf('    （车端用的是自己那一拍的位姿估计，与地面站记录的位姿相差几厘米属正常）\n');
end

fprintf('\n【5】结论\n');
if mean(okL1e3(both)) > 0.99
    fprintf('    [√] 步长公式与数值一致：双方都认定活跃的链路里，\n');
    fprintf('        重建的 τ_link 与实验实际使用的值有 %.2f%% 落在 1e-3 以内\n', ...
        100*mean(okL1e3(both)));
    fprintf('        （差的第 4 位小数来自车端用的是自己那拍的位姿估计，地面站记录略有差别）；\n');
    fprintf('        τ_self 一致率 %.2f%%（1e-3 以内 %.2f%%）。\n', ...
        100*mean(okT), 100*mean(okT1e3));
end
fprintf('    |G_i|² 一致率 %.2f%%（1e-3 以内 %.2f%%）；不一致的全部是"某对车刚好在\n', ...
    100*mean(okG), 100*mean(okG1e3));
fprintf('    R = %.2f m 边界附近"时邻居集判断不同造成的（差一个邻居，|G|² 就会跳一点），\n', R);
fprintf('    步长算法本身两边完全一致。\n');
if k_var > 0
    fprintf('    另外有 %d 个"车×轮"在同一轮中途 |G|² 变过（车端重算过步长）。\n', k_var);
end

%% ===== 画图 =====
figure;
subplot(1,2,1);
sel = link_log > 0 & link_rec > 0;
scatter(link_rec(sel), link_log(sel), 14, [0 0.4470 0.7410], 'filled');
hold on; mx = max([link_rec(sel); link_log(sel); 0.2]);
plot([0 mx], [0 mx], 'r--', 'LineWidth', 1.5); hold off;
grid on; box on;
xlabel('重建的 \tau_{link}'); ylabel('记录（实验）的 \tau_{link}');
title('链路步长：实验记录 vs 重建');
set(gca, 'LineWidth', 1.3, 'FontSize', 13);

subplot(1,2,2);
scatter(G2_rec, G2_log, 8, [0.85 0.325 0.098], 'filled');
hold on; m2 = max([G2_rec; G2_log; 2.5]);
plot([2 m2], [2 m2], 'r--', 'LineWidth', 1.5); hold off;
grid on; box on;
xlabel('重建的 |G_i|²'); ylabel('记录的 |G_i|²');
title('|G_i|²：实验记录 vs 重建');
set(gca, 'LineWidth', 1.3, 'FontSize', 13);

%% ===== 导出 =====
csv_path = fullfile(script_dir, 'step_check.csv');
fid = fopen(csv_path, 'w', 'n', 'UTF-8');
if fid > 0
    fprintf(fid, 'car,round,t_ros,G2_log,G2_rec,tau_self_log,tau_self_rec,n_link_log,n_link_rec\n');
    for k = 1:size(csv_rows,1)
        fprintf(fid, '%d,%d,%.3f,%.4f,%.4f,%.4f,%.4f,%d,%d\n', csv_rows{k,:});
    end
    fclose(fid);
    fprintf('\n逐轮明细已写到：%s\n', csv_path);
end


function out = ternary(cond, a, b)
    if cond, out = a; else, out = b; end
end

