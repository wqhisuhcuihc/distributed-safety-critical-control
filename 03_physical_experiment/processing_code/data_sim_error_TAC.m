%% 物理实验误差 vs TAC 自适应步长仿真误差（三条曲线画在一张图里）
%
% 曲线① 实测（真实物理实验）
%     e_i(t_k) = | mu_i(τ_k,M) − v_i^ideal(t_k) |
%     mu 取日志里 k_self = MAX_iter−1 那一行记录的实测安全速度，
%     v^ideal 是集中式 QP（论文式 (11)-(12)）用 quadprog 求出来的最优解。
%
% 曲线② 仿真·与实物同口径
%     在每个采样点用【日志里的位姿】重建 QP，用 TAC 论文的自适应步长
%         τ_self(i)   = 2/|G_i|²
%         τ_link(i,j) = 2/(|G_i|²+|G_j|²)      |G_i|² = 2 + λ_max(Σ a_ij a_ijᵀ)
%     迭代 M = MAX_iter 次，再与 v^ideal 比。
%     ⚠ 两条与实物对齐的口径（2026-09-18 修正）：
%        · 迭代次数：车端一轮里做 λ/μ 更新 k_self = 0 … MAX_iter−1 ⇒ 共 MAX_iter 次
%          （日志也是每轮 MAX_iter 行）。旧口径写 MAX_iter−1，少算了一次迭代。
%        · λ 初始化：车端 resetRoundState() 每轮把 λ 清零
%          （lambda_.assign(N_+1, lambda_default_)，lambda_default_ 由地面站下发 = 0）
%          ⇒ 仿真也必须每个采样点从 λ=0 开始（warm_start = false，见下）。
%          旧口径按"沿采样点递推"热启动，实测 μ 与仿真 μ 的差会大 3 倍左右。
%
% 曲线③ 仿真·指定迭代次数
%     同上，但迭代 M_user 次（下面可调），看迭代次数加大后误差能压到多少。
%
% 三条曲线都画同一时刻 6 台车的最大值（aggregate，可改成均值）。
% 步长用 check_step_consistency.m 校验过：与实验实际使用的值 100% 一致。

clc; clear; close all;

%% ===== 参数（自动读取车端回传值）=====
dataset  = '';     % ★要分析哪一批就写哪一批：「实验数据」下那个批次文件夹的名字，
                   %   例如 dataset = '0915_2318_标签'; 留空 = 运行时列出来让你输入（回车=最新）
M_user   = 6;     % 曲线③ 的迭代次数（可调；调大可看收敛极限，计算会更慢）
aggregate = 'max';  % 'max' = 每个时刻取 6 台车的最大误差；也可写 'mean'
% λ 的初始化：车端每轮从 0 开始（冷启动），所以这里必须是 false 才能复现实物。
% 想 A/B 对照"若沿采样点递推会怎样"，把它改成 true 即可。
warm_start = false;

script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir)
    script_dir = pwd;
end
addpath(script_dir);
% 把一次实验的整个文件夹放进「实验数据」下，参数全自动识别
P        = read_exp_params(fullfile(script_dir, '实验数据'), dataset);
data_dir = P.data_dir;
N        = P.N;
MAX_iter = P.MAX_iter;
M        = P.MAX_iter;   % 实物一轮的 λ/μ 更新次数 = MAX_iter（k_self = 0 … MAX_iter−1）
D        = P.D;
R        = P.R;
alpha    = P.alpha;
v_max    = P.v_max;
fprintf('本次对比：实验每轮迭代 %d 次，仿真③ 迭代 %d 次，%s。\n', M, M_user, ...
    ternary(warm_start, 'λ 沿采样点递推（A/B 对照，非实物）', 'λ 每轮清零（冷启动，与实物一致）'));

%% ===== 读数据并对齐 =====
RD = load_rounds(data_dir, N, MAX_iter);
% ★★ 跨车对齐用**地面站节拍号**（新架构：同一节拍号 = 同一份快照 = 同一个 QP），
%    不再用 t_ros —— 六台车的时钟不同步（实测差 16~90 ms），按时间配会把
%    对端的相邻轮次配进来，造出假尖峰。老数据没有 carN_cycle.txt 时自动退回按时间对齐。
[idxmap, alinfo] = align_cars(RD, N);
fprintf('跨车对齐方式：%s', alinfo.mode);
if strcmp(alinfo.mode, 'cycle')
    fprintf('（按地面站节拍号；缺失对应 %d 处）\n', alinfo.nMissing);
else
    fprintf('（这批数据里没有 carN_cycle.txt，退回按 t_ros 最近时刻——新架构数据请勿用）\n');
end
% 参考时间网格：用 car1 的轮次时刻（≈35 ms 一次，和实验采样率一致）
nk = RD.rounds(1);
t  = RD.t{1} - RD.t{1}(1);
fprintf('参考采样点 %d 个，时长 %.1f s\n', nk, t(end));

%% ===== 逐采样点：重建 QP、跑 TAC 仿真、算误差 =====
qp_options = optimoptions('quadprog', 'Display', 'off');
e_meas = nan(N, nk);      % 曲线①（被跳过的采样点保持 NaN，画图上是断点）
e_simM = nan(N, nk);      % 曲线②
e_simu = nan(N, nk);      % 曲线③
du_sim = nan(N, nk);      % 仿真①(同次数) 与实测 μ 的差（用来检验仿真是否复现实验）
lam_w  = zeros(N,N);  ls_w = zeros(4,N);      % 曲线②的 λ 状态（热启动用）
lam_u  = zeros(N,N);  ls_u = zeros(4,N);      % 曲线③的 λ 状态
nskip  = 0;                                   % 有车这一拍没有对应记录的采样点（跳过）
if ~isfinite(M_user) || M_user < 1
    error('M_user 必须是不小于 1 的整数。');
end

fprintf('开始逐点仿真（%d 个采样点 × 2 组迭代）...\n', nk);
for k = 1:nk
    pos = zeros(2,N); u_aim = zeros(2,N); u_log = zeros(2,N);
    qi = zeros(1,N); qi(1) = k;
    for i = 2:N, qi(i) = idxmap{1,i}(k); end
    if any(qi == 0), nskip = nskip + 1; continue; end   % 这一拍有车没有记录 ⇒ 跳过
    for i = 1:N
        pos(:,i)   = RD.pose{i}(:,qi(i));
        u_aim(:,i) = RD.uaim{i}(:,qi(i));
        u_log(:,i) = RD.ulog{i}(:,qi(i));
    end
    u_aim = u_aim(:);   u_log = u_log(:);

    % 集中式 QP 最优解
    u_ideal = central_qp(pos, u_aim, D, R, alpha, v_max, qp_options);
    e_meas(:,k) = vecnorm(reshape(u_log - u_ideal, 2, N), 2, 1).';

    % 仿真②：迭代 M 次（与实验同次数）
    if ~warm_start, lam_w = zeros(N,N); ls_w = zeros(4,N); end
    [uM, lam_w, ls_w] = tac_sim(pos, u_aim, D, R, alpha, v_max, M, lam_w, ls_w);
    e_simM(:,k) = vecnorm(reshape(uM - u_ideal, 2, N), 2, 1).';
    du_sim(:,k) = vecnorm(reshape(uM - u_log,    2, N), 2, 1).';

    % 仿真③：迭代 M_user 次
    if ~warm_start, lam_u = zeros(N,N); ls_u = zeros(4,N); end
    [uU, lam_u, ls_u] = tac_sim(pos, u_aim, D, R, alpha, v_max, M_user, lam_u, ls_u);
    e_simu(:,k) = vecnorm(reshape(uU - u_ideal, 2, N), 2, 1).';
end

%% ===== 汇总（三条曲线的对比）=====
E1 = aggregate_curve(e_meas, aggregate);
E2 = aggregate_curve(e_simM, aggregate);
E3 = aggregate_curve(e_simu, aggregate);

fprintf('\n==================== 迭代误差对比（%s 口径）====================\n', aggregate);
fprintf('%-34s %10s %10s %10s\n', '曲线', '最大', '均值', '中位数');
fprintf('%-34s %10.4f %10.4f %10.4f\n', '① 实测（真实物理实验）', ...
    max(E1,[],'omitnan'), mean(E1,'omitnan'), median(E1,'omitnan'));
fprintf('%-34s %10.4f %10.4f %10.4f\n', sprintf('② 仿真（TAC 步长，迭代 %d 次）', M), ...
    max(E2,[],'omitnan'), mean(E2,'omitnan'), median(E2,'omitnan'));
fprintf('%-34s %10.4f %10.4f %10.4f\n', sprintf('③ 仿真（TAC 步长，迭代 %d 次）', M_user), ...
    max(E3,[],'omitnan'), mean(E3,'omitnan'), median(E3,'omitnan'));
fprintf('期望指标 e_bar = %.4f\n', P.e_bar);
fprintf('（超界采样点：① %.0f 个，② %.0f 个，③ %.0f 个；因缺对应记录被跳过 %d 个采样点）\n', ...
    sum(E1 > P.e_bar), sum(E2 > P.e_bar), sum(E3 > P.e_bar), nskip);

fprintf('\n【检验】仿真②(与实物同口径：冷启动 λ、迭代 %d 次) 与实测 μ 的差别：均值 %.4f，最大 %.4f\n', ...
    M, mean(du_sim(:),'omitnan'), max(du_sim(:),[],'omitnan'));
fprintf('        差别越小说明"用位姿重建 QP + TAC 步长"这套仿真越贴近真实实验。\n');

%% ===== 画三条曲线 =====
figure;
stairs(t, E1, 'k-',  'LineWidth', 2.0); hold on;
stairs(t, E2, 'Color', [0 0.4470 0.7410], 'LineWidth', 1.6);
stairs(t, E3, 'Color', [0.8500 0.3250 0.0980], 'LineWidth', 1.6);
stairs([t(1), t(end)], [P.e_bar P.e_bar], 'r--', 'LineWidth', 2);
hold off; grid on; box on;
xlabel('t (s)'); ylabel(sprintf('迭代误差 e（%s_i）', aggregate));
legend({ '① 实测（物理实验）', ...
         sprintf('② 仿真：TAC 步长，迭代 %d 次，冷启动 λ（与实物一致）', M), ...
         sprintf('③ 仿真：TAC 步长，迭代 %d 次', M_user), ...
         ['e_bar = ' num2str(P.e_bar)] }, 'Location', 'best');
title(sprintf('迭代误差对比（%s，R = %.2f m）', strrep(data_dir, filesep, '/'), R));
set(gcf, 'position', [50, 50, 900, 560]);
set(gca, 'LineWidth', 1.5, 'FontSize', 14);

% 另附：逐车误差（和论文 Fig.11(c) 一样一张图 6 条线）
figure;
subplot(1,2,1); plot_per_car(t, e_meas, '① 实测（物理实验）', P.e_bar);
subplot(1,2,2); plot_per_car(t, e_simu, sprintf('③ 仿真（TAC，迭代 %d 次）', M_user), P.e_bar);
sgtitle('逐车迭代误差');

%% ===== 导出 =====
csv_path = fullfile(script_dir, 'error_compare_TAC.csv');
fid = fopen(csv_path, 'w', 'n', 'UTF-8');
if fid > 0
    fprintf(fid, 't_s,e_meas_%s,e_simM%d_%s,e_simM%d_%s\n', aggregate, M, aggregate, M_user, aggregate);
    for k = 1:nk
        fprintf(fid, '%.4f,%.6f,%.6f,%.6f\n', t(k), E1(k), E2(k), E3(k));
    end
    fclose(fid);
    fprintf('\n三条曲线数据已写到：%s\n', csv_path);
end


%% ===================== 局部函数 =====================
function [u, lam, lself] = tac_sim(pos, u_aim, D, R, alpha, v_max, M, lam, lself)
%TAC_SIM 按 TAC 论文的自适应步长做 M 次对偶迭代
%   τ_self(i) = 2/|G_i|²，τ_link(i,j) = 2/(|G_i|²+|G_j|²)
%   |G_i|² = 2 + λ_max(Σ_{j∈N_i} a_ij a_ijᵀ)，N_i = {j: |p_i-p_j| <= R}
    N = size(pos, 2);
    nb   = false(N,N);
    dirs = zeros(2,N,N);
    b    = zeros(N,N);
    for i = 1:N
        for j = 1:N
            if i == j, continue; end
            dp = pos(:,j) - pos(:,i);
            d  = norm(dp);
            if d <= R
                nb(i,j) = true;
                dirs(:,i,j) = dp/d;
                b(i,j) = alpha*(d - D);
            end
        end
    end
    G2 = zeros(1,N);
    for i = 1:N
        S = zeros(2,2);
        for j = find(nb(i,:))
            a = dirs(:,i,j);
            S = S + a*a.';
        end
        G2(i) = 2 + max(max(eig((S+S.')/2)), 0);
    end

    x = u_aim;
    for it = 1:M
        % (1) 速度盒乘子：投影梯度，步长 2/|G_i|²
        for i = 1:N
            ts = 2/G2(i);
            xi = x(2*i-1:2*i);
            lself(1,i) = max(0, lself(1,i) + ts*( xi(1) - v_max));
            lself(2,i) = max(0, lself(2,i) + ts*(-xi(1) - v_max));
            lself(3,i) = max(0, lself(3,i) + ts*( xi(2) - v_max));
            lself(4,i) = max(0, lself(4,i) + ts*(-xi(2) - v_max));
        end
        % (2) 链路乘子：投影梯度，步长 2/(|G_i|²+|G_j|²)，两边取同一个值
        lam_new = lam;
        for i = 1:N-1
            for j = i+1:N
                if ~nb(i,j), continue; end
                tl  = 2/(G2(i) + G2(j));
                res = dirs(:,i,j).'*(x(2*i-1:2*i) - x(2*j-1:2*j)) - b(i,j);
                v   = max(0, lam(i,j) + tl*res);
                lam_new(i,j) = v;  lam_new(j,i) = v;
            end
        end
        lam = lam_new;
        % (3) 更新 μ：mu_i = u_aim_i − 0.5*Σ λ_ij a_ij − 0.5*(速度盒项)
        xnew = zeros(2*N,1);
        for i = 1:N
            xi = u_aim(2*i-1:2*i);
            for j = 1:N
                if j ~= i && nb(i,j)
                    xi = xi - 0.5*lam(i,j)*dirs(:,i,j);
                end
            end
            xi(1) = xi(1) - 0.5*(lself(1,i) - lself(2,i));
            xi(2) = xi(2) - 0.5*(lself(3,i) - lself(4,i));
            xnew(2*i-1:2*i) = xi;
        end
        x = xnew;
    end
    u = x;
end


function u_ideal = central_qp(pos, u_aim, D, R, alpha, v_max, options)
%CENTRAL_QP 集中式 QP（论文式 (11)-(12)）：
%   min (u-v*)^T(u-v*)  s.t. a_ij^T(u_i-u_j) <= alpha*(d_ij-D)（距离<=R 的配对）、|u|<=v_max
    N = size(pos,2);
    A = zeros(0, 2*N); b = zeros(0,1);
    for i = 1:N-1
        for j = i+1:N
            dp = pos(:,j) - pos(:,i);
            d  = norm(dp);
            if d <= R
                dir = dp/d;
                row = zeros(1, 2*N);
                row(2*i-1:2*i) = dir.';
                row(2*j-1:2*j) = -dir.';
                A(end+1,:) = row;                      %#ok<AGROW>
                b(end+1,1) = alpha*(d - D);            %#ok<AGROW>
            end
        end
    end
    [u_ideal, ~, ef] = quadprog(2*eye(2*N), -2*u_aim, A, b, [], [], ...
        -v_max*ones(2*N,1), v_max*ones(2*N,1), [], options);
    if ef <= 0 || any(~isfinite(u_ideal))
        error('集中式 QP 求解失败（exitflag=%d）。', ef);
    end
end


function y = aggregate_curve(E, mode)
    switch lower(mode)
        case 'max',  y = max(E, [], 1, 'omitnan');   % 跳过的采样点是 NaN，别把它算成 0
        case 'mean', y = mean(E, 1, 'omitnan');
        otherwise, error('aggregate 只能是 ''max'' 或 ''mean''。');
    end
end


function plot_per_car(t, E, ttl, ebar)
    colors = [1 0 0; 0 0.4470 0.7410; 0 0.7 0; 0.85 0.325 0.098; 0.494 0.184 0.556; 0.929 0.694 0.125];
    hold on;
    for i = 1:size(E,1)
        stairs(t, E(i,:), 'Color', colors(mod(i-1,size(colors,1))+1,:), 'LineWidth', 1.4);
    end
    stairs([t(1), t(end)], [ebar ebar], 'r--', 'LineWidth', 1.8);
    hold off; grid on; box on;
    xlabel('t (s)'); ylabel('e_i');
    title(ttl);
    legend(arrayfun(@(i) sprintf('car%d', i), 1:size(E,1), 'UniformOutput', false), ...
        'Location', 'best');
    set(gca, 'LineWidth', 1.3, 'FontSize', 12);
end


function out = ternary(cond, a, b)
    if cond, out = a; else, out = b; end
end

