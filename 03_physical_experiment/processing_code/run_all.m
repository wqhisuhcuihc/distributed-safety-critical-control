%% 一键运行：constrain + data_sim_error_TAC + network_components + time
%
% 运行这一个脚本，四套结果图会一起出来（原来那四个脚本保持原样，没有改动）。
% 与逐个运行相比只有一点不同：数据只读一次，四套分析共用同一份数据。
%
% 数据放法：把一次实验的整个文件夹放进 <本文件夹>\实验数据\ ，
%   然后在下面 dataset 写它的名字；留空则运行时列出来让你输入（回车 = 最新那批）。
%
% 四套结果分别是：
%   ① constrain          地面站记录：安全速度无穷范数、各车到最近邻的距离
%   ② data_sim_error_TAC 三条误差曲线：实测 / 仿真·TAC·与实物同口径（冷启动 λ、迭代 MAX_iter 次）
%                                                                  / 仿真·TAC·指定迭代次数
%   ③ network_components 每个采样时刻的连接关系与最大局部子网络规模
%   ④ time               每一轮大迭代耗时的分布（柱状图 + 各区间占比）

clc; clear; close all;

%% ===================== 0. 参数与数据（只读一次）=====================
dataset    = '';       % ★要分析哪一批就写哪一批：「实验数据」下那个批次文件夹的名字，
                       %   例如 dataset = '0915_2318_标签'; 留空 = 运行时列出来让你输入（回车=最新）
R_override = NaN;      % 想换邻域半径算连接关系就填数字
M_user     = 10;        % 曲线③ 的迭代次数
aggregate  = 'max';    % 误差曲线取 'max'（每时刻六车最大）或 'mean'
% λ 初始化：车端每轮把 λ 清零（resetRoundState()），所以仿真必须冷启动才能复现实物；
% 改成 true 只是 A/B 对照"若沿采样点递推会怎样"。
warm_start = false;

script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir)
    script_dir = pwd;
end
addpath(script_dir);
P        = read_exp_params(fullfile(script_dir, '实验数据'), dataset);
data_dir = P.data_dir;
N        = P.N;
MAX_iter = P.MAX_iter;
M        = P.MAX_iter;        % 实物一轮的 λ/μ 更新次数 = MAX_iter（k_self = 0 … MAX_iter−1）
D        = P.D;
R        = P.R;
alpha    = P.alpha;
v_max    = P.v_max;
if ~isnan(R_override), R = R_override; end

RD = load_rounds(data_dir, N, MAX_iter);
% ★★ 跨车按**地面站节拍号**对齐（新架构：同一节拍号 = 同一份快照 = 同一个 QP）。
%    不能用 t_ros —— 六台车的 ROS 时钟不同步（实测 16~90 ms，一个节拍才 ~40 ms），
%    按时间配对会把对端的相邻轮次配进来，重建的 QP 与车端真正解的不是同一个问题 ⇒ 假尖峰。
%    老数据没有 carN_cycle.txt 时 align_cars 会自动退回按时间对齐。
[idxmap, alinfo] = align_cars(RD, N);
fprintf('\n跨车对齐：%s', alinfo.mode);
if strcmp(alinfo.mode, 'cycle')
    fprintf('（按地面站节拍号；缺失对应 %d 处）\n', alinfo.nMissing);
else
    fprintf('（本批数据没有 carN_cycle.txt，退回按 t_ros —— 仅老架构数据适用）\n');
end
nk = RD.rounds(1);
tt = RD.t{1} - RD.t{1}(1);
fprintf('\n开始分析：%s（%d 个采样点，一轮迭代 %d 次）\n', data_dir, nk, M);

%% ===================== ① constrain：地面站记录 =====================
[vxy, t_v, min_dis, t_p] = read_ground_station(data_dir, N);
D0_plot   = P.D0;        % 图 (a) 的红色虚线：期望安全距离
vbar_plot = P.v_bar;     % 图 (b) 的红色虚线：速度上界（read_exp_params 里设定，默认 0.073）
plot_data(vxy, t_v, 'uxy');                 % 图 ①-a：安全速度无穷范数
plot_data(min_dis, t_p, 'agent2nearest');   % 图 ①-b：各车到最近邻的距离
fprintf('\n【① constrain】地面站记录：速度最大 %.4f m/s（限速 %.3f），最近邻距离最小 %.3f m\n', ...
    max(vxy(:)), v_max, min(min_dis(:)));

%% ===================== ② 三条误差曲线 =====================
qp_options = optimoptions('quadprog', 'Display', 'off');
e_meas = nan(N,nk); e_simM = nan(N,nk); e_simu = nan(N,nk); du = nan(N,nk);
lam_w = zeros(N,N); ls_w = zeros(4,N);
lam_u = zeros(N,N); ls_u = zeros(4,N);
nbad = 0;                                  % 车挤得太近、约束互相冲突 ⇒ 该点 QP 不可行
nskip = 0;                                 % 有车这一拍没有对应记录 ⇒ 跳过（避免配错轮次）
for k = 1:nk
    pos = zeros(2,N); u_aim = zeros(2,N); mu = zeros(2,N);
    qi = zeros(1,N); qi(1) = k;
    for i = 2:N, qi(i) = idxmap{1,i}(k); end
    if any(qi == 0), nskip = nskip + 1; continue; end
    for i = 1:N
        pos(:,i)   = RD.pose{i}(:,qi(i));
        u_aim(:,i) = RD.uaim{i}(:,qi(i));
        mu(:,i)    = RD.ulog{i}(:,qi(i));
    end
    u_aim = u_aim(:); mu = mu(:);
    u_ideal = central_qp(pos, u_aim, D, R, alpha, v_max, qp_options);
    if any(isnan(u_ideal))
        nbad = nbad + 1;
        continue;                          % 这个采样点跳过（图上是断点）
    end
    e_meas(:,k) = vecnorm(reshape(mu - u_ideal, 2, N), 2, 1).';
    if ~warm_start, lam_w = zeros(N,N); ls_w = zeros(4,N); end
    [uM, lam_w, ls_w] = tac_sim(pos, u_aim, D, R, alpha, v_max, M, lam_w, ls_w);
    e_simM(:,k) = vecnorm(reshape(uM - u_ideal, 2, N), 2, 1).';
    du(:,k)     = vecnorm(reshape(uM - mu,       2, N), 2, 1).';
    if ~warm_start, lam_u = zeros(N,N); ls_u = zeros(4,N); end
    [uU, lam_u, ls_u] = tac_sim(pos, u_aim, D, R, alpha, v_max, M_user, lam_u, ls_u);
    e_simu(:,k) = vecnorm(reshape(uU - u_ideal, 2, N), 2, 1).';
end
E1 = agg(e_meas, aggregate); E2 = agg(e_simM, aggregate); E3 = agg(e_simu, aggregate);

figure;
stairs(tt, E1, 'k-', 'LineWidth', 2.0); hold on;
stairs(tt, E2, 'Color', [0 0.4470 0.7410], 'LineWidth', 1.6);
stairs(tt, E3, 'Color', [0.8500 0.3250 0.0980], 'LineWidth', 1.6);
stairs([tt(1), tt(end)], [P.e_bar P.e_bar], 'r--', 'LineWidth', 2);
hold off; grid on; box on;
xlabel('t (s)'); ylabel(sprintf('迭代误差 e（%s_i）', aggregate));
legend({ '① 实测（物理实验）', ...
         sprintf('② 仿真：TAC 步长，迭代 %d 次', M-1), ...
         sprintf('③ 仿真：TAC 步长，迭代 %d 次', M_user), ['e_bar = ' num2str(P.e_bar)] }, ...
       'Location', 'best');
title('② 迭代误差对比（固定迭代次数版）');
set(gcf, 'position', [40, 40, 980, 540]); set(gca, 'LineWidth', 1.5, 'FontSize', 14);

figure;
subplot(1,2,1); plot_per_car(tt, e_meas, '① 实测（物理实验）', P.e_bar);
subplot(1,2,2); plot_per_car(tt, e_simu, sprintf('③ 仿真（TAC，迭代 %d 次）', M_user), P.e_bar);
sgtitle('② 逐车迭代误差');

fprintf('\n【② data_sim_error_TAC】%s 口径  实测：最大 %.4f / 均值 %.4f\n', ...
    aggregate, max(E1,[],'omitnan'), mean(E1,'omitnan'));
fprintf('     仿真·同 %d 次：最大 %.4f / 均值 %.4f   仿真·%d 次：最大 %.4f / 均值 %.4f\n', ...
    M, max(E2,[],'omitnan'), mean(E2,'omitnan'), M_user, max(E3,[],'omitnan'), mean(E3,'omitnan'));
fprintf('     仿真②与实测 μ 的差别：均值 %.4f，最大 %.4f\n', mean(du(:)), max(du(:)));
if nskip > 0
    fprintf('     注：有 %d 个采样点因"某台车没有对应记录"被跳过（按节拍号对齐时才会出现）。\n', nskip);
end
if nbad > 0
    fprintf('     注：有 %d 个采样点的集中式 QP 本身不可行（车挤得太近、约束互相冲突），已跳过。\n', nbad);
end

%% ===================== ③ 连接关系与最大局部子网络规模 =====================
max_link = nan(1,nk);
edges_link = cell(1,nk); sizes_link = cell(1,nk);
deg = nan(N,nk); conn_cnt = zeros(N,N);
for k = 1:nk
    pos = zeros(2,N);
    qi = zeros(1,N); qi(1) = k;
    for i = 2:N, qi(i) = idxmap{1,i}(k); end
    if any(qi == 0), continue; end
    for i = 1:N
        pos(:,i) = RD.pose{i}(:,qi(i));
    end
    Ag = false(N,N); Al = false(N,N);
    for i = 1:N-1
        for j = i+1:N
            if norm(pos(:,i)-pos(:,j)) <= R, Ag(i,j)=true; Ag(j,i)=true; end
            li = RD.lam{i}(:, qi(i));        % car i 记的 λ（对齐到 car1 的这一拍）
            lj = RD.lam{j}(:, qi(j));
            if li(j) > 0 || lj(i) > 0, Al(i,j)=true; Al(j,i)=true; end
        end
    end
    Ak = Ag | Al;
    [~, szk] = comps(Ak);
    max_link(k) = max(szk);
    sizes_link{k} = strjoin(arrayfun(@(v) sprintf('%d', v), szk, 'UniformOutput', false), ' ');
    edges_link{k} = edges_str(Ak);
    deg(:,k) = sum(Ak, 2);
    conn_cnt = conn_cnt + double(Ak);
end

figure;
stairs(tt, max_link, 'LineWidth', 1.8, 'Color', [0 0.4470 0.7410]);
grid on; box on; xlabel('t (s)'); ylabel('最大局部子网络规模（辆）');
ylim([0.5, max(3, max(max_link))+0.5]); yticks(1:max(3, max(max_link)));
title('③ 每个采样时刻的最大局部子网络规模');
set(gcf, 'position', [40, 40, 980, 500]); set(gca, 'LineWidth', 1.4, 'FontSize', 14);

figure;
plot(tt, deg.', 'LineWidth', 1.2); grid on; box on;
xlabel('t (s)'); ylabel('邻居数（辆）');
legend(arrayfun(@(i) sprintf('car%d', i), 1:N, 'UniformOutput', false), 'Location', 'best');
title('③ 每台车的邻居数随时间');
set(gcf, 'position', [40, 40, 980, 500]); set(gca, 'LineWidth', 1.4, 'FontSize', 14);

fprintf('\n【③ network_components】最大局部子网络规模 = %d 辆', max(max_link));
[~, km] = max(max_link);
fprintf('（第 %d 个采样点, t = %.2f s）\n', km, tt(km));
for s = 1:N
    f = 100*mean(max_link==s);
    if f > 0, fprintf('     %d 辆: %.1f%% 的采样点\n', s, f); end
end

%% ===================== ④ 每轮大迭代耗时分布（原来的 time.m）=====================
dt_col = 8 + N;
all_dt = []; removed = zeros(1,N); widths = zeros(1,N);
for i = 1:N
    Mi = readmatrix(fullfile(data_dir, sprintf('car%d.txt', i)), 'Delimiter', ' ');
    widths(i) = size(Mi,2);
    dv = Mi(:, dt_col);
    dv = dv(~isnan(dv) & dv > 0);
    if ~isempty(dv)
        removed(i) = dv(1);          % 去掉每车第一个（agent 启动那一轮）
        dv = dv(2:end);
    end
    all_dt = [all_dt; dv];           %#ok<AGROW>
end
% 区间间隔 0.02 s：前 12 档是 [0,0.02) [0.02,0.04) … [0.22,0.24)，第 13 档是 >0.24
edges  = [0, 0.02, 0.04, 0.06, 0.08, 0.1, 0.12, 0.14, 0.16, 0.18, 0.2, 0.22, 0.24, inf];
labels = {'0~0.02', '0.02~0.04', '0.04~0.06', '0.06~0.08', ...
          '0.08~0.1', '0.1~0.12', '0.12~0.14', '0.14~0.16', ...
          '0.16~0.18', '0.18~0.2', '0.2~0.22', '0.22~0.24', '>0.24'};
counts = histcounts(all_dt, edges);

figure;
bar(counts, 'FaceColor', [0.2 0.6 0.8]);
set(gca, 'XTick', 1:numel(counts), 'XTickLabel', labels, 'FontSize', 11, 'LineWidth', 1.2);
xtickangle(45); grid on;
xlabel('每轮大迭代耗时 (s)'); ylabel('数量');
ylim([0, max(counts)*1.15]);
for i = 1:numel(counts)
    text(i, counts(i), num2str(counts(i)), 'HorizontalAlignment','center', ...
        'VerticalAlignment','bottom', 'FontSize', 11);
end
title('④ 每轮大迭代耗时分布');
set(gcf, 'position', [40, 40, 900, 520]);

fprintf('\n【④ time】合计 %d 轮，均值 %.4f s，中位 %.4f s，最大 %.4f s\n', ...
    sum(counts), mean(all_dt), median(all_dt), max(all_dt));
for i = 1:numel(counts)
    fprintf('     %-12s %8d  (%.2f%%)\n', labels{i}, counts(i), 100*counts(i)/sum(counts));
end

fprintf('\n===== 四套结果都画完了（共 7 个图窗），逐个查看即可 =====\n');


%% ===================== 局部函数 =====================
function [vxy, t_v, min_dis, t_p] = read_ground_station(data_dir, N)
% 读地面站两份记录：record_vsafe.txt（安全速度, cm/s）与 car_poses_wide.txt（位姿）
    vsafe  = readmatrix(fullfile(data_dir, 'record_vsafe.txt'), 'Delimiter', '\t');
    poses  = readmatrix(fullfile(data_dir, 'car_poses_wide.txt'), 'Delimiter', '\t');
    vsafe  = vsafe(2:end, :);
    poses  = poses(2:end, :);
    t0 = min([first_num(fullfile(data_dir, 'record_vsafe.txt')), ...
              first_num(fullfile(data_dir, 'car_poses_wide.txt'))]);
    t_v = vsafe(:,1) - t0;
    vxy = zeros(size(vsafe,1), N);
    for c = 1:N
        vx = vsafe(:, 2*c) * 0.01;   vy = vsafe(:, 2*c+1) * 0.01;
        vxy(:,c) = max(abs(vx), abs(vy));
    end
    vxy = vxy.';
    jump = 1.5 * max(vxy(:));
    for c = 1:N
        for k = 2:size(vxy,2)-50
            if abs(vxy(c,k) - vxy(c,k-1)) > jump
                vxy(c,k) = vxy(c,k-1);
            end
        end
    end
    t_p = poses(:,1) - t0;
    rows = size(poses,1);
    min_dis = zeros(N, rows);
    for k = 1:rows
        Pk = zeros(2,N);
        for i = 1:N, Pk(:,i) = [poses(k,2*i); poses(k,2*i+1)]; end
        for i = 1:N
            d = vecnorm(Pk - Pk(:,i), 2, 1); d(i) = inf;
            min_dis(i,k) = min(d);
        end
    end
end

function t0 = first_num(f)
    t0 = NaN;
    fid = fopen(f, 'r');
    if fid < 0, return; end
    while ~feof(fid)
        ln = fgetl(fid);
        if ~ischar(ln), break; end
        ln = strtrim(ln);
        if isempty(ln) || startsWith(ln, '%'), continue; end
        v = sscanf(ln, '%f', 1);
        if ~isempty(v), t0 = v; end
        break;
    end
    fclose(fid);
end


function [u, lam, lself] = tac_sim(pos, u_aim, D, R, alpha, v_max, M, lam, lself)
    N = size(pos,2);
    nb = false(N,N); dirs = zeros(2,N,N); b = zeros(N,N);
    for i = 1:N
        for j = 1:N
            if i == j, continue; end
            dp = pos(:,j) - pos(:,i); d = norm(dp);
            if d <= R
                nb(i,j) = true; dirs(:,i,j) = dp/d; b(i,j) = alpha*(d - D);
            end
        end
    end
    G2 = zeros(1,N);
    for i = 1:N
        S = zeros(2,2);
        for j = find(nb(i,:)), a = dirs(:,i,j); S = S + a*a.'; end
        G2(i) = 2 + max(max(eig((S+S.')/2)), 0);
    end
    x = u_aim;
    for it = 1:M
        for i = 1:N
            ts = 2/G2(i); xi = x(2*i-1:2*i);
            lself(1,i) = max(0, lself(1,i) + ts*( xi(1) - v_max));
            lself(2,i) = max(0, lself(2,i) + ts*(-xi(1) - v_max));
            lself(3,i) = max(0, lself(3,i) + ts*( xi(2) - v_max));
            lself(4,i) = max(0, lself(4,i) + ts*(-xi(2) - v_max));
        end
        lam_new = lam;
        for i = 1:N-1
            for j = i+1:N
                if ~nb(i,j), continue; end
                tl  = 2/(G2(i) + G2(j));
                res = dirs(:,i,j).'*(x(2*i-1:2*i) - x(2*j-1:2*j)) - b(i,j);
                v   = max(0, lam(i,j) + tl*res);
                lam_new(i,j) = v; lam_new(j,i) = v;
            end
        end
        lam = lam_new;
        xnew = zeros(2*N,1);
        for i = 1:N
            xi = u_aim(2*i-1:2*i);
            for j = 1:N
                if j ~= i && nb(i,j), xi = xi - 0.5*lam(i,j)*dirs(:,i,j); end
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
    N = size(pos,2);
    A = zeros(0, 2*N); b = zeros(0,1);
    for i = 1:N-1
        for j = i+1:N
            dp = pos(:,j) - pos(:,i); d = norm(dp);
            if d <= R
                dir = dp/d; row = zeros(1, 2*N);
                row(2*i-1:2*i) = dir.'; row(2*j-1:2*j) = -dir.';
                A(end+1,:) = row; b(end+1,1) = alpha*(d - D);   %#ok<AGROW>
            end
        end
    end
    [u_ideal, ~, ef] = quadprog(2*eye(2*N), -2*u_aim, A, b, [], [], ...
        -v_max*ones(2*N,1), v_max*ones(2*N,1), [], options);
    if ef <= 0 || any(~isfinite(u_ideal))
        u_ideal = nan(2*N,1);      % 该采样点无可行解（返回 NaN，由调用方跳过）
    end
end

function y = agg(E, mode)
    switch lower(mode)
        case 'max',  y = max(E, [], 1, 'omitnan');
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
    hold off; grid on; box on; xlabel('t (s)'); ylabel('e_i'); title(ttl);
    legend(arrayfun(@(i) sprintf('car%d', i), 1:size(E,1), 'UniformOutput', false), 'Location', 'best');
    set(gca, 'LineWidth', 1.3, 'FontSize', 12);
end

function [comp, sizes] = comps(A)
    N = size(A,1); comp = zeros(1,N); k = 0; sizes = [];
    for s = 1:N
        if comp(s) ~= 0, continue; end
        k = k+1; stk = s; comp(s) = k; cnt = 0;
        while ~isempty(stk)
            v = stk(end); stk(end) = []; cnt = cnt+1;
            nb = find(A(v,:) & comp == 0); comp(nb) = k; stk = [stk, nb];
        end
        sizes(k) = cnt;                              %#ok<AGROW>
    end
end

function s = edges_str(A)
    N = size(A,1); p = {};
    for i = 1:N-1
        for j = i+1:N
            if A(i,j), p{end+1} = sprintf('%d-%d', i, j); end   %#ok<AGROW>
        end
    end
    if isempty(p), s = 'none'; else, s = strjoin(p, ' | '); end
end
