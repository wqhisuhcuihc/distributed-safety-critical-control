%% 计算分布式迭代误差 e 并绘图
%
% 误差定义（与论文一致）：
%     e_i(t_k) = | mu_i(tau_k,M) - v_i^ideal(t_k) |
% 其中
%     mu_i(tau_k,M)   —— 取日志里 k_self = Maxiter-1 那一行记录的实际安全速度；
%     v_i^ideal(t_k)  —— 集中式 QP（论文式 (11)-(12)）的最优解，用 quadprog 求。
%
% 参考值直接由集中式 QP 求得。

clc; clear; close all;

%% ===== 参数设置：自动读取车端回传的实验参数 =====
% 换数据时只要替换「实验数据」文件夹里的内容即可，这里不用再手改任何数字：
% 脚本会自动从 agent*.log 里读 N / MAX_iter / Ds / comm / K_a / K_b /
% Limit / tau，并换算出 QP 里要用的 D、R、alpha、v_max、M。
% 若要在某批数据上强制指定某个值，把它填进下面的 override（NaN = 自动）。
R_override  = NaN;      % 约束激活半径，自动 = Ds + comm
D0_override = NaN;      % 期望安全距离参考线，自动 = 0.60
M_override  = NaN;      % 每轮迭代次数，自动 = MAX_iter
dataset     = '';       % ★要分析哪一批就写哪一批：「实验数据」下那个批次文件夹的名字，
                        %   例如 dataset = '0915_2318_标签'; 留空 = 运行时列出来让你输入（回车=最新）

script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir)
    script_dir = pwd;
end
addpath(script_dir);    % 保证同目录下的 read_exp_params.m 能被调用
P        = read_exp_params(fullfile(script_dir, '实验数据'), dataset);
data_dir = P.data_dir;

N        = P.N;           % 车辆数
MAX_iter = P.MAX_iter;    % 一轮大迭代写 MAX_iter 行日志（k_self = 0..MAX_iter-1）
M        = P.M;           % 论文口径 M = MAX_iter（每轮更新 MAX_iter 次）
D0       = P.D0;          % 车体直径（硬件参数）
D        = P.D;           % 约束里的安全距离
R        = P.R;           % 约束激活半径 = Ds + comm
alpha    = P.alpha;
v_max    = P.v_max;
if ~isnan(R_override),  R  = R_override;  end
if ~isnan(D0_override), D0 = D0_override; end
if ~isnan(M_override),  M  = M_override;  end

skip_first_cycle = true;   % 丢掉 agent 启动那一轮（耗时上百秒，不属于实验过程）

%% ===== 读取各车迭代日志 =====
% 日志列：k_self u_aim(x,y) pose(x,y) u(x,y) lambda1..lambdaN [dt |G|^2 ...]
% 所以 lambda 占第 8 ~ 7+N 列，dt 紧跟在后面，即第 8+N 列
% （6 车批次为第 14 列，4 车批次为第 12 列）。
dt_col = 8 + N;
fprintf('识别到 %d 台车，时间数据取第 %d 列。\n', N, dt_col);

raw = cell(1, N);
ncyc = inf;
for i = 1:N
    % 必须显式指定空格分隔：日志每行列数不一致，直接 readmatrix 只会解析出 1 列。
    raw{i} = readmatrix(fullfile(data_dir, sprintf('car%d.txt', i)), 'Delimiter', ' ');
    if size(raw{i}, 2) < dt_col
        error('car%d.txt 只有 %d 列，取不到第 %d 列的时间数据。', i, size(raw{i},2), dt_col);
    end
    ncyc = min(ncyc, floor(size(raw{i},1)/MAX_iter));   % 完整轮数（每轮 MAX_iter 行）
end
widths = cellfun(@(x) size(x,2), raw);
if numel(unique(widths)) > 1
    error(['各车日志的列数不一致（%s），说明 实验数据 文件夹里混进了' ...
        '不同批次的文件。请只保留同一次实验的 car*.txt，把多余的删掉或移走。'], ...
        mat2str(widths));
end
first = 1 + skip_first_cycle;
idx   = first:ncyc;
n     = numel(idx);
fprintf('各车完整轮数 %d，本次处理第 %d ~ %d 轮，共 %d 个采样点\n', ...
    ncyc, idx(1), idx(end), n);

row_k0 = (idx-1)*MAX_iter + 1;          % k_self = 0 行：u_aim 与位姿
row_kM = (idx-1)*MAX_iter + MAX_iter;   % k_self = Maxiter-1 行：实测安全速度与本轮 dt

u_aim_s    = zeros(2*N, n);
car_pose_s = zeros(2*N, n);
u_safe_s   = zeros(2*N, n);
dt         = zeros(N, n);
for i = 1:N
    data = raw{i};
    u_aim_s(2*i-1,:)    = data(row_k0, 2).';
    u_aim_s(2*i,:)      = data(row_k0, 3).';
    car_pose_s(2*i-1,:) = data(row_k0, 4).';
    car_pose_s(2*i,:)   = data(row_k0, 5).';
    u_safe_s(2*i-1,:)   = data(row_kM, 6).';
    u_safe_s(2*i,:)     = data(row_kM, 7).';
    dt(i,:)             = data(row_kM, dt_col).';
end

% 时间轴：每轮大迭代周期累加（与实验一致，采样周期不固定）
time = cumsum(dt, 2);

%% ===== 逐时刻求集中式 QP 最优解，计算迭代误差 =====
qp_options = optimoptions('quadprog', 'Display', 'off');
error_record = zeros(N, n);
for k = 1:n
    u_aim   = u_aim_s(:,k);
    pos     = reshape(car_pose_s(:,k), 2, N);
    u_exp   = reshape(u_safe_s(:,k), 2, N);        % 实验实测的 mu(tau_M)
    u_ideal = centralized_ideal_u(pos, u_aim, D, R, alpha, v_max, qp_options);
    error_record(:,k) = vecnorm(u_exp - reshape(u_ideal, 2, N), 2, 1).';
end

e_max = max(error_record(:));
fprintf('迭代误差 e：最大 %.4f，均值 %.4f\n', e_max, mean(error_record(:)));
fprintf('期望指标 e_bar = %.4f\n', P.e_bar);

%% ===== 绘图 =====
ebar_plot = P.e_bar;        % 供 plot_dismin 画那条红色虚线
plot_dismin(error_record, time, 'error');


function u_ideal = centralized_ideal_u(position, u_aim, D, R, alpha, v_max, options)
%CENTRALIZED_IDEAL_U 论文式 (11)-(12) 的集中式 QP：
%   min_u (u - v*)^T (u - v*)   s.t.  A u <= b
% 约束为所有距离不超过 R 的配对的 CBF 约束，外加速度箱约束。
    N = size(position, 2);
    n = size(position, 1);
    A = zeros(0, N*n); b = zeros(0, 1);
    for i = 1:N-1
        for j = i+1:N
            dp = position(:,j) - position(:,i);
            dist = norm(dp);
            if dist <= R
                dir = dp/dist;                       % A_s = (p_j-p_i)/|p_j-p_i|
                row = zeros(1, N*n);
                row((i-1)*n+1:i*n) = dir.';
                row((j-1)*n+1:j*n) = -dir.';
                A(end+1,:) = row;                    %#ok<AGROW>
                b(end+1,1) = alpha*(dist - D);       %#ok<AGROW>
            end
        end
    end
    lb = -v_max*ones(N*n,1);
    ub =  v_max*ones(N*n,1);
    [u_ideal, ~, exitflag] = quadprog(2*eye(N*n), -2*u_aim, A, b, ...
        [], [], lb, ub, [], options);
    if exitflag <= 0 || any(~isfinite(u_ideal))
        error('集中式 QP 求解失败（exitflag=%d）。', exitflag);
    end
end
