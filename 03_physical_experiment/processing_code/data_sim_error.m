%% 在实验轨迹上重跑分布式优化算法，仿真计算迭代误差 e
%
% 与 data_exact.m 的区别：
%   data_exact.m  用日志里【实测】的安全速度 μ(τ_M)，算的是实验的真实误差；
%   本脚本        用日志里的【位置与标称速度】在每个采样节点重新构建 QP，
%                 再用分布式算法【仿真】跑 M 次迭代得到 μ(τ_M)，
%                 与集中式 QP 最优解比较 —— 即"如果在这条实验轨迹上跑
%                 我们的分布式算法，误差会是多少"。
%
% 误差定义与论文一致：
%   e_i(t_k) = | μ_i(τ_k,M) − v_i^ideal(t_k) |，
%   v^ideal 由集中式 QP（quadprog）求得。
%
% 三种步长都会算，便于比较：
%   'experiment' 实验下发的固定步长 τ = tau_experiment（日志 tau=0.40）
%   'ICCA'       会议论文的固定步长 1/W̄
%   'TAC'        期刊论文的自适应步长 2/(G_i²+G_j²)

clc; clear; close all;

%% ===== 参数设置：自动读取车端回传的实验参数 =====
% 换数据时只要替换「实验数据」文件夹里的内容即可，这里不用再手改任何数字：
% 脚本会自动从 agent*.log 里读 N / MAX_iter / Ds / comm / K_a / K_b /
% Limit / tau，并换算出 QP 里要用的 D、R、alpha、v_max、M、τ。
% 若要在某批数据上强制指定某个值，把它填进下面的 override（NaN = 自动）。
R_override    = NaN;    % 约束激活半径，自动 = Ds + comm
D0_override   = NaN;    % 期望安全距离参考线，自动 = 0.60
M_override    = NaN;    % 每轮迭代次数，自动 = MAX_iter
tau_override  = NaN;    % 实验固定步长，自动 = 日志 tau
dataset       = '';     % ★要分析哪一批就写哪一批：「实验数据」下那个批次文件夹的名字，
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
M        = P.M;           % 论文口径 M = MAX_iter（车端实际更新 MAX_iter 次）
D0       = P.D0;          % 车体直径（硬件参数）
D        = P.D;           % 约束里的安全距离
R        = P.R;           % 约束激活半径 = Ds + comm
alpha    = P.alpha;
v_max    = P.v_max;
tau_experiment = P.tau_experiment;
if ~isnan(R_override),   R  = R_override;   end
if ~isnan(D0_override),  D0 = D0_override;  end
if ~isnan(M_override),   M  = M_override;   end
if ~isnan(tau_override), tau_experiment = tau_override; end

skip_first_cycle = true;                    % 丢掉 agent 启动那一轮
mode_for_plot = 'experiment';               % 主图画哪一种步长的结果
modes = {'experiment','TAC'};
warm_start = true;    % true ：λ 沿采样点递推（与实验下位机行为一致）
                      % false：每个采样点 λ 从 0 开始（论文里"默认 λ(τ_k,0)=0"）

%% ===== 读取日志 =====
dt_col = 8 + N;      % λ 占 8~7+N 列，dt 紧接其后 = 第 8+N 列
fprintf('识别到 %d 台车，dt 取第 %d 列。\n', N, dt_col);

raw = cell(1,N); ncyc = inf;
for i = 1:N
    raw{i} = readmatrix(fullfile(data_dir, sprintf('car%d.txt', i)), 'Delimiter', ' ');
    if size(raw{i},2) < dt_col
        error('car%d.txt 只有 %d 列，取不到第 %d 列。', i, size(raw{i},2), dt_col);
    end
    ncyc = min(ncyc, floor(size(raw{i},1)/MAX_iter));
end
widths = cellfun(@(x) size(x,2), raw);
if numel(unique(widths)) > 1
    error(['各车日志的列数不一致（%s），可能混了不同批次，请先清理 实验数据 文件夹。'], ...
        mat2str(widths));
end

first = 1 + skip_first_cycle;
idx = first:ncyc;
n = numel(idx);
row_k0 = (idx-1)*MAX_iter + 1;            % k_self=0：标称速度与位置
row_kM = (idx-1)*MAX_iter + MAX_iter;     % k_self=Maxiter-1：实测速度与本轮 dt
fprintf('完整轮数 %d，处理第 %d ~ %d 轮，共 %d 个采样点。\n', ncyc, idx(1), idx(end), n);

u_aim_s    = zeros(2*N,n);
car_pose_s = zeros(2*N,n);
u_log_s    = zeros(2*N,n);
dt         = zeros(N,n);
for i = 1:N
    data = raw{i};
    u_aim_s(2*i-1,:)    = data(row_k0,2).';
    u_aim_s(2*i,:)      = data(row_k0,3).';
    car_pose_s(2*i-1,:) = data(row_k0,4).';
    car_pose_s(2*i,:)   = data(row_k0,5).';
    u_log_s(2*i-1,:)    = data(row_kM,6).';      % 实测安全速度
    u_log_s(2*i,:)      = data(row_kM,7).';
    dt(i,:)             = data(row_kM,dt_col).';
end
time = cumsum(dt,2);

%% ===== 逐采样点：重建 QP、跑分布式算法、算误差 =====
qp_options = optimoptions('quadprog','Display','off');
e_sim = struct();  e_meas = zeros(N,n);
for m = 1:numel(modes), e_sim.(modes{m}) = zeros(N,n); end
lam_prev = cell(1,numel(modes));  ls_prev = cell(1,numel(modes));
for m = 1:numel(modes)
    lam_prev{m} = zeros(N,N);  ls_prev{m} = zeros(4,N);
end

fprintf('开始逐点仿真（%d 个采样点 × %d 种步长）...\n', n, numel(modes));
for k = 1:n
    pos   = reshape(car_pose_s(:,k),2,N);
    u_aim = u_aim_s(:,k);
    u_log = u_log_s(:,k);

    % 该采样点的集中式 QP 最优解
    u_ideal = centralized_qp(pos,u_aim,D,R,alpha,v_max,qp_options);
    e_meas(:,k) = vecnorm(reshape(u_log-u_ideal,2,N),2,1).';

    % 三种步长各仿真一次
    for m = 1:numel(modes)
        if ~warm_start
            lam_prev{m} = zeros(N,N);  ls_prev{m} = zeros(4,N);
        end
        [u_sim,lam_prev{m},ls_prev{m}] = distributed_sim(pos,u_aim,D0,D,R, ...
            alpha,v_max,M,modes{m},tau_experiment,lam_prev{m},ls_prev{m});
        e_sim.(modes{m})(:,k) = vecnorm(reshape(u_sim-u_ideal,2,N),2,1).';
    end
end

%% ===== 结果输出 =====
if warm_start
    fprintf('\nλ 起点：热启动（跟随上一个采样点，与实验下位机一致）\n');
else
    fprintf('\nλ 起点：每个采样点从 0 开始（论文默认设定）\n');
end
fprintf('%-12s %12s %12s %12s\n','步长','e 最大','e 均值','e 中位数');
fprintf('%-12s %12.4f %12.4f %12.4f\n','实测(日志)', ...
    max(e_meas(:)), mean(e_meas(:)), median(e_meas(:)));
for m = 1:numel(modes)
    E = e_sim.(modes{m});
    fprintf('%-12s %12.4f %12.4f %12.4f\n', modes{m}, ...
        max(E(:)), mean(E(:)), median(E(:)));
end

%% ===== 画误差曲线（与 data_exact.m 同样的图）=====
plot_dismin(e_sim.(mode_for_plot), time, 'error');
title(sprintf('simulated iteration error (%s step)', mode_for_plot));

%% ===== 额外：四种结果的"每时刻最大误差"对比 =====
figure; hold on;
stairs(time(1,:), max(e_meas,[],1), 'k-', 'LineWidth', 2);
len = lines(numel(modes));
for m = 1:numel(modes)
    plot(time(1,:), max(e_sim.(modes{m}),[],1), 'Color', len(m,:), 'LineWidth', 1.5);
end
    stairs([time(1,1), time(1,end)], [P.e_bar, P.e_bar], 'r--', 'LineWidth', 2);
xlabel('t (s)'); ylabel('max_i e_i');
    legend([{'measured (log)'}, modes, {['e_bar = ' num2str(P.e_bar)]}], 'Location','best');
box on; grid on; hold off;


function u_ideal = centralized_qp(pos,u_aim,D,R,alpha,v_max,options)
% 集中式 QP 最优解（论文式 (11)-(12)）：
%   min_u (u-v*)^T(u-v*),  s.t. A u <= b 与速度箱约束
    N = size(pos,2); n = size(pos,1);
    A = zeros(0,N*n); b = zeros(0,1);
    for i = 1:N-1
        for j = i+1:N
            dp = pos(:,j)-pos(:,i); d = norm(dp);
            if d <= R
                dir = dp/d;                              % A_s(i->j)
                row = zeros(1,N*n);
                row((i-1)*n+1:i*n) = dir.';
                row((j-1)*n+1:j*n) = -dir.';
                A(end+1,:) = row; %#ok<AGROW>
                b(end+1,1) = alpha*(d-D); %#ok<AGROW>
            end
        end
    end
    [u_ideal,~,ef] = quadprog(2*eye(N*n),-2*u_aim,A,b,[],[], ...
        -v_max*ones(N*n,1),v_max*ones(N*n,1),[],options);
    if ef<=0 || any(~isfinite(u_ideal))
        error('集中式 QP 求解失败（exitflag=%d）。',ef);
    end
end


function [u_safe,lam,ls] = distributed_sim(pos,u_aim,D0,D,R,alpha,v_max,M, ...
        mode,tau_exp,lam,ls)
% 在给定位置与标称速度上，用分布式对偶梯度算法迭代 M 次。
% 更新式与 DG_lamda.m 一致，另外：
%   (1) μ 更新里速度箱项按论文式 (25) 带 1/2 系数；
%   (2) 速度箱乘子按标准投影梯度恒更新（越界增大、回到界内衰减到 0）；
%       原 DG_lamda.m 只在越界时更新，会让算法收敛不到 QP 最优解。
% 步长由 mode 选择：'experiment'（固定 τ）、'ICCA'（固定 1/W̄）、
% 'TAC'（自适应 2/(G_i²+G_j²)）。
    N = size(pos,2);
    % 单元方向 A_s(i->j) = (p_j-p_i)/|p_j-p_i|，以及约束界 b_ij
    dirx = zeros(N,N); diry = zeros(N,N); b = inf(N,N);
    for i = 1:N
        for j = 1:N
            if i==j, continue; end
            dp = pos(:,j)-pos(:,i); d = norm(dp);
            dirx(i,j) = dp(1)/d; diry(i,j) = dp(2)/d;
            if d <= R
                b(i,j) = alpha*(d-D);       % 只有距离不超过 R 的配对才有约束
            end
        end
    end
    % G_i = | [A_s ; C] |，用于 TAC 的自适应步长
    % 与仿真程序 distributed_safety_filter.m 里的定义一致：
    %   A_s 为 N×2（第 i 行是 i 指向 j 的单位方向，j=i 时为 0 行）
    %   C   = [1 0;0 1;-1 0;0 -1] 为 4×2，表示速度箱约束的四个方向
    % 二者行数不同，必须【纵向】拼接成 (N+4)×2 再取 Frobenius 范数。
    C = [1 0;0 1;-1 0;0 -1];
    G = zeros(1,N);
    for i = 1:N
        As_i = [dirx(i,:); diry(i,:)].';     % N×2：i 指向各 j 的单位方向
        G(i) = norm([As_i; C]);              % (N+4)×2
    end
    n_dim = size(pos,1);
    W_bar = N/2*(1+2*R/D0)^n_dim - N/2 + N*n_dim;
    tau_fixed = 1/W_bar;          % ICCA 的全局固定步长

    x = u_aim(:);
    for it = 1:M
        % (1) 速度箱乘子：投影梯度
        for i = 1:N
            xi = x(2*i-1:2*i);
            switch mode
                case 'experiment', tb = 2/G(i);
                case 'ICCA',       tb = tau_fixed;
                case 'TAC',        tb = 2/G(i)^2;
            end
            ls(1,i) = max(0, ls(1,i) + tb*( xi(1)-v_max));
            ls(2,i) = max(0, ls(2,i) + tb*(-xi(1)-v_max));
            ls(3,i) = max(0, ls(3,i) + tb*( xi(2)-v_max));
            ls(4,i) = max(0, ls(4,i) + tb*(-xi(2)-v_max));
        end
        % (2) 边约束乘子：投影梯度，方向为 A_s^T(μ_i-μ_j) - b
        lam_new = zeros(N,N);
        for i = 1:N
            for j = 1:N
                if i==j || ~isfinite(b(i,j)), continue; end
                switch mode
                    case 'experiment', t_ij = tau_exp;
                    case 'ICCA',       t_ij = tau_fixed;
                    case 'TAC',        t_ij = 2/(G(i)^2+G(j)^2);
                end
                res = dirx(i,j)*(x(2*i-1)-x(2*j-1)) + ...
                      diry(i,j)*(x(2*i)-x(2*j)) - b(i,j);
                lam_new(i,j) = max(0, lam(i,j) + t_ij*res);
            end
        end
        lam = lam_new;
        % (3) 更新 μ（速度箱项带 1/2）
        xnew = zeros(2*N,1);
        for i = 1:N
            xi = u_aim(2*i-1:2*i);
            for j = 1:N
                if j~=i
                    xi = xi - 0.5*lam(i,j)*[dirx(i,j);diry(i,j)];
                end
            end
            xi(1) = xi(1) - 0.5*(ls(1,i)-ls(2,i));
            xi(2) = xi(2) - 0.5*(ls(3,i)-ls(4,i));
            xnew(2*i-1:2*i) = xi;
        end
        x = xnew;
    end
    u_safe = x;
end
