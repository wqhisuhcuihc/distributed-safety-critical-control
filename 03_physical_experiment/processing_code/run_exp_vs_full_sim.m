%% 物理实验 vs 全程闭环仿真：各出四张图 + 各出一段视频（分开存放，不叠加）
%%
%%  输出（<本文件夹>\结果_实测vs全程仿真\<批次>\）：
%%      物理实验\曲线1_最小距离 ~ 曲线4_局部联通子网最大节点数  (+ 轨迹.mp4)
%%      仿真\  曲线1_最小距离 ~ 曲线4_局部联通子网最大节点数    (+ 轨迹.mp4)
%%
%%  仿真用与实验完全相同的参数（α、D、R、v̆、M）和相同的初始位置/目标点：
%%      v* = kp(target - p) 限幅 v̆；每拍跑 M 次论文分布式对偶迭代；
%%      下发上一拍结果（一拍延迟 + 零阶保持）；第一拍直接下发 v*；p ← p + u·dt。
%
% 输出（全部存到 <本文件同级>\曲线图\，与「TAC_N20_定稿\曲线图」的文件清单一致）：
%   曲线1_最小距离.png / .jpg             各车到最近邻智能体的距离（红色虚线 = D0）
%   曲线2_速度最大值.png / .jpg           各车速度的无穷范数（红色虚线 = v_bar）
%   曲线3_迭代误差.png / .jpg             各车迭代误差（无参考虚线）
%   曲线4_局部联通子网最大节点数.png/.jpg  最大局部子网规模（蓝线 + 红色虚线 = n_max）
%   三曲线合并.png                        (a)(b)(c) 三幅横排
%
% 绘图风格完全照搬「TAC_N20_定稿\export_curve_figures.m」，参数一个不改：
%   白底、无标题、无坐标轴标签、无网格；边框 LineWidth=2，刻度朝内(TickDir=in)，
%   字号 18，parula 配色，曲线线宽 1.5，参考线红色虚线线宽 2.0，
%   图例 FontSize 12 / 右上角 / 带边框；每张 1024x768 像素（96 dpi），同时存 .png 与 .jpg。
%
% 数据放法：把一次实验的整个文件夹放进 <本文件夹>\实验数据\，
%   然后在下面 dataset 写它的名字；留空 = 运行时列出来让你输入（回车 = 最新那批）。

clc; clear; close all;

%% ===================== 配置 =====================
dataset     = '';        % ★要分析哪一批就写哪一批：「实验数据」下那个批次文件夹的名字
conn_mode   = 'geo';     % 连接判据：'geo' = 距离<=R（论文口径，默认）；'union' = 几何 ∪ (λ>0)
R_override  = NaN;       % 想换邻域半径算连接关系就填数字（例如 0.6）
warm_start  = false;     % false = 车端口径（每轮 λ 清零、冷启动），与实物一致
out_dirname = '结果_实测vs全程仿真';  % 总输出文件夹（建在本文件同级）
batch_env = getenv('TAC_BATCH'); if ~isempty(batch_env), dataset = batch_env; end
show_ebar   = true;      % true  = 误差图上画出红色虚线 e_bar（规定的最大误差上界，当前 0.003）
                         % false = 误差图不画参考虚线（与 N20 定稿原始版本一致）
show_figures = true;     % true  = 运行结束后把四幅图在屏幕上弹出来（保存的文件不受影响）
                         % false = 只保存到「曲线图」文件夹，不弹窗
trim_prestart = true;    % true  = 去掉地面站记录里"实验开始前"的那段静止（记录器先开、后按使能，
                         %         前面约十几秒车是不动的），把三幅图的时间原点对齐到小车开始动的时刻
                         % false = 保持地面站记录的原始时间原点（曲线前面会多一段静止）

%% ---- 四条红色虚线的数值：想手填就直接改这四个数 ----
%   NaN  = 用默认值（曲线1/2/3 来自 read_exp_params：D0 = 0.60、v_bar = 0.073、e_bar = 0.003；
%          曲线4 默认 = 本批实测的最大局部子网规模）
%   数字 = 就用你填的这个数（例如 D0_line = 0.6）
%   Inf  = 这条红虚线不画
D0_line    = 0.6;        % 曲线1 最小距离：规定的最小安全距离 D0
v_bar_line = 0.073;        % 曲线2 速度：规定的速度上界 v_bar（m/s）
e_bar_line = 0.003;        % 曲线3 迭代误差：规定的最大误差上界 e_bar
n_max_line = 3;        % 曲线4 局部子网：规定的最大子网规模 n_max
ask_bounds = true;      % true = 运行时在命令行逐个提示你输入这四条红虚线的值（直接回车 = 用上面的值）
                         %        需要交互式 MATLAB 桌面；false 时完全不打断，直接用上面的值

%% ===================== 参数与数据 =====================
script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir), script_dir = pwd; end
addpath(script_dir);

P        = read_exp_params(fullfile(script_dir, '实验数据'), dataset);
data_dir = P.data_dir;
N        = P.N;
MAX_iter = P.MAX_iter;
M        = P.MAX_iter;          % 实物一轮的 λ/μ 更新次数 = MAX_iter（k_self = 0 … MAX_iter−1）
D        = P.D;
R        = P.R;
alpha    = P.alpha;
v_max    = P.v_max;
if ~isnan(R_override), R = R_override; end

% ---- 输出目录：物理实验 / 仿真 分开 ----
base_out = fullfile(script_dir, out_dirname, dataset);
out_dir  = fullfile(base_out, '物理实验');
sim_dir  = fullfile(base_out, '仿真');
if ~exist(out_dir, 'dir'), mkdir(out_dir); end
if ~exist(sim_dir, 'dir'), mkdir(sim_dir); end

fprintf('\n【数据】%s\n', data_dir);
fprintf('  N = %d, MAX_iter = %d, Ds = %.3f, comm = %.3f ⇒ R = %.4f, alpha = %.4f, v_max = %.4f\n', ...
    N, MAX_iter, P.Ds, P.comm, R, alpha, v_max);

%% ---- 解析四条红虚线的值（手填的优先，NaN = 用默认，Inf = 不画）----
D0v   = line_value(D0_line,    P.D0);      % 曲线1
vbarv = line_value(v_bar_line, P.v_bar);   % 曲线2
ebarv = line_value(e_bar_line, P.e_bar);   % 曲线3
nmaxv = n_max_line;                        % 曲线4：NaN = 稍后取本批实测最大值

if ask_bounds && usejava('desktop')
    fprintf('\n=== 手动输入红虚线的值（直接回车 = 用方括号里的值，输入 inf = 这条线不画）===\n');
    D0v   = ask_line('曲线1 最小距离  D0      ', D0v);
    vbarv = ask_line('曲线2 速度上界  v_bar   ', vbarv);
    ebarv = ask_line('曲线3 误差上界  e_bar   ', ebarv);
    nmaxv = ask_line('曲线4 子网上限  n_max   ', nan);
end
fprintf('  红虚线：曲线1 D0 = %s、曲线2 v_bar = %s、曲线3 e_bar = %s、曲线4 n_max = %s\n', ...
    fmt_line(D0v), fmt_line(vbarv), fmt_line(ebarv), ...
    ternary_str(isnan(nmaxv), '本批实测最大值', fmt_line(nmaxv)));

%% ===================== ① 车端日志：迭代误差 + 局部联通子网 =====================
RD = load_rounds(data_dir, N, MAX_iter);
% 跨车按地面站节拍号对齐（新架构：同一节拍号 = 同一份快照 = 同一个 QP）
[idxmap, alinfo] = align_cars(RD, N);
nk = RD.rounds(1);
t_log = RD.t{1} - RD.t{1}(1);

qp_options = optimoptions('quadprog', 'Display', 'off');
e_meas   = nan(N, nk);          % 逐车误差
max_link = nan(1, nk);          % 最大局部子网规模（按 conn_mode）
max_geo  = nan(1, nk);          % 仅几何邻域口径（对照）
nbad = 0; nskip = 0;
pos_first = []; pos_last = [];

for k = 1:nk
    pos = zeros(2,N); u_aim = zeros(2,N); mu = zeros(2,N);
    qi = zeros(1,N); qi(1) = k;
    for i = 2:N, qi(i) = idxmap{1,i}(k); end
    if any(qi == 0), nskip = nskip + 1; continue; end
    for i = 1:N
        pos(:,i)   = RD.pose{i}(:, qi(i));
        u_aim(:,i) = RD.uaim{i}(:, qi(i));
        mu(:,i)    = RD.ulog{i}(:, qi(i));
    end
    if isempty(pos_first), pos_first = pos; end
    pos_last = pos;

    % --- 连接关系：几何邻域（距离 <= R）与活跃约束（λ > 0）---
    Ag = false(N,N); Al = false(N,N);
    for i = 1:N-1
        for j = i+1:N
            if norm(pos(:,i) - pos(:,j)) <= R, Ag(i,j) = true; Ag(j,i) = true; end
            li = RD.lam{i}(:, qi(i));
            lj = RD.lam{j}(:, qi(j));
            if li(j) > 0 || lj(i) > 0, Al(i,j) = true; Al(j,i) = true; end
        end
    end
    [~, sz_geo] = comps(Ag);
    max_geo(k)  = max(sz_geo);
    if strcmpi(conn_mode, 'union')
        [~, sz] = comps(Ag | Al);
    else
        sz = sz_geo;
    end
    max_link(k) = max(sz);

    % --- 误差：实测 μ 与集中式 QP 最优解的逐车偏差 ---
    u_ideal = central_qp(pos, u_aim(:), D, R, alpha, v_max, qp_options);
    if any(isnan(u_ideal)), nbad = nbad + 1; continue; end
    e_meas(:,k) = vecnorm(reshape(mu(:) - u_ideal, 2, N), 2, 1).';
end

E = e_meas;                               % N x nk
e_max = max(E(:));                        % 全程最大（逐车逐拍）
n_max = max(max_link);                    % 局部子网最大节点数 = 子网图红虚线
if isnan(nmaxv), n_line = n_max; else, n_line = nmaxv; end   % 曲线4 红虚线（可手填）

%% ===================== ② 地面站记录：最小距离 + 速度 =====================
[vxy, t_v, min_dis, t_p, t_shift] = read_ground_station(data_dir, N, trim_prestart);
d_min = min(min_dis(:));
v_peak = max(vxy(:));
if t_shift > 0
    fprintf('  地面站记录开头 %.2f s 是实验开始前的静止（记录器先开、后按使能），已去掉；\n', t_shift);
    fprintf('  三幅图的时间原点统一为"小车开始动"的那一刻。\n');
end

%% ===================== ③ 按 N20 风格出图 =====================
figs = gobjects(1,4);          % 四幅图的句柄（show_figures = true 时最后弹出来）

% (1) 最小距离：1024x768，带图例，红虚线 = D0，纵轴下限贴近 D0
figs(1) = make_paper_figure(min_dis, t_p, t_p(end), 'bound_low', D0v, true);
save_paper_figure(figs(1), fullfile(out_dir, '曲线1_最小距离.jpg'), 1024, 768);
save_paper_figure(figs(1), fullfile(out_dir, '曲线1_最小距离.png'), 1024, 768);

% (2) 速度最大值：1024x768，带图例，红虚线 = v_bar
figs(2) = make_paper_figure(vxy, t_v, t_v(end), 'bound', vbarv, true);
save_paper_figure(figs(2), fullfile(out_dir, '曲线2_速度最大值.jpg'), 1024, 768);
save_paper_figure(figs(2), fullfile(out_dir, '曲线2_速度最大值.png'), 1024, 768);

% (3) 迭代误差：1024x768，带图例，红虚线 = e_bar（规定的最大误差上界）
if show_ebar && isfinite(ebarv)
    figs(3) = make_paper_figure(E, t_log, t_log(end), 'free', NaN, true, ebarv);
else
    figs(3) = make_paper_figure(E, t_log, t_log(end), 'free', NaN, true);
end
save_paper_figure(figs(3), fullfile(out_dir, '曲线3_迭代误差.jpg'), 1024, 768);
save_paper_figure(figs(3), fullfile(out_dir, '曲线3_迭代误差.png'), 1024, 768);

% (4) 局部联通子网最大节点数：单幅，蓝线，红虚线 = n_max，无图例
figs(4) = make_paper_figure(max_link, t_log, t_log(end), 'bound', n_line, false);
save_paper_figure(figs(4), fullfile(out_dir, '曲线4_局部联通子网最大节点数.jpg'), 1024, 768);
save_paper_figure(figs(4), fullfile(out_dir, '曲线4_局部联通子网最大节点数.png'), 1024, 768);

% 三曲线合并（同风格，(a)(b)(c) 标注）
export_combined_figure(t_p, min_dis, D0v, t_v, vxy, vbarv, t_log, E, ebarv, ...
    fullfile(out_dir, '三曲线合并.png'));

% 四幅图：要么弹出来，要么关掉（保存好的文件都一样）
if show_figures
    tile_figures(figs);
else
    for k = 1:numel(figs)
        if isvalid(figs(k)), close(figs(k)); end
    end
end

%% ===================== ④ 命令行汇总 =====================
fprintf('\n【曲线1 最小距离】全程最小 %.4f m（红虚线 D0 = %s）\n', d_min, fmt_line(D0v));
fprintf('【曲线2 速度最大值】全程最大 %.4f m/s（红虚线 v_bar = %s，限速 %.4f）\n', ...
    v_peak, fmt_line(vbarv), v_max);
fprintf('【曲线3 迭代误差】最大 %.4f（均值 %.4f）', e_max, mean(E(:), 'omitnan'));
if isfinite(ebarv), fprintf('，红虚线 e_bar = %.4f', ebarv); end
fprintf('\n');
fprintf('【曲线4 局部联通子网最大节点数】本批实测 n_max = %d', n_max);
[~, km] = max(max_link);
fprintf('（t = %.2f s），红虚线 n_max = %s\n', t_log(km), fmt_line(n_line));
fprintf('     几何口径（距离<=R）n_max = %d；', max(max_geo));
for s = 1:N
    f = 100*mean(max_link == s, 'omitnan');
    if f > 0, fprintf('\n     %d 辆: %.1f%% 的采样点', s, f); end
end
fprintf('\n');
if nskip > 0, fprintf('     注：%d 个采样点因某台车没有对应记录被跳过。\n', nskip); end
if nbad  > 0, fprintf('     注：%d 个采样点的集中式 QP 不可行（车挤得太近），已跳过。\n', nbad); end

fprintf('\n曲线图已按《TAC_N20_定稿》风格导出到：%s\n', out_dir);
if show_figures
    fprintf('四幅图已弹出（窗口显示大小不影响保存出来的像素尺寸）。\n');
end

%% ===================== ⑤ 全程闭环仿真（同参数、同初始位置/目标）=====================
if ~isempty(pos_first) && ~isempty(pos_last)
    P0 = pos_first;  Gtar = pos_last;
    fprintf('\n【全程闭环仿真】初始位置取实验首帧，目标取实验末帧；kp=0.40，dt=0.10 s，M=%d\n', M);
    sim = run_full_sim(P0, Gtar, D0v, D, R, alpha, v_max, 0.40, M, 0.10, 200, qp_options);
    fprintf('  仿真结束 t = %.1f s；最小距离 %.4f m，速度最大 %.4f m/s，误差最大 %.4f，n_max = %d\n', ...
        sim.t(end), sim.min_dist, sim.v_peak, sim.e_max, sim.n_max);

    figs_s = gobjects(1,4);
    figs_s(1) = make_paper_figure(sim.nearest, sim.t, sim.t(end), 'bound_low', D0v, true);
    save_paper_figure(figs_s(1), fullfile(sim_dir, '曲线1_最小距离.jpg'), 1024, 768);
    save_paper_figure(figs_s(1), fullfile(sim_dir, '曲线1_最小距离.png'), 1024, 768);

    figs_s(2) = make_paper_figure(sim.speed, sim.t, sim.t(end), 'bound', vbarv, true);
    save_paper_figure(figs_s(2), fullfile(sim_dir, '曲线2_速度最大值.jpg'), 1024, 768);
    save_paper_figure(figs_s(2), fullfile(sim_dir, '曲线2_速度最大值.png'), 1024, 768);

    if show_ebar && isfinite(ebarv)
        figs_s(3) = make_paper_figure(sim.err, sim.t, sim.t(end), 'free', NaN, true, ebarv);
    else
        figs_s(3) = make_paper_figure(sim.err, sim.t, sim.t(end), 'free', NaN, true);
    end
    save_paper_figure(figs_s(3), fullfile(sim_dir, '曲线3_迭代误差.jpg'), 1024, 768);
    save_paper_figure(figs_s(3), fullfile(sim_dir, '曲线3_迭代误差.png'), 1024, 768);

    figs_s(4) = make_paper_figure(sim.ncomp, sim.t, sim.t(end), 'bound', n_line, false);
    save_paper_figure(figs_s(4), fullfile(sim_dir, '曲线4_局部联通子网最大节点数.jpg'), 1024, 768);
    save_paper_figure(figs_s(4), fullfile(sim_dir, '曲线4_局部联通子网最大节点数.png'), 1024, 768);

    % ---- 两段视频：物理实验 / 仿真 ----
    render_experiment_video(data_dir, N, R, t_shift, fullfile(out_dir, '物理实验轨迹.mp4'));
    render_animation(sim.X, sim.t, R, '仿真', fullfile(sim_dir, '仿真轨迹.mp4'));

    if show_figures
        tile_figures(figs_s);
    else
        for k = 1:numel(figs_s)
            if isvalid(figs_s(k)), close(figs_s(k)); end
        end
    end
    fprintf('仿真四图 + 两段视频已输出到：%s\n', base_out);
else
    warning('没有可用的实验采样点，跳过全程仿真。');
end


%% ===================== 局部函数 =====================
function S = run_full_sim(P0, G, D0, D, R, alpha, vmax, kp, M, dt, Tmax, qpopts)
% 全程闭环：标称控制 + 论文分布式安全滤波器（一拍延迟 + 零阶保持）
    N = size(P0,2);
    radius = D0/2; safe = D - D0; wifi = R - D0;
    steps = round(Tmax/dt);
    X = zeros(2,N,steps); nearest = zeros(N,steps); speed = zeros(N,steps);
    err = zeros(N,steps); ncomp = zeros(1,steps); tt = zeros(1,steps);
    P = P0; u_safe = zeros(2*N,1); nrec = 0; cnt_arrive = 0;
    min_dist = inf; v_peak = 0; e_max = 0; n_max = 1;
    for k = 1:steps
        nominal = kp*(G - P);
        nominal = nominal .* min(1, vmax ./ max(vecnorm(nominal,2,1), eps));
        u_aim = nominal(:);
        if k == 1, u_app = u_aim; else, u_app = u_safe; end
        u_safe = dg_filter_local(P, u_aim, radius, safe, wifi, alpha, M, vmax);
        u_ideal = central_qp(P, u_aim, D, R, alpha, vmax, qpopts);
        if any(isnan(u_ideal))
            e_now = nan(N,1);
        else
            e_now = vecnorm(reshape(u_safe - u_ideal,2,N),2,1).';
        end
        P = P + reshape(u_app,2,N)*dt;
        nrec = nrec + 1;
        X(:,:,nrec) = P; tt(nrec) = k*dt;
        for i = 1:N
            d = vecnorm(P - P(:,i)); d(i) = inf; nearest(i,nrec) = min(d);
        end
        speed(:,nrec) = max(abs(reshape(u_app,2,N)),[],1).';
        err(:,nrec) = e_now;
        ncomp(nrec) = largest_comp(P, R);
        min_dist = min(min_dist, min(nearest(:,nrec)));
        v_peak = max(v_peak, max(speed(:,nrec)));
        e_max = max(e_max, max(e_now));
        n_max = max(n_max, ncomp(nrec));
        if max(vecnorm(G - P,2,1)) < 0.01
            cnt_arrive = cnt_arrive + 1;
            if cnt_arrive >= 20, break; end
        else
            cnt_arrive = 0;
        end
    end
    S = struct('X',X(:,:,1:nrec),'t',tt(1:nrec),'nearest',nearest(:,1:nrec), ...
        'speed',speed(:,1:nrec),'err',err(:,1:nrec),'ncomp',ncomp(1:nrec), ...
        'min_dist',min_dist,'v_peak',v_peak,'e_max',e_max,'n_max',n_max);
end

function x = dg_filter_local(P, u_aim, radius, safe, wifi, alpha, M, vmax)
% 论文 (22)-(25)/(32)-(34)；|G_i|² 只累加 R 内邻居；λ 冷启动
    N = size(P,2); R = 2*radius + wifi; D = 2*radius + safe;
    nb = false(N); A = zeros(2,N,N); b = zeros(N);
    for i = 1:N
        for j = 1:N
            if i == j, continue; end
            dp = P(:,j) - P(:,i); d = norm(dp);
            if d <= R
                nb(i,j) = true; A(:,i,j) = dp/d; b(i,j) = alpha*(d - D);
            end
        end
    end
    G2 = zeros(1,N);
    for i = 1:N
        S = zeros(2);
        for j = find(nb(i,:)), a = A(:,i,j); S = S + a*a.'; end
        G2(i) = 2 + max(max(eig((S+S.')/2)), 0);
    end
    lam = zeros(N); lself = zeros(4,N); x = u_aim;
    for it = 1:M
        for i = 1:N
            ts = 2/G2(i); xi = x(2*i-1:2*i);
            lself(1,i) = max(0, lself(1,i) + ts*( xi(1) - vmax));
            lself(2,i) = max(0, lself(2,i) + ts*(-xi(1) - vmax));
            lself(3,i) = max(0, lself(3,i) + ts*( xi(2) - vmax));
            lself(4,i) = max(0, lself(4,i) + ts*(-xi(2) - vmax));
        end
        lam_new = lam;
        for i = 1:N-1
            for j = i+1:N
                if ~nb(i,j), continue; end
                tl = 2/(G2(i)+G2(j));
                res = A(:,i,j).'*(x(2*i-1:2*i) - x(2*j-1:2*j)) - b(i,j);
                v = max(0, lam(i,j) + tl*res);
                lam_new(i,j) = v; lam_new(j,i) = v;
            end
        end
        lam = lam_new;
        xnew = zeros(2*N,1);
        for i = 1:N
            xi = u_aim(2*i-1:2*i);
            for j = 1:N
                if j ~= i && nb(i,j), xi = xi - 0.5*lam(i,j)*A(:,i,j); end
            end
            xi(1) = xi(1) - 0.5*(lself(1,i) - lself(2,i));
            xi(2) = xi(2) - 0.5*(lself(3,i) - lself(4,i));
            xnew(2*i-1:2*i) = xi;
        end
        x = xnew;
    end
end

function m = largest_comp(P, R)
    N = size(P,2); A = false(N);
    for i = 1:N-1
        for j = i+1:N
            if norm(P(:,i)-P(:,j)) <= R, A(i,j)=true; A(j,i)=true; end
        end
    end
    seen = false(1,N); m = 0;
    for s = 1:N
        if seen(s), continue; end
        stk = s; seen(s) = true; cnt = 0;
        while ~isempty(stk)
            v = stk(end); stk(end) = [];
            cnt = cnt + 1;
            nb = find(A(v,:) & ~seen);
            stk = [stk, nb]; seen(nb) = true; %#ok<AGROW>
        end
        m = max(m, cnt);
    end
end

function render_experiment_video(data_dir, N, R, t_start, outfile)
    poses = readmatrix(fullfile(data_dir,'car_poses_wide.txt'), 'Delimiter', '\t');
    poses = poses(~any(isnan(poses),2),:);
    t = poses(:,1) - t_start;
    keep = t >= 0;
    poses = poses(keep,:); t = t(keep);
    X = zeros(2,N,numel(t));
    for i = 1:N
        X(1,i,:) = poses(:,2*i); X(2,i,:) = poses(:,2*i+1);
    end
    render_animation(X, t, R, '实测', outfile);
end

function render_animation(X, t, R, prefix, outfile)
    N = size(X,2);
    colors = [0.85 0.33 0.10; 0.00 0.45 0.74; 0.47 0.67 0.19; ...
              0.49 0.18 0.56; 0.30 0.75 0.93; 0.93 0.69 0.13];
    circle_r = 0.13;
    fig = figure('Color','w','Position',[60 60 820 720]); set(fig,'Renderer','painters');
    ax = axes('Parent',fig); hold(ax,'on');
    allP = reshape(X, 2, []);
    lo = min(allP,[],2)-0.45; hi = max(allP,[],2)+0.45;
    xlim(ax,[lo(1) hi(1)]); ylim(ax,[lo(2) hi(2)]); axis(ax,'equal'); grid(ax,'on'); box(ax,'on');
    xlabel(ax,'x (m)'); ylabel(ax,'y (m)'); set(ax,'FontSize',11);
    pairs = zeros(0,2); hL = gobjects(0);
    for i = 1:N-1
        for j = i+1:N
            pairs(end+1,:) = [i j];
            hL(end+1) = plot(ax, nan, nan, '--', 'Color',[0 0 0], 'LineWidth',1.4);
        end
    end
    h = gobjects(1,N); tr = gobjects(1,N); hLeg = gobjects(1,N);
    for i = 1:N
        h(i) = rectangle(ax,'Position',[0 0 2*circle_r 2*circle_r],'Curvature',[1 1], ...
            'FaceColor',colors(i,:),'EdgeColor',colors(i,:)*0.65,'LineWidth',1.2);
        tr(i) = plot(ax, X(1,i,1), X(2,i,1), '-', 'Color',[colors(i,:) 0.45], 'LineWidth',1.0);
        hLeg(i) = plot(ax, NaN, NaN, 'o', 'MarkerSize',12, 'LineStyle','none', ...
            'MarkerFaceColor',colors(i,:),'MarkerEdgeColor',colors(i,:)*0.65);
    end
    legend(ax, [hL(1), hLeg], [{'link (d \leq R)'}, arrayfun(@(i) sprintf('car%d',i),1:N,'UniformOutput',false)], ...
        'Location','northeastoutside','FontSize',9);
    try, vw = VideoWriter(outfile,'MPEG-4'); catch, vw = VideoWriter(outfile,'Motion JPEG AVI'); end
    vw.FrameRate = 10; vw.Quality = 92; open(vw);
    for f = 1:size(X,3)
        P = X(:,:,f); nlink = 0;
        for q = 1:size(pairs,1)
            i = pairs(q,1); j = pairs(q,2);
            if norm(P(:,i)-P(:,j)) <= R
                nlink = nlink + 1;
                set(hL(q),'XData',[P(1,i) P(1,j)],'YData',[P(2,i) P(2,j)]);
            else
                set(hL(q),'XData',NaN,'YData',NaN);
            end
        end
        for i = 1:N
            set(h(i),'Position',[P(1,i)-circle_r, P(2,i)-circle_r, 2*circle_r, 2*circle_r]);
            set(tr(i),'XData',X(1,i,1:f),'YData',X(2,i,1:f));
        end
        title(ax, sprintf('%s   t = %.1f s   links = %d', prefix, t(f), nlink));
        drawnow; writeVideo(vw, getframe(fig));
    end
    close(vw); close(fig);
    fprintf('  视频已保存：%s\n', outfile);
end

function fig = make_paper_figure(data, t, final_time, kind, bound, show_legend, extra_bound)
% 与 TAC_N20_定稿\export_curve_figures.m 的 make_reference_figure 完全一致
% extra_bound（可选）：额外再画一条红色虚线（默认不画）
    if nargin < 7, extra_bound = NaN; end
    width_px = 1024; height_px = 768;
    fig = figure('Color','w', ...
        'Visible','off', ...
        'Units','pixels', ...
        'Position',[50 50 width_px height_px], ...
        'Renderer','painters', ...
        'InvertHardcopy','off');

    ax = axes('Parent',fig,'Units','normalized','Position',[0.060 0.058 0.921 0.903]);
    hold(ax,'on');

    n_curve = size(data,1);
    colors = parula(n_curve);
    if n_curve == 1
        % 单条曲线（局部联通子网最大节点数）：用默认蓝
        colors = [0 0.4470 0.7410];
    end
    curve_handles = gobjects(n_curve,1);
    for i = 1:n_curve
        curve_handles(i) = plot(ax, t, data(i,:), 'Color', colors(i,:), 'LineWidth', 1.5);
    end

    if strcmp(kind,'bound') || strcmp(kind,'bound_low')
        plot(ax, [0 final_time], [bound bound], 'r--', 'LineWidth', 2.0);
    end
    if isfinite(extra_bound)
        plot(ax, [0 final_time], [extra_bound extra_bound], 'r--', 'LineWidth', 2.0);
    end

    set(ax,'Box','on','LineWidth',2.0,'FontSize',18,'FontWeight','normal', ...
        'TickDir','in','TickLength',[0.012 0.025],'Layer','top', ...
        'XMinorTick','off','YMinorTick','off');
    grid(ax,'off');

    xlim(ax,[0 final_time]);
    set_time_ticks(ax, final_time);

    finite_values = data(isfinite(data));
    switch kind
        case 'bound'
            if isempty(finite_values)
                upper_limit = 1.1*max(bound,1);
            else
                upper_limit = 1.1*max([finite_values(:); bound]);
            end
            ylim(ax,[0 upper_limit]);
        case 'bound_low'
            % 论文 Fig.6(a) 的纵轴下限贴在 D0 附近
            upper_limit = 1.1*max([finite_values(:); bound]);
            ylim(ax,[0.95*bound upper_limit]);
        case 'free'
            if isfinite(extra_bound) && ~isempty(finite_values)
                % 画了 e_bar 红线：按"11 成"取上限，和另外两幅带红线的图一致，
                % 保证红线不贴在顶边上
                upper_limit = 1.1*max([finite_values(:); extra_bound]);
            elseif isempty(finite_values)
                upper_limit = 1;
            else
                upper_limit = max(1.05*max(finite_values), eps);
            end
            ylim(ax,[0 upper_limit]);
    end

    if show_legend
        labels = arrayfun(@(k) sprintf('Agent%d',k), 1:n_curve, 'UniformOutput', false);
        lgd = legend(ax, curve_handles, labels, 'Location','northeast', ...
            'FontSize',12,'Box','on','Interpreter','none');
        try
            lgd.LineWidth = 1.5;
        catch
        end
    else
        legend(ax,'off');
    end

    hold(ax,'off');
end

function export_combined_figure(t1, d1, b1, t2, d2, b2, t3, d3, b3, filename)
% 三幅横排：(a) 最小距离 (b) 速度最大值 (c) 迭代误差，风格与单幅一致
    final_time = max([t1(end), t2(end), t3(end)]);
    fig = figure('Color','w','Visible','off','Units','pixels', ...
        'Position',[60 60 1560 470],'Renderer','painters','InvertHardcopy','off');

    specs = {t1, d1, b1, '(a)'; t2, d2, b2, '(b)'; t3, d3, b3, '(c)'};
    for k = 1:3
        ax = axes('Parent',fig,'Units','normalized', ...
            'Position',[0.045+(k-1)*0.325 0.09 0.285 0.84]);
        hold(ax,'on');
        tk = specs{k,1}; data = specs{k,2}; bound = specs{k,3};
        n_curve = size(data,1);
        colors = parula(n_curve);
        handles = gobjects(n_curve,1);
        for i = 1:n_curve
            handles(i) = plot(ax, tk, data(i,:), 'Color', colors(i,:), 'LineWidth', 1.5);
        end
        if isfinite(bound)
            plot(ax, [0 final_time], [bound bound], 'r--', 'LineWidth', 2.0);
        end
        set(ax,'Box','on','LineWidth',2.0,'FontSize',16, ...
            'TickDir','in','TickLength',[0.012 0.025],'Layer','top', ...
            'XMinorTick','off','YMinorTick','off');
        grid(ax,'off');
        xlim(ax,[0 final_time]);
        set_time_ticks(ax, final_time);
        finite_values = data(isfinite(data));
        if k == 3
            % (c) 与单幅误差图一致：画了 e_bar 红线就按 11 成取上限，没画就按 1.05 倍
            if isfinite(bound)
                upper = 1.1*max([finite_values(:); bound]);
            else
                upper = max(1.05*max(finite_values), eps);
            end
        elseif isfinite(bound)
            upper = 1.1*max([finite_values(:); bound]);
        else
            upper = max(1.05*max(finite_values), eps);
        end
        ylim(ax,[0 upper]);
        text(ax, 0.02*final_time, 0.93*upper, specs{k,4}, ...
            'FontSize',16,'FontWeight','bold');
        hold(ax,'off');
    end
    print(fig, filename, '-dpng', '-r96');
    close(fig);
end

function set_time_ticks(ax, final_time)
    if final_time <= 40
        tick_step = 5;
    elseif final_time <= 80
        tick_step = 10;
    elseif final_time <= 160
        tick_step = 20;
    else
        tick_step = 50;
    end
    xticks(ax, 0:tick_step:final_time);
end

function save_paper_figure(fig, filename, width_px, height_px)
% 以 96 dpi + 显式纸张尺寸保存，输出像素尺寸精确等于 width_px x height_px
    dpi = 96;
    set(fig,'PaperUnits','inches', ...
        'PaperPositionMode','manual', ...
        'PaperPosition',[0 0 width_px/dpi height_px/dpi], ...
        'PaperSize',[width_px/dpi height_px/dpi]);
    [~,~,ext] = fileparts(filename);
    resolution_flag = sprintf('-r%d', dpi);
    if exist(filename,'file'), delete(filename); end
    switch lower(ext)
        case {'.jpg','.jpeg'}
            print(fig, filename, '-djpeg', resolution_flag);
        case '.png'
            print(fig, filename, '-dpng', resolution_flag);
        otherwise
            error('Unsupported figure format: %s', ext);
    end
end

function tile_figures(figs)
% 把四幅图排成 2x2 显示在屏幕上（只影响窗口显示，不影响保存出来的像素尺寸）
    try
        scr = get(0, 'ScreenSize');            % [x0 y0 宽 高]
    catch
        scr = [1 1 1920 1080];
    end
    W = scr(3); H = scr(4);
    w = min(860, round(0.45*W));
    h = min(500, round(0.42*H));
    x0 = max(20, round(0.02*W));
    y0 = max(50, round(0.05*H));
    gap = 30;
    pos = [x0,       y0+h+gap, w, h; ...
           x0+w+gap, y0+h+gap, w, h; ...
           x0,       y0,       w, h; ...
           x0+w+gap, y0,       w, h];
    drawnow;
    for k = 1:numel(figs)
        if ~isvalid(figs(k)), continue; end
        set(figs(k), 'Position', pos(k,:));
        figure(figs(k));                       % 显示并置顶
    end
    drawnow;
end

function v = line_value(user_val, auto_val)
% 红虚线取值：手填的优先；NaN = 用默认值；Inf = 不画这条线
    if isnan(user_val), v = auto_val; else, v = user_val; end
end

function v = ask_line(name, cur)
% 命令行问一条红虚线的值：回车 = 保持不变，输入 inf = 不画
    if isnan(cur)
        s = input(sprintf('  %s [自动]（回车=自动，填数字，inf=不画）： ', name), 's');
    else
        s = input(sprintf('  %s [%.4g]（回车=不变，填数字，inf=不画）： ', name, cur), 's');
    end
    s = strtrim(s);
    if isempty(s), v = cur; return; end
    x = str2double(s);
    if isnan(x) && ~strcmpi(s, 'nan')
        fprintf('    没看懂「%s」，沿用原值。\n', s);
        v = cur;
    else
        v = x;
    end
end

function s = fmt_line(v)
    if isnan(v)
        s = '自动';
    elseif isinf(v)
        s = '不画';
    else
        s = sprintf('%.4g', v);
    end
end

function s = ternary_str(cond, a, b)
    if cond, s = a; else, s = b; end
end

function [vxy, t_v, min_dis, t_p, t_shift] = read_ground_station(data_dir, N, trim_prestart)
% 读地面站两份记录：record_vsafe.txt（安全速度, cm/s）与 car_poses_wide.txt（位姿）
    if nargin < 3, trim_prestart = false; end
    vsafe = readmatrix(fullfile(data_dir, 'record_vsafe.txt'), 'Delimiter', '\t');
    poses = readmatrix(fullfile(data_dir, 'car_poses_wide.txt'), 'Delimiter', '\t');
    vsafe = vsafe(2:end, :);
    poses = poses(2:end, :);
    vsafe = vsafe(~any(isnan(vsafe), 2), :);      % 丢掉可能被写了一半的末行
    poses = poses(~any(isnan(poses), 2), :);

    t0 = min([first_num(fullfile(data_dir, 'record_vsafe.txt')), ...
              first_num(fullfile(data_dir, 'car_poses_wide.txt'))]);

    t_v = vsafe(:,1) - t0;
    vxy = zeros(size(vsafe,1), N);
    for c = 1:N
        vx = vsafe(:, 2*c) * 0.01;   vy = vsafe(:, 2*c+1) * 0.01;   % cm/s -> m/s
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

    % ---- 去掉"实验开始前"那段静止：记录器先开、后按使能，前面车是不动的 ----
    %      判据：第一次出现明确的速度指令（> 0.5 mm/s）的时刻，就是小车开始动的时刻。
    %      把它平移成 t = 0，这样距离/速度两幅图与误差/子网两幅图共用同一个时间原点。
    t_shift = 0;
    if trim_prestart
        mv  = max(vxy, [], 1);
        idx = find(mv > 5e-4, 1, 'first');
        if ~isempty(idx), t_shift = t_v(idx); end
    end
    t_v = t_v - t_shift;
    t_p = t_p - t_shift;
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
        u_ideal = nan(2*N,1);
    end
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
