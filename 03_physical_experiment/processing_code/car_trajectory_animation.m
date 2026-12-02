%% 六个小车的运动轨迹动画（每台车一个彩色圆），导出 MP4
%
% 数据来源：<实验数据>\<批次>\car_poses_wide.txt —— 地面站记录的六车位姿宽表
%           （10 Hz，一行一个时刻，列 = %TimeSeq_s, Car1_X, Car1_Y, …, Car6_X, Car6_Y）
% 输出：本文件夹下的 car_trajectory_animation.mp4
%
% 用法：和别的脚本一样，把整批数据文件夹放进「实验数据」，
%       在下面 dataset 写那个文件夹的名字（留空 = 运行时列出来让你输入/自动选最新），
%       然后直接运行本脚本。本脚本是独立的，不参与 run_all.m。
%
% 可用下面的参数调整：帧率、抽样、圆的半径、要不要尾迹、只录某一段时间。

clc; clear; close all;

%% ===================== 参数 =====================
dataset    = '';        % ★要分析哪一批就写哪一批（批次文件夹名）；留空 = 运行时输入/自动
fps        = 10;        % 视频帧率。数据本身 10 Hz，所以 10 = 实时速度
step       = 1;         % 每隔几帧取一帧（1 = 全取；想快点渲染可设 2、3）
circle_r   = 0.13;      % 画面上圆的半径（米）。车体半径约 0.18，画小一点更清楚
show_trail = true;      % true = 车后面留一条同色细尾迹；不想要就改 false
show_links = true;      % ★true = 两车距离 <= R（互动半径 Ds+comm）时用黑色虚线连起来
link_lw    = 1.4;       % 黑色虚线的粗细
t_range    = [];        % 只录某一段时间，例如 [10 40]；留空 [] = 整段都录
out_name   = 'car_trajectory_animation.mp4';

script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir)
    script_dir = pwd;
end
addpath(script_dir);
P        = read_exp_params(fullfile(script_dir, '实验数据'), dataset);
data_dir = P.data_dir;
N        = P.N;
R        = P.R;                                % 互动半径 = Ds + comm（判"是否有连接"用）

%% ===================== 读六车位姿 =====================
poses = readmatrix(fullfile(data_dir, 'car_poses_wide.txt'), 'Delimiter', '\t');
poses = poses(2:end, :);                       % 第一行是表头
tt    = poses(:,1) - poses(1,1);               % 相对时间（以第一帧为 0）
K     = size(poses,1);
X     = nan(2, N, K);
for i = 1:N
    X(1,i,:) = poses(:, 2*i);
    X(2,i,:) = poses(:, 2*i+1);
end
% 丢掉含 NaN 的行（记录器最后一行常常是半行）和不在时间窗内的帧
ok = all(all(~isnan(X), 1), 2);  ok = ok(:).';
if ~isempty(t_range)
    ok = ok & tt(:).' >= t_range(1) & tt(:).' <= t_range(2);
end
X  = X(:, :, ok);  tt = tt(ok);  K = numel(tt);
if K < 2
    error('可用帧数太少（%d 帧），检查一下 car_poses_wide.txt 和数据时间窗设置。', K);
end
fprintf('共 %d 帧（%.2f ~ %.2f s，10 Hz），开始画动画…\n', K, tt(1), tt(end));
fprintf('通信判据：两车距离 <= R = %.3f m（= Ds %.3f + comm %.3f）\n', ...
    R, P.Ds, P.comm);

% 先算好每一帧每对车是否"连着"（距离 <= R），标题和下面的统计都用它
np = N*(N-1)/2;
pairs = zeros(np,2);  p = 0;
for i = 1:N-1
    for j = i+1:N
        p = p + 1;  pairs(p,:) = [i j];
    end
end
link = false(np, K);
for f = 1:K
    for q = 1:np
        i = pairs(q,1);  j = pairs(q,2);
        link(q,f) = hypot(X(1,i,f)-X(1,j,f), X(2,i,f)-X(2,j,f)) <= R;
    end
end
nlink_f = sum(link, 1);
fprintf('连接统计：平均每帧 %.2f 条，最多 %d 条；有连接的帧占 %.1f%%\n', ...
    mean(nlink_f), max(nlink_f), 100*mean(nlink_f > 0));

%% ===================== 画布与"小车" =====================
colors = [ 0.85 0.10 0.10;    % car1 红
           0.10 0.40 0.85;    % car2 蓝
           0.10 0.65 0.20;    % car3 绿
           0.95 0.55 0.05;    % car4 橙
           0.55 0.20 0.70;    % car5 紫
           0.25 0.25 0.25 ];  % car6 深灰

figure('Color', 'w', 'Position', [80 80 900 760], 'Name', '六车轨迹动画');
set(gcf, 'Renderer', 'painters');              % 2D 动画用 painters 最稳（避免无界面批量渲染崩溃）
ax = axes('Parent', gcf); hold(ax, 'on'); axis(ax, 'equal'); grid(ax, 'on'); box(ax, 'on');
xlabel(ax, 'x (m)'); ylabel(ax, 'y (m)');

xs = squeeze(X(1,:,:));  ys = squeeze(X(2,:,:));
mg = 0.7;                                      % 坐标外留一点边
xlim(ax, [min(xs(:))-mg, max(xs(:))+mg]);
ylim(ax, [min(ys(:))-mg, max(ys(:))+mg]);

% 连接线：每对车一根，先建好（画在圆的下层），每帧按 link 决定显不显示
hL = gobjects(1,np);
if show_links
    for q = 1:np
        hL(q) = plot(ax, nan, nan, '--', 'Color', [0 0 0], 'LineWidth', link_lw);
    end
end

h = gobjects(1,N);                             % 六个圆（画在连接线之上）
for i = 1:N
    h(i) = rectangle(ax, 'Position', [0 0 2*circle_r 2*circle_r], 'Curvature', [1 1], ...
        'FaceColor', colors(i,:), 'EdgeColor', colors(i,:)*0.65, 'LineWidth', 1.2);
end
% legend 不接受 rectangle 句柄，所以另做一批"看不见的圆点线"专门给图例用
hLeg = gobjects(1,N);
for i = 1:N
    hLeg(i) = plot(ax, NaN, NaN, 'o', 'MarkerSize', 12, 'LineStyle', 'none', ...
        'MarkerFaceColor', colors(i,:), 'MarkerEdgeColor', colors(i,:)*0.65);
end
tr = gobjects(1,N);                            % 六条尾迹
if show_trail
    x0 = X(1,:,1); y0 = X(2,:,1);
    for i = 1:N
        tr(i) = plot(ax, x0(i), y0(i), '-', 'Color', [colors(i,:) 0.45], 'LineWidth', 1.0);
    end
end
if show_links
    legend(ax, [hL(1), hLeg], [{'通信连接（d <= R）'}, ...
        arrayfun(@(i) sprintf('car%d', i), 1:N, 'UniformOutput', false)], ...
        'Location', 'northeastoutside');
else
    legend(ax, hLeg, arrayfun(@(i) sprintf('car%d', i), 1:N, 'UniformOutput', false), ...
        'Location', 'northeastoutside');
end
title(ax, '');

%% ===================== 写 MP4 =====================
out_path = fullfile(script_dir, out_name);
try
    vw = VideoWriter(out_path, 'MPEG-4');
catch ME
    warning(['这台机器上 MPEG-4 编码器不可用（%s），改用 Motion JPEG AVI 输出。'], ME.message);
    out_path = fullfile(script_dir, 'car_trajectory_animation.avi');
    vw = VideoWriter(out_path, 'Motion JPEG AVI');
end
vw.FrameRate = fps;
vw.Quality   = 95;
open(vw);

frames = 1:step:K;
fprintf('录制 %d 帧到 %s（帧率 %d fps，约 %.1f s 长）…\n', ...
    numel(frames), out_path, fps, numel(frames)/fps);
for f = frames
    if show_links
        for q = 1:np
            i = pairs(q,1);  j = pairs(q,2);
            if link(q,f)
                set(hL(q), 'XData', [X(1,i,f) X(1,j,f)], 'YData', [X(2,i,f) X(2,j,f)]);
            else
                set(hL(q), 'XData', NaN, 'YData', NaN);    % 没连上就不画
            end
        end
    end
    for i = 1:N
        set(h(i), 'Position', [X(1,i,f)-circle_r, X(2,i,f)-circle_r, 2*circle_r, 2*circle_r]);
        if show_trail
            set(tr(i), 'XData', [get(tr(i),'XData'), X(1,i,f)], ...
                       'YData', [get(tr(i),'YData'), X(2,i,f)]);
        end
    end
    if show_links
        title(ax, sprintf('t = %.2f s   （第 %d / %d 帧，当前连接 %d 条，R = %.2f m）', ...
            tt(f), f, K, nlink_f(f), R));
    else
        title(ax, sprintf('t = %.2f s   （第 %d / %d 帧）', tt(f), f, K));
    end
    drawnow;
    writeVideo(vw, getframe(gcf));
    if mod(f-frames(1), 200) == 0
        fprintf('   进度 %d / %d\n', f-frames(1)+1, numel(frames));
    end
end
close(vw);
fprintf('\n视频已保存到：%s\n', out_path);
fprintf('（想改速度：调 fps；想改渲染时间：调 step；想只录一段：设 t_range 例如 [10 40]）\n');
