function plot_dismin(Ds_safesss, T, plot_title)
% 迭代误差绘图（静态版，无动画）
%
% 与最新版 plot_dismin.m 的区别只有两点：
%   1) 去掉逐帧的 drawnow/pause 动画循环，一次性把整条曲线画出来；
%   2) 画布尺寸按论文 Fig.11 / Fig.12 子图 (c) 的比例设置，
%      绘图区宽高比约 1.43。
% 配色、阈值虚线、坐标范围判断逻辑都保持原样。

    figure;
    hold on;
    grid off;

    N = size(Ds_safesss, 1);

    colors = [
        1.0000 0.0000 0.0000;   % 第1条：红
        0.0000 0.4470 0.7410;   % 第2条：蓝
        0.0000 0.7000 0.0000;   % 第3条：绿
        0.8500 0.3250 0.0980;   % 第4条：橙
        0.4940 0.1840 0.5560;   % 第5条：紫
        0.9290 0.6940 0.1250    % 第6条：黄
    ];

    set(gcf, 'position', [50, 50, 780, 560], ...
        'PaperUnits', 'inches', 'PaperPosition', [0, 0, 7.8, 5.6]);
    set(gca, 'position', [0.14, 0.16, 0.83, 0.80]);

    for j = 1:N
        if ismatrix(T) && size(T, 1) == N
            x_data = T(j, :);
        else
            x_data = T;
        end
        stairs(x_data, Ds_safesss(j, :), 'Color', colors(j, :), ...
            'LineWidth', 1.5);
    end

    xlabel('t (s)');
    ylabel(plot_title);

    % 时间轴按实际数据范围
    if ismatrix(T) && size(T,1) == N
        t_lo = min(T(:)); t_hi = max(T(:));
    else
        t_lo = min(T);    t_hi = max(T);
    end
    xlim([t_lo, t_hi]);

    ebar_ref = base_scalar('ebar_plot', 0.003);  % 期望的 e_bar（默认 0.003）
    switch plot_title
        case 'error'
            title('error');
            stairs([t_lo, t_hi], [ebar_ref, ebar_ref], 'r--', 'LineWidth', 2);

        case {'agent2agent', 'agent2nearest'}
            title(plot_title);
            stairs([t_lo, t_hi], [ebar_ref, ebar_ref], 'r--', 'LineWidth', 2);

        case {'ux', 'uy'}
            title(plot_title);
            yline(1, 'r--', 'LineWidth', 2);
            yline(-1, 'r--', 'LineWidth', 2);

        case 'uxy'
            title(plot_title);
            yline(1, 'r--', 'LineWidth', 2);
    end

    ax = gca;
    ax.LineWidth = 1.5;
    ax.FontSize = 15;

    hold off;
    legend('off');
end

function value = base_scalar(name, default_value)
%BASE_SCALAR 取工作区里的标量参数，取不到就用默认值
    value = default_value;
    try
        if evalin('base', sprintf('exist(''%s'',''var'')', name))
            v = evalin('base', name);
            if isnumeric(v) && isscalar(v) && isfinite(v)
                value = v;
            end
        end
    catch
        value = default_value;
    end
end
