function plot_data(data, t, plot_title)
% 实验数据绘图（静态版，无动画）
%
% 与最新版 plot_data.m 的区别只有两点：
%   1) 去掉逐帧的 drawnow/pause 动画循环，一次性把整条曲线画出来；
%   2) 画布尺寸按论文 Fig.11 / Fig.12 单个子图的比例设置，
%      绘图区宽高比约 1.43（论文第 15 页实测 291 x 203 px）。
% 配色、阈值虚线、坐标范围判断逻辑都保持原样。

    figure;
    hold on;

    N = size(data, 1);

    colors = [
        112 48 160;    % 第1条：紫
        70 154 85;     % 第2条：绿
        9 44 122;      % 第3条：蓝
        200 57 52;     % 第4条：红
        249 251 21;    % 第5条：黄
        238 130 47     % 第6条：橙
    ];
    colors = colors / 256;

    set(gcf, 'position', [50, 50, 780, 560], ...
        'PaperUnits', 'inches', 'PaperPosition', [0, 0, 7.8, 5.6]);
    set(gca, 'position', [0.14, 0.16, 0.83, 0.80]);

    for j = 1:N
        stairs(t, data(j, :), 'Color', colors(j, :), 'LineWidth', 1.5);
    end

    % 参考线阈值：优先取工作区里的 D0_plot / vbar_plot（constrain.m 会设置）
    d0_ref   = base_scalar('D0_plot', 0.60);
    vbar_ref = base_scalar('vbar_plot', 0.25);
    if strcmp(plot_title, 'ux') || strcmp(plot_title, 'uy')
        stairs([min(t), max(t)], [vbar_ref, vbar_ref], ...
            'r--', 'LineWidth', 2);
        stairs([min(t), max(t)], [-vbar_ref, -vbar_ref], ...
            'r--', 'LineWidth', 2);

    elseif strcmp(plot_title, 'agent2agent') || strcmp(plot_title, 'agent2nearest')
        stairs([min(t), max(t)], [d0_ref, d0_ref], ...
            'r--', 'LineWidth', 2);

    elseif strcmp(plot_title, 'uxy')
        stairs([min(t), max(t)], [vbar_ref, vbar_ref], ...
            'r--', 'LineWidth', 2);
    end

    % 横轴按数据实际长度自适应
    xlim([min(t), max(t)]);

    switch plot_title
        case 'error'
        case {'agent2agent', 'agent2nearest'}
            % 纵轴随数据与阈值自动缩放（原来写死 0.3~1.8，换一批参数就会被截断）
            ylim([min(0.9*d0_ref, 0.95*min(data(:))), 1.05*max(data(:))]);
        case {'ux', 'uy'}
            lim = 1.1 * max(vbar_ref, max(abs(data(:))));
            ylim([-lim, lim]);
        case 'uxy'
            ylim([0, max(1.15*vbar_ref, 1.05*max(data(:)))]);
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
