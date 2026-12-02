function output_files = export_trajectory_snapshots(result_file, snapshot_times, output_folder, visible_state)
%EXPORT_TRAJECTORY_SNAPSHOTS Export four trajectory snapshots as PNG/JPG.
%
%   output_files = EXPORT_TRAJECTORY_SNAPSHOTS()
%   reads TAC_results.mat in the same folder as this file, takes snapshots
%   at 0, 1/3, 3/8 and 1 times the simulated duration, and writes both PNG
%   and JPG files into a newly created folder named trajectory_snapshots.
%
%   output_files = EXPORT_TRAJECTORY_SNAPSHOTS(result_file, ...
%       snapshot_times, output_folder, visible_state)
%   optionally specifies:
%       result_file     path to a MAT file containing variable "result"
%       snapshot_times  four requested times in seconds
%       output_folder   destination folder
%       visible_state   'on' or 'off' (default: 'off')
%
%   Example:
%       export_trajectory_snapshots;
%       export_trajectory_snapshots('TAC_results.mat',[0 40 45 120]);

    base_folder = fileparts(mfilename('fullpath'));
    if nargin < 1 || isempty(result_file)
        result_file = fullfile(base_folder, 'TAC_results.mat');
    end
    if nargin < 3 || isempty(output_folder)
        output_folder = fullfile(base_folder, 'trajectory_snapshots');
    end
    if nargin < 4 || isempty(visible_state)
        visible_state = 'off';
    end

    if exist(result_file, 'file') ~= 2
        error('Result file not found: %s', result_file);
    end
    loaded_data = load(result_file, 'result');
    if ~isfield(loaded_data, 'result')
        error('The MAT file must contain a structure named result.');
    end
    result = loaded_data.result;
    required_fields = {'N','R','D0','Time','initial_position','target', ...
        'time_record','trajectory_record'};
    for field_index = 1:numel(required_fields)
        if ~isfield(result, required_fields{field_index})
            error('result.%s is missing.', required_fields{field_index});
        end
    end

    N = result.N;
    target = result.target;
    recorded_times = result.time_record(:).';
    trajectory = result.trajectory_record;
    if size(trajectory, 1) ~= 2 || size(trajectory, 2) ~= N || ...
            size(trajectory, 3) ~= numel(recorded_times)
        error('The dimensions of result.trajectory_record are inconsistent.');
    end
    if ~isequal(size(result.initial_position), [2, N]) || ...
            ~isequal(size(target), [2, N])
        error('Initial positions and targets must both be 2-by-N arrays.');
    end

    % Add the exact initial state at t=0 because the stored trajectory starts
    % at the first recorded simulation step (t=0.001 s in the supplied data).
    all_times = [0, recorded_times];
    all_positions = cat(3, result.initial_position, trajectory);
    final_recorded_time = all_times(end);
    final_time = max(final_recorded_time, result.Time);
    if nargin < 2 || isempty(snapshot_times)
        % 默认四张图：
        %   ① t = 0        初始状态
        %   ② t = 35.561 s 最大局部子网 = 8 辆（连续区间 34.151~36.981 s 的中点）
        %   ③ t = 42.371 s 最大局部子网 = 12 辆（连续区间 41.501~43.241 s 的中点）
        %   ④ t = final    小车已经停稳（113.1 s 之后各车位置不再变化，末帧到目标点误差为 0）
        % 这三个时刻是对本仿真结果逐帧统计得到的；想换时刻直接给第二个入参传数组即可。
        snapshot_times = [0, 35.561, 42.371, final_time];
    end
    snapshot_times = snapshot_times(:).';
    if isempty(snapshot_times) || any(~isfinite(snapshot_times))
        error('snapshot_times must contain at least one finite value.');
    end
    n_snapshots = numel(snapshot_times);
    if any(snapshot_times < 0) || any(snapshot_times > final_time + 1e-9)
        error('Snapshot times must lie between 0 and %.6g s.', final_time);
    end
    % A simulation ending at 120 s may have its last stored sample at
    % 119.991 s. Requests at exactly result.Time should use that last sample.
    snapshot_times_for_lookup = min(snapshot_times, final_recorded_time);

    if exist(output_folder, 'dir') ~= 7
        mkdir(output_folder);
    end

    % Use identical axes in every snapshot so that the four images can be
    % compared directly and combined into a paper figure without rescaling.
    all_x = [reshape(all_positions(1, :, :), 1, []), target(1, :)];
    all_y = [reshape(all_positions(2, :, :), 1, []), target(2, :)];
    scene_span = max(range(all_x), range(all_y));
    if scene_span <= 0
        scene_span = max(result.D0, 1);
    end
    padding = max(result.D0, 0.05 * scene_span);
    x_limits = [min(all_x)-padding, max(all_x)+padding];
    y_limits = [min(all_y)-padding, max(all_y)+padding];

    colors = parula(N);
    image_size = 768;
    margin = 15;
    output_files = cell(n_snapshots, 2);

    % ---- 通信连线的外观（两车距离 <= result.R 时画一条黑线）----
    % 注意：整幅图的坐标跨度有上百米，而一条连接线往往只有几米（本数据里约 3.6 m），
    % 换算成像素只有 20 来个，比小车的圆点（13 像素 ≈ 2 m）大不了多少。
    % 所以连线必须画在圆点**之上**、并且足够醒目，否则会被两个圆点盖住看不见。
    % 想改外观/改层次只改下面这几行即可。
    link_line_style   = 'dots'; % 'dots' = 密集圆点（默认）；'--' 虚线；':' 点线；'-' 实线
    link_line_width   = 2.0;    % '--' / ':' / '-' 三种样式的线宽
    link_dot_size     = 2.2;    % 'dots' 样式：每个圆点的直径（点，1 点 ≈ 1.33 像素）
    link_dot_spacing  = 5;      % 'dots' 样式：相邻圆点的间距（像素），越小越密
    draw_links_on_top = true;   % true = 连线画在圆点上层（默认）；false = 画在圆点下层
    agent_marker_size = 13;     % 小车圆点大小

    for snapshot_index = 1:n_snapshots
        [~, frame_index] = min(abs(all_times-snapshot_times_for_lookup(snapshot_index)));
        actual_time = all_times(frame_index);
        current_position = all_positions(:, :, frame_index);

        fig = figure('Visible', visible_state, 'Color', 'w', ...
            'Position', [50, 50, image_size, image_size], ...
            'Resize', 'off', 'Name', sprintf('Trajectory snapshot %d', snapshot_index));
        ax = axes('Parent', fig, 'Position', ...
            [margin/image_size, margin/image_size, ...
             (image_size-2*margin)/image_size, (image_size-2*margin)/image_size]);
        hold(ax, 'on');
        axis(ax, 'equal');
        box(ax, 'on');
        xlim(ax, x_limits);
        ylim(ax, y_limits);
        set(ax, 'XTick', [], 'YTick', [], 'XTickLabel', [], 'YTickLabel', [], ...
            'XColor', [0, 0, 0], 'YColor', [0, 0, 0], 'LineWidth', 1.5);

        % 画图顺序：轨迹 → 通信连线（可选，在下层） → 目标点与小车圆点 → 通信连线（在上层）
        % 连线在最后画，保证两条短连线不会被小车圆点盖掉。
        for agent_index = 1:N
            if frame_index > 1
                plot(ax, squeeze(all_positions(1, agent_index, 1:frame_index)), ...
                    squeeze(all_positions(2, agent_index, 1:frame_index)), '--', ...
                    'Color', colors(agent_index, :), 'LineWidth', 1.2);
            end
        end
        if ~draw_links_on_top
            draw_communication_links(ax, current_position, result.R, link_line_style, ...
                link_line_width, link_dot_size, link_dot_spacing);
        end
        for agent_index = 1:N
            plot(ax, target(1, agent_index), target(2, agent_index), 'x', ...
                'Color', colors(agent_index, :), 'MarkerSize', 10, 'LineWidth', 1.8);
            plot(ax, current_position(1, agent_index), current_position(2, agent_index), 'o', ...
                'Color', colors(agent_index, :), ...
                'MarkerFaceColor', colors(agent_index, :), 'MarkerSize', agent_marker_size);
        end
        if draw_links_on_top
            draw_communication_links(ax, current_position, result.R, link_line_style, ...
                link_line_width, link_dot_size, link_dot_spacing);
        end
        drawnow;

        png_file = fullfile(output_folder, sprintf('Trajectory%d.png', snapshot_index));
        jpg_file = fullfile(output_folder, sprintf('Trajectory%d.jpg', snapshot_index));
        save_snapshot(fig, png_file, image_size, image_size);
        save_snapshot(fig, jpg_file, image_size, image_size);
        output_files{snapshot_index, 1} = png_file;
        output_files{snapshot_index, 2} = jpg_file;
        fprintf('Snapshot %d: requested %.3f s, exported %.3f s\n', ...
            snapshot_index, snapshot_times(snapshot_index), actual_time);
        close(fig);
    end

    % 本次只写了 1..n_snapshots 号文件；把上一次运行留下的多余编号删掉，
    % 免得文件夹里混着旧图（只删本函数生成的 Trajectory*.png / *.jpg）。
    stale = [dir(fullfile(output_folder, 'Trajectory*.png')), ...
             dir(fullfile(output_folder, 'Trajectory*.jpg'))];
    for stale_index = 1:numel(stale)
        name = stale(stale_index).name;
        token = regexp(name, '^Trajectory(\d+)\.(png|jpg)$', 'tokens', 'once');
        if ~isempty(token) && str2double(token{1}) > n_snapshots
            delete(fullfile(output_folder, name));
        end
    end

    fprintf('Trajectory snapshots saved in: %s\n', output_folder);
end

function save_snapshot(fig, filename, width_px, height_px)
%SAVE_SNAPSHOT Export a figure with an exact pixel size at 96 dpi.
    dpi = 96;
    set(fig, 'PaperUnits', 'inches', 'PaperPositionMode', 'manual', ...
        'PaperPosition', [0, 0, width_px/dpi, height_px/dpi], ...
        'PaperSize', [width_px/dpi, height_px/dpi]);
    if exist(filename, 'file') == 2
        delete(filename);
    end
    [~, ~, extension] = fileparts(filename);
    resolution_flag = sprintf('-r%d', dpi);
    switch lower(extension)
        case '.png'
            print(fig, filename, '-dpng', resolution_flag);
        case {'.jpg', '.jpeg'}
            print(fig, filename, '-djpeg', resolution_flag);
        otherwise
            error('Unsupported image format: %s', extension);
    end
end

function draw_communication_links(ax, current_position, R, line_style, line_width, ...
        dot_size, dot_spacing, scale_x, scale_y)
%DRAW_COMMUNICATION_LINKS 两车距离 <= R 就用一条黑线连起来
%   line_style = 'dots' 时按固定像素间距画一串圆点（"密集圆点"），
%   其余取值（'--' / ':' / '-'）走普通线条。
%   scale_x / scale_y = 每米对应多少像素，只在 'dots' 样式下用来定密度。
    if nargin < 8 || isempty(scale_x)
        [scale_x, scale_y] = pixel_scale(ax);
    end
    N = size(current_position, 2);
    for first_agent = 1:N-1
        for second_agent = first_agent+1:N
            p1 = current_position(:, first_agent);
            p2 = current_position(:, second_agent);
            if norm(p1 - p2) > R, continue; end
            if strcmpi(line_style, 'dots')
                % 像素长度 -> 该放几个点，再沿线段均匀铺开
                pixel_length = hypot((p2(1)-p1(1))*scale_x, (p2(2)-p1(2))*scale_y);
                num_dots = max(2, round(pixel_length/dot_spacing) + 1);
                fraction = linspace(0, 1, num_dots);
                dot_x = p1(1) + (p2(1)-p1(1))*fraction;
                dot_y = p1(2) + (p2(2)-p1(2))*fraction;
                plot(ax, dot_x, dot_y, 'o', 'LineStyle', 'none', ...
                    'MarkerSize', dot_size, 'MarkerEdgeColor', [0, 0, 0], ...
                    'MarkerFaceColor', [0, 0, 0]);
            else
                plot(ax, [p1(1), p2(1)], [p1(2), p2(2)], line_style, ...
                    'Color', [0, 0, 0], 'LineWidth', line_width);
            end
        end
    end
end

function [scale_x, scale_y] = pixel_scale(ax)
%PIXEL_SCALE 当前坐标轴里"1 个数据单位 = 多少像素"
    figure_handle = ancestor(ax, 'figure');
    figure_position = get(figure_handle, 'Position');
    axes_position = get(ax, 'Position');
    box_width_px  = axes_position(3) * figure_position(3);
    box_height_px = axes_position(4) * figure_position(4);
    x_limits = get(ax, 'XLim');
    y_limits = get(ax, 'YLim');
    scale_x = box_width_px  / (x_limits(2) - x_limits(1));
    scale_y = box_height_px / (y_limits(2) - y_limits(1));
end
