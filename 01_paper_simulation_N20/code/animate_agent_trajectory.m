function video_file = animate_agent_trajectory(trajectory, N, agent_radius, ...
    wifi_distance, targets, varargin)
%ANIMATE_AGENT_TRAJECTORY Shared trajectory animation with video recording.
%
%   video_file = ANIMATE_AGENT_TRAJECTORY(trajectory, N, agent_radius, ...
%       wifi_distance, targets, 'Name', Value, ...)
%
%   trajectory : 2-by-N-by-F array of recorded agent positions, where F is
%                the number of stored frames.
%   targets    : 2-by-N array of target positions.
%
%   Name/Value options
%     'frame_interval'     simulated seconds per stored frame   (0.01)
%     'fps'                video frame rate                     (25)
%     'max_frames'         upper bound on written frames        (3000)
%     'video_file'         output path; '' disables recording
%     'obstacle_positions' M-by-2 static obstacle centres       (empty)
%     'visible'            'on' or 'off' figure visibility      ('on')
%     'display_pause'      pause per displayed frame in seconds (0.005)
%
%   The same routine is used by the TAC and the ICCA simulation so that both
%   produce an identical animation and an identical video file.

    parser = inputParser;
    parser.addParameter('frame_interval', 0.01, ...
        @(x) isnumeric(x) && isscalar(x) && isfinite(x) && x > 0);
    parser.addParameter('fps', 25, ...
        @(x) isnumeric(x) && isscalar(x) && isfinite(x) && x > 0);
    parser.addParameter('max_frames', 3000, ...
        @(x) isnumeric(x) && isscalar(x) && isfinite(x) && x >= 1);
    parser.addParameter('video_file', '', ...
        @(x) ischar(x) || (isstring(x) && isscalar(x)));
    parser.addParameter('obstacle_positions', zeros(0, 2), ...
        @(x) isnumeric(x) && size(x, 2) == 2);
    parser.addParameter('visible', 'on', ...
        @(x) ischar(x) || (isstring(x) && isscalar(x)));
    parser.addParameter('display_pause', 0.005, ...
        @(x) isnumeric(x) && isscalar(x) && x >= 0);
    parser.parse(varargin{:});
    options = parser.Results;
    visible_state = char(options.visible);
    video_file = char(options.video_file);

    if ~isnumeric(trajectory) || size(trajectory, 1) ~= 2
        error('trajectory must be a 2-by-N-by-F numeric array.');
    end
    if size(trajectory, 2) ~= N
        error('trajectory has %d agents but N=%d.', size(trajectory, 2), N);
    end
    if ~isnumeric(targets) || size(targets, 2) ~= N
        error('targets must be a 2-by-N numeric array.');
    end
    stored_frames = size(trajectory, 3);
    if stored_frames < 1
        error('trajectory must contain at least one stored frame.');
    end

    %% Frame selection: keep real-time playback within the frame budget
    real_time_step = max(1, round(1/(options.fps*options.frame_interval)));
    budget_step = ceil(stored_frames/options.max_frames);
    frame_step = max(real_time_step, budget_step);
    frame_indices = 1:frame_step:stored_frames;
    sampled = trajectory(:, :, frame_indices);
    output_frames = numel(frame_indices);

    %% Scene bounds
    sampled_x = reshape(sampled(1, :, :), N, []);
    sampled_y = reshape(sampled(2, :, :), N, []);
    all_x = [sampled_x(:).', targets(1, :)];
    all_y = [sampled_y(:).', targets(2, :)];
    if ~isempty(options.obstacle_positions)
        all_x = [all_x, options.obstacle_positions(:, 1).'];
        all_y = [all_y, options.obstacle_positions(:, 2).'];
    end
    if ~all(isfinite([all_x, all_y]))
        error('trajectory, targets and obstacles must be finite.');
    end
    span = max(range(all_x), range(all_y));
    if span <= 0
        span = max(2*agent_radius, 1);
    end
    padding = max(2*agent_radius, 0.05*span);

    %% Figure and axes sized to the scene aspect ratio so that the black box
    %% border frames the plot area with a thin, uniform white margin.
    x_limits = [min(all_x)-padding, max(all_x)+padding];
    y_limits = [min(all_y)-padding, max(all_y)+padding];
    scene_aspect = diff(y_limits)/diff(x_limits);
    margin = 25;
    plot_width = 1000;
    plot_height = round(plot_width*scene_aspect);
    % Keep the window inside the usable screen area so that the platform does
    % not clamp it, which would make the white margins uneven.
    screen_size = get(0, 'ScreenSize');
    max_figure_width = min(1160, screen_size(3)-80);
    max_figure_height = min(840, screen_size(4)-160);
    scale = min([1, (max_figure_width-2*margin)/plot_width, ...
        (max_figure_height-2*margin)/max(plot_height, 1)]);
    plot_width = max(200, round(plot_width*scale));
    plot_height = max(120, round(plot_width*scene_aspect));
    figure_width = plot_width+2*margin;
    figure_height = plot_height+2*margin;
    fig = figure('Visible', visible_state, 'Color', 'w', ...
        'Position', [100, 100, figure_width, figure_height], 'Resize', 'off', ...
        'Name', sprintf('%d-agent trajectory animation', N));
    ax = axes('Parent', fig, 'Position', ...
        [margin/figure_width, margin/figure_height, ...
         plot_width/figure_width, plot_height/figure_height]);
    hold(ax, 'on');
    axis(ax, 'equal');
    box(ax, 'on');
    xlim(ax, x_limits);
    ylim(ax, y_limits);
    % No tick marks: the axes are delimited by the black box border only.
    set(ax, 'XTick', [], 'YTick', [], 'XTickLabel', [], 'YTickLabel', [], ...
        'XColor', [0, 0, 0], 'YColor', [0, 0, 0], ...
        'LineWidth', 1.5, 'FontSize', 12);

    %% Static scene elements
    if ~isempty(options.obstacle_positions)
        obstacle_color = 0.55*[1, 1, 1];
        for obstacle_index = 1:size(options.obstacle_positions, 1)
            plot(ax, options.obstacle_positions(obstacle_index, 1), ...
                options.obstacle_positions(obstacle_index, 2), 'o', ...
                'MarkerSize', 14, 'MarkerFaceColor', obstacle_color, ...
                'MarkerEdgeColor', obstacle_color);
        end
    end

    communication_distance = 2*agent_radius + wifi_distance;
    colors = parula(N);
    relative_radius = 2*agent_radius/span;
    marker_size = min(26, max(8, relative_radius*150));
    trajectory_handles = gobjects(1, N);
    agent_handles = gobjects(1, N);
    target_handles = gobjects(1, N);
    connection_handles = gobjects(N, N);

    for agent_index = 1:N
        trajectory_handles(agent_index) = plot(ax, NaN, NaN, '--', ...
            'Color', colors(agent_index, :), 'LineWidth', 1.2);
        agent_handles(agent_index) = plot(ax, NaN, NaN, 'o', ...
            'Color', colors(agent_index, :), ...
            'MarkerFaceColor', colors(agent_index, :), ...
            'MarkerSize', marker_size);
        target_handles(agent_index) = plot(ax, targets(1, agent_index), ...
            targets(2, agent_index), 'x', 'Color', colors(agent_index, :), ...
            'MarkerSize', 10, 'LineWidth', 1.8);
        for other_index = agent_index+1:N
            connection_handles(agent_index, other_index) = plot(ax, ...
                NaN, NaN, ':', 'Color', [0, 0, 0], 'LineWidth', 1.5);
        end
    end
    drawnow;

    %% Video writer
    writer = [];
    if ~isempty(video_file)
        [video_folder, ~, ~] = fileparts(video_file);
        if ~isempty(video_folder) && exist(video_folder, 'dir') ~= 7
            mkdir(video_folder);
        end
        [writer, video_file] = create_video_writer(video_file, options.fps);
    end
    if ~isempty(writer)
        writer_cleanup = onCleanup(@() cleanup_video_writer(writer));
    end

    %% Animation and frame capture
    for frame_index = 1:output_frames
        if ~isgraphics(fig, 'figure')
            break;
        end
        current = sampled(:, :, frame_index);
        for agent_index = 1:N
            set(trajectory_handles(agent_index), ...
                'XData', sampled_x(agent_index, 1:frame_index), ...
                'YData', sampled_y(agent_index, 1:frame_index));
            set(agent_handles(agent_index), ...
                'XData', current(1, agent_index), ...
                'YData', current(2, agent_index));
        end
        for first_agent = 1:N-1
            for second_agent = first_agent+1:N
                if norm(current(:, first_agent)-current(:, second_agent)) ...
                        <= communication_distance
                    set(connection_handles(first_agent, second_agent), ...
                        'XData', current(1, [first_agent, second_agent]), ...
                        'YData', current(2, [first_agent, second_agent]));
                else
                    set(connection_handles(first_agent, second_agent), ...
                        'XData', NaN, 'YData', NaN);
                end
            end
        end
        drawnow;
        if ~isempty(writer)
            frame = getframe(fig);
            % H.264 requires even frame dimensions.
            frame.cdata = frame.cdata(1:2*floor(size(frame.cdata, 1)/2), ...
                1:2*floor(size(frame.cdata, 2)/2), :);
            writeVideo(writer, frame);
        end
        if options.display_pause > 0 && strcmp(visible_state, 'on')
            pause(options.display_pause);
        end
    end

    if ~isempty(writer)
        close(writer);
        fprintf('animation video saved: %s\n', video_file);
    end
    if strcmp(visible_state, 'off') && isgraphics(fig, 'figure')
        close(fig);
    end
end

function [writer, resolved_path] = create_video_writer(requested_path, fps)
%CREATE_VIDEO_WRITER Open an MP4 writer, falling back to Motion JPEG AVI.
    resolved_path = requested_path;
    try
        writer = VideoWriter(requested_path, 'MPEG-4');
        writer.FrameRate = fps;
        writer.Quality = 95;
        open(writer);
    catch mp4_error
        [folder, base] = fileparts(requested_path);
        resolved_path = fullfile(folder, [base, '.avi']);
        try
            writer = VideoWriter(resolved_path, 'Motion JPEG AVI');
            writer.FrameRate = fps;
            writer.Quality = 95;
            open(writer);
            warning('animate_agent_trajectory:mp4Unavailable', ...
                'MPEG-4 unavailable (%s); wrote AVI instead.', mp4_error.message);
        catch avi_error
            writer = [];
            resolved_path = '';
            warning('animate_agent_trajectory:videoUnavailable', ...
                'No video writer available (%s / %s); animation continues without recording.', ...
                mp4_error.message, avi_error.message);
        end
    end
end

function cleanup_video_writer(writer)
%CLEANUP_VIDEO_WRITER Close the writer if it is still open after an error.
    if isempty(writer) || ~isvalid(writer)
        return;
    end
    try
        close(writer);
    catch
        % The normal exit path already closed this writer.
    end
end
