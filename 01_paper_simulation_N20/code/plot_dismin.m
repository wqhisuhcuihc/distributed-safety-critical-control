function fig = plot_dismin(data, sample_count, plot_title)
% Plot simulation histories in the same visual style as the supplied
% reference figures.
%
% Main style settings:
%   - white reference-size figure (985/1024 x 768 px)
%   - large plotting area, boxed axes, inward ticks
%   - parula colors, no grid, no title/x/y labels
%   - Agent1--AgentN legend for error and velocity plots
%   - red dashed bound for distance and velocity plots

    number_of_curves = size(data, 1);
    number_of_samples = size(data, 2);
    colors = parula(number_of_curves);
    time_values = 0.01*(1:number_of_samples);
    final_time = 0.01*sample_count;

    if ismember(plot_title,{'agent2agent','agent2nearest'})
        figure_width = 985;
        axes_position = [0.068 0.071 0.907 0.918];
    else
        figure_width = 1024;
        axes_position = [0.060 0.058 0.921 0.903];
    end

    fig = figure('Color','w', ...
                 'Units','pixels', ...
                 'Position',[50 50 figure_width 768], ...
                 'Renderer','painters');
    ax = axes('Parent',fig, ...
              'Units','normalized', ...
              'Position',axes_position);
    hold(ax,'on');

    curve_handles = gobjects(number_of_curves,1);
    for curve_index = 1:number_of_curves
        curve_handles(curve_index) = plot(ax,time_values,data(curve_index,:), ...
            'Color',colors(curve_index,:), ...
            'LineWidth',1.5);
    end

    % Axis appearance follows the uploaded MATLAB figures.
    set(ax, ...
        'Box','on', ...
        'LineWidth',2.0, ...
        'FontSize',18, ...
        'FontWeight','normal', ...
        'TickDir','in', ...
        'TickLength',[0.012 0.025], ...
        'Layer','top', ...
        'XMinorTick','off', ...
        'YMinorTick','off');
    grid(ax,'off');

    xlim(ax,[0 final_time]);
    set_time_ticks(ax,final_time);

    switch plot_title
        case {'agent2agent','agent2nearest'}
            safety_distance = base_scalar('D0',0.8);
            plot(ax,[0 final_time],[safety_distance safety_distance], ...
                'r--','LineWidth',2.0);

            finite_values = data(isfinite(data));
            if isempty(finite_values)
                upper_limit = 1.1*max(safety_distance,1);
            else
                upper_limit = 1.1*max([finite_values; safety_distance]);
            end
            ylim(ax,[0 upper_limit]);
            legend(ax,'off');

        case 'error'
            finite_values = data(isfinite(data));
            if isempty(finite_values)
                upper_limit = 1;
            else
                upper_limit = 1.05*max(finite_values);
                upper_limit = max(upper_limit,eps);
            end
            ylim(ax,[0 upper_limit]);
            add_agent_legend(ax,curve_handles,number_of_curves);

        case {'ux','uy'}
            velocity_limit = base_scalar('v_bar',1.0);
            plot(ax,[0 final_time],[ velocity_limit  velocity_limit], ...
                'r--','LineWidth',2.0);
            plot(ax,[0 final_time],[-velocity_limit -velocity_limit], ...
                'r--','LineWidth',2.0);
            ylim(ax,1.1*[-velocity_limit velocity_limit]);
            legend(ax,'off');

        case 'uxy'
            velocity_limit = base_scalar('v_bar',1.0);
            plot(ax,[0 final_time],[velocity_limit velocity_limit], ...
                'r--','LineWidth',2.0);
            ylim(ax,[0 1.1*velocity_limit]);
            add_agent_legend(ax,curve_handles,number_of_curves);

        otherwise
            finite_values = data(isfinite(data));
            if ~isempty(finite_values)
                lower_limit = min(0,min(finite_values));
                upper_limit = 1.05*max(finite_values);
                if upper_limit <= lower_limit
                    upper_limit = lower_limit + 1;
                end
                ylim(ax,[lower_limit upper_limit]);
            end
            legend(ax,'off');
    end

    hold(ax,'off');
end

function add_agent_legend(ax,curve_handles,number_of_curves)
    labels = arrayfun(@(k)sprintf('Agent%d',k),1:number_of_curves, ...
        'UniformOutput',false);
    lgd = legend(ax,curve_handles,labels, ...
        'Location','northeast', ...
        'FontSize',12, ...
        'Box','on', ...
        'Interpreter','none');
    try
        lgd.LineWidth = 1.5;
    catch
    end
end

function set_time_ticks(ax,final_time)
    if final_time <= 40
        tick_step = 5;
    elseif final_time <= 80
        tick_step = 10;
    elseif final_time <= 160
        tick_step = 20;
    else
        tick_step = 50;
    end
    xticks(ax,0:tick_step:final_time);
end

function value = base_scalar(variable_name,default_value)
    value = default_value;
    try
        exists_in_base = evalin('base', ...
            sprintf('exist(''%s'',''var'')',variable_name));
        if exists_in_base
            candidate = evalin('base',variable_name);
            if isnumeric(candidate) && isscalar(candidate) && isfinite(candidate)
                value = candidate;
            end
        end
    catch
        value = default_value;
    end
end
