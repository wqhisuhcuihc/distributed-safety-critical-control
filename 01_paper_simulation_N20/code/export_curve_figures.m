function export_curve_figures(result,out_dir)
% 按论文参考图的风格导出仿真曲线：
%   曲线1 最小距离   : 985x768 ，无图例，红色虚线 = D0
%   曲线2 速度最大值 : 1024x768，Agent1..AgentN 图例，红色虚线 = v_bar
%   曲线3 迭代误差   : 1024x768，Agent1..AgentN 图例，无参考虚线
%   曲线4 局部联通子网最大节点数 : 1024x768，单幅（不要右侧热图），红色虚线 = n_max
%   三曲线合并.png   : 三幅横排、(a)(b)(c) 标注，风格与上面一致
%
% 统一风格：白底、无标题、无坐标轴标签、无网格，边框 LineWidth=2，
%           刻度朝内 TickDir=in，字号 18，parula 配色，线宽 1.5。
% 每张图同时保存 .jpg（与参考图一致）与 .png（无损，便于排版）。

    if nargin<2||isempty(out_dir)
        out_dir=fullfile(fileparts(mfilename('fullpath')),'曲线图');
    end
    if ~exist(out_dir,'dir'), mkdir(out_dir); end

    t=result.time_record;
    final_time=result.Time;
    N=result.N;

    % (1) 智能体之间最小距离：1024x768，带图例，红虚线 = D0
    %     纵轴下限取到 D0 附近（与论文原图一致，红线贴在底部）
    fig=make_reference_figure(result.nearest_record,t,final_time,N, ...
        'bound_low',result.D0,1024,768,true);
    save_reference_figure(fig,fullfile(out_dir,'曲线1_最小距离.jpg'),1024,768);
    save_reference_figure(fig,fullfile(out_dir,'曲线1_最小距离.png'),1024,768);
    close(fig);

    % (2) 速度最大值：1024x768，图例，红虚线 = v_bar
    fig=make_reference_figure(result.control_record,t,final_time,N, ...
        'bound',result.v_bar,1024,768,true);
    save_reference_figure(fig,fullfile(out_dir,'曲线2_速度最大值.jpg'),1024,768);
    save_reference_figure(fig,fullfile(out_dir,'曲线2_速度最大值.png'),1024,768);
    close(fig);

    % (3) 迭代误差：1024x768，图例，无参考虚线
    fig=make_reference_figure(result.error_record,t,final_time,N, ...
        'free',NaN,1024,768,true);
    save_reference_figure(fig,fullfile(out_dir,'曲线3_迭代误差.jpg'),1024,768);
    save_reference_figure(fig,fullfile(out_dir,'曲线3_迭代误差.png'),1024,768);
    close(fig);

    % (4) 局部联通子网最大节点数：单幅，红虚线 = n_max
    fig=make_reference_figure(result.component_record,t,final_time,1, ...
        'bound',result.n_max,1024,768,false);
    save_reference_figure(fig,fullfile(out_dir,'曲线4_局部联通子网最大节点数.jpg'),1024,768);
    save_reference_figure(fig,fullfile(out_dir,'曲线4_局部联通子网最大节点数.png'),1024,768);
    close(fig);

    % (3/4) Performance figures with explicit bounds e_bar=0.01 and Nc=12.
    fig=make_reference_figure(result.error_record,t,final_time,N, ...
        'bound',result.e_design,1024,768,true);
    save_reference_figure(fig,fullfile(out_dir,'迭代误差_带红色约束线.jpg'),1024,768);
    save_reference_figure(fig,fullfile(out_dir,'迭代误差_带红色约束线.png'),1024,768);
    close(fig);

    fig=make_reference_figure(result.component_record,t,final_time,1, ...
        'bound',result.Nc,1024,768,false);
    save_reference_figure(fig,fullfile(out_dir,'连通规模_带红色约束线.jpg'),1024,768);
    save_reference_figure(fig,fullfile(out_dir,'连通规模_带红色约束线.png'),1024,768);
    close(fig);

    fig=make_reference_figure(result.error_record,t,final_time,N, ...
        'free',NaN,1024,768,true);
    save_reference_figure(fig,fullfile(out_dir,'迭代误差_无约束线.jpg'),1024,768);
    save_reference_figure(fig,fullfile(out_dir,'迭代误差_无约束线.png'),1024,768);
    close(fig);

    fig=make_reference_figure(result.component_record,t,final_time,1, ...
        'free',NaN,1024,768,false);
    save_reference_figure(fig,fullfile(out_dir,'连通规模_无约束线.jpg'),1024,768);
    save_reference_figure(fig,fullfile(out_dir,'连通规模_无约束线.png'),1024,768);
    close(fig);

    export_performance_versions(result,out_dir);

    % 三曲线合并（同风格，(a)(b)(c) 标注）
    export_combined_figure(result,fullfile(out_dir,'三曲线合并.png'));

    fprintf('曲线图已按参考图风格导出到: %s\n',out_dir);
end

function export_performance_versions(result,out_dir)
% Export the error/connectivity pair with and without constraint lines.
    configs = { ...
        false,false,'性能曲线_无约束线.png'; ...
        false,true,'性能曲线_e无线_连通有线.png'; ...
        true,true,'性能曲线_带红色约束线.png'};
    for config_index = 1:size(configs,1)
        show_e_bound = configs{config_index,1};
        show_n_bound = configs{config_index,2};
        fig=figure('Color','w','Visible','off','Units','pixels', ...
            'Position',[50 50 1500 560],'Renderer','painters', ...
            'InvertHardcopy','off');
        t=result.time_record; final_time=result.Time;
        axes_specs={result.error_record,result.e_design,'迭代误差'; ...
                    result.component_record,result.Nc,'最大连通规模'};
        for panel=1:2
            ax=axes('Parent',fig,'Units','normalized', ...
                'Position',[0.055+(panel-1)*0.49,0.12,0.43,0.78]);
            hold(ax,'on'); grid(ax,'off');
            data=axes_specs{panel,1}; bound=axes_specs{panel,2};
            color_count=size(data,1); colors=parula(color_count);
            if color_count==1, colors=[0 0.4470 0.7410]; end
            for row=1:color_count
                plot(ax,t,data(row,:),'Color',colors(row,:),'LineWidth',1.4);
            end
            if (panel==1 && show_e_bound) || ...
                    (panel==2 && show_n_bound)
                plot(ax,[0 final_time],[bound bound],'r--','LineWidth',2);
            end
            set(ax,'Box','on','LineWidth',1.8,'FontSize',14, ...
                'TickDir','in','Layer','top');
            xlim(ax,[0 final_time]);
            if panel==1
                upper=1.1*max([data(:);bound]);
            else
                upper=max([1.1*max(data(:));bound+1]);
                ylim(ax,[0 upper]);
            end
            if panel==1, ylim(ax,[0 upper]); end
            title(ax,axes_specs{panel,3});
        end
        filename=fullfile(out_dir,configs{config_index,3});
        print(fig,filename,'-dpng','-r96');
        close(fig);
    end
end

function fig = make_reference_figure(data,t,final_time,N,kind,bound,width_px,height_px,show_legend)
    fig=figure('Color','w', ...
        'Visible','off', ...
        'Units','pixels', ...
        'Position',[50 50 width_px height_px], ...
        'Renderer','painters', ...
        'InvertHardcopy','off');

    % 参考图里第一张图的绘图区上边距略小
    if width_px==985
        axes_position=[0.068 0.071 0.907 0.918];
    else
        axes_position=[0.060 0.058 0.921 0.903];
    end

    ax=axes('Parent',fig,'Units','normalized','Position',axes_position);
    hold(ax,'on');

    colors=parula(N);
    if N==1
        % 单条曲线（局部联通子网最大节点数）：使用默认蓝色。
        colors=[0 0.4470 0.7410];
    end
    curve_handles=gobjects(N,1);
    for i=1:N
        curve_handles(i)=plot(ax,t,data(i,:),'Color',colors(i,:),'LineWidth',1.5);
    end

    if strcmp(kind,'bound')||strcmp(kind,'bound_low')
        plot(ax,[0 final_time],[bound bound],'r--','LineWidth',2.0);
    end

    set(ax,'Box','on','LineWidth',2.0,'FontSize',18,'FontWeight','normal', ...
        'TickDir','in','TickLength',[0.012 0.025],'Layer','top', ...
        'XMinorTick','off','YMinorTick','off');
    grid(ax,'off');

    xlim(ax,[0 final_time]);
    set_time_ticks(ax,final_time);

    finite_values=data(isfinite(data));
    switch kind
        case 'bound'
            if isempty(finite_values)
                upper_limit=1.1*max(bound,1);
            else
                upper_limit=1.1*max([finite_values(:); bound]);
            end
            ylim(ax,[0 upper_limit]);
        case 'bound_low'
            % 论文 Fig.6(a) 的纵轴下限贴在 D0 附近
            upper_limit=1.1*max([finite_values(:); bound]);
            ylim(ax,[0.95*bound upper_limit]);
        case 'free'
            if isempty(finite_values)
                upper_limit=1;
            else
                upper_limit=max(1.05*max(finite_values),eps);
            end
            ylim(ax,[0 upper_limit]);
    end

    if show_legend
        labels=arrayfun(@(k)sprintf('Agent%d',k),1:N,'UniformOutput',false);
        lgd=legend(ax,curve_handles,labels,'Location','northeast', ...
            'FontSize',12,'Box','on','Interpreter','none');
        try
            lgd.LineWidth=1.5;
        catch
        end
    else
        legend(ax,'off');
    end

    % 参考图没有标题/坐标轴标签/网格，这里保持一致
    hold(ax,'off');
end

function export_combined_figure(result,filename)
% 三幅横排：(a) 最小距离 (b) 速度最大值 (c) 迭代误差，风格与单幅一致
    t=result.time_record; final_time=result.Time; N=result.N;
    fig=figure('Color','w','Visible','off','Units','pixels', ...
        'Position',[60 60 1560 470],'Renderer','painters','InvertHardcopy','off');

    specs={result.nearest_record,result.D0,'(a)';
           result.control_record,result.v_bar,'(b)';
           result.error_record,NaN,'(c)'};
    colors=parula(N);
    for k=1:3
        ax=axes('Parent',fig,'Units','normalized', ...
            'Position',[0.045+(k-1)*0.325 0.09 0.285 0.84]);
        hold(ax,'on');
        data=specs{k,1}; bound=specs{k,2};
        handles=gobjects(N,1);
        for i=1:N
            handles(i)=plot(ax,t,data(i,:),'Color',colors(i,:),'LineWidth',1.5);
        end
        if isfinite(bound)
            plot(ax,[0 final_time],[bound bound],'r--','LineWidth',2.0);
        end
        set(ax,'Box','on','LineWidth',2.0,'FontSize',16, ...
            'TickDir','in','TickLength',[0.012 0.025],'Layer','top', ...
            'XMinorTick','off','YMinorTick','off');
        grid(ax,'off');
        xlim(ax,[0 final_time]);
        set_time_ticks(ax,final_time);
        finite_values=data(isfinite(data));
        if isfinite(bound)
            upper=1.1*max([finite_values(:); bound]);
        else
            upper=max(1.05*max(finite_values),eps);
        end
        ylim(ax,[0 upper]);
        text(ax,0.02*final_time,0.93*upper,specs{k,3}, ...
            'FontSize',16,'FontWeight','bold');
        hold(ax,'off');
    end
    print(fig,filename,'-dpng','-r96');
    close(fig);
end

function set_time_ticks(ax,final_time)
    if final_time<=40
        tick_step=5;
    elseif final_time<=80
        tick_step=10;
    elseif final_time<=160
        tick_step=20;
    else
        tick_step=50;
    end
    xticks(ax,0:tick_step:final_time);
end

function save_reference_figure(fig,filename,width_px,height_px)
% 以 96 dpi + 显式纸张尺寸保存，输出像素尺寸精确等于 width_px x height_px
% （exportgraphics 会按绘图区重新排版，尺寸会变，所以这里用 print）。
    dpi=96;
    set(fig,'PaperUnits','inches', ...
        'PaperPositionMode','manual', ...
        'PaperPosition',[0 0 width_px/dpi height_px/dpi], ...
        'PaperSize',[width_px/dpi height_px/dpi]);
    [~,~,ext]=fileparts(filename);
    resolution_flag=sprintf('-r%d',dpi);
    if exist(filename,'file'), delete(filename); end   % 避免旧文件被占用导致写入失败
    switch lower(ext)
        case {'.jpg','.jpeg'}
            print(fig,filename,'-djpeg',resolution_flag);
        case '.png'
            print(fig,filename,'-dpng',resolution_flag);
        otherwise
            error('Unsupported figure format: %s',ext);
    end
end
