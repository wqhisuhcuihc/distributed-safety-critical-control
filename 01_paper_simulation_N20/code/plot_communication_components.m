function summary = plot_communication_components(result,save_png,visible)
% 画局部联通子网统计图（通信图：两车距离 <= R 即连通）：
%   (a) 最大联通子网规模 n(t) 随时间的变化，并标出全过程的 n_max
%   (b) 每个智能体的邻居数随时间变化（热图）
%
% 用途：论文把条件 (74) 里的 N-1 换成 n_max-1 之后，需要给出这次仿真的 n_max。

    if nargin<2||isempty(save_png), save_png=true; end
    if nargin<3||isempty(visible), visible='off'; end
    if isempty(result.n_max)||~isfield(result,'component_record')
        error('结果里没有联通子网统计，请用带 component_stats 的主程序重跑。');
    end

    t=result.time_record;
    fig=figure('Color','w','Position',[60 60 1400 460],'Visible',visible);
    tiledlayout(fig,1,2,'TileSpacing','compact','Padding','compact');

    nexttile; hold on;
    stairs(t,result.component_record,'LineWidth',1.6,'Color',[0 0.4470 0.7410]);
    yline(result.n_max,'r--','LineWidth',1.6);
    text(0.02*t(end),result.n_max+0.25,sprintf('n_{max} = %d (t = %.2f s)', ...
        result.n_max,result.n_max_time),'Color','r','FontSize',11);
    xlabel('t (s)'); ylabel('largest connected subnetwork size');
    title(sprintf('(a) local connectivity: n_{max} = %d (N = %d, R = %.2f)', ...
        result.n_max,result.N,result.R));
    xlim([0,t(end)]); ylim([0,max(result.n_max+1,result.N*0.4)]);
    grid on; box on;

    nexttile;
    imagesc(t,1:result.N,result.neighbor_count_record);
    set(gca,'CLim',[0,max(1,max(result.neighbor_count_record(:)))]);
    colorbar;
    xlabel('t (s)'); ylabel('agent index');
    title(sprintf('(b) number of neighbours within R = %.2f',result.R));
    box on;

    if save_png
        base_folder=fileparts(mfilename('fullpath'));
        png_file=fullfile(base_folder,sprintf('communication_components_%s.png',result.tag));
        exportgraphics(fig,png_file,'Resolution',150);
        fprintf('连通性图已保存: %s\n',png_file);
    end

    summary=struct('n_max',result.n_max,'n_max_time',result.n_max_time, ...
        'neighbor_max',max(result.neighbor_max_record));
end
