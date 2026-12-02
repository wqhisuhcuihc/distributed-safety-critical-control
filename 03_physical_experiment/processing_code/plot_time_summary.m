function output_file = plot_time_summary()
%PLOT_TIME_SUMMARY Combine the four final physical-experiment time figures.

    root = fileparts(mfilename('fullpath'));
    datasets = {'1111_2259_shangxia', ...
                '1111_2313_zuoyou', ...
                '1111_2356_shangxia', ...
                '1112_0001_zuoyou'};
    labels = {'0~0.02','0.02~0.04','0.04~0.06','0.06~0.08', ...
              '0.08~0.10','0.10~0.12','0.12~0.14','0.14~0.16', ...
              '0.16~0.18','0.18~0.20','0.20~0.22','0.22~0.24','>0.24'};

    fig = figure('Color','w','Visible','off','Units','pixels', ...
        'Position',[50 50 1500 1000]);
    tiledlayout(fig,2,2,'Padding','compact','TileSpacing','compact');
    for k = 1:numel(datasets)
        file = fullfile(root,'time_results',char(datasets{k}), ...
            'iteration_time_summary.txt');
        txt = fileread(file);
        total = get_number(txt,'samples');
        over = get_number(txt,'over_0p1_count');
        percent = get_number(txt,'over_0p1_percent');
        counts = regexp(txt,'(?m)^[^,\r\n]+,\d+,[^\r\n]+$', ...
            'match');
        counts = cellfun(@(s) str2double(split(string(s),",")) , ...
            counts,'UniformOutput',false);
        counts = cellfun(@(v) v(2),counts);

        ax = nexttile;
        bar(ax,counts,'FaceColor',[0.2 0.6 0.8]);
        set(ax,'XTick',1:numel(counts),'XTickLabel',labels, ...
            'FontSize',9,'LineWidth',1.1);
        xtickangle(ax,45);
        ylim(ax,[0 max(1,1.15*max(counts))]);
        grid(ax,'on');
        title(ax,char(datasets{k}),'Interpreter','none');
        ylabel(ax,'数量');
        text(ax,0.98,0.94, ...
            sprintf('\\Deltat > 0.1 s: %d/%d (%.2f%%)', ...
                over,total,percent), ...
            'Units','normalized','HorizontalAlignment','right', ...
            'VerticalAlignment','top','FontSize',10,'FontWeight','bold', ...
            'BackgroundColor','w','EdgeColor',[0.3 0.3 0.3]);
    end

    out_dir = fullfile(root,'time_results');
    if exist(out_dir,'dir') ~= 7, mkdir(out_dir); end
    output_file = fullfile(out_dir,'四组迭代耗时分布汇总.png');
    set(fig,'PaperUnits','inches','PaperPositionMode','manual', ...
        'PaperPosition',[0 0 15 10],'PaperSize',[15 10]);
    print(fig,output_file,'-dpng','-r100');
    close(fig);
end

function value = get_number(txt,key)
    token = regexp(txt,[key '=([^\r\n]+)'],'tokens','once');
    value = str2double(token{1});
end
