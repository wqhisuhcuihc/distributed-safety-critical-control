%% 统计每轮大通讯迭代的耗时分布
%
% 功能：把 car1.txt ~ carN.txt 里每轮大迭代的耗时汇总起来，
%       去掉每台车的第一个数据（agent 启动那一轮，耗时明显比别的大），
%       再把剩下的按 9 个时间区间统计数量，画柱状图，
%       并在每根柱子顶端标注该区间的数量。
%
% 日志列格式（车辆数不同，列号会变）：
%   k_self u_aim_x u_aim_y pose_x pose_y u_x u_y lambda1..lambdaN [dt |G|^2 ...]
% 普通行只有前 7+N 列；轮末行（k_self = Maxiter-1）行尾多出 dt 等若干列，
% 所以 dt 恒为第 8+N 列：6 车批次是第 14 列，4 车批次是第 12 列。

clc; clear; close all;

%% 数据文件夹设置
% 实验数据统一放在与本脚本同级的「实验数据」文件夹里。
% ★要分析哪一批就写哪一批：「实验数据」下那个批次文件夹的名字，
%   例如 dataset = '0915_2318_标签'; 留空 = 运行时列出来让你输入（回车 = 最新那批）
dataset = getenv('TAC_TIME_DATASET');
script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir)
    script_dir = pwd;
end
addpath(script_dir);
data_dir = resolve_data_dir(fullfile(script_dir, '实验数据'), dataset);

%% 自动识别车辆数（car1.txt、car2.txt … 连续存在）
N_car = 0;
while exist(fullfile(data_dir, sprintf('car%d.txt', N_car+1)), 'file') == 2
    N_car = N_car + 1;
end
if N_car == 0
    error('在 %s 里没有找到 car1.txt。', data_dir);
end
dt_col = 8 + N_car;
fprintf('识别到 %d 台车，迭代耗时取第 %d 列。\n', N_car, dt_col);

%% 汇总各车的迭代耗时
all_dt = [];
removed = zeros(1, N_car);
widths  = zeros(1, N_car);

for i = 1:N_car
    filename = fullfile(data_dir, sprintf('car%d.txt', i));
    % 必须显式指定空格分隔：日志每行列数不一致，直接 readmatrix 只会解析出 1 列。
    data = readmatrix(filename, 'Delimiter', ' ');
    widths(i) = size(data, 2);
    if size(data, 2) < dt_col
        error('car%d.txt 只有 %d 列，取不到第 %d 列的时间数据。', i, size(data,2), dt_col);
    end
    % 只有轮末行才带 dt，其余行该列是 NaN，直接筛掉，不依赖固定行间隔。
    dt = data(:, dt_col);
    dt = dt(~isnan(dt) & dt > 0);
    % 去掉第一个数据
    if ~isempty(dt)
        removed(i) = dt(1);
        dt = dt(2:end);
    end
    all_dt = [all_dt; dt]; %#ok<AGROW>
end

if numel(unique(widths)) > 1
    error(['各车日志的列数不一致（%s），说明 实验数据 文件夹里混进了' ...
        '不同批次的文件。请只保留同一次实验的 car*.txt，把多余的删掉或移走。'], ...
        mat2str(widths));
end

fprintf('各车去掉的第一个数据（s）：%s\n', mat2str(removed, 6));
fprintf('剩余样本数 = %d\n', numel(all_dt));

%% 分区间统计
% 区间间隔 0.02 s：前 12 档是 [0,0.02) [0.02,0.04) … [0.22,0.24)，第 13 档是 >0.24
edges = [0, 0.02, 0.04, 0.06, 0.08, 0.1, 0.12, 0.14, 0.16, 0.18, 0.2, 0.22, 0.24, inf];
labels = {'0~0.02', '0.02~0.04', '0.04~0.06', '0.06~0.08', ...
          '0.08~0.1', '0.1~0.12', '0.12~0.14', '0.14~0.16', ...
          '0.16~0.18', '0.18~0.2', '0.2~0.22', '0.22~0.24', '>0.24'};

counts = histcounts(all_dt, edges);

%% 画柱状图
figure;
bar(counts, 'FaceColor', [0.2 0.6 0.8]);
set(gca, 'XTick', 1:numel(counts), 'XTickLabel', labels, ...
    'FontSize', 11, 'LineWidth', 1.2);
xtickangle(45);
grid on;
xlabel('每轮大迭代耗时 (s)');
ylabel('数量');
ylim([0, max(counts)*1.15]);

% 每根柱子顶端标注数量
for i = 1:numel(counts)
    text(i, counts(i), num2str(counts(i)), ...
        'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', ...
        'FontSize', 11);
end

%% 命令行汇总
fprintf('区间统计：\n');
for i = 1:numel(counts)
    fprintf('  %-12s %8d  (%.2f%%)\n', labels{i}, counts(i), ...
        100*counts(i)/sum(counts));
end
fprintf('合计 %d 轮，均值 %.4f s，中位数 %.4f s，最大 %.4f s\n', ...
    sum(counts), mean(all_dt), median(all_dt), max(all_dt));

%% 超过 0.1 s 的次数与占比
over_count = sum(all_dt > 0.1);
total_count = numel(all_dt);
over_percent = 100*over_count/total_count;
fprintf('超过0.1s：%d/%d = %.2f%%\n', ...
    over_count,total_count,over_percent);

% 在图中标明超限占比
yl = ylim;
text(0.985,0.94, ...
    sprintf('\\Deltat > 0.1 s: %d/%d (%.2f%%)', ...
        over_count,total_count,over_percent), ...
    'Units','normalized','HorizontalAlignment','right', ...
    'VerticalAlignment','top','FontSize',12,'FontWeight','bold', ...
    'BackgroundColor','w','EdgeColor',[0.3 0.3 0.3]);
ylim(yl);

%% 保存结果
out_env = getenv('TAC_TIME_OUT');
if isempty(out_env)
    [~,dataset_name] = fileparts(data_dir);
    out_dir = fullfile(script_dir,'time_results',dataset_name);
else
    out_dir = out_env;
end
if exist(out_dir,'dir') ~= 7, mkdir(out_dir); end
base_name = fullfile(out_dir,'iteration_time_distribution');
set(gcf,'PaperUnits','inches','PaperPositionMode','manual', ...
    'PaperPosition',[0 0 10.24 7.68], ...
    'PaperSize',[10.24 7.68]);
print(gcf,[base_name '.png'],'-dpng','-r100');
print(gcf,[base_name '.jpg'],'-djpeg','-r100');
fid = fopen(fullfile(out_dir,'iteration_time_summary.txt'),'w');
fprintf(fid,'dataset=%s\n',dataset);
fprintf(fid,'samples=%d\n',total_count);
fprintf(fid,'mean_s=%.9g\nmedian_s=%.9g\nmax_s=%.9g\n', ...
    mean(all_dt),median(all_dt),max(all_dt));
fprintf(fid,'over_0p1_count=%d\nover_0p1_percent=%.6f\n', ...
    over_count,over_percent);
for i = 1:numel(counts)
    fprintf(fid,'%s,%d,%.6f\n',labels{i},counts(i), ...
        100*counts(i)/sum(counts));
end
fclose(fid);
fprintf('time result saved: %s\n',fullfile(out_dir,'iteration_time_distribution.png'));
