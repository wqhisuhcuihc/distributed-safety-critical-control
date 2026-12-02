
%% 数据文件夹与参数设置（自动读取）
% 新的实验数据统一放到与本脚本同级的「实验数据」文件夹里，
% 换数据时把这个文件夹里的内容替换掉即可，脚本会自动读参数、自动找文件夹。
script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir)
    script_dir = pwd;
end
addpath(script_dir);    % 保证同目录下的 read_exp_params.m 能被调用
dataset   = '';         % ★要分析哪一批就写哪一批：「实验数据」下那个批次文件夹的名字，
                        %   例如 dataset = '0915_2318_标签'; 留空 = 运行时列出来让你输入（回车=最新）
P         = read_exp_params(fullfile(script_dir, '实验数据'), dataset);
data_dir  = P.data_dir;

D0_plot   = P.D0;       % 图 (a) 的红色虚线：期望安全距离（read_exp_params 里设定，默认 0.60）
vbar_plot = P.v_bar;    % 图 (b) 的红色虚线：速度上界（默认 0.073 m/s）
front     = 0;          % 丢弃开头 / 结尾的行数（数据异常时手动调）
back      = 0;

% 时间轴零点：取地面站两个记录文件起始时刻中较早的那个
t_start = min(first_time(fullfile(data_dir, 'record_vsafe.txt')), ...
              first_time(fullfile(data_dir, 'car_poses_wide.txt')));

%% 读取record_vsafe.txt到data
v_data = readmatrix(fullfile(data_dir, 'record_vsafe.txt'), 'Delimiter', '\t');
v_data = v_data((front+1):(end-back), :);
% 检查数据是否成功读取
if isempty(v_data)
    error('无法读取数据文件，请检查文件格式和路径。');
end
% 获取总行数和列数
[rows, cols] = size(v_data);
N = 0.5*(cols-1); 

t = v_data(:, 1)-t_start;
vxy = zeros(rows, N);
for car = 1:N
    vx_start_col = 2 * car;
    vy_start_col = vx_start_col + 1;
    vxy(:, car) = max(abs(v_data(:, vx_start_col)), ...
                      abs(v_data(:, vy_start_col))) * 0.01;
end
% 离群修正：相邻时刻的速度指令跳变超过阈值时，保持上一时刻数据。
% 阈值随速度上限自动缩放：正常一帧最多变 2*Limit，取 1.5*Limit 只挡异常毛刺。
jump_threshold = 1.5 * vbar_plot;

for car = 1:N
    for k = 2:rows-50
        if abs(vxy(k, car) - vxy(k-1, car)) > jump_threshold
            vxy(k, car) = vxy(k-1, car);
        end
    end
end

vxy = vxy';
plot_title = 'uxy';
plot_data(vxy, t, plot_title);

%% 读取record_vsafe.txt到data
pose_data = readmatrix(fullfile(data_dir, 'car_poses_wide.txt'), 'Delimiter', '\t');
pose_data = pose_data((front+1):(end-back), :);
% 检查数据是否成功读取
if isempty(pose_data)
    error('无法读取数据文件，请检查文件格式和路径。');
end
% 获取总行数和列数
[rows, cols] = size(pose_data);
N = 0.5*(cols-1); 

% 初始化 vx 和 vy 矩阵
t = pose_data(:, 1)-t_start;
% 计算每个智能体的最近其他智能体距离
dis = 100*ones(N,N);
min_dis = zeros(rows,N);
for k = 1:rows
    for i = 1:N
        for j = i+1:N
%             pose_data(k,2*i)智能体i的x、pose_data(k,2*i+1)智能体i的y   pose_data(k,2*j)智能体j的x、pose_data(k,2*j+1)智能体j的y
            dis(i,j) = sqrt((pose_data(k,2*i)-pose_data(k,2*j))^2+(pose_data(k,2*i+1)-pose_data(k,2*j+1))^2);
        end
        rowk = dis(i, :);
        colk = dis(:, i);
        combined = [rowk, colk'];     
        min_dis(k,i) = min(combined);
    end
end
min_dis = min_dis';
plot_title = 'agent2nearest';
plot_data(min_dis, t, plot_title);


function t0 = first_time(f)
%FIRST_TIME 读取地面站记录文件第一条数据行的时刻（跳过 % 开头的表头）
    t0 = NaN;
    fid = fopen(f, 'r');
    if fid < 0
        return;
    end
    while ~feof(fid)
        ln = fgetl(fid);
        if ~ischar(ln)
            break;
        end
        ln = strtrim(ln);
        if isempty(ln) || startsWith(ln, '%')
            continue;
        end
        v = sscanf(ln, '%f', 1);
        if ~isempty(v)
            t0 = v;
        end
        break;
    end
    fclose(fid);
end
