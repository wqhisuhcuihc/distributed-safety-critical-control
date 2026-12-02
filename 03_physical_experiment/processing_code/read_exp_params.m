function P = read_exp_params(data_dir, dataset)
%READ_EXP_PARAMS 自动读取「实验数据」文件夹里车端回传的实验参数
%
% 用法：
%   P = read_exp_params();           % 自动定位本文件同级的「实验数据」文件夹
%   P = read_exp_params(data_dir);   % 也可以指定数据文件夹
%   P = read_exp_params(data_dir, '0915_1607_zuoyou');   % 指定批次子文件夹
%
% 参数来源是每台车的启动日志 agent*.log 里这一行：
%   [car_agent-1] [INFO] [...] [car1_node]: Car 1 收到实验参数:
%       N=6 MAX_iter=8 Ds=0.76 comm=0.04 t_cal=0.200 K_a=0.285 K_b=0.285 Limit=0.07 tau=0.40
%
% 返回结构体字段（括号里是日志里的原名）：
%   P.N               车辆数（按 car1.txt、car2.txt … 连续存在数出来的，并与日志核对）
%   P.MAX_iter        一轮大迭代写几行日志（原名 MAX_iter）
%   P.M               论文口径的迭代次数 M = MAX_iter
%                     （μ(0) 由 λ(0)=0 直接求出，这一步不算迭代；
%                      日志 k=0 行已是第 1 次对偶更新后的值；车端与论文均执行
%                      MAX_iter 次更新。
%   P.D               约束里的安全距离   （= 日志 Ds）
%   P.alpha           CBF 衰减率         （= 日志 K_a）
%   P.v_max           速度上限           （= 日志 Limit）
%   P.tau_experiment  实验固定步长       （= 日志 tau）
%   P.R               约束激活半径       （= Ds + comm）
%   P.D0              图上"期望安全距离"参考线（默认 0.60 m）
%   P.v_bar           图上"速度上界"参考线（默认 0.073 m/s）
%   P.e_bar           图上"期望迭代误差"参考线（默认 0.003）
%   P.Ds P.comm P.K_a P.K_b P.t_cal P.tau P.MAX_iter   日志原始值，备用
%   P.N_log           日志里写的车辆数（可能为空）
%   P.source          参数实际取自哪个 agent*.log
%   P.data_dir        实际使用的数据文件夹
%
% 说明：
%   1) 六台车的日志都会读；若某台车收到的参数与 car1 不一致会给出警告，
%      提示检查该车是否收到本次实验参数。
%   2) 若 agent*.log 里找不到参数行（老批次没有这一行），会给出警告并
%      使用下面的默认值，脚本仍然能跑。
%   3) R 为什么取 Ds + comm：用日志里记录的 λ 反查过，间距小于该半径的
%      配对才会出现 λ>0；R 取别的值时重建出来的 QP 与实测偏差明显变大。

    if nargin < 1 || isempty(data_dir)
        here = fileparts(mfilename('fullpath'));
        if isempty(here)
            here = pwd;
        end
        data_dir = fullfile(here, '实验数据');
    end
    if nargin >= 2
        data_dir = resolve_data_dir(data_dir, dataset);
    else
        data_dir = resolve_data_dir(data_dir);
    end

    % ---- 默认值：agent*.log 里读不到的字段就用这些（也用于字段缺失时补全）----
    P = struct('data_dir', data_dir, 'source', '(正式默认值)', 'N_log', NaN, ...
               'MAX_iter', 8,  'Ds', 0.76, 'comm', 0.04, 't_cal', 0.200, ...
               'K_a', 0.285,   'K_b', 0.285, 'Limit', 0.07, 'tau', 0.40);

    % ---- 车辆数：按 car1.txt、car2.txt … 连续存在来数 ----
    N = 0;
    while exist(fullfile(data_dir, sprintf('car%d.txt', N+1)), 'file') == 2
        N = N + 1;
    end
    P.N = N;

    % ---- 读 agent*.log，取“收到实验参数”那一行 ----
    logs = dir(fullfile(data_dir, 'agent*.log'));
    kv = {}; names = {};
    for i = 1:numel(logs)
        line = pick_param_line(read_text_file(fullfile(data_dir, logs(i).name)));
        if ~isempty(line)
            kv{end+1}    = parse_kv(line);      %#ok<AGROW>
            names{end+1} = logs(i).name;        %#ok<AGROW>
        end
    end

    if isempty(kv)
        warning(['read_exp_params:在 %s 的 agent*.log 里没找到参数行，' ...
                 '本次使用默认参数。'], data_dir);
    else
        % 各车收到的参数必须一致，否则提示是哪几台车对不上
        fld = fieldnames(kv{1});
        fld = fld(~strcmp(fld, 'N'));          % 日志里的 N 单独核对，不覆盖 P.N
        for f = 1:numel(fld)
            v = nan(1, numel(kv));
            for q = 1:numel(kv)
                if isfield(kv{q}, fld{f})
                    v(q) = kv{q}.(fld{f});
                end
            end
            if numel(unique(v(~isnan(v)))) > 1
                warning('read_exp_params:各车日志里的 %s 不一致：%s（%s）', ...
                    fld{f}, mat2str(v), strjoin(names, ', '));
            end
            if isfield(kv{1}, fld{f})
                P.(fld{f}) = kv{1}.(fld{f});    % 以 car1 为准
            end
        end
        if isfield(kv{1}, 'N')
            P.N_log = kv{1}.N;
        end
        P.source = names{1};
    end

    % ---- 派生量：脚本里真正用的名字 ----
    P.M              = max(round(P.MAX_iter), 1);        % 论文口径：每轮更新 MAX_iter 次
    P.D              = P.Ds;
    P.alpha          = P.K_a;
    P.v_max          = P.Limit;
    P.tau_experiment = P.tau;
    P.R              = P.Ds + P.comm;

    % ---- K_b_override：车端 launch 里钉的**全精度** K_b ----
    % 参数行里的 K_a/K_b 是 "%.1f" 打印的（0.435 会显示成 0.4、0.285 会显示成 0.3），
    % 只有 agent 日志里 distributed_car.launch 那一行带全精度的 K_b_override=0.435。
    kb = nan(1, numel(logs));
    for i = 1:numel(logs)
        txt_i = read_text_file(fullfile(data_dir, logs(i).name));
        tk = regexp(txt_i, 'K_b_override=(-?\d*\.?\d+(?:[eE][-+]?\d+)?)', 'tokens', 'once');
        if ~isempty(tk), kb(i) = str2double(tk{1}); end
    end
    kb = kb(~isnan(kb) & kb >= 0);
    if ~isempty(kb)
        P.K_b_override = median(kb);          % 六台车一致时就是这批的真实 K_b
    else
        P.K_b_override = NaN;
    end
    if isfinite(P.K_b_override)
        % 车端约束：d > Ds 用 K_a、d <= Ds 用 K_b；正常配置两者同值，
        % 此时用全精度的 K_b_override 作为 alpha（K_a 只是被 %.1f 截断了）
        if abs(round(P.K_a,1) - round(P.K_b_override,1)) <= 0.05
            P.alpha = P.K_b_override;
            P.K_b   = P.K_b_override;
        else
            warning(['read_exp_params:K_a（%.3f，日志一位小数）与 K_b_override（%.3f）不一致，' ...
                     'alpha 仍用 K_a；请确认这批实验的意图值。'], P.K_a, P.K_b_override);
        end
    end
    % ---- 画图/判定用的"既定指标"（2026-09-16 按实验设定固定下来）----
    %      这三项只决定图上那条红色虚线（与论文指标对齐），不参与任何算法
    P.D0             = 0.60;    % 期望安全距离（最近邻距离图的红色虚线）
    if ~isfield(P,'v_bar')
        P.v_bar = 0.073;        % 正式速度上界
    end
    P.e_bar          = 0.003;   % 期望迭代误差（误差图的红色虚线）

    % ---- 核对 ----
    if P.N == 0
        error('read_exp_params:在 %s 里没有找到 car1.txt。', data_dir);
    end
    if ~isnan(P.N_log) && P.N_log ~= P.N
        warning(['read_exp_params:日志里 N=%d，但 car*.txt 有 %d 个，' ...
                 '请检查 实验数据 文件夹是否混了批次。'], P.N_log, P.N);
    end
    % ---- 架构核对 ----
    if exist(fullfile(data_dir, 'car1_cycle.txt'), 'file') == 2
        fprintf(['【说明】这批数据带 carN_cycle.txt（每拍一快照的节拍架构）。\n' ...
                 '        跨车对齐会用**地面站节拍号**（align_cars.m），不要再用 t_ros ——\n' ...
                 '        六台车是六台机器，ROS 时钟不同步（实测差 20~90 ms），按时间配会造出假尖峰。\n']);
    end

    % ---- 把自动读到的参数打印出来，方便核对 ----
    fprintf('==== 自动读取的实验参数（来源：%s）====\n', P.source);
    fprintf('  车辆数 N        = %d（日志 N=%s）\n', P.N, num2str(P.N_log));
    fprintf('  MAX_iter        = %d   -> 每轮 %d 行日志，迭代 M = %d 次\n', ...
        P.MAX_iter, P.MAX_iter, P.M);
    fprintf('  D   = Ds        = %.4g\n', P.D);
    fprintf('  R   = Ds + comm = %.4g   (comm = %.4g)\n', P.R, P.comm);
    if isfinite(P.K_b_override)
        fprintf('  alpha           = %.4g   (= K_b_override 全精度；日志参数行只有一位小数)\n', P.alpha);
    else
        fprintf('  alpha = K_a     = %.4g\n', P.alpha);
    end
    fprintf('  v_max = Limit   = %.4g\n', P.v_max);
    fprintf('  v_bar           = %.4g   ← 速度图的红色虚线\n', P.v_bar);
    fprintf('  tau             = %.4g\n', P.tau_experiment);
    fprintf('  K_b             = %.4g   t_cal = %.4g\n', P.K_b, P.t_cal);
    fprintf('  D0              = %.4g   ← 最近邻距离图的红色虚线\n', P.D0);
    fprintf('  e_bar           = %.4g   ← 误差图的红色虚线\n', P.e_bar);
    fprintf('==========================================\n');
end


function txt = read_text_file(f)
% 按字节读进来即可：参数行是纯 ASCII，不受文件编码（UTF-8/GBK）影响
    txt = '';
    fid = fopen(f, 'r');
    if fid < 0
        return;
    end
    txt = fread(fid, Inf, '*char')';
    fclose(fid);
end


function line = pick_param_line(txt)
% 挑出含 MAX_iter 与 Ds 的那一行（就是“收到实验参数”那一行，
% 不用匹配中文，避免受文件编码影响）
    line = '';
    if isempty(txt)
        return;
    end
    lines = regexp(txt, '\r?\n', 'split');
    hit = find(contains(lines, 'MAX_iter') & contains(lines, 'Ds'));
    if isempty(hit)
        return;
    end
    line = lines{hit(end)};
end


function s = parse_kv(line)
% 把 "N=6 MAX_iter=8 Ds=0.76 ..." 解析成结构体
    s = struct();
    tok = regexp(line, ...
        '([A-Za-z_][A-Za-z0-9_]*)\s*=\s*(-?\d*\.?\d+(?:[eE][-+]?\d+)?)', ...
        'tokens');
    for i = 1:numel(tok)
        name = tok{i}{1};
        if isvarname(name)
            s.(name) = str2double(tok{i}{2});
        end
    end
end
