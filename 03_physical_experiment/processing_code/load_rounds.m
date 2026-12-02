function R = load_rounds(data_dir, N, MAX_iter)
%LOAD_ROUNDS 把各车的迭代日志整理成"一轮一条"的结构，供误差/步长分析使用
%
% 每轮在 carN.txt 里占 MAX_iter 行（k_self = 0 … MAX_iter-1）：
%   k=0 行        ：位姿、标称速度 u_aim
%   k=MAX_iter-1 行：实测安全速度 u、λ、本轮 dt（以及 |G|²/τ 等列）
%
% 返回（每个都是 1×N 的 cell，第 i 个元素属于 car i）：
%   R.t{i}(r)        第 r 轮的 ROS 时间（carN_step.txt 里有 t_ros；没有就用累计 dt 代替）
%   R.pose{i}(:,r)   k=0 的位姿
%   R.uaim{i}(:,r)   k=0 的标称速度
%   R.ulog{i}(:,r)   轮末的实测安全速度 μ
%   R.lam{i}(:,r)    轮末的 λ（N×1）
%   R.dt{i}(r)       轮末记录的该轮周期
%   R.G2{i}(r)       |G_i|²（记录值，没有 step 文件时取自 carN.txt 第 8+N+1 列）
%   R.tself{i}(r)    τ_self（记录值）
%   R.tlink{i}(:,r)  τ_link 到各车的记录值（0 = 不活跃）
%   R.rounds{i}      该车可用的完整轮数
%   R.t_abs          是否有绝对时间 t_ros
%   R.cyc{i}(r)      第 r 轮对应的**地面站节拍号**（carN_cycle.txt 第 1 列）；
%                    新架构（每拍一快照）的数据用它做跨车对齐，0 = 这一轮没对上节拍。
%                    ⚠ 六台车是六台机器，ROS 时钟互不同步（实测差 20~90 ms），
%                      所以**不要用 R.t 做跨车对齐**，要用 R.cyc（见 align_cars.m）。

    dt_col = 8 + N;
    R = struct();
    R.t = cell(1,N); R.pose = cell(1,N); R.uaim = cell(1,N);
    R.ulog = cell(1,N); R.lam = cell(1,N); R.dt = cell(1,N);
    R.G2 = cell(1,N); R.tself = cell(1,N); R.tlink = cell(1,N);
    R.rounds = zeros(1,N);
    R.t_abs = exist(fullfile(data_dir, 'car1_step.txt'), 'file') == 2;

    for i = 1:N
        M  = readmatrix(fullfile(data_dir, sprintf('car%d.txt', i)), 'Delimiter', ' ');
        nr = floor(size(M,1)/MAX_iter);                      % carN.txt 里的完整轮数
        if R.t_abs
            S  = read_step_file(fullfile(data_dir, sprintf('car%d_step.txt', i)), N);
            nr = min(nr, floor(size(S,1)/MAX_iter));         % 两个文件取交集
        else
            S  = [];
        end
        use = 2:nr;                                          % 丢掉第 1 轮（agent 启动那轮）
        r0  = (use-1)*MAX_iter + 1;                          % k=0 行
        rM  = (use-1)*MAX_iter + MAX_iter;                   % 轮末行
        R.rounds(i) = numel(use);
        R.pose{i}   = M(r0, 4:5).';
        R.uaim{i}   = M(r0, 2:3).';
        R.ulog{i}   = M(rM, 6:7).';
        R.dt{i}     = M(rM, dt_col).';
        R.lam{i}    = M(rM, 8:7+N).';
        if R.t_abs
            % step 文件与 carN.txt 行号一一对应，带上绝对时间 t_ros
            R.t{i}     = S(r0, 3).';
            R.cycRaw{i} = S(r0, 1).';      % 节拍架构下这一列就是**地面站节拍号**（下面核对）
            R.G2{i}    = S(r0, 4).';
            R.tself{i} = S(r0, 5).';
            R.tlink{i} = S(r0, 6:5+N).';
        else
            R.t{i} = cumsum(R.dt{i});
            if size(M,2) >= dt_col + 2
                R.G2{i}    = M(rM, dt_col+1).';
                R.tself{i} = M(rM, dt_col+2).';
                R.tlink{i} = M(rM, dt_col+3:dt_col+2+N).';
            else
                R.G2{i} = nan(1,numel(use)); R.tself{i} = nan(1,numel(use));
                R.tlink{i} = nan(N,numel(use));
            end
        end
    end

    % ---- 节拍号：carN_step.txt 第 1 列在节拍架构下就是地面站节拍号 ----
    %      用 carN_cycle.txt 第 1 列逐行核对；核对不过才退回"按本车时钟就近匹配"。
    R.cyc = cell(1,N);
    for i = 1:N
        c = zeros(1, numel(R.t{i}));
        if isfield(R, 'cycRaw'), c = R.cycRaw{i}; end
        Cno = read_cyc_nums(data_dir, i);
        nn  = numel(c);
        hit = false;
        % load_rounds 丢掉了每台车的第 1 轮（use = 2:nr），所以节拍号要错开一格比对
        if nn > 0 && numel(Cno) >= nn + 1
            if all(abs(Cno(2:nn+1) - c) < 0.5)
                hit = true;
            elseif all(abs(Cno(1:nn) - c) < 0.5)
                hit = true;
            end
        end
        if hit
            R.cyc{i} = c;                                  % 逐行核对通过：直接用
            R.cyc_src = 'step第1列(=节拍号, 已与carN_cycle核对)';
        else
            R.cyc{i} = map_cycles(data_dir, i, R.t{i}, R.t_abs);   % 退回按本车时钟就近匹配
            R.cyc_src = '按本车时钟就近匹配';
        end
    end
    R.has_cyc = all(cellfun(@(c) sum(c > 0) > 0.8*numel(c), R.cyc));
end


function c = read_cyc_nums(data_dir, i)
%READ_CYC_NUMS 读 carN_cycle.txt 第 1 列（节拍号）
    c = [];
    f = fullfile(data_dir, sprintf('car%d_cycle.txt', i));
    if exist(f, 'file') ~= 2, return; end
    fid = fopen(f, 'r');
    if fid < 0, return; end
    while ~feof(fid)
        ln = fgetl(fid);
        if ~ischar(ln), break; end
        ln = strtrim(ln);
        if isempty(ln) || ln(1) == '#', continue; end
        v = sscanf(ln, '%f', 1);
        if ~isempty(v), c(end+1) = v; end %#ok<AGROW>
    end
    fclose(fid);
end


function cyc = map_cycles(data_dir, i, t_round, t_abs)
%MAP_CYCLES 用**本车自己的时钟**（不存在跨机偏移）把节拍号对应到轮号
%   t_round : 本车每轮 k=0 行的 t_ros（R.t{i}，递增）
%   cyc(r)  : 第 r 轮对应的节拍号；没对上（差值超过半个节拍）记 0
    cyc = zeros(1, numel(t_round));
    if ~t_abs, return; end
    f = fullfile(data_dir, sprintf('car%d_cycle.txt', i));
    if exist(f, 'file') ~= 2, return; end
    C = read_cyc_file(f);
    if isempty(C), return; end
    tc = C(:,2);  cn = C(:,1);
    d  = diff(tc);  d = d(d > 0.001 & d < 1);
    tol = max(0.5*median(d), 0.02);          % 半个节拍
    nr = numel(t_round);  p = 1;
    for k = 1:numel(tc)
        while p < nr && abs(t_round(p+1)-tc(k)) <= abs(t_round(p)-tc(k))
            p = p + 1;
        end
        if abs(t_round(p)-tc(k)) <= tol && cyc(p) == 0
            cyc(p) = cn(k);
        end
    end
end


function C = read_cyc_file(f)
%READ_CYC_FILE 读 carN_cycle.txt（跳过 # 表头；兼容 8 列/9 列）
%   列：cycle t_start t_end dur_ms levels active u0 u1 [mask]
    fid = fopen(f, 'r');
    if fid < 0, C = zeros(0,9); return; end
    rows = {};
    while ~feof(fid)
        ln = fgetl(fid);
        if ~ischar(ln), break; end
        ln = strtrim(ln);
        if isempty(ln) || ln(1) == '#', continue; end
        v = sscanf(ln, '%f');
        if numel(v) >= 8, rows{end+1} = v(1:min(9,numel(v))).'; end %#ok<AGROW>
    end
    fclose(fid);
    if isempty(rows)
        C = zeros(0,9);
    else
        n = max(cellfun(@numel, rows));
        C = nan(numel(rows), 9);
        for k = 1:numel(rows)
            C(k,1:numel(rows{k})) = rows{k};
        end
        C = C(:,1:min(9, n));
    end
end


function M = read_step_file(f, N)
% 读 carN_step.txt：round k t_ros |Gi|² τ_self τ_link(1..N)
    fid = fopen(f, 'r');
    if fid < 0
        error('打不开步长文件：%s', f);
    end
    fmt = repmat('%f ', 1, 5 + N);
    C = textscan(fid, fmt, 'CommentStyle', '#', 'CollectOutput', true);
    fclose(fid);
    M = C{1};
end
