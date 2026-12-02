function [idxmap, info] = align_cars(R, N)
%ALIGN_CARS 跨车对齐（**新架构必须用地面站节拍号，不能用 t_ros**）
%
%   为什么不能用 t_ros：六台车是六台机器，ROS 时钟互不同步。实测同一节拍号下
%   六车记录的 t_start 相差 16~90 ms（取决于开机时长/漂移），而一个节拍只有
%   ~40 ms ⇒ 按"最近时刻"配对会把对端的**相邻轮次**配进来，重建出来的 QP 是
%   不同时刻的位姿拼的，参考解与车端真正解的不是同一个问题 ⇒ 误差曲线上出现
%   假的尖峰（实测假尖峰可达 0.05，而真实误差只有 0.003 量级）。
%
%   用法：
%     [idxmap, info] = align_cars(RD, N);
%    qi(1) = k，qi(i) 为车 i 在第 k 个节拍对应的轮号。
%    若 qi 中出现 0，说明该拍至少有一台车没有对应记录，应跳过或计数。
%
%   idxmap{i,j}(k) = car i 的第 k 轮 在 car j 里对应的**轮号**
%                    （0 = car j 那一拍没有记录 / 没对上节拍）
%   info.mode      'cycle'（按节拍号，新架构）或 'time'（按最近时刻，老数据退回）
%   info.nMissing  idxmap 里 0 的个数

    if nargin < 2 || isempty(N), N = numel(R.t); end
    N = min(N, numel(R.t));
    idxmap = cell(N,N);
    use_cyc = isfield(R, 'has_cyc') && R.has_cyc && isfield(R, 'cyc');

    for i = 1:N
        for j = 1:N
            if j == i, continue; end
            if use_cyc
                cj   = R.cyc{j};
                good = find(cj > 0);                 % car j 里"对上了节拍号"的轮
                m    = zeros(1, numel(R.cyc{i}));
                if ~isempty(good)
                    [tf, loc] = ismember(R.cyc{i}, cj(good));
                    m(tf)     = good(loc(tf));       % 同一节拍号 ⇒ 同一拍
                end
                idxmap{i,j} = m;
            else
                idxmap{i,j} = nearest_idx(R.t{j}, R.t{i});   % 老数据：没有节拍号，只能按时间
            end
        end
    end
    nm = 0;
    for i = 1:N
        for j = 1:N
            if j ~= i, nm = nm + sum(idxmap{i,j} == 0); end
        end
    end
    info = struct('mode', tern(use_cyc, 'cycle', 'time'), 'nMissing', nm);
end


function s = tern(c,a,b)
    if c, s = a; else, s = b; end
end


function idx = nearest_idx(Tj, Ti)
%NEAREST_IDX 对 Ti 里每个时刻，返回 Tj（递增）里最接近的下标（老数据退回用）
    nj = numel(Tj); idx = zeros(1, numel(Ti)); p = 1;
    for k = 1:numel(Ti)
        while p < nj && abs(Tj(p+1)-Ti(k)) <= abs(Tj(p)-Ti(k))
            p = p + 1;
        end
        idx(k) = p;
    end
end
