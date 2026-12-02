function write_parameter_report(mat_file,out_file)
% 导出论文所需的全部参数、各车初始位置/目标位置、实测结果与条件余量。
% 用法：write_parameter_report          （默认读 TAC_results.mat，写 参数与位置.txt）

    if nargin<1||isempty(mat_file), mat_file='TAC_results.mat'; end
    if nargin<2||isempty(out_file), out_file='参数与位置.txt'; end
    data=load(mat_file); r=data.result;

    e=r.e_returned;
    m74_global=r.D0*r.v_check-r.alpha*(r.D-r.D0)*(r.Nc-1)*r.R;
    m74_local=r.D0*r.v_check-r.alpha*(r.D-r.D0)*(r.n_max-1)*r.R;
    m119_design=r.alpha*(r.D-r.D0)-(4*r.alpha*sqrt(r.n)*r.v_bar*r.dt ...
        +16*r.n*r.v_check*r.v_bar*r.dt/r.D0+2*r.e_design);
    m119_observed=r.alpha*(r.D-r.D0)-(4*r.alpha*sqrt(r.n)*r.v_bar*r.dt ...
        +16*r.n*r.v_check*r.v_bar*r.dt/r.D0+2*e);
    m120=r.R-(r.D0+4*sqrt(r.n)*r.v_bar*r.dt);
    m121=(r.v_bar-r.e_design)-r.v_check;

    fid=fopen(out_file,'w','n','UTF-8');
    if fid<0, error('无法写入 %s', out_file); end

    fprintf(fid,'N=20 十字路口 TAC 仿真：参数、初始位置与目标位置\n');
    fprintf(fid,'============================================================\n\n');

    fprintf(fid,'一、论文相关参数\n');
    fprintf(fid,'------------------------------------------------------------\n');
    fprintf(fid,'N              = %d\n',r.N);
    fprintf(fid,'n              = %d\n',r.n);
    fprintf(fid,'Delta t        = %.4f  s\n',r.dt);
    fprintf(fid,'D0             = %.4f\n',r.D0);
    fprintf(fid,'D              = %.4f\n',r.D);
    fprintf(fid,'R              = %.4f\n',r.R);
    fprintf(fid,'v_bar          = %.4f\n',r.v_bar);
    fprintf(fid,'v_check        = %.4f\n',r.v_check);
    fprintf(fid,'alpha          = %.4f\n',r.alpha);
    fprintf(fid,'Nc             = %d\n',r.Nc);
    fprintf(fid,'M              = %d\n',r.M);
    fprintf(fid,'Time           = %.1f s\n',r.Time);
    fprintf(fid,'e_design(e_bar)= %.4f\n',r.e_design);
fprintf(fid,'kp             = %.2f   (比例控制器增益, 与实物一致)\n',0.40);
    fprintf(fid,'\n派生量：\n');
    fprintf(fid,'safe_distance  = D - D0   = %.4f\n',r.D-r.D0);
    fprintf(fid,'wifi_distance  = R - D0   = %.4f\n',r.R-r.D0);
    fprintf(fid,'agent_radius   = D0/2     = %.4f\n',r.D0/2);
    fprintf(fid,'R - D                     = %.4f\n',r.R-r.D);
    fprintf(fid,'初始最小间距                = %.4f   (条件 (79) 要求 >= %.4f)\n', ...
        r.initial_minimum, r.D0+2*sqrt(r.n)*r.v_bar*r.dt);
    fprintf(fid,'\n求解器：safety_filter_TAC_configured\n');
    fprintf(fid,'  乘子步长 = 2/(G_i^2+G_j^2)，G_i = |[A_i; C]|，本场景 = 2/46 = 0.043478\n');

    fprintf(fid,'\n二、实测结果\n');
    fprintf(fid,'------------------------------------------------------------\n');
    fprintf(fid,'e（第 M 次更新后的解与集中式 QP 最优解的最大偏差）= %.6f  (<= e_design: %d)\n', ...
        e, r.passed_error);
    fprintf(fid,'全过程最小距离 = %.4f  (>= D0: %d)\n',r.minimum_distance,r.safe);
    fprintf(fid,'速度上限（实测最大）      = %.4f\n',max(r.control_record(:)));
    fprintf(fid,'局部联通子网最大节点数 n_max = %d（t = %.2f s）\n',r.n_max,r.n_max_time);
    fprintf(fid,'达到 n_max 的时间占比       = %.1f%%\n',r.peak_fraction*100);
    fprintf(fid,'仿真耗时                    = %.1f s\n',r.elapsed);

    fprintf(fid,'\n三、条件余量（设计误差与实测误差分开）\n');
    fprintf(fid,'------------------------------------------------------------\n');
    fprintf(fid,'(74) 最大规模 Nc-1 口径 : %.6f  (%.2f%%)\n', ...
        m74_global, m74_global/(r.D0*r.v_check)*100);
    fprintf(fid,'(74) 局部 n_max-1  : %.6f  (%.2f%%)\n', ...
        m74_local, m74_local/(r.D0*r.v_check)*100);
    fprintf(fid,'(119) 设计 e_bar  : %.6f  (%.2f%%)\n', ...
        m119_design, m119_design/(r.alpha*(r.D-r.D0))*100);
    fprintf(fid,'(119) 实测 e      : %.6f  (%.2f%%)\n', ...
        m119_observed, m119_observed/(r.alpha*(r.D-r.D0))*100);
    fprintf(fid,'(120)             : %.6f  (%.2f%%)\n', m120, m120/r.R*100);
    fprintf(fid,'(121)             : %.6f  (%.2f%%)\n', m121, m121/r.v_bar*100);

    fprintf(fid,'\n四、各智能体初始位置与目标位置（坐标单位与 D0 相同）\n');
    fprintf(fid,'------------------------------------------------------------\n');
    fprintf(fid,'注意：agent 1-5 为 x 正侧一队，6-10 为 y 正侧，11-15 为 x 负侧，\n');
    fprintf(fid,'      16-20 为 y 负侧；四个方向均穿过路口到达对侧。\n\n');
    fprintf(fid,' 序号   初始 x     初始 y     目标 x     目标 y    行程\n');
    for i=1:r.N
        d=hypot(r.target(1,i)-r.initial_position(1,i),r.target(2,i)-r.initial_position(2,i));
        fprintf(fid,' %3d  %9.4f %10.4f %10.4f %10.4f %9.4f\n', ...
            i,r.initial_position(1,i),r.initial_position(2,i), ...
            r.target(1,i),r.target(2,i),d);
    end

    fprintf(fid,'\n五、布局说明\n');
    fprintf(fid,'------------------------------------------------------------\n');
    fprintf(fid,'四个方向各 5 辆车穿行十字路口，与原始版本完全一致的队形：\n');
    fprintf(fid,'  队内车距   = 2.5*D0 = %.4f\n',2.5*r.D0);
    fprintf(fid,'  入场距离   = (12/4.5)*车距 = %.4f\n',(12/4.5)*2.5*r.D0);
    fprintf(fid,'  车道偏移   = (1.7/4.5)*车距 = %.4f\n',(1.7/4.5)*2.5*r.D0);
    fprintf(fid,'只对【目标点】做了很小的微调（让 20 条曲线不再完全重合）：\n');
    fprintf(fid,'  同一队内每辆车目标点沿行进方向偏移 0 / +1.8 / -1.4 / +2.0 / -1.6；\n');
    fprintf(fid,'  四个方向的目标再整体错开 0 / +0.5 / +1.0 / +1.5；\n');
    fprintf(fid,'  每辆车横向 ±0.12 以内。\n');
    fprintf(fid,'因此前段（出发 → 路口交汇）与原来完全一致，n_max 与迭代误差保持不变。\n');
    fclose(fid);
    fprintf('参数报告已写入: %s\n',out_file);
end
