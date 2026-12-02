function result = multiagent_main_TAC_N20_cross_v3(Time,show_plots,save_video)
% TAC 仿真：N=20 十字路口场景。
%
% 参数条件：
%   (74)  0 < alpha*(D-D0)*(Nc-1)/2 < v_check < v_bar
%   (75)  R > D0
%   (119) alpha*D >= alpha*D0 + 4*alpha*sqrt(n)*v_bar*dt
%                    + 16*n*v_check*v_bar*dt/D0 + 2*e
%   (120) R >= D0 + 4*sqrt(n)*v_bar*dt
%   (121) v_check <= v_bar - e
%
% 正式参数：
%   N=20, Nc=12, D0=3.00, D=3.50, R=3.60,
%   v_bar=1.00, v_check=0.90, alpha=0.069,
%   e_design=0.010, M=200, dt=0.001.

    if nargin<1||isempty(Time), Time=120; end
    if nargin<2||isempty(show_plots), show_plots=true; end
    if nargin<3||isempty(save_video), save_video=true; end
    base_folder=fileparts(mfilename('fullpath'));
    addpath(fullfile(base_folder,'safety_filter_TAC_configured'),'-begin');
    addpath(base_folder,'-begin');

    kp=0.40; dt=0.001; M=200; N=20; n=2; Nc=12; tag='TAC_N20_dt001_Nc12_final';
    D0=3.00; D=3.50; R=3.60;
    v_bar=1.00; v_check=0.90; alpha=0.069; e_design=0.010;
    agent_radius=D0/2; safe_distance=D-D0; wifi_distance=R-D0;
    static_obstacle=zeros(2,0); obstacle_radius=[0.4 0.4 0.4 0.4];

    nc_term=alpha*(D-D0)*(Nc-1)/2;
    condition_margin=[nc_term,v_check-nc_term,v_bar-v_check, ...
        alpha*D-(alpha*D0+4*alpha*sqrt(n)*v_bar*dt+16*n*v_check*v_bar*dt/D0+2*e_design), ...
        R-(D0+4*sqrt(n)*v_bar*dt),(v_bar-e_design)-v_check];
    condition_pass=[nc_term>0,v_check-nc_term>0,v_bar-v_check>0, ...
        condition_margin(4)>=0,condition_margin(5)>=0,condition_margin(6)>=0];
    if any(~condition_pass)||R-D0<0.2||D>=R||Nc<1||Nc>N
        error('The specified TAC parameter configuration is infeasible.');
    end

    % Restore the exact paper geometry and safety distances.
    layout_scale=3.0;
    [position,target]=scaled_traffic_N20(layout_scale);
    initial_position=position;
    initial_minimum=pair_minimum(position);
    u_safe_next=zeros(2*N,1); e_returned=0; residual_max=0; minimum_distance=inf;
    qp_options=optimoptions('quadprog','Display','off');
    steps=round(Time/dt); record_stride=1; record_count=ceil(steps/record_stride);
    nearest_record=zeros(N,record_count); error_record=zeros(N,record_count);
    residual_record=zeros(N,record_count);
    control_record=zeros(N,record_count);
    computed_control_record=zeros(N,record_count);
    applied_control_record=zeros(N,record_count);
    pre_solve_position=zeros(2,N,record_count);
    trajectory_record=zeros(2,N,record_count);
    time_record=zeros(1,record_count); record_index=0;
    % 局部联通子网统计（通信图：两车距离 <= R 即视为连通）
    component_record=zeros(1,record_count);          % 最大联通子网规模 n(t)
    neighbor_max_record=zeros(1,record_count);       % 单个智能体最大邻居数
    neighbor_count_record=zeros(N,record_count);     % 每个智能体的邻居数
    n_max=1; n_max_time=0;

    fprintf(['TAC N=20 十字路口 (v3): Nc=%d, D0=%.2f, D=%.2f, ' ...
        'R=%.2f, v_bar=%.2f, v_check=%.2f\n'], ...
        Nc,D0,D,R,v_bar,v_check);
    fprintf('alpha=%.3f, e_design=%.4f, dt=%.3f, M=%d, kp=%.2f, initial min distance=%.3f\n', ...
        alpha,e_design,dt,M,kp,initial_minimum);
    fprintf('condition margins: [%.6f %.6f %.6f %.6f]\n',condition_margin);
    timer=tic;
    for k=1:steps
        pre_solve_position_current=position;
        nominal=kp*(target-position);
        nominal=nominal.*min(1,v_bar./max(vecnorm(nominal,2,1),eps));
        u_aim=nominal(:);
        % Paper Eq. (29): v(t0)=v*(t0), then v(t_{k+1})=mu(tau_k,M).
        % The control computed from the current state is applied next step.
        if k==1
            u_applied=u_aim;
        else
            u_applied=u_safe_next;
        end
        [u_safe_next,residual_vector]=distributed_safety_filter(position,u_aim,agent_radius,safe_distance, ...
            wifi_distance,static_obstacle,obstacle_radius,alpha,M,v_check);
        % 迭代误差：第 M 次迭代解相对集中式 QP 最优解的偏差（与论文 e 同口径）
        u_ideal=exact_reference_qp(position,u_aim,D,R,alpha,v_check,qp_options);
        exact_error_norm=vecnorm(reshape(u_safe_next-u_ideal,2,N),2,1).';
        residual_norm=vecnorm(reshape(residual_vector,2,N),2,1).';
        e_returned=max(e_returned,max(exact_error_norm));
        residual_max=max(residual_max,max(residual_norm));

        position=position+reshape(u_applied,2,N)*dt;
        [nearest_distance,current_minimum]=nearest_distances(position);
        minimum_distance=min(minimum_distance,current_minimum);
        [largest_component,neighbor_max,neighbor_count]=component_stats(position,R);
        if largest_component>n_max
            n_max=largest_component; n_max_time=k*dt;
        end

        if mod(k-1,record_stride)==0
            record_index=record_index+1;
            nearest_record(:,record_index)=nearest_distance;
            error_record(:,record_index)=exact_error_norm;
            residual_record(:,record_index)=residual_norm;
            computed_control_record(:,record_index)=max(abs(reshape(u_safe_next,2,N)),[],1).';
            applied_control_record(:,record_index)=max(abs(reshape(u_applied,2,N)),[],1).';
            control_record(:,record_index)=applied_control_record(:,record_index);
            pre_solve_position(:,:,record_index)=pre_solve_position_current;
            trajectory_record(:,:,record_index)=position;
            component_record(record_index)=largest_component;
            neighbor_max_record(record_index)=neighbor_max;
            neighbor_count_record(:,record_index)=neighbor_count;
            time_record(record_index)=k*dt;
        end
        if any(~isfinite(position),'all')||any(~isfinite(u_safe_next))
            error('TAC N=20 (v3) simulation diverged at step %d.',k);
        end
    end
    elapsed=toc(timer);

    nearest_record=nearest_record(:,1:record_index);
    error_record=error_record(:,1:record_index);
    residual_record=residual_record(:,1:record_index);
    control_record=control_record(:,1:record_index);
    computed_control_record=computed_control_record(:,1:record_index);
    applied_control_record=applied_control_record(:,1:record_index);
    pre_solve_position=pre_solve_position(:,:,1:record_index);
    trajectory_record=trajectory_record(:,:,1:record_index);
    component_record=component_record(1:record_index);
    neighbor_max_record=neighbor_max_record(1:record_index);
    neighbor_count_record=neighbor_count_record(:,1:record_index);
    time_record=time_record(1:record_index);
    peak_fraction=mean(component_record>=n_max);   % 达到最大联通规模的时间占比
    result=struct('tag',tag, ...
        'Nc',Nc,'Nc_term',nc_term, ...
        'margin_Nc_lower',nc_term,'margin_Nc_upper',v_check-nc_term, ...
        'N',N,'n',n,'D0',D0,'D',D,'R',R,'v_bar',v_bar,'v_check',v_check, ...
        'alpha',alpha,'dt',dt,'M',M,'Time',Time,'e_design',e_design,'e_returned',e_returned, ...
        'passed_error',e_returned<=e_design,'initial_minimum',initial_minimum, ...
        'minimum_distance',minimum_distance,'safe',minimum_distance>=D0, ...
        'condition_margin',condition_margin,'condition_pass',condition_pass, ...
        'theory_pass',all(condition_pass),'elapsed',elapsed, ...
        'n_max',n_max,'n_max_time',n_max_time,'peak_fraction',peak_fraction, ...
        'component_record',component_record, ...
        'neighbor_max_record',neighbor_max_record,'neighbor_count_record',neighbor_count_record, ...
        'initial_position',initial_position,'target',target,'time_record',time_record, ...
        'pre_solve_position',pre_solve_position,'e_record_time',time_record, ...
        'nearest_record',nearest_record,'error_record',error_record, ...
        'residual_record',residual_record,'residual_max',residual_max, ...
        'computed_control_record',computed_control_record, ...
        'applied_control_record',applied_control_record, ...
        'control_record',control_record,'trajectory_record',trajectory_record);
    fprintf('returned e=%.9f (pass=%d), residual=%.9f, min distance=%.9f (safe=%d)\n', ...
        e_returned,result.passed_error,residual_max,minimum_distance,result.safe);
    fprintf('局部联通子网：n_max=%d (t=%.2f s), 单智能体最大邻居数=%d\n', ...
        n_max,n_max_time,max(neighbor_max_record));
    fprintf('达到 n_max 的时间占比 = %.1f%%\n',peak_fraction*100);
    fprintf('条件(74) 余量：Nc=%d -> min(%.6f, %.6f) = %.6f\n', ...
        Nc,nc_term,v_check-nc_term,condition_margin(1));
    fprintf('elapsed=%.3f s\n',elapsed);

    % 局部联通子网统计图（论文改了 (74) 之后的关键输出）
    if show_plots, component_visibility='on'; else, component_visibility='off'; end
    comp_summary=plot_communication_components(result,true,component_visibility);
    assignin('base','TAC_N20_v3_component_summary',comp_summary);

    if show_plots
        assignin('base','D0',D0); assignin('base','e_design',e_design); assignin('base','v_bar',v_bar);
        plot_dismin(nearest_record,Time/dt*0.1,'agent2nearest');
        plot_dismin(error_record,Time/dt*0.1,'error');
        plot_dismin(control_record,Time/dt*0.1,'uxy');
    end

    %% 轨迹动画与视频导出
    if save_video
        video_file=fullfile(base_folder,'simulation_videos',[tag '_trajectory.mp4']);
    else
        video_file='';
    end
    if save_video||show_plots
        if show_plots, figure_visibility='on'; else, figure_visibility='off'; end
        video_file=animate_agent_trajectory(trajectory_record,N,agent_radius, ...
            wifi_distance,target,'frame_interval',record_stride*dt, ...
            'video_file',video_file,'obstacle_positions',static_obstacle.', ...
            'visible',figure_visibility);
    end
    result.video_file=video_file;
    result.discrete_sampled_safe=result.safe;
    result.error_audit_status=string(result.passed_error);
    if result.passed_error, result.error_audit_status="passed"; else, result.error_audit_status="failed"; end
    result.overall_pass=result.theory_pass&&result.passed_error&&result.safe;
    assignin('base','TAC_N20_v3_result',result);
    fprintf('animation video: %s\n',video_file);
end

function [position,target]=scaled_traffic_N20(D0)
% 十字路口布局：四个方向，每个方向 5 辆车。
% 恢复论文原始十字路口结构：车距 2.5*D0、入场距离
% (12/4.5)*车距、四方向同步、每侧 5 辆车。
%
% 出发点与队形完全保持原样（入场距离、队内车距、车道偏移都不动），
% 只对【目标点】做很小的微调：
%   tgt_offset : 同一队内每辆车沿行进方向偏移 0 / +1.8 / −1.4 / +2.0 / −1.6
%   dir_shift  : 四个方向的目标再整体偏移 0 / +0.5 / +1.0 / +1.5
%   lat_offset : 每辆车横向 ±0.12 以内
% 这样前段（出发→路口交汇）与原来完全一致，n_max 与迭代误差都保持不变；
% 只有后段（减速停车）时刻不同，于是各条曲线不再完全重合。
% 初始最小间距 ≈ 7.4，远大于条件 (79) 要求的 D0+2*sqrt(n)*v_bar*dt = 3.003。
    cars=5;
    spacing=2.5*D0;
    entry=(12/4.5)*spacing;
    lane=(1.7/4.5)*spacing;
    direction_phase=[0 0 0 0];
    entry_factor=[1 1 1 1];                   % 入场距离：与原版一致
    spacing_factor=[1 1 1 1];                 % 队内车距：与原版一致
    lane_factor=[1 1 1 1];                    % 车道偏移：与原版一致
    tgt_offset=[0 1.8 -1.4 2.0 -1.6];         % 每辆车目标点沿行进方向的微调
    lat_offset=[0 0.1 -0.1 0.1 -0.1];         % 一位小数的轻微横向扰动
    dir_shift=0.5;                            % 四个方向目标再整体错开 0/0.5/1.0/1.5
    position=zeros(2,4*cars); target=zeros(2,4*cars);
    for d=1:4
        idx=(d-1)*cars+(1:cars);
        e=entry*entry_factor(d);
        s=spacing*spacing_factor(d);
        L=lane*lane_factor(d);
        base=e+s*(0:cars-1);
        longitudinal=base+direction_phase(d);          % 起点：按方向错峰
        lateral=L+lat_offset;                          % 横向：仅 ±0.12 微调
        oppos=-fliplr(base)-tgt_offset-dir_shift*(d-1) ...
            +direction_phase(d);                   % 目标：镜像并同步错峰
        switch d
            case 1      % x 正向一侧，沿 -x 穿过路口
                position(:,idx)=[ longitudinal; -lateral];
                target(:,idx)  =[ oppos;        -L*ones(1,cars)];
            case 2      % y 正向一侧，沿 -y
                position(:,idx)=[ lateral;       longitudinal];
                target(:,idx)  =[ L*ones(1,cars); oppos];
            case 3      % x 负向一侧，沿 +x
                position(:,idx)=[-longitudinal;  lateral];
                target(:,idx)  =[-oppos;         L*ones(1,cars)];
            case 4      % y 负向一侧，沿 +y
                position(:,idx)=[-lateral;      -longitudinal];
                target(:,idx)  =[-L*ones(1,cars); -oppos];
        end
    end
end

function [nearest,minimum]=nearest_distances(position)
    N=size(position,2);
    dx=position(1,:).'-position(1,:);
    dy=position(2,:).'-position(2,:);
    distances=hypot(dx,dy);
    distances(1:N+1:end)=inf;
    nearest=min(distances,[],2);
    minimum=min(nearest);
end

function minimum=pair_minimum(position)
    [~,minimum]=nearest_distances(position);
end

function u_ideal=exact_reference_qp(position,u_aim,D,R,alpha,v_check,options)
% 集中式 QP 最优解（论文里的 v^ideal），与 ICCA 主程序同名函数一致。
    N=size(position,2);
    A=zeros(N*(N-1)/2,2*N); b=zeros(N*(N-1)/2,1); edge_count=0;
    for first_agent=1:N-1
        for second_agent=first_agent+1:N
            relative_position=position(:,second_agent)-position(:,first_agent);
            distance=norm(relative_position,2);
            if distance<=R
                edge_count=edge_count+1;
                direction=relative_position/max(distance,eps);
                first_columns=2*first_agent-1:2*first_agent;
                second_columns=2*second_agent-1:2*second_agent;
                A(edge_count,first_columns)=direction.';
                A(edge_count,second_columns)=-direction.';
                b(edge_count)=alpha*(distance-D);
            end
        end
    end
    if edge_count==0
        u_ideal=min(max(u_aim,-v_check),v_check);
        return;
    end
    [u_ideal,~,exitflag]=quadprog(2*eye(2*N),-2*u_aim, ...
        A(1:edge_count,:),b(1:edge_count),[],[], ...
        -v_check*ones(2*N,1),v_check*ones(2*N,1),[],options);
    if exitflag<=0||any(~isfinite(u_ideal))
        error('The exact reference QP failed (exitflag=%d).',exitflag);
    end
end
