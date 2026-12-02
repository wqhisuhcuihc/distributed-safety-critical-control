function [u_safe,error_vector] = distributed_safety_filter( ...
    pos_all,u_aim,radius_agent,safe_distance,wifi_distance, ...
    static_obstacle,obstacle_radius,alpha,M,v_breve)
%DISTRIBUTED_SAFETY_FILTER Paper-consistent TAC filter.
% Neighbor graph: ||p_i-p_j|| <= R, where R = 2*radius_agent+wifi_distance.
% Exactly M dual/primal updates are executed.

    N = size(pos_all,2);
    O_num = size(static_obstacle,2);
    R = 2*radius_agent + wifi_distance;
    tol = 1e-12;

    dmat = zeros(N,N);
    for i = 1:N
        dmat(i,:) = vecnorm(pos_all-pos_all(:,i),2,1);
    end
    dmat(1:N+1:end) = inf;
    neighbor = dmat <= R + tol;

    edge_pairs = [];
    edge_i = zeros(0,1);
    edge_j = zeros(0,1);
    A_edge = zeros(2,0);
    h_edge = zeros(0,1);
    G2 = zeros(1,N);

    box_A = [1 0;-1 0;0 1;0 -1];
    for i = 1:N
        active = find(neighbor(i,:));
        dirs = zeros(2,numel(active));
        for r = 1:numel(active)
            j = active(r);
            if dmat(i,j) <= tol
                error('Coincident agents have undefined constraint direction.');
            end
            dirs(:,r) = (pos_all(:,j)-pos_all(:,i))/dmat(i,j);
        end
        C_aug = [dirs, box_A.'];
        singular_values = svd(C_aug,0);
        G2(i) = max(singular_values)^2;
        if G2(i) <= tol
            error('G2 must be positive for agent %d.',i);
        end
    end

    for i = 1:N-1
        for j = i+1:N
            if ~neighbor(i,j), continue; end
            d = dmat(i,j);
            a = (pos_all(:,j)-pos_all(:,i))/d;
            edge_i(end+1,1) = i; %#ok<AGROW>
            edge_j(end+1,1) = j; %#ok<AGROW>
            A_edge(:,end+1) = a; %#ok<AGROW>
            h_edge(end+1,1) = alpha*(d-(2*radius_agent+safe_distance)); %#ok<AGROW>
        end
    end

    lambda_edge = zeros(size(h_edge));
    lambda_box = zeros(4,N);
    X = reshape(u_aim,2,N);

    local_obstacle = zeros(2,O_num,N);
    local_b = zeros(O_num,N);
    if O_num ~= 0
        for i = 1:N
            local_obstacle(:,:,i) = static_obstacle-pos_all(:,i);
            local_b(:,i) = vecnorm(local_obstacle(:,:,i),2,1);
        end
    end

    for iter = 1:M
        [x,lambda_edge,lambda_box] = DG_lamda( ...
            u_aim,lambda_edge,lambda_box,edge_i,edge_j,A_edge,h_edge, ...
            G2,v_breve);

        if O_num ~= 0
            X = reshape(x,2,N);
            for i = 1:N
                for j = 1:O_num
                    if local_b(j,i) <= tol
                        error('Coincident static obstacle has undefined direction.');
                    end
                    real_A = local_obstacle(:,j,i)/local_b(j,i);
                    real_b = local_b(j,i)-obstacle_radius(j);
                    touying = 0.2*dot(real_A,X(:,i));
                    if ~(real_b >= 0 && real_b >= touying)
                        X(:,i) = X(:,i)-5*(touying-real_b)*real_A;
                    end
                end
            end
            x = X(:);
        end
    end

    u_safe = x;
    error_vector = zeros(2*N,1);
end