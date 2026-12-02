function [x,lambda_edge,lambda_box] = DG_lamda( ...
    u_aim,lambda_edge,lambda_box,edge_i,edge_j,A_edge,h_edge,G2,v_breve)
%DG_LAMDA One paper-consistent dual/primal update.
% For A_e.^T (u_i-u_j) <= h_e, the dual update is
%   lambda_e <- max(0,lambda_e + 2*r_e/(G2_i+G2_j)).
% The primal is reconstructed after all multipliers have been updated.

    N = numel(G2);
    X = reshape(u_aim,2,N);
    E = numel(h_edge);
    C_box = [1 0;-1 0;0 1;0 -1];
    for e = 1:E
        i = edge_i(e);
        j = edge_j(e);
        term = 0.5*A_edge(:,e)*lambda_edge(e);
        X(:,i) = X(:,i)-term;
        X(:,j) = X(:,j)+term;
    end
    for i = 1:N
        X(:,i) = X(:,i)-0.5*(C_box.'*lambda_box(:,i));
    end

    for e = 1:E
        i = edge_i(e);
        j = edge_j(e);
        r = A_edge(:,e).'*(X(:,i)-X(:,j))-h_edge(e);
        denom = max(G2(i)+G2(j),eps);
        lambda_edge(e) = max(0,lambda_edge(e)+2*r/denom);
    end

    box_residual = [ X(1,:)-v_breve;
                    -X(1,:)-v_breve;
                     X(2,:)-v_breve;
                    -X(2,:)-v_breve];
    for i = 1:N
        lambda_box(:,i) = max(0,lambda_box(:,i) + ...
            (2/G2(i))*box_residual(:,i));
    end

    X_new = reshape(u_aim,2,N);
    for e = 1:E
        i = edge_i(e);
        j = edge_j(e);
        term = 0.5*A_edge(:,e)*lambda_edge(e);
        X_new(:,i) = X_new(:,i)-term;
        X_new(:,j) = X_new(:,j)+term;
    end
    for i = 1:N
        X_new(:,i) = X_new(:,i)-0.5*(C_box.'*lambda_box(:,i));
    end
    x = X_new(:);
end
