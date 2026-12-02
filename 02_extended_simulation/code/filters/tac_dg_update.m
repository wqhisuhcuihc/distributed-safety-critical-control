function [x,lambda,lambda_self] = tac_dg_update(u_aim,lambda,Fst,Sec,B, ...
    N,G,v_max,lambda_self,denominator,active)
%TAC_DG_UPDATE One paper-consistent dual/primal update.
% Multipliers are updated first; x is reconstructed from the new multipliers.

    X = reshape(u_aim,2,N);
    edge_term = 0.5*[sum(Fst.*lambda,1);sum(Sec.*lambda,1)];
    X = X-edge_term;
    C_box = [1 0;-1 0;0 1;0 -1];
    for i = 1:N
        X(:,i) = X(:,i)-0.5*(C_box.'*lambda_self(:,i));
    end

    dx = X(1,:).' - X(1,:);
    dy = X(2,:).' - X(2,:);
    residual = -Fst.*dx-Sec.*dy-B;
    lambda = max(0,lambda+2*residual./denominator).*active;
    lambda(1:N+1:end) = 0;

    lambda_edge = 0.5*[sum(Fst.*lambda,1);sum(Sec.*lambda,1)];
    box_residual = [ X(1,:)-v_max;
                    -X(1,:)-v_max;
                     X(2,:)-v_max;
                    -X(2,:)-v_max];
    two_over_G2 = 2./(G.^2);
    for i = 1:N
        lambda_self(:,i) = max(0,lambda_self(:,i)+ ...
            two_over_G2(i)*box_residual(:,i));
    end

    X_new = reshape(u_aim,2,N)-lambda_edge;
    for i = 1:N
        X_new(:,i) = X_new(:,i)-0.5*(C_box.'*lambda_self(:,i));
    end
    x = X_new(:);
end
