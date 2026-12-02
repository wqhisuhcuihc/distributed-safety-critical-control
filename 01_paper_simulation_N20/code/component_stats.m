function [largest,neighbor_max,neighbor_count,component_sizes] = component_stats(position,R)
% 统计通信图（距离 <= R 即认为连通）里的局部联通子网：
%   largest          最大联通子网的智能体数量（含孤立个体，孤立时返回 1）
%   neighbor_max     单个智能体的最大邻居数
%   neighbor_count   N×1，每个智能体的邻居数
%   component_sizes  各联通子网的规模（降序）
%
% 用布尔可达性闭包算联通分量：对 20×20 的小图只需 O(log N) 次矩阵乘法，
% 比逐对并查集快很多，可以每个仿真步都算一次。

    N=size(position,2);
    dx=position(1,:).'-position(1,:);
    dy=position(2,:).'-position(2,:);
    adjacent=(dx.^2+dy.^2)<=R^2;
    adjacent(1:N+1:end)=false;

    if nargout>2
        neighbor_count=sum(adjacent,2);
    end
    if nargout>1
        neighbor_max=max(neighbor_count);
    end
    if ~any(adjacent(:))
        largest=1;
        component_sizes=ones(N,1);
        return;
    end

    reach=adjacent|eye(N);
    while true
        next=(reach*reach)>0;
        if isequal(next,reach)
            break;
        end
        reach=next;
    end
    [~,first_rows]=unique(reach,'rows');
    component_sizes=sum(reach(first_rows,:),2);
    component_sizes=sort(component_sizes,'descend');
    largest=max(component_sizes);
end
