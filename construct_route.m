function route = construct_route(map, Nodes, tree_connections)
% construct_route reconstructs the path from goal to start
% tree_connections: [nodeID, parentID, cost_to_start]

    route = [];

    % start from last node (goal node)
    current = tree_connections(Nodes, 1);

    while true
        route = [route; current];

        % get parent of current node
        idx = find(tree_connections(:,1) == current);

        parent = tree_connections(idx, 2);

        % If we reach parent = Inf, this is the start node → stop
        if isinf(parent)
            break;
        end

        current = parent;
    end

    % reverse route: start → goal
    route = flipud(route);
end