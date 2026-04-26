%Probabilistic Road Map
clear all
close all

seed = 5354870
rng(seed)

% Generate some points

nrows = 1300;
ncols = 1300;

obstacle = false(nrows, ncols);

[x, y] = meshgrid (1:ncols, 1:nrows);  %x corresponds to cols and y corresponds to rows

% Generate some obstacles

obstacle (y<50 | y>1250 | x<50 | x>1250) = true;
obstacle (y<650 & y>600 & x<200) = true;
obstacle (y<650 & y>600 & x>1000) = true;
obstacle (y<350 & y>300 & x>1000) = true;
obstacle (y>950 & x>650 & x<700) = true;
obstacle (y>950 & y<1000 & x>400 & x<700) = true;
obstacle (y>200 & y<650 & x>650 & x<700) = true;
obstacle (y<650 & x>500 & x<550) = true;
obstacle (y>600 & y<650 & x>500 & x<700) = true;
obstacle (y<200 & x>350 & x<550) = true;

figure;
imshow(~obstacle);

axis ([0 ncols 0 nrows]);
axis xy;
axis on;

xlabel('x axis');
ylabel('y axis');

title('RRT* Map')
grid on

% create RRT* parameters
Max_Connect_Length = 200;
segments = 150;
Goal_found = false;
rewiring = true;

% RRT Algorithm
Nodes = 1; %Node counter
map = zeros(size(obstacle));
map(obstacle) = 1;  % 1 in map(row,col) means obstacle
tree_connections = []; %tree graph array rep (eah row has 3 items: node_ID, parent_ID and distance to start)

% Locate start node and add it to the tree array
start_node = [1200; 1200];
tree_connections = [sub2ind(size(map), start_node(1), start_node(2)) Inf 0];  %first node is start node, it has no parent and dist to start is 0
map(start_node(2), start_node(1)) = 2;
hold on
plot(start_node(2), start_node(1), 'b^')
hold off

% Locate goal node
Goal_node = [200,200];
hold on
plot(Goal_node(2), Goal_node(1), 'mv')
hold off

while (true)
    % generate a node at a random location in the map
    Node_X = randi(ncols);
    Node_Y = randi(nrows);

    %check if node location is part of an obstacle
    if (map(Node_Y, Node_X) == 1 || map(Node_Y,Node_X) == 2)
        continue
    end

    % connect the new node to the closest node
    neighbour_distances = [];
    for i= 1: numel(tree_connections(:,1))

        [row, col] = ind2sub(size(map), tree_connections(i,1));

        %check if its within range
        if (norm([Node_Y, Node_X]-[row,col]) > Max_Connect_Length)
            continue
        end

        % check if theres an obstacle between them
        if (via_obstacle(map, segments, [Node_Y, Node_X], [row,col]))
            continue
        end

        % add this node as a node to connect
        neighbour_distances = [neighbour_distances; [tree_connections(i, 1), norm([Node_Y,Node_X]-[row,col])]];
    end

    %choose the parent so the distance to the start_node is minimal
    if(size(neighbour_distances>0))
        distances_sorted = sortrows(neighbour_distances,2);

        %add the node to the map and set its parent to the closest node to
        %the start node
        map(Node_Y,Node_X) =2;  %2 means a node exists in that location
        Nodes = Nodes+1;

        %plot the new added node
        hold on
        plot(Node_X,Node_Y, 'r*')
        hold off

        min_dist_to_start = Inf;
        for i = 1 : size(distances_sorted,1)
            %calculate the distance to neighbour i
            [row, col] = ind2sub(size(map), distances_sorted(i,1));
            dist_to_neighbour_i = norm([Node_Y, Node_X] - [row,col]);

            %calculate distance to start
            %get distance of neighbour i to start node
            neighbour_i_index_in_tree_connections = find(tree_connections(:,1)==distances_sorted(i,1));
            neighbour_i_distance_to_start_node = tree_connections(neighbour_i_index_in_tree_connections,3);

            %calculate total distance to start node through neighbour i
            dist_to_start_through_neighbour_i = dist_to_neighbour_i + neighbour_i_distance_to_start_node;

            if (dist_to_start_through_neighbour_i < min_dist_to_start)
                min_dist_to_start = dist_to_start_through_neighbour_i
                neighbour_to_connect = distances_sorted(i, 1);
                row_neighbour = row;
                col_neighbour = col;
                dist_new_node_to_start_node = dist_to_start_through_neighbour_i;
            end
        end

        tree_connections = [tree_connections; [sub2ind(size(map), Node_Y, Node_X) neighbour_to_connect dist_new_node_to_start_node]];

        %plot edge between the new node and its parent
        hold on
        line([Node_X, col_neighbour], [Node_Y, row_neighbour])
        hold off

    else
        continue  %not a valid node to add to the tree as it has no parent (all nodes around are far)
    end

    % Rewiring
    if(rewiring)
        if(size(neighbour_distances > 1))
            new_node_dist_to_start = tree_connections(Nodes,3);
            for i = 1 : size(neighbour_distances,1)

                %get distance of neighbour i to start node
                neighbour_i_index_in_tree_connections = find(tree_connections(:,1)==neighbour_distances(i,1));
                neighbour_i_distance_to_start_node = tree_connections(neighbour_i_index_in_tree_connections,3);

                %calculate te distance to start through new node
                %calculate distance to new node
                [row,col] = ind2sub(size(map), neighbour_distances(i,1));
                dist_to_new_node = norm([Node_Y,Node_X] - [row,col]);
                %calculate the distance to start through new node
                dist_to_start_through_new_node = dist_to_new_node + new_node_dist_to_start;

                if(dist_to_start_through_new_node < neighbour_i_distance_to_start_node)
                    %set new node as a parent to neighbour i
                    %get old parent of neighbour i and overwrite it
                    [row_old_parent, col_old_parent] = ind2sub(size(map), tree_connections(neighbour_i_index_in_tree_connections,2));
                    
                    %get new node id
                    new_node_ID = sub2ind(size(map), Node_Y,Node_X);
                    %set new node as the parent of neighbour i
                    tree_connections(neighbour_i_index_in_tree_connections,2) = new_node_ID;

                    %update distance to start
                    tree_connections(neighbour_i_index_in_tree_connections,3) = dist_to_start_through_new_node;

                    %plot an edge between neighbour i and new node (its new
                    %parent)
                    hold on
                    line([Node_X,col], [Node_Y,row])
                    hold off
                    drawnow;
                    pause(0.05);

                    %remove old edge between neighbour i and its old parent
                    hold on
                    line([col_old_parent, col], [row_old_parent, row], 'Color', 'white')
                    hold off
                    drawnow;
                    pause(0.05);
                end
            end
        end
    end
    %check if we are close to the goal
    if (norm([Node_Y, Node_X]-Goal_node) < Max_Connect_Length ...
        && ~via_obstacle(map,segments,[Node_Y,Node_X], Goal_node))
        Nodes = Nodes+1;

        %add the goal node to the map and set goal node parent to the new
        %node
        %calculate the distance from goal to start
        goal_distance_to_start = norm([Node_Y, Node_X] - Goal_node) + tree_connections(Nodes-1,3);
        % add goal node to the tree
        tree_connections = [tree_connections; ...
            sub2ind(size(map), Goal_node(1), Goal_node(2)), ...
            sub2ind(size(map), Node_Y, Node_X), ...
            goal_distance_to_start];


        map(Goal_node(1),Goal_node(2)) = 2; %2 means node exists at that location

        %plot edge between new node and goal
        hold on
        line([Node_X,Goal_node(2)], [Node_Y,Goal_node(1)])
        hold off
        drawnow;
        pause(0.1);

        Goal_found = true;
    end

    % construct the path to the start node
    if(Goal_found)
        dist_to_start = tree_connections(Nodes,3)
        route = [];
        route = construct_route(map, Nodes, tree_connections)

        %plot the route
        for i = 1: numel(route) - 1
            [node1y, node1x] = ind2sub(size(map), route(i));
            [node2y, node2x] = ind2sub(size(map), route(i+1));
            hold on
            plot(node1x,node1y, 'ro')

            plot(node2x, node2y, 'ro')
            line([node1x,node2x], [node1y,node2y], 'Color', 'green', 'LineWidth',2)
            hold off
        end
    end

    % break if goal found
    if(Goal_found) %Nodes == Max_Nodes
        break
    end
end