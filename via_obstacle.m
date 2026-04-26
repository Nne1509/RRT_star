function blocked = via_obstacle(map, segments, p1, p2)
% via_obstacle checks if a straight-line path intersects an obstacle.
% map is a matrix with 1 = obstacle, 0 = free, 2 = tree node
% p1 = [y1, x1], p2 = [y2, x2]

    blocked = false;

    % create segment interpolation
    x_values = linspace(p1(2), p2(2), segments);
    y_values = linspace(p1(1), p2(1), segments);

    for k = 1 : segments
        row = round(y_values(k));
        col = round(x_values(k));

        % check map bounds
        if row < 1 || row > size(map,1) || col < 1 || col > size(map,2)
            blocked = true;
            return
        end

        % check if collision
        if map(row, col) == 1
            blocked = true;
            return
        end
    end
end