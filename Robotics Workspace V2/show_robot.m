function show_robot(robot, q, ax)
% Draws the real 3D parts at joint angles q (radians).
% Needs link0.stl ... link4.stl in the same folder.
if nargin < 3
    figure('Name', '3D robot'); ax = axes;
end
colors = [0.3 0.3 0.3; 0.2 0.4 0.8; 0.9 0.5 0.1; 0.2 0.65 0.3; 0.8 0.2 0.2];
T  = eye(4);      % current pose of the link
T0 = eye(4);      % pose of the same link when upright
hold(ax, 'on');
for k = 0:4
    if k > 0
        A = robot.links(k).A(q(k));  A0 = robot.links(k).A(0);
        T  = T  * A.T;
        T0 = T0 * A0.T;
    end
    M = T / T0;   % moves the part from upright to the new pose
    part = stlread(sprintf('link%d.stl', k));
    V = part.Points * M(1:3,1:3)' + M(1:3,4)';
    patch(ax, 'Faces', part.ConnectivityList, 'Vertices', V, ...
        'FaceColor', colors(k+1,:), 'EdgeColor', 'none');
end
axis(ax, 'equal'); grid(ax, 'on'); view(ax, 35, 20);
camlight(ax, 'headlight'); lighting(ax, 'gouraud');
xlabel(ax, 'X (mm)'); ylabel(ax, 'Y (mm)'); zlabel(ax, 'Z (mm)');
end
