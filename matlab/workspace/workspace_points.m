clear; clc; close all;
robot = build_robot();

N = 30000;
qlim = robot.qlim;
Q = qlim(:,1)' + rand(N, robot.n) .* (qlim(:,2) - qlim(:,1))';

P = zeros(N, 3);
for i = 1:N
    P(i,:) = transl(robot.fkine(Q(i,:)));
end

r = hypot(P(:,1), P(:,2));                     % distance from base axis
keep = P(:,3) >= 0 & ~(r < 65 & P(:,3) < 100); % not under table or inside base
P = P(keep,:);  r = r(keep);

figure('Name', 'Workspace', 'Position', [100 100 1200 550]);

ax1 = subplot(1,2,1); hold(ax1, 'on');
axis(ax1, 'equal'); grid(ax1, 'on'); view(ax1, 35, 20);
xlabel(ax1, 'X (mm)'); ylabel(ax1, 'Y (mm)'); zlabel(ax1, 'Z (mm)');
scatter3(ax1, P(:,1), P(:,2), P(:,3), 2, P(:,3), 'filled', 'MarkerFaceAlpha', 0.5);
colorbar(ax1); title(ax1, '3D workspace');

ax2 = subplot(1,2,2);
scatter(ax2, r, P(:,3), 2, P(:,3), 'filled');
axis(ax2, 'equal'); grid(ax2, 'on');
xlabel(ax2, 'Distance from base axis (mm)'); ylabel(ax2, 'Z (mm)');
title(ax2, 'Side profile');

fprintf('Max reach from base axis: %.1f mm\n', max(r));
fprintf('Max height: %.1f mm\n', max(P(:,3)));
