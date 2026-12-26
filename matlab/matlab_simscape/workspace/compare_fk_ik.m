% FK vs IK on the same point, side by side
clear; clc; close all;
Rob = build_robot();

% 1) FK: same angles as my_fk.m
qFK = deg2rad([60 -20 -40 -30]);
P = transl(Rob.fkine(qFK));
P = P(:)';

% 2) IK: like my_ik.m, on the point FK gave
[qIK, ok] = solve_ik(Rob, P);
if ~ok, error('IK found no solution. Run again.'); end
Pcheck = transl(Rob.fkine(qIK));

figure('Color', 'w', 'Position', [100 100 1200 600]);
Q = [qFK; qIK];
titles = {'Forward kinematics: angles \rightarrow point', ...
          'Inverse kinematics: point \rightarrow angles'};
for i = 1:2
    ax = subplot(1,2,i);
    show_robot(Rob, Q(i,:), ax);
    plot3(ax, P(1), P(2), P(3), 'kp', 'MarkerSize', 18, 'MarkerFaceColor', 'y');
    xlim(ax, [-80 240]); ylim(ax, [-80 320]); zlim(ax, [0 320]);
    title(ax, {titles{i}, sprintf('Angles: %.0f, %.0f, %.0f, %.0f deg', rad2deg(Q(i,:)))});
end
sgtitle(sprintf('Same point: X = %.0f, Y = %.0f, Z = %.0f mm', P));

fprintf('Distance between the two tip positions: %.3f mm\n', norm(Pcheck(:)' - P));
exportgraphics(gcf, 'fk_ik_comparison.png', 'Resolution', 200);
