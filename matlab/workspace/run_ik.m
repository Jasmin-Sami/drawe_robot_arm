% Inverse kinematics: tip position -> joint angles
clear; clc; close all;
robot = build_robot();

target = [200 100 150];            % [x y z] in mm, change this

[q, ok] = solve_ik(robot, target);
if ~ok
    error('No solution found. Pick a point inside the workspace.');
end

fprintf('Joint angles (deg): %.1f  %.1f  %.1f  %.1f\n', rad2deg(q));
p = transl(robot.fkine(q));
fprintf('Check with FK: %.1f  %.1f  %.1f mm\n', p);

show_robot(robot, q);