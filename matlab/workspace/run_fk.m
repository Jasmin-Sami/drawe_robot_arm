% Forward kinematics: joint angles -> tip position
clear; clc; close all;
robot = build_robot();

q_deg = [30 -30 -45 -30];          % change these (base +-180, others +-90)
q = deg2rad(q_deg);

T = robot.fkine(q);
p = transl(T);

disp('Transformation matrix:'); disp(T);
fprintf('Tip position: X = %.1f, Y = %.1f, Z = %.1f mm\n', p);

show_robot(robot, q);