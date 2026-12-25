robot = importrobot('robot_arm.urdf');
robot.DataFormat = 'column';
showdetails(robot)

K = [eye(4) zeros(4,1);
     0 0 0 0  1;    % left_gear
     0 0 0 0 -1;    % left_jaw
     0 0 0 0  1;    % left_gripper
     0 0 0 0 -1;    % right_gear
     0 0 0 0 -1;    % right_jaw
     0 0 0 0 -1];   % right_gripper

K_ik = [eye(4) zeros(4,6)];   % 4x10: base, link1, link2, link3