function robot = build_robot()
% 4-DOF arm: base yaw + 3 pitch joints. Units: mm, rad.
% q = [0 0 0 0] is the arm pointing straight up.
d1 = 83.5;    % base bottom -> shoulder axis
a2 = 100;     % shoulder -> elbow
a3 = 99.5;    % elbow -> wrist
a4 = 191;     % wrist -> gripper tip

base = deg2rad([-180 180]);   % base: 360 servo
lim  = deg2rad([-90 90]);     % other joints: 180 deg servos

L(1) = Link('revolute', 'd', d1, 'a', 0,  'alpha', pi/2, 'qlim', base);
L(2) = Link('revolute', 'd', 0,  'a', a2, 'alpha', 0, 'offset', pi/2, 'qlim', lim);
L(3) = Link('revolute', 'd', 0,  'a', a3, 'alpha', 0, 'qlim', lim);
L(4) = Link('revolute', 'd', 0,  'a', a4, 'alpha', 0, 'qlim', lim);

robot = SerialLink(L, 'name', 'Arm4DOF');
end