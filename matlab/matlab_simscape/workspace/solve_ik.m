function [q, ok] = solve_ik(robot, target)
% target = [x y z] in mm. Tries several starting guesses and
% accepts only an answer inside the joint limits.
guess = deg2rad([0 -30 -45 -30; 0 30 45 30; 45 -45 -45 -20; -45 45 45 20]);
guess(:,1) = atan2(target(2), target(1));
guess = [guess; (rand(40,4) - 0.5) * pi];

T = transl(target(1), target(2), target(3));
lim = robot.qlim;
q = []; ok = false;

for i = 1:size(guess,1)
    s = robot.ikine(T, 'q0', guess(i,:), 'mask', [1 1 1 0 0 0], 'tol', 1e-6);
    if isempty(s), continue; end
    s = atan2(sin(s), cos(s));     % wrap to -180..180 deg
    err = norm(transl(robot.fkine(s)) - target(:)');
    inside = all(s >= lim(:,1)' & s <= lim(:,2)');
    if err < 1 && inside
        q = s; ok = true; return;
    end
end
end
