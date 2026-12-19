robot_calib;
if ~exist('servoDeg','var'), error('Run servo_angles first.'); end

sp = serialport(COMPORT, 115200);
configureTerminator(sp, "LF");
pause(2); flush(sp);              % Arduino resets when the port opens
cleaner = onCleanup(@() clear('sp'));

home = [offs(1:4) servoOpen];     % must equal HOME in the sketch

% 1. smooth move to the first pose
for a = linspace(0,1,150)
    send(sp, (1-a)*home + a*servoDeg(1,:));
    pause(0.02);
end

% 2. run the path in real time
t0 = tic;
for k = 1:size(servoDeg,1)
    send(sp, servoDeg(k,:));
    while toc(t0) < tt(k), end
end

% 3. return to home
for a = linspace(0,1,150)
    send(sp, (1-a)*servoDeg(end,:) + a*home);
    pause(0.02);
end
disp('Done.');