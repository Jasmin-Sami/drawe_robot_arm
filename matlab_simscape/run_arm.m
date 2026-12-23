robot_calib;
if ~exist('servoDeg','var'), error('Run servo_angles first.'); end

sp = serialport(COMPORT, 115200);
configureTerminator(sp, "LF");
sp.Timeout = 6;
cleaner = onCleanup(@() clear('sp'));

% wait for the Arduino to finish setup() (it resets when the port opens)
while true
    r = readline(sp);
    if isempty(r) || ismissing(r)
        error('Arduino never sent READY. Check the sketch, power and I2C wiring.');
    end
    r = strtrim(r); disp(r);
    if r == "READY", break; end
end
flush(sp);

home = [homeServo servoOpen];     % must equal HOME in the sketch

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