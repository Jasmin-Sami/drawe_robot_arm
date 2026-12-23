robot_calib;
sp = serialport(COMPORT,115200); configureTerminator(sp,"LF"); pause(4); flush(sp);
for k=1:40, send(sp,[90 70 90 0 110]); pause(0.03); end    % model zero pose
input('Arm should be straight up. Press Enter');
for k=1:40, send(sp,[90 70 90 30 110]); pause(0.03); end   % move wrist only
clear sp