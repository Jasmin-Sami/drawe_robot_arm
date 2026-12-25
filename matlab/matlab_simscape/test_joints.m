% Joint direction test. Remove the pen first. Keep a hand on the servo power switch.
clear sp
robot_calib
sp = serialport(COMPORT, 115200);
configureTerminator(sp, "LF");
sp.Timeout = 6;
disp('Connecting...'); pause(4); flush(sp);

home  = [90 70 90 0 110];
poses = [90 100  90  0 110;    % shoulder +30
         90  70 120  0 110;    % forearm  +30
         90  70  90 30 110];   % wrist    +30
expect = ["SHOULDER: the arm should lean AWAY from the drawing side"
          "FOREARM: the forearm should tip TOWARD the drawing side"
          "WRIST: the gripper should RAISE about 30 degrees"];

input('Arm upright, gripper horizontal toward the drawing side? Press Enter. (Ctrl+C to stop)');
for k = 1:3
    fprintf('\n%s\n', expect(k));
    input('Press Enter to move.');
    for i = 1:20, send(sp, poses(k,:)); pause(0.02); end
    input('Check it, then press Enter to go back home.');
    for i = 1:20, send(sp, home); pause(0.02); end
end
clear sp
disp('Test finished.');