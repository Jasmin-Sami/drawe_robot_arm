% calibration: edit after the single-joint tests
offs = [90 70 90 90 90];          % servo deg at MODEL zero (arm and gripper all straight up)
dirs = [ 1 -1  1 -1  1];          % base, shoulder, forearm, wrist, gripper; -1 if a joint moves the wrong way
homeServo = [90 70 90 0];         % real rest pose (= sim start pose); must match HOME in the sketch
servoClosed = 70;                 % gripper servo angle when closed (measure)
servoOpen   = 110;                % gripper servo angle when open (measure)
COMPORT = "COM7";                 % shown in Arduino IDE > Tools > Port