% calibration: edit after the single-joint tests
offs = [90 90 90 90 90];          % servo deg at model zero pose (base, shoulder, forearm, wrist, gripper)
dirs = [ 1  1  1  1  1];          % -1 if a joint moves the wrong way
servoClosed = 70;                 % gripper servo angle when closed (measure)
servoOpen   = 110;                % gripper servo angle when open (measure)
COMPORT = "COM3";                 % shown in Arduino IDE > Tools > Port