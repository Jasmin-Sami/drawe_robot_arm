% FK: change the angles, then press Run
Rob = build_robot();
q = deg2rad([60 -20 -40 -30]);   % base, shoulder, elbow, wrist
T = Rob.fkine(q)
show_robot(Rob, q)
