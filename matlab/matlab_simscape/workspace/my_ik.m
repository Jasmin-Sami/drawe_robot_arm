% IK: change the point, then press Run
Rob = build_robot();
q = solve_ik(Rob, [200 100 150]);  % [x y z] in mm
angles = rad2deg(q)
T = Rob.fkine(q)
show_robot(Rob, q)
