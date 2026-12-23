function p = traj_J(xb, y0, h, w, zDraw, zUp)
% Letter J: top right > down > round the bottom > left
% The first and last columns are the same spots as their neighbours, with the pen up.
x = xb - h*[   1    1  0.2    0    0  0.3  0.3];    % 0 = bottom of letter, 1 = top
y = y0 + w*[   1    1    1  0.7  0.2    0    0];    % 0 = left edge,        1 = right edge
z = [zUp zDraw zDraw zDraw zDraw zDraw zUp];
p = [x; y; z];
end