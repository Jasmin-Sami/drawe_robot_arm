function p = traj_A(xb, y0, h, w, zDraw, zUp)
% Letter A: bottom left > top > bottom right > crossbar > down to bottom left
% The first and last columns are the same spots as their neighbours, with the pen up.
x = xb - h*[   0    0    1    0  0.4  0.4    0    0];    % 0 = bottom of letter, 1 = top
y = y0 + w*[   0    0  0.5    1  0.8  0.2    0    0];    % 0 = left edge,        1 = right edge
z = [zUp zDraw zDraw zDraw zDraw zDraw zDraw zUp];
p = [x; y; z];
end