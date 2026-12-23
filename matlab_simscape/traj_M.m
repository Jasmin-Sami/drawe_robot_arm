function p = traj_M(xb, y0, h, w, zDraw, zUp)
% Letter M: bottom left > top left > middle > top right > bottom right
% The first and last columns are the same spots as their neighbours, with the pen up.
x = xb - h*[   0    0    1  0.5    1    0    0];    % 0 = bottom of letter, 1 = top
y = y0 + w*[   0    0    0  0.5    1    1    1];    % 0 = left edge,        1 = right edge
z = [zUp zDraw zDraw zDraw zDraw zDraw zUp];
p = [x; y; z];
end