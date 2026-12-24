P0 = [-0.1503; 0.01575; 0.283];   % start position
xb = -0.15;                       % x of the bottom of the letters
h = 0.10;  w = 0.060;             % letter height, width (m)
y0 = -w/2;                        % left edge (letters are centred on the paper)
zDraw = 0.088;                    % pen on the paper
zUp   = 0.168;                    % pen raised

% all letters are drawn in the same place, in this order
letters = {traj_M(xb, y0, h, w, zDraw, zUp), ...
           traj_J(xb, y0, h, w, zDraw, zUp), ...
           traj_K(xb, y0, h, w, zDraw, zUp), ...
           traj_O(xb, y0, h, w, zDraw, zUp), ...
           traj_A(xb, y0, h, w, zDraw, zUp)};

% go to the start position before and after every letter
wp = [P0 P0];
for i = 1:numel(letters)
    wp = [wp, letters{i}, P0];
end
wp = [wp, P0];                    % 3 x 45, used by Simulink

% stop if any letter point is outside the A4 sheet (landscape, centre x = -0.20, y = 0)
pts = [letters{:}];
assert(all(abs(pts(1,:) + 0.20) <= 0.210/2) && all(abs(pts(2,:)) <= 0.297/2), ...
       'Drawing goes outside the A4 sheet.');

tp = 0:2:2*(size(wp,2)-1);        % 2 s per segment, 88 s total
stopTime = tp(end)
gDeg = timeseries([20 -5 -5 20]', [0 2 tp(end-1) tp(end)]');

figure; hold on;
rectangle('Position', [-0.297/2, -0.20-0.210/2, 0.297, 0.210]);   % A4 outline
for i = 1:numel(letters)
    plot(letters{i}(2,:), letters{i}(1,:), '-o');
end
axis equal; set(gca,'YDir','reverse');
title('Planned letters'); xlabel('y'); ylabel('x');