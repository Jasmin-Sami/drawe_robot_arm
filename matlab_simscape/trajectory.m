P0 = [-0.1503; 0.01575; 0.283];   % start position
zm = 0.088;                       % drawing height
xb = -0.15;                       % x of the bottom of the letters
h = 0.10;  w = 0.045;  g = 0.030;  % letter height, width, gap (m)
y0 = -(5*w + 4*g)/2;              % left edge, so the word is centred

% letter shapes: row 1 = height (0 bottom, 1 top), row 2 = width (0 left, 1 right)
sM = [0 1 0.5 1 0;   0 0 0.5 1 1];
sO = [0 1 1   0 0;   0 0 1   1 0];
sJ = [1 0.2 0 0 0.3; 1 1 0.7 0.2 0];
sK = [1 0 0.5 1 0.5 0;   0 0 0 1 0 1];
sA = [0 1 0 0.4 0.4;     0 0.5 1 0.8 0.2];

place = @(s,k) [xb - h*s(1,:); y0 + (k-1)*(w+g) + w*s(2,:); zm*ones(1,size(s,2))];
up = [0; 0; 0.05];                % pen lift after each letter

M = place(sM,1);  O = place(sO,2);  J = place(sJ,3);
ltrK = place(sK,4);  ltrA = place(sA,5);
wp = [P0 P0, M, M(:,end)+up, O, O(:,end)+up, J, J(:,end)+up, ...
      ltrK, ltrK(:,end)+up, ltrA, ltrA(:,end)+up, P0 P0];   % 3 x 35
tp = 0:2:2*(size(wp,2)-1);      % 2 s per segment, 68 s total
stopTime = tp(end)
gDeg = timeseries([20 -5 -5 20]', [0 2 tp(end-1) tp(end)]');

figure; hold on;
plot(M(2,:), M(1,:), '-o');  plot(O(2,:), O(1,:), '-o');  plot(J(2,:), J(1,:), '-o');
plot(ltrK(2,:), ltrK(1,:), '-o');  plot(ltrA(2,:), ltrA(1,:), '-o');
axis equal; set(gca,'YDir','reverse');
title('Planned MOJKA'); xlabel('y'); ylabel('x');