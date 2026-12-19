P0 = [-0.1503; 0.01575; 0.283];
zp = 0.05;
zl = zp + 0.05;

%        start hold |        M (5)                       lift |        O (4) + O1               lift |        J (5)                  lift | end  end-hold
x = [P0(1) P0(1),  -0.19 -0.29 -0.23 -0.29 -0.19, -0.19,  -0.19 -0.24 -0.29 -0.24 -0.19, -0.19,  -0.29 -0.29 -0.21 -0.19 -0.21, -0.21,  P0(1) P0(1)];
y = [P0(2) P0(2),  -0.075 -0.075 -0.055 -0.035 -0.035, -0.035,  0.000 0.020 0.000 -0.020 0.000, 0.000,  0.035 0.075 0.075 0.055 0.035, 0.035,  P0(2) P0(2)];
z = [P0(3) P0(3),   zp zp zp zp zp,  zl,   zp zp zp zp zp,  zl,   zp zp zp zp zp,  zl,  P0(3) P0(3)];
wp = [x; y; z];     % 3 x 22

%      start hold |      M (5)                    lift |     O (4) + O1               lift |       J (5)                  lift | end   end-hold
tp = [0    2,       6.5  10.5 12.5 14.5 16.5,    18.0,   20.0 22.0 24.0 26.0 28.0,    29.5,   31.5 33.5 36.0 38.0 40.0,     41.5,  46.5  48.5];
stopTime = tp(end)    % 48.5

% gripper: 20 deg -> -5 deg during the first hold, stays closed, opens to 20 deg during the final hold
gDeg = timeseries([20 -5 -5 20]', [0 2 tp(end-1) tp(end)]');