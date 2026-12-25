robot_calib;                                   % offs, dirs, servoClosed, servoOpen

qLog = out.qLog;
q  = squeeze(qLog.Data); if size(q,1)==5, q = q'; end      % N x 5, rad
tt = (0:0.02:qLog.Time(end))';
q  = interp1(qLog.Time, q, tt);                             % uniform 50 Hz

names = {'base','shoulder','forearm','wrist','grip(gear)'};
% joint limits in rad (from the URDF)
lim = [-3.14   3.14;
       -1.5708 1.5708;
       -1.5708 1.5708;
       -1.5708 1.5708;
       -0.212  0.518];

%% ---- convert to servo degrees ----
servoRaw = rad2deg(q).*dirs + offs;                         % joints 1-4
servoRaw(:,5) = interp1([-5 20], [servoClosed servoOpen], ...
                        rad2deg(q(:,5)), 'linear', 'extrap');   % gripper has its own mapping

%% ---- report ----
fprintf('\n%-12s %9s %9s %9s %9s %9s %9s  %s\n', ...
    'joint','min(deg)','max(deg)','lim lo','lim hi','servo lo','servo hi','status');
allOK = true;
for j = 1:5
    lo = min(q(:,j)); hi = max(q(:,j));
    sLo = min(servoRaw(:,j)); sHi = max(servoRaw(:,j));
    jointBad = lo < lim(j,1) || hi > lim(j,2);
    servoBad = sLo < 0 || sHi > 180;
    if jointBad || servoBad, status = 'OUT OF RANGE'; allOK = false; else, status = 'ok'; end
    fprintf('%-12s %9.1f %9.1f %9.1f %9.1f %9.1f %9.1f  %s\n', names{j}, ...
        rad2deg(lo), rad2deg(hi), rad2deg(lim(j,1)), rad2deg(lim(j,2)), sLo, sHi, status);

    if jointBad
        bad = q(:,j) < lim(j,1) | q(:,j) > lim(j,2);
        warning('%s exceeds its joint limit from t = %.2f s to %.2f s (%d samples).', ...
            names{j}, tt(find(bad,1,'first')), tt(find(bad,1,'last')), nnz(bad));
    end
    if servoBad
        bad = servoRaw(:,j) < 0 | servoRaw(:,j) > 180;
        warning('%s needs a servo angle outside 0-180 deg (t = %.2f s to %.2f s). It will be clamped.', ...
            names{j}, tt(find(bad,1,'first')), tt(find(bad,1,'last')));
    end
end
if allOK, disp('All joints are inside their limits.'); end

%% ---- plot the angles with their limits ----
figure;
for j = 1:5
    subplot(5,1,j); plot(tt, rad2deg(q(:,j))); hold on;
    yline(rad2deg(lim(j,1)),'r--'); yline(rad2deg(lim(j,2)),'r--');
    ylabel([names{j} ' (deg)']); grid on;
end
xlabel('time (s)');

%% ---- final servo angles (clamped only after the check) ----
servoDeg = min(max(servoRaw, 0), 180); 
%% ---- display the servo angle matrix ----
T = array2table([tt servoDeg], 'VariableNames', ...
    {'t_s','base','shoulder','forearm','wrist','gripper'});
disp(T(1:10,:));          % first 10 rows in the Command Window
openvar('T');             % full table in a spreadsheet-style viewer