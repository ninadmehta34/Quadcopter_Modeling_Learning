%% Constant-speed reference generator
clear; clc;

% Waypoints [x, y, altitude] in metres
W = [  0   0   0;     % start on the ground
    0   0  10;     % climb straight up
    10   0  10;     % ---- square at 10 m ----
    10  10  10;
    0  10  10;
    0   0  10];    % back over the start

% Insert intermediate points along each leg at ~2 m spacing
spacing = 2.0;
Wd = W(1,:);
for k = 1:size(W,1)-1
    L = norm(W(k+1,:) - W(k,:));
    n = max(1, round(L/spacing));
    for j = 1:n
        Wd(end+1,:) = W(k,:) + (j/n)*(W(k+1,:) - W(k,:));
    end
end
W = Wd;

v  = 1.5;    % cruise speed, m/s
dt = 0.01;   % reference sample interval

% Arc length along the polyline
seg = vecnorm(diff(W), 2, 2);   % length of each leg %
% diff: difference between 2 consec rows - get 5x3 as a result
% vecnorm(A,2,2): first p is the norm order - p=2 is Eucledian norm
% second 2 is the dimension to operate along: 1: along columns, 2: across
% rows
% result: 5x1 [10; 10; 10; 10; 10] — each leg of this particular path happens to be 10 m.

s   = [0; cumsum(seg)];         % distance traveled at each waypoint
t   = (s / v)';           % => arrival time at each waypoint => transpose to 1xp

% Minimum-jerk trajectory through the waypoints
%minjerkpolytraj(waypoints,timePoints,numSamples) generates a minimum jerk polynomial trajectory that 
% passes through a set of input waypoints with their corresponding time points. 
% The function returns positions, velocities, accelerations, and jerks at the number of samples that you specified.
numSamples = round(t(end)/dt) + 1;
[q, qd, qdd, ~, ~, ~, tvec] = minjerkpolytraj(W', t, numSamples);
% Its default boundary conditions are zero velocity at the first and last waypoints 
% and unconstrained (NaN) at the intermediate ones, so the optimiser carries speed 
% through the corners rather than stopping. [That's the behaviour you want, and ' ...
% 'it']s also smoother — minimum jerk means continuous acceleration, so the attitude loop never sees a step.

% minpol traj gives one traj and time in columns, your script thinks in
% rows. so convert back.
tq  = tvec(:);
ref = q';

% Pack as [time, value] for From Workspace blocks
X_ref   = [tq, ref(:,1)]; % x value at each tq, likewise for below
Y_ref   = [tq, ref(:,2)];
Alt_ref = [tq, ref(:,3)];
Yaw_ref = [tq, zeros(size(tq))]; % returns a 1 column vector of zeros (MX1) zeros. 
%A yaw command held at 0 rad for the whole flight since no yaw. 

T_end = t(end);

% Sanity check
figure; plot3(ref(:,1), ref(:,2), ref(:,3), 'LineWidth', 1.5); hold on
plot3(W(:,1), W(:,2), W(:,3), 'ro--')
grid on; axis equal
xlabel('X (m)'); ylabel('Y (m)'); zlabel('Altitude (m)')
legend('reference', 'waypoints')