function [tau, errTrue, errGps, path] = fallbackRun(mode, s0, t0, max_s, step_s, D, stop_m, min_s)
%% =========================================================================
%  fallbackRun.m  -  Simulate ONE GPS outage with ONE backup method
%  =========================================================================
%  Starting from the last good EKF position, GPS is "switched off" and the
%  train's position is estimated using only the onboard sensors. Every
%  step_s seconds the estimate is compared with the true position.
%
%  Called by fallbackExperiment.m (once per outage per method) and by
%  spoofExperiment.m (once, after the spoofing alarm).
%
%  INPUTS
%    mode   : which backup method to use
%               'imu'    - IMU only: acceleration + turn rate (via imuPropagate)
%               'odo'    - odometer speed + gyro turn rate (no accelerometer)
%               'odomap' - like 'odo', then snapped to the nearest track
%                          on the track map every step (map matching)
%    s0     : EKF state when GPS was lost, 7x1 [x y d v a heading turnrate]
%             (x, y in UTM metres; heading in rad, clockwise from North)
%    t0     : time when GPS was lost (s)
%    max_s  : longest outage to simulate (s)
%    step_s : how often to measure the error (s), 1 in the experiments
%    D      : data struct built by rdLoad.m
%               ti, acc, w, M  IMU times, forward acceleration, turn rate (rad/s), IMU noise
%               vi             signed odometer speed at the IMU times (m/s)
%               segA, segB     track-map segments: start and end points (K x 2, UTM)
%               tr, rx, ry     true position (iNat reference): times, x, y
%               tg, gx, gy     Javad GPS: times, x, y
%    stop_m, min_s : optional early stop once the error passes stop_m,
%                    but not before min_s seconds (default: never stop early)
%
%  OUTPUTS
%    tau     : seconds since GPS was lost, one value per step
%    errTrue : distance from the TRUE position (m)
%    errGps  : distance from the recorded GPS position (m); NaN = no GPS fix
%    path    : estimated [x y] position at each step
%  =========================================================================


%% 1) DEFAULTS AND EMPTY RESULT ARRAYS _____________________________________

if nargin < 7 || isempty(stop_m), stop_m = inf; end   % no early stop by default
if nargin < 8 || isempty(min_s),  min_s = 0;    end

n = floor(max_s / step_s);                 % maximum number of steps
tau     = nan(n,1);                        % filled in as we go;
errTrue = nan(n,1);                        % unused rows are cut off at the end
errGps  = nan(n,1);
path    = nan(n,2);

ti = D.ti;                                 % IMU sample times
j  = find(ti > t0, 1);                     % index of the first IMU sample after t0

% No IMU data after t0 -> nothing to simulate, return empty results
if isempty(j)
    tau = tau(1:0); errTrue = errTrue(1:0); errGps = errGps(1:0); path = path(1:0,:);
    return
end


%% 2) STARTING POINT = LAST GOOD EKF STATE _________________________________

s    = s0(:);           % full EKF state (used by the IMU-only method)
tcur = t0;              % time the current estimate refers to
x    = s(1);            % east position (m)
y    = s(2);            % north position (m)
th   = s(6);            % heading (rad, clockwise from North)
k    = 0;               % number of steps completed


%% 3) STEP FORWARD IN TIME WITHOUT GPS _____________________________________

for kk = 1:n
    t = t0 + kk * step_s;                  % time of this measurement step

    % Stop if we run past the end of the IMU data or the true-position data
    if t > ti(end) || t > D.tr(end), break; end

    switch mode

        % ---------------------------------------------------------------
        % IMU ONLY: use the EKF's own motion model with IMU data only
        % ---------------------------------------------------------------
        case 'imu'
            [s, j] = imuPropagate(s, tcur, t, ti, D.acc, D.w, j, D.M);
            x = s(1);
            y = s(2);

        % ---------------------------------------------------------------
        % ODOMETER + GYRO ('odo' and 'odomap')
        %   distance  = wheel speed x time
        %   direction = previous heading + gyro turn rate x time
        % ---------------------------------------------------------------
        otherwise
            % Move forward one IMU sample at a time up to time t
            while j <= numel(ti) && ti(j) <= t
                dt = ti(j) - tcur;             % time since the last update
                if dt > 0
                    v  = D.vi(j);              % odometer speed (m/s)
                    th = th + D.w(j) * dt;     % update heading with the gyro
                    x  = x + v * sin(th) * dt; % east  (sin because heading is from North)
                    y  = y + v * cos(th) * dt; % north
                    tcur = ti(j);
                end
                j = j + 1;
            end

            % Last small piece from the last IMU sample up to exactly t
            % (without this, a slice of motion would be skipped every step)
            dt = t - tcur;
            if dt > 0
                jj = min(max(j-1, 1), numel(ti));   % most recent IMU sample
                v  = D.vi(jj);
                th = th + D.w(jj) * dt;
                x  = x + v * sin(th) * dt;
                y  = y + v * cos(th) * dt;
            end

            % ODOMETER + GYRO + TRACK MAP: snap the position onto the rails
            if strcmp(mode, 'odomap') && ~isempty(D.segA)
                [x, y, thTrack] = snapToTrack(x, y, D.segA, D.segB);

                % The track's angle could point either way along the rails.
                % Pick the direction closest to where the train was heading,
                % so the train never suddenly turns around.
                d1 = abs(angle(exp(1i * (thTrack - th))));        % gap to track direction
                d2 = abs(angle(exp(1i * (thTrack + pi - th))));   % gap to the opposite one
                if d1 <= d2
                    th = thTrack;
                else
                    th = thTrack + pi;
                end
            end
    end

    % ---- Record this step ----
    tcur = t;
    k    = kk;
    tau(k)    = kk * step_s;               % seconds since GPS was lost
    path(k,:) = [x y];

    % Error vs. the TRUE position (reference interpolated to time t)
    errTrue(k) = hypot(x - interp1(D.tr, D.rx, t), y - interp1(D.tr, D.ry, t));

    % Error vs. the recorded GPS, only if there is a GPS fix within 0.5 s
    if min(abs(D.tg - t)) <= 0.5
        errGps(k) = hypot(x - interp1(D.tg, D.gx, t), y - interp1(D.tg, D.gy, t));
    end

    % Optional early stop: error is past stop_m (vs. truth and vs. GPS)
    if tau(k) >= min_s && errTrue(k) > stop_m && (isnan(errGps(k)) || errGps(k) > stop_m)
        break
    end
end


%% 4) KEEP ONLY THE STEPS THAT WERE ACTUALLY SIMULATED _____________________

tau     = tau(1:k);
errTrue = errTrue(1:k);
errGps  = errGps(1:k);
path    = path(1:k,:);
end


%% =========================================================================
%  snapToTrack  -  Map matching: move a point onto the nearest track
%  =========================================================================
%  The track map is a list of straight line segments from A to B.
%  For every segment, find the closest point on it to (x, y); then keep the
%  closest of all. Also return the direction of that segment.
%
%  OUTPUTS
%    px, py : the snapped position on the track (UTM metres)
%    th     : the track's heading there (rad, clockwise from North)
%  =========================================================================
function [px, py, th] = snapToTrack(x, y, A, B)

d  = B - A;                                % direction vector of each segment
L2 = max(sum(d.^2, 2), 1e-9);              % squared segment length (avoid dividing by 0)

% How far along each segment the closest point is (0 = at A, 1 = at B)
u = ((x - A(:,1)) .* d(:,1) + (y - A(:,2)) .* d(:,2)) ./ L2;
u = min(max(u, 0), 1);                     % stay within the segment's ends

% Closest point on each segment
qx = A(:,1) + u .* d(:,1);
qy = A(:,2) + u .* d(:,2);

% Pick the segment whose closest point is nearest to (x, y)
[~, i] = min((qx - x).^2 + (qy - y).^2);
px = qx(i);
py = qy(i);

% Heading of that segment (atan2(east, north) = clockwise from North)
th = atan2(d(i,1), d(i,2));
end
