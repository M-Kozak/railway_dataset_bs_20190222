%  =========================================================================
%  Called at the start of fallbackExperiment.m and spoofExperiment.m.
%
%  WHAT IT DOES
%    1. Finds the dataset folders and loads GPS, IMU, reference (truth),
%       odometer and track map using the dataset's own loaders.
%    2. Runs the dataset's EKF once on the clean GPS + IMU data.
%    3. Converts everything to UTM metres and packs it into one struct, D,
%       which fallbackRun.m uses.
%    4. Builds a signed odometer speed (forward / backward).
%    5. Turns the track map into straight line segments for map matching.
%



%% 1) DEFAULTS (if the calling script didn't set them) ______________________

if ~exist('session', 'var'), session = 1; end     % dataset recording session
if ~exist('Ts', 'var'), Ts = 0.1; end            % EKF time step (s)


%% 2) FIND THE DATASET FOLDERS (same path setup as the dataset's scripts) ___
%  Walk up the folders until setDatasetPaths is found, then run it so MATLAB
%  can find the data and the dataset's functions.

saved_pwd = pwd;
pwd_parts = strfind(pwd, filesep);
if ~exist('dataset_paths_set', 'var') || (dataset_paths_set == false)
    dataset_paths_set = false;
    for i = 1:length(pwd_parts)
        if exist('setDatasetPaths', 'file')
            setDatasetPaths();
            dataset_paths_set = true;
            break;
        elseif exist('_fcns', 'dir')
            cd('_fcns');
        else
            cd('..')
        end
    end
    cd(saved_pwd);
end
if ~dataset_paths_set
    error('Couldn''t add dataset folders to path!')
end


%% 3) LOAD THE DATA (dataset loaders) _______________________________________

loadFilenamePatterns
importProcessedData
importReferenceData
importMapData

gnss   = eval(gnss_javad_processed_data_root_string);           % Javad GPS
imu    = eval(imu_xsens_processed_data_root_string);            % Xsens IMU
ref    = eval(ref_inatm200stn_reference_data_root_string);      % iNat reference (truth)
odoAll = eval(speedDist_odometer_processed_data_root_string);   % odometer


%% 4) RUN THE NORMAL (CLEAN) EKF: GPS + IMU _________________________________
%  This is the "normal" train position. Outages start from it, and its
%  innovations are used to calibrate the spoofing detector.

fprintf('Running the clean EKF (GPS + IMU)...\n');
[x_c, ~, nu_c, S_c, zone_c] = runEkfFusion(gnss, imu, session, Ts, []);
X     = x_c{session}.Data;        % EKF states [x y d v a heading turnrate]
tX    = x_c{session}.Time;        % EKF times (s)
zone0 = zone_c{session}.Data(1);  % UTM zone, so all positions use the same grid


%% 5) GPS, TRUTH AND IMU INTO D _____________________________________________

% --- GPS: drop rows without a fix, convert lat/lon to UTM metres ---
g   = gnss{session};
gOk = g(~isnan(g.Latitude_deg) & ~isnan(g.Longitude_deg), :);
[D.gx, D.gy] = ll2utm(gOk.Latitude_deg, gOk.Longitude_deg, 'wgs84', zone0);
D.tg = seconds(gOk.Time);

% --- Truth (reference): same, plus a fix for swapped columns ---
r = ref{session};
r = r(~isnan(r.Latitude_deg) & ~isnan(r.Longitude_deg), :);
% The reference file stores latitude and longitude in swapped columns.
% Test: if the reference "latitude" is closer to the GPS latitude than the
% reference "longitude" is, the columns are fine; otherwise swap them.
% (Comparing reference longitude to GPS latitude here is intentional.)
if abs(median(r.Latitude_deg) - median(gOk.Latitude_deg)) > ...
   abs(median(r.Longitude_deg) - median(gOk.Latitude_deg))
    tmp = r.Latitude_deg;
    r.Latitude_deg = r.Longitude_deg;
    r.Longitude_deg = tmp;
end
[D.rx, D.ry] = ll2utm(r.Latitude_deg, r.Longitude_deg, 'wgs84', zone0);
D.tr = seconds(r.Time);

% --- IMU: forward acceleration and turn rate (converted to rad/s) ---
m  = imu{session};
ok = ~isnan(m.AccX_mss) & ~isnan(m.TurnRateZ_degs);
D.ti  = seconds(m.Time(ok));
D.acc = m.AccX_mss(ok);
D.w   = m.TurnRateZ_degs(ok) * pi/180;
D.M   = blkdiag((0.005*9.81)^2, (0.05*pi/180)^2);   % IMU noise, same as runEkfFusion


%% 6) ODOMETER: SIGNED SPEED (+ forward / - backward) _______________________
%  The odometer gives speed (always positive) and a separate driving
%  direction flag. The train goes back and forth, so combine them into a
%  signed speed, then line it up with the IMU sample times.

o    = odoAll{session};
to   = seconds(o.Time);
spd  = abs(o.VelocityGround_ms);           % speed (m/s)
dirv = double(o.DirectionVehicle);         % direction flag (+/-, 0 or NaN = unknown)

% Drop rows with no speed reading
okO  = ~isnan(spd);
to   = to(okO); spd = spd(okO); dirv = dirv(okO);
dirv(isnan(dirv)) = 0;

% Where the direction is unknown, keep the last known direction
last = 0;
for k = 1:numel(dirv)
    if dirv(k) ~= 0
        last = dirv(k);
    else
        dirv(k) = last;
    end
end

% Before the first known direction: use that first direction
% (or assume forward if there is no direction information at all)
fk = find(dirv ~= 0, 1);
if isempty(fk)
    dirv(:) = 1;
    fprintf('Note: odometer has no direction information; speed treated as forward.\n');
else
    dirv(1:fk-1) = dirv(fk);
end

vsig = spd .* sign(dirv);                  % signed speed

% Make "forward" mean the same thing as in the EKF: if the odometer mostly
% disagrees with the EKF's speed sign while moving, flip it
vE = interp1(tX, X(:,4), to);              % EKF speed at the odometer times
mv = ~isnan(vE) & abs(vE) > 0.5;           % only while moving (> 0.5 m/s)
if sum(vsig(mv) .* vE(mv)) < 0
    vsig = -vsig;
end

% Sanity check printout: direction agreement and speed ratio vs. the EKF
fprintf('Odometer direction agrees with the EKF %.0f%% of the time while moving; speed ratio odometer/EKF = %.3f\n', ...
        100 * mean(sign(vsig(mv)) == sign(vE(mv))), median(abs(vsig(mv)) ./ abs(vE(mv))));

% Odometer speed at every IMU sample time (0 outside the odometer's time range)
D.vi = interp1(to, vsig, D.ti, 'linear', 0);


%% 7) TRACK MAP: STRAIGHT LINE SEGMENTS IN UTM ______________________________
%  The map is a list of points along each track. Consecutive points become
%  segments A -> B, which fallbackRun's map matching snaps onto.

D.segA = zeros(0,2);
D.segB = zeros(0,2);

if exist('map_xy_track_map', 'var') && ~isempty(map_xy_track_map)
    tm = map_xy_track_map;
    tracks = unique(tm.track_num);

    for k = 1:numel(tracks)
        % Points of this track (need at least 2 to make a segment)
        sel = tm.track_num == tracks(k) & ~isnan(tm.lat) & ~isnan(tm.lon);
        if sum(sel) < 2, continue; end
        [mx, my] = ll2utm(tm.lat(sel), tm.lon(sel), 'wgs84', zone0);
        D.segA = [D.segA; mx(1:end-1) my(1:end-1)];   % segment start points
        D.segB = [D.segB; mx(2:end)   my(2:end)];     % segment end points
    end

    % Sanity check: how far is the TRUE path from the mapped track?
    % (every 500th reference point; same nearest-point math as snapToTrack)
    idx  = 1:500:numel(D.rx);
    dmap = zeros(numel(idx),1);
    for k = 1:numel(idx)
        [qx, qy] = deal(D.rx(idx(k)), D.ry(idx(k)));
        dd = D.segB - D.segA;
        L2 = max(sum(dd.^2,2), 1e-9);
        u  = min(max(((qx - D.segA(:,1)).*dd(:,1) + (qy - D.segA(:,2)).*dd(:,2)) ./ L2, 0), 1);
        dmap(k) = sqrt(min((D.segA(:,1) + u.*dd(:,1) - qx).^2 + (D.segA(:,2) + u.*dd(:,2) - qy).^2));
    end
    fprintf('Track map: %i tracks, %i segments; median distance of the true path from the map: %.2f m\n', ...
            numel(tracks), size(D.segA,1), median(dmap));
    if median(dmap) > 10
        fprintf('Warning: the track map does not line up with the true path; map matching may be wrong.\n');
    end
else
    fprintf('Warning: no track map loaded; ''odomap'' will behave like ''odo''.\n');
end
