%% =========================================================================
%  gpsVsImu.m  -  Baseline + Experiment 1: GPS vs. IMU
%  =========================================================================
%  QUESTION: With normal (clean) GPS, how well do GPS and the IMU agree,
%            and how fast does the IMU drift when it is never corrected?
%
%  Every 5 seconds of the recorded run, this script compares five positions:
%    GPS        - Javad GPS position
%    IMU (1 s)  - IMU prediction: start from the EKF position 1 s earlier and
%                 move forward using ONLY the Xsens IMU. This is what the EKF
%                 compares the GPS against every step.
%    IMU only   - IMU dead reckoning from the very start, NEVER corrected by
%                 GPS (shows how fast the IMU drifts on its own)
%    EKF        - the dataset's GPS + IMU fusion result
%    True       - iNat M200 STN reference (ground truth)
%
%  All positions are in metres East/North of the true starting point.
%  Rows where GPS and the 1 s IMU prediction disagree a lot are flagged
%  (and shaded red in Excel on Windows).
%
%  OUTPUT
%    gps_vs_imu.csv / gps_vs_imu.xlsx  - one row every 5 s
%    2 figures                         - positions; gaps and errors vs. time
%
%  HOW TO RUN
%    Put in '_scripts/02_ekfFusion' with imuPropagate.m, then type:
%    clear; gpsVsImu
%  =========================================================================


%% 1) SETTINGS ______________________________________________________________

step_s          = 5;     % one output row every 5 seconds
predict_s       = 1;     % IMU prediction horizon: start from the EKF position 1 s earlier
highlight_gap_m = [];    % flag rows where GPS and IMU differ by more than this (m)
                         % [] = automatic: 3 x the median gap (at least 1 m)
session     = 1;         % dataset recording session to use
Ts          = 0.1;       % EKF time step (s), same as the dataset's calcEkfFusionData
output_file = 'gps_vs_imu';


%% 2) FIND THE DATASET FOLDERS (same path setup as the dataset's scripts) __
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

gnss = eval(gnss_javad_processed_data_root_string);         % Javad GPS
imu  = eval(imu_xsens_processed_data_root_string);          % Xsens IMU
ref  = eval(ref_inatm200stn_reference_data_root_string);    % iNat reference (truth)


%% 4) RUN THE NORMAL (CLEAN) EKF ____________________________________________
%  Gives the EKF position over the whole run. The IMU predictions below start
%  from these EKF states.

[x_c, ~, ~, ~, zone_c] = runEkfFusion(gnss, imu, session, Ts, []);
X     = x_c{session}.Data;        % EKF states [x y d v a heading turnrate], UTM metres
tX    = x_c{session}.Time;        % EKF times (s)
zone0 = zone_c{session}.Data(1);  % UTM zone, so all positions use the same grid


%% 5) PREPARE GPS, TRUTH AND IMU DATA _______________________________________

% --- GPS: drop rows without a fix, convert lat/lon to UTM metres ---
g = gnss{session};
g = g(~isnan(g.Latitude_deg) & ~isnan(g.Longitude_deg), :);
[gx, gy] = ll2utm(g.Latitude_deg, g.Longitude_deg, 'wgs84', zone0);
tg = seconds(g.Time);

% --- Truth (reference): same, plus a fix for swapped columns ---
r = ref{session};
r = r(~isnan(r.Latitude_deg) & ~isnan(r.Longitude_deg), :);
% The reference file stores latitude and longitude in swapped columns.
% Test: if the reference "latitude" is closer to the GPS latitude than the
% reference "longitude" is, the columns are fine; otherwise swap them.
% (Comparing reference longitude to GPS latitude here is intentional.)
if abs(median(r.Latitude_deg) - median(g.Latitude_deg)) > ...
   abs(median(r.Longitude_deg) - median(g.Latitude_deg))
    tmp = r.Latitude_deg;
    r.Latitude_deg = r.Longitude_deg;
    r.Longitude_deg = tmp;
end
[rx, ry] = ll2utm(r.Latitude_deg, r.Longitude_deg, 'wgs84', zone0);
tr = seconds(r.Time);

% --- IMU: forward acceleration and turn rate (converted to rad/s) ---
m   = imu{session};
ok  = ~isnan(m.AccX_mss) & ~isnan(m.TurnRateZ_degs);
ti  = seconds(m.Time(ok));
acc = m.AccX_mss(ok);
w   = m.TurnRateZ_degs(ok) * pi/180;
M   = blkdiag((0.005*9.81)^2, (0.05*pi/180)^2);   % IMU noise, same as runEkfFusion


%% 6) IMU PREDICTIONS EVERY 5 SECONDS _______________________________________

% Output times: every 5 s, within the time all data sources cover
t_out = (ceil(tX(1)) + step_s : step_s : floor(min([tX(end), tg(end), ti(end), tr(end)])))';
N = numel(t_out);
imu1    = nan(N,2);     % IMU 1-second prediction [east north]
imuOnly = nan(N,2);     % IMU only, never corrected [east north]

% "IMU only" starts from the first EKF state and is never corrected
s_only = X(1,:)';
t_only = tX(1);
j_only = find(ti > t_only, 1);

fprintf('Computing IMU predictions for %i seconds...\n', N);
for k = 1:N
    t = t_out(k);

    % IMU only: keep moving the same state forward, never reset by GPS
    [s_only, j_only] = imuPropagate(s_only, t_only, t, ti, acc, w, j_only, M);
    t_only = t;
    imuOnly(k,:) = s_only(1:2)';

    % IMU 1 s prediction: start from the EKF state 1 s earlier,
    % then move forward to time t using only the IMU
    i0 = find(tX <= t - predict_s, 1, 'last');
    if isempty(i0), continue; end
    j0 = find(ti > tX(i0), 1);
    s1 = imuPropagate(X(i0,:)', tX(i0), t, ti, acc, w, j0, M);
    imu1(k,:) = s1(1:2)';
end


%% 7) LINE EVERYTHING UP AT THE SAME TIMES __________________________________

% GPS at each output time; blank it out if there's no GPS fix within 0.5 s
gpsE = interp1(tg, gx, t_out);
gpsN = interp1(tg, gy, t_out);
gap  = arrayfun(@(t) min(abs(tg - t)), t_out);
gpsE(gap > 0.5) = NaN;
gpsN(gap > 0.5) = NaN;

% EKF position and speed, and the true position, at each output time
ekfE = interp1(tX, X(:,1), t_out);
ekfN = interp1(tX, X(:,2), t_out);
spd  = interp1(tX, X(:,4), t_out);
truE = interp1(tr, rx, t_out);
truN = interp1(tr, ry, t_out);

% Express everything as metres East/North of the true starting point
% (smaller, easier-to-read numbers than full UTM coordinates)
oE  = truE(find(~isnan(truE), 1));
oN  = truN(find(~isnan(truN), 1));
rel = @(e,n) deal(e - oE, n - oN);
[gpsE, gpsN] = rel(gpsE, gpsN);
[ekfE, ekfN] = rel(ekfE, ekfN);
[truE, truN] = rel(truE, truN);
imu1(:,1)    = imu1(:,1) - oE;      imu1(:,2)    = imu1(:,2) - oN;
imuOnly(:,1) = imuOnly(:,1) - oE;   imuOnly(:,2) = imuOnly(:,2) - oN;


%% 8) BUILD THE RESULTS TABLE _______________________________________________

d = @(e1,n1,e2,n2) hypot(e1 - e2, n1 - n2);    % distance between two points

T = table( ...
    datetime(t_out, 'ConvertFrom', 'posixtime', 'Format', 'HH:mm:ss'), t_out - t_out(1), spd, ...
    gpsE, gpsN, imu1(:,1), imu1(:,2), imuOnly(:,1), imuOnly(:,2), ekfE, ekfN, truE, truN, ...
    d(gpsE, gpsN, imu1(:,1), imu1(:,2)), ...              % gap: GPS vs. IMU 1 s prediction
    d(gpsE, gpsN, truE, truN), ...                        % error of GPS
    d(imu1(:,1), imu1(:,2), truE, truN), ...              % error of IMU 1 s prediction
    d(imuOnly(:,1), imuOnly(:,2), truE, truN), ...        % error of IMU only
    d(ekfE, ekfN, truE, truN), ...                        % error of EKF
    'VariableNames', {'UTC_Time', 'Time_s', 'Speed_ms', ...
        'GPS_East_m', 'GPS_North_m', 'IMU1s_East_m', 'IMU1s_North_m', ...
        'IMUonly_East_m', 'IMUonly_North_m', 'EKF_East_m', 'EKF_North_m', ...
        'True_East_m', 'True_North_m', ...
        'Gap_GPS_vs_IMU1s_m', ...
        'Error_GPS_m', 'Error_IMU1s_m', 'Error_IMUonly_m', 'Error_EKF_m'});


%% 9) FLAG BIG GPS-vs-IMU DISAGREEMENTS _____________________________________
%  A big gap between GPS and the IMU prediction is exactly what a spoofing
%  detector looks for.

gap_all = T.Gap_GPS_vs_IMU1s_m;
if isempty(highlight_gap_m)
    highlight_gap_m = max(1, 3 * median(gap_all, 'omitnan'));   % auto: 3x median, at least 1 m
end
flag = gap_all > highlight_gap_m;
T.Significant = repmat("", height(T), 1);
T.Significant(flag) = "YES";


%% 10) SAVE TO CSV / EXCEL __________________________________________________

xlsx = fullfile(pwd, [output_file '.xlsx']);
if exist(xlsx, 'file'), delete(xlsx); end
writetable(T, [output_file '.csv']);
try, writetable(T, xlsx); catch, end
fprintf('Saved %s.xlsx / .csv (%i rows) in %s\n', output_file, height(T), pwd);

% Shade flagged rows light red in Excel (only works with Excel on Windows)
try
    xl = actxserver('Excel.Application');
    wb = xl.Workbooks.Open(xlsx);
    sh = wb.Sheets.Item(1);

    % Excel column letter of the last column (A..Z, then AA, AB, ...)
    nc = width(T);
    if nc <= 26
        lastCol = char(64 + nc);
    else
        lastCol = [char(64 + floor((nc-1)/26)) char(65 + mod(nc-1, 26))];
    end

    sh.Range(sprintf('A1:%s1', lastCol)).Font.Bold = true;          % bold header
    for rr = find(flag)'
        sh.Range(sprintf('A%d:%s%d', rr+1, lastCol, rr+1)).Interior.Color = 13421823; % light red
    end
    sh.Columns.AutoFit;
    wb.Save; wb.Close; xl.Quit; delete(xl);
    fprintf('Highlighted %i rows in Excel.\n', sum(flag));
catch
    fprintf('(Excel shading skipped - use the "Significant" column or filter on it in Excel.)\n');
end


%% 11) PRINT THE KEY NUMBERS ________________________________________________

fprintf('\nSignificant-difference threshold: %.2f m  ->  %i of %i rows flagged\n', ...
        highlight_gap_m, sum(flag), height(T));
if any(flag)
    disp(T(flag, {'UTC_Time', 'Time_s', 'Speed_ms', 'Gap_GPS_vs_IMU1s_m', 'Error_GPS_m', 'Error_IMU1s_m'}))
end

% Typical error of each method vs. truth
fprintf('\nMedian error vs truth:  GPS %.2f m | IMU 1-s prediction %.2f m | EKF %.2f m\n', ...
        median(T.Error_GPS_m, 'omitnan'), median(T.Error_IMU1s_m, 'omitnan'), median(T.Error_EKF_m, 'omitnan'));

% Typical gap between GPS and the IMU prediction (and the 95th percentile)
gs = sort(T.Gap_GPS_vs_IMU1s_m(~isnan(T.Gap_GPS_vs_IMU1s_m)));
fprintf('Median gap GPS vs IMU %g-s prediction: %.2f m (95%% of seconds below %.2f m)\n', ...
        predict_s, median(gs), gs(max(1, round(0.95*numel(gs)))));

% How far IMU only has drifted after 1, 5 and 10 minutes
for mins = [1 5 10]
    k = find(T.Time_s >= 60*mins, 1);
    if ~isempty(k)
        fprintf('IMU-only drift after %2i min: %.0f m\n', mins, T.Error_IMUonly_m(k));
    end
end


%% 12) FIGURES ______________________________________________________________

% --- Figure 1: where each method puts the train (map view) ---
figure('Name', 'GPS vs IMU: positions');
hold on; grid on; axis equal
plot(T.True_East_m, T.True_North_m, 'k-', 'LineWidth', 2, 'DisplayName', 'True (iNat reference)');
plot(T.GPS_East_m, T.GPS_North_m, '.', 'Color', [0.85 0.33 0.1], 'DisplayName', 'GPS (Javad)');
plot(T.IMU1s_East_m, T.IMU1s_North_m, 'o', 'Color', [0 0.45 0.74], 'MarkerSize', 3, 'DisplayName', 'IMU 1-s prediction');
xlabel('East (m)'); ylabel('North (m)');
plot(T.GPS_East_m(flag), T.GPS_North_m(flag), 'rx', 'MarkerSize', 10, 'LineWidth', 2, ...
     'DisplayName', 'Significant GPS-IMU difference');
title(sprintf('Position every %g s', step_s)); legend('Location', 'best');

% --- Figure 2: gap and errors over time ---
figure('Name', 'GPS vs IMU: differences');

% Top: gap between GPS and the IMU 1 s prediction
subplot(2,1,1); hold on; grid on
plot(T.Time_s, T.Gap_GPS_vs_IMU1s_m, '.-', 'Color', [0.5 0 0.5]);
xlabel('Time (s)'); ylabel('Distance (m)');
plot(T.Time_s(flag), T.Gap_GPS_vs_IMU1s_m(flag), 'ro', 'MarkerFaceColor', 'r');
yline(highlight_gap_m, 'r--', sprintf('Significant (%.1f m)', highlight_gap_m));
title('Gap between GPS and IMU 1-s prediction (what the spoofing detector watches)');

% Bottom: error of each method vs. truth (log scale)
subplot(2,1,2); hold on; grid on
plot(T.Time_s, T.Error_GPS_m, 'Color', [0.85 0.33 0.1], 'DisplayName', 'GPS');
plot(T.Time_s, T.Error_IMU1s_m, 'Color', [0 0.45 0.74], 'DisplayName', 'IMU 1-s prediction');
plot(T.Time_s, T.Error_IMUonly_m, 'r--', 'DisplayName', 'IMU only (no GPS ever)');
set(gca, 'YScale', 'log');
xlabel('Time (s)'); ylabel('Error vs truth (m)'); title('Error vs true position'); legend('Location', 'best');
