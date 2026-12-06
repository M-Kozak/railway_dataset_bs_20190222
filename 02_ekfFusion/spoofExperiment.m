%% =========================================================================
%  spoofExperiment.m  -  Experiment 4: GPS spoofing
%  =========================================================================
%  QUESTION: If someone slowly drags the GPS position away, how fast does
%            the detector notice, and how much does switching to the backup
%            sensors help?
%
%  WHAT IT DOES
%    A slow "drag-off" attack is added to the Javad GPS starting at 11:32:30,
%    while the train is cruising. 6 scenarios:
%       direction : sideways, or along the track
%       speed     : 0.2, 0.5 or 1.0 m/s
%    For each scenario:
%      1. NO DEFENSE   - run the dataset's EKF on the spoofed GPS
%      2. DETECTOR     - watch the EKF innovations (GPS vs. IMU prediction)
%                        over a 10 s window and raise an alarm
%      3. WITH DEFENSE - at the alarm, drop GPS and continue on the
%                        odometer + gyro + track map fallback (Experiment 3)
%    All errors are measured against the true position (iNat M200 reference).
%
%  OUTPUT
%    spoof_experiment.xlsx - one row per scenario
%    2 figures             - detection delay; error over time for one scenario
%
%  HOW TO RUN
%    Put in '_scripts/02_ekfFusion' with rdLoad.m, fallbackRun.m,
%    imuPropagate.m, spoofOffsetLatLon.m and windowedNisDetector.m, then:
%    clear; spoofExperiment
%    (It runs the full EKF once per scenario, so it takes a while.)
%  =========================================================================


%% 1) SETTINGS ______________________________________________________________

attack_start_s = 784;              % attack starts 784 s after the first GPS sample (11:32:30)
drift_rates_ms = [0.2 0.5 1.0];    % how fast the fake position moves away (m/s)
drift_dirs     = {'sideways', 'along-track'};
eval_window_s  = 300;              % measure errors for 300 s after the attack starts

window_s = 10;                     % detector window (s)
pfa      = 1e-5;                   % false-alarm probability per test
calibrate_on_clean = true;         % raise the threshold above the clean run's highest value

fallback_mode = 'odomap';          % backup after the alarm: 'odomap', 'odo' or 'imu'
plot_scenario = 2;                 % which scenario the time plot shows (row in the table)

session     = 1;                   % dataset recording session
Ts          = 0.1;                 % EKF time step (s)
output_file = 'spoof_experiment.xlsx';


%% 2) LOAD DATA AND RUN THE NORMAL (CLEAN) EKF ______________________________
%  rdLoad leaves: gnss, imu (raw data), X, tX (clean EKF), nu_c, S_c
%  (clean EKF innovations) and D (data for fallbackRun).

rdLoad

g      = gnss{session};                        % recorded GPS
tg0    = seconds(g.Time(1));                   % time of the first GPS sample
t_att  = tg0 + attack_start_s;                 % attack start time
t_stop = min([t_att + eval_window_s, tX(end), D.tr(end), D.ti(end)]);   % end of evaluation


%% 3) CALIBRATE THE DETECTOR ON THE CLEAN RUN _______________________________
%  The clean data has real GPS glitches. If any of them would trigger the
%  alarm, raise the threshold to 1.1 x the highest clean value, so the
%  clean run gives no false alarms.

[td_c, r_c] = windowedNisDetector(nu_c{session}.Time, nu_c{session}.Data, S_c{session}.Data, window_s, pfa);
thr_scale = 1;
if calibrate_on_clean && max(r_c) > 1
    thr_scale = 1.1 * max(r_c);
end
fprintf('Detector threshold scale: %.2f (clean-run false alarms after calibration: %i)\n', ...
        thr_scale, sum(r_c / thr_scale > 1));


%% 4) DIRECTION OF THE TRACK AT THE ATTACK START ____________________________
%  From the true path over the next 10 s (degrees, 0 = East, counter-clockwise).
%  "Along-track" drifts in this direction; "sideways" is 90 degrees to it.

k0 = find(D.tr >= t_att, 1);
k1 = find(D.tr >= t_att + 10, 1);
track_dir_deg = atan2d(D.ry(k1) - D.ry(k0), D.rx(k1) - D.rx(k0));

% Clean EKF error over the same time window (for comparison)
truthAt = @(t) [interp1(D.tr, D.rx, t), interp1(D.tr, D.ry, t)];   % (helper, not used below)
win    = tX >= t_att & tX <= t_stop;
eClean = hypot(X(win,1) - interp1(D.tr, D.rx, tX(win)), X(win,2) - interp1(D.tr, D.ry, tX(win)));


%% 5) RUN THE 6 ATTACK SCENARIOS ____________________________________________

rows  = {};       % results table rows
store = {};       % curves kept for the figures

for di = 1:numel(drift_dirs)                              % ---- each direction ----
    if strcmp(drift_dirs{di}, 'along-track')
        dir_deg = track_dir_deg;                          % along the rails
    else
        dir_deg = track_dir_deg + 90;                     % sideways, off the rails
    end

    for ri = 1:numel(drift_rates_ms)                      % ---- each drift speed ----
        rate = drift_rates_ms(ri);
        fprintf('\n=== %s attack, %.1f m/s ===\n', drift_dirs{di}, rate);

        % --- a) Create the spoofed GPS: recorded GPS + growing offset ---
        [dlat, dlon] = spoofOffsetLatLon(seconds(g.Time) - tg0, g.Latitude_deg, attack_start_s, rate, dir_deg);
        gs = gnss;
        gs{session}.Latitude_deg  = g.Latitude_deg  + dlat;
        gs{session}.Longitude_deg = g.Longitude_deg + dlon;

        % --- b) Run the EKF on the spoofed GPS, then run the detector ---
        [x_n, ~, nu_n, S_n] = runEkfFusion(gs, imu, session, Ts, []);
        Xn = x_n{session}.Data;
        tn = x_n{session}.Time;
        [td_n, r_n] = windowedNisDetector(nu_n{session}.Time, nu_n{session}.Data, S_n{session}.Data, window_s, pfa);
        r_n = r_n / thr_scale;                            % apply the calibrated threshold

        % --- c) NO DEFENSE: the EKF follows the spoofed GPS ---
        w2  = tn >= t_att & tn <= t_stop;
        eNo = hypot(Xn(w2,1) - interp1(D.tr, D.rx, tn(w2)), Xn(w2,2) - interp1(D.tr, D.ry, tn(w2)));
        tNo = tn(w2) - t_att;                             % seconds since the attack started

        % --- d) WITH DEFENSE: first alarm after the attack started ---
        i_det = find(r_n > 1 & td_n >= t_att, 1);
        if isempty(i_det)
            % Never detected
            detected = "No"; delay = NaN; offset = NaN; eDefFinal = NaN; eDefMax = NaN;
            tDef = []; eDef = [];
        else
            detected = "Yes";
            t_det  = td_n(i_det);                         % alarm time
            delay  = t_det - t_att;                       % seconds until detected
            offset = rate * delay;                        % how far the GPS had been dragged

            % At the alarm, drop GPS and continue on the fallback
            iS = find(tn <= t_det, 1, 'last');
            [tau, eF] = fallbackRun(fallback_mode, Xn(iS,:)', tn(iS), t_stop - tn(iS), 1, D);

            % Defended error curve: spoofed EKF before the alarm, fallback after it
            pre  = tNo <= delay;
            tDef = [tNo(pre); delay + tau];
            eDef = [eNo(pre); eF];
            eDefFinal = eDef(end);
            eDefMax   = max(eDef);
        end

        % --- e) Save this scenario's results ---
        rows(end+1, :)  = {drift_dirs{di}, rate, char(detected), delay, offset, ...
                           max(eNo), eNo(end), eDefMax, eDefFinal, max(eClean)}; %#ok<SAGROW>
        store(end+1, :) = {tNo, eNo, tDef, eDef, td_n - t_att, r_n};              %#ok<SAGROW>
    end
end


%% 6) RESULTS TABLE, SAVE TO EXCEL, PRINT ___________________________________

Results = cell2table(rows, 'VariableNames', {'AttackDirection', 'DriftRate_ms', 'Detected', ...
    'DetectionDelay_s', 'SpoofOffsetAtDetection_m', 'MaxError_NoDefense_m', 'FinalError_NoDefense_m', ...
    'MaxError_WithDefense_m', 'FinalError_WithDefense_m', 'MaxError_CleanRun_m'});
Results.AttackDirection = string(Results.AttackDirection);
Results.Detected        = string(Results.Detected);

xlsx = fullfile(pwd, output_file);
if exist(xlsx, 'file'), delete(xlsx); end
writetable(Results, xlsx, 'Sheet', 'Results');

fprintf('\n===== Experiment 4: spoofing detection (attack at 11:32:30, %g s window, fallback: %s) =====\n', ...
        eval_window_s, fallback_mode);
disp(Results)
fprintf('Saved %s\n', xlsx);


%% 7) FIGURES _______________________________________________________________

% --- Figure 1: how long each attack took to detect ---
figure('Name', 'Experiment 4: detection delay');
hold on; grid on
mk = {'o-', 's-'};                                 % circles = sideways, squares = along-track
for di = 1:numel(drift_dirs)
    sel = Results.AttackDirection == string(drift_dirs{di});
    plot(Results.DriftRate_ms(sel), Results.DetectionDelay_s(sel), mk{di}, 'LineWidth', 2, ...
         'MarkerSize', 8, 'DisplayName', drift_dirs{di});
end
xlabel('Attack drift speed (m/s)'); ylabel('Seconds until detected');
title('Experiment 4: how fast the spoofing was detected'); legend('Location', 'northeast');

% --- Figure 2: one scenario in detail ---
k = min(plot_scenario, size(store, 1));
figure('Name', 'Experiment 4: one scenario');

% Top: error with and without the defense
subplot(2,1,1); hold on; grid on
plot(store{k,1}, store{k,2}, 'Color', [0.85 0.45 0.1], 'LineWidth', 2, 'DisplayName', 'No defense');
if ~isempty(store{k,3})
    plot(store{k,3}, store{k,4}, 'Color', [0 0.45 0.74], 'LineWidth', 2, 'DisplayName', 'With detection + fallback');
    xline(Results.DetectionDelay_s(k), 'k:', 'Detected');
end
xlabel('Seconds since attack started'); ylabel('Error vs. true position (m)');
title(sprintf('%s attack at %.1f m/s', Results.AttackDirection(k), Results.DriftRate_ms(k)));
legend('Location', 'northwest');

% Bottom: detector statistic (alarm when it crosses 1), from 60 s before the attack
subplot(2,1,2); hold on; grid on
sel = store{k,5} >= -60 & store{k,5} <= eval_window_s;
semilogy(store{k,5}(sel), max(store{k,6}(sel), 1e-3), 'm');
set(gca, 'YScale', 'log');
yline(1, 'k--', 'Alarm threshold'); xline(0, 'r--', 'Attack starts');
xlabel('Seconds since attack started'); ylabel('Detector statistic / threshold');
