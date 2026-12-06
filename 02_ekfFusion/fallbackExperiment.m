%% =========================================================================
%  fallbackExperiment.m  -  Experiments 2 and 3: life without GPS
%  =========================================================================
%  QUESTION: When GPS is lost, how long can the train still know where it is?
%
%  WHAT IT DOES
%    1. Every 30 s along the recorded run, pretend GPS is lost ("an outage").
%    2. Start from the EKF position at that moment (the last good position).
%    3. Keep estimating the position with three different backup methods:
%         IMU only                     - acceleration + turn rate     (Exp. 2)
%         Odometer + gyro              - wheel speed + turn rate      (Exp. 3)
%         Odometer + gyro + track map  - same, snapped to the rails   (Exp. 3)
%    4. Every second, measure how far the estimate is from the TRUE position
%       (iNat M200 reference system = ground truth).
%    5. Summarize: error after 30/60/120/300 s and time until 10/25/50/100 m.
%
%  OUTPUT
%    fallback_experiment.xlsx  - sheet "Summary"   (one row per method)
%                              - sheet "PerOutage" (one row per outage x method)
%    1 figure                  - median error vs. seconds without GPS
%
%  HOW TO RUN
%    Put in '_scripts/02_ekfFusion' with rdLoad.m, fallbackRun.m and
%    imuPropagate.m, then type:   clear; fallbackExperiment
%  =========================================================================


%% 1) SETTINGS ______________________________________________________________

threshold_m    = 100;              % main "lost" threshold for the summary (m)
thresholds_m   = [10 25 50 100];   % all thresholds we record a crossing time for (m)
outage_every_s = 30;               % start a new simulated outage every 30 s
max_outage_s   = 300;              % odometer methods: simulate up to 5 minutes
max_imu_s      = 150;              % IMU only: 150 s is plenty (it passes 100 m much sooner)
eval_after_s   = [30 60 120 300];  % record the error at these times into the outage (s)

session     = 1;                   % dataset recording session to use
Ts          = 0.1;                 % EKF time step (s) - used by rdLoad
output_file = 'fallback_experiment.xlsx';


%% 2) LOAD DATA AND RUN THE NORMAL (CLEAN) EKF ______________________________
%  rdLoad leaves these in the workspace:
%    X, tX : clean EKF states [x y d v a heading turnrate] and their times
%    D     : everything fallbackRun needs (IMU, odometer, track map, truth)

rdLoad


%% 3) DEFINE THE METHODS AND THE OUTAGE START TIMES _________________________

modes  = {'imu', 'odo', 'odomap'};                       % codes fallbackRun understands
mnames = ["IMU only"; "Odometer + gyro"; "Odometer + gyro + track map"];  % readable names

% Last moment where we have EKF, IMU and truth data
t_end  = min([tX(end), D.ti(end), D.tr(end)]);

% Outage start times: 30 s after the run starts, then every 30 s,
% stopping 10 s before the data ends
starts = (tX(1) + outage_every_s : outage_every_s : t_end - 10)';
nS     = numel(starts);                                  % number of outages (53)


%% 4) RUN EVERY OUTAGE WITH EVERY METHOD ____________________________________
%  For each outage start time and each method:
%    - fallbackRun simulates the outage and returns the error every second
%    - we pull out the numbers we care about and store one table row

fprintf('Experiment 3: %i outages x %i fallbacks...\n', nS, numel(modes));

curves  = cell(nS, numel(modes));      % full error curve of every run (for the figure)
numRows = zeros(0, 4 + numel(eval_after_s) + numel(thresholds_m));  % numeric results
fbNames = strings(0, 1);               % method name for each row

for s = 1:nS                                   % ---- loop over outages ----
    % EKF sample at (or just before) this outage start = last good position
    i0 = find(tX <= starts(s), 1, 'last');

    for mI = 1:numel(modes)                    % ---- loop over methods ----
        % How long to simulate: IMU only gets a shorter run
        if strcmp(modes{mI}, 'imu')
            mx = max_imu_s;
        else
            mx = max_outage_s;
        end

        % Simulate the outage, measuring every 1 s
        %   tau = seconds since GPS was lost, eT = error vs. truth (m)
        [tau, eT] = fallbackRun(modes{mI}, X(i0,:)', tX(i0), mx, 1, D);
        curves{s, mI} = eT;

        % When did the error first pass 10 / 25 / 50 / 100 m?  (NaN = never)
        firstOver = nan(1, numel(thresholds_m));
        for k = 1:numel(thresholds_m)
            v = tau(find(eT > thresholds_m(k), 1));
            if ~isempty(v), firstOver(k) = v; end
        end

        % What was the error after 30 / 60 / 120 / 300 s?  (NaN = run ended earlier)
        % eT has one value per second, so eT(30) is the error after 30 s
        at = nan(1, numel(eval_after_s));
        for k = 1:numel(eval_after_s)
            if numel(eT) >= eval_after_s(k), at(k) = eT(eval_after_s(k)); end
        end

        % How many seconds were actually simulated (shorter near the end of the data)
        lasted = max([tau; 0]);

        % Store one row: start time, start offset, train speed, length, errors, crossing times
        numRows(end+1, :) = [starts(s), starts(s) - tX(1), X(i0,4), lasted, at, firstOver]; %#ok<SAGROW>
        fbNames(end+1, 1) = mnames(mI);                                                    %#ok<SAGROW>
    end
end


%% 5) BUILD THE PER-OUTAGE TABLE ____________________________________________

% Column names, e.g. Error_after30s_m, SecondsUntil_100m
vn = [{'Start_posix', 'OutageStart_s', 'Speed_ms', 'SecondsSimulated'}, ...
      arrayfun(@(v) sprintf('Error_after%gs_m', v), eval_after_s, 'UniformOutput', false), ...
      arrayfun(@(v) sprintf('SecondsUntil_%gm', v), thresholds_m, 'UniformOutput', false)];

PerOutage = array2table(numRows, 'VariableNames', vn);
PerOutage.Fallback = fbNames;

% Replace the raw POSIX time with a readable clock time, and put it first
PerOutage.OutageStart_UTC = datetime(PerOutage.Start_posix, 'ConvertFrom', 'posixtime', 'Format', 'HH:mm:ss');
PerOutage.Start_posix = [];
PerOutage = movevars(PerOutage, {'OutageStart_UTC', 'Fallback'}, 'Before', 1);


%% 6) SUMMARY: ONE ROW PER METHOD ___________________________________________
%  For each method: median error at 30/60/120/300 s, median time to 100 m,
%  and how many complete outages never passed 100 m.

S = {};
for mI = 1:numel(modes)
    T = PerOutage(PerOutage.Fallback == mnames(mI), :);   % rows for this method only

    % Median error at each checkpoint (ignoring runs that ended early)
    medAt = arrayfun(@(v) median(T.(sprintf('Error_after%gs_m', v)), 'omitnan'), eval_after_s);

    % Time until 100 m for each outage (NaN = never passed it)
    t100 = T.(sprintf('SecondsUntil_%gm', threshold_m));

    % Only count outages that ran for the full time (not cut short by end of data)
    if strcmp(modes{mI}, 'imu')
        full = T.SecondsSimulated >= max_imu_s;
    else
        full = T.SecondsSimulated >= max_outage_s;
    end
    within = sum(isnan(t100) & full);   % full-length outages that stayed under 100 m

    S(end+1, :) = [{char(mnames(mI))}, num2cell(medAt), {median(t100, 'omitnan'), ...
                    sprintf('%i of %i', within, sum(full))}]; %#ok<SAGROW>
end

Summary = cell2table(S, 'VariableNames', [{'Fallback'}, ...
    arrayfun(@(v) sprintf('MedianError_after%gs_m', v), eval_after_s, 'UniformOutput', false), ...
    {sprintf('MedianSecondsUntil_%gm', threshold_m), ...
     sprintf('Outages_never_past_%gm', threshold_m)}]);
Summary.Fallback = string(Summary.Fallback);


%% 7) SAVE TO EXCEL AND PRINT ________________________________________________

xlsx = fullfile(pwd, output_file);
if exist(xlsx, 'file'), delete(xlsx); end          % start from a fresh file
writetable(Summary,   xlsx, 'Sheet', 'Summary');
writetable(PerOutage, xlsx, 'Sheet', 'PerOutage');

fprintf('\n===== Experiment 3: fallback comparison (%i outages) =====\n', nS);
disp(Summary)
fprintf('NaN in MedianSecondsUntil = most outages never passed %g m in the time simulated.\n', threshold_m);
fprintf('Saved %s\n', xlsx);


%% 8) FIGURE: MEDIAN ERROR VS. TIME WITHOUT GPS _____________________________
%  One line per method. For each second since GPS was lost, take the median
%  error across all outages. Log scale, so 1 m, 10 m and 100 m are evenly spaced.

figure('Name', 'Experiment 3: fallback comparison');
cols = {[0.85 0.45 0.1], [0.5 0.5 0.5], [0 0.45 0.74]};   % orange, grey, blue

for mI = 1:numel(modes)
    % Put all error curves for this method into one matrix (rows = outages)
    L = max(cellfun(@numel, curves(:, mI)));
    A = nan(nS, L);
    for s = 1:nS
        c = curves{s, mI};
        A(s, 1:numel(c)) = c;
    end

    med    = median(A, 1, 'omitnan');               % median error at each second
    enough = sum(~isnan(A), 1) >= nS / 2;           % only plot where most outages still run

    semilogy(find(enough), max(med(enough), 0.01), 'Color', cols{mI}, 'LineWidth', 2, ...
             'DisplayName', char(mnames(mI)));
    hold on
end

grid on
yline(threshold_m, 'k--', sprintf('%g m', threshold_m));   % 100 m reference line
xlabel('Seconds since GPS was lost');
ylabel('Median error vs. true position (m)');
title(sprintf('Experiment 3: median error across %i simulated outages', nS));
legend('Location', 'southeast');
