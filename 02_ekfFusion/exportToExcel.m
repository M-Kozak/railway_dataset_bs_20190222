% Export the RailDriVE sensor data to Excel
%
%   Loads the original processed and reference data and writes one sheet per
%   sensor to RailDriVE_data.xlsx (in the current folder):
%     - a readable UTC time column plus time in seconds from the start
%     - only columns that actually contain data (empty placeholder columns dropped)
%     - optional thinning of high-rate sensors so the file stays manageable
%   An 'Info' sheet lists every sheet with its rate, rows and columns.
%
%   Put this file in '_scripts/02_ekfFusion' and run it.

%% Settings (edit) _________________________________________________________

max_rate_hz   = 10;      % thin sensors faster than this (e.g. 500 Hz IMU -> 10 Hz); [] = full rate
drop_empty    = true;    % remove columns that are 100% empty
output_file   = 'RailDriVE_data.xlsx';
session       = 1;

%% Init (same path setup as the data set's scripts) _______________________

saved_pwd = pwd;
pwd_parts = strfind(pwd,filesep);
if ~exist('dataset_paths_set','var') || (dataset_paths_set == false)
    dataset_paths_set = false;
    for i = 1:length(pwd_parts)
        if exist('setDatasetPaths','file')
            setDatasetPaths();
            dataset_paths_set = true;
            break;
        elseif exist('_fcns','dir')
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

loadFilenamePatterns
importProcessedData
importReferenceData

%% Sensors to export: {variable name, sheet name, description} _____________

files = { ...
  gnss_javad_processed_data_root_string,          'Javad_GPS',       'Javad GNSS receiver'; ...
  imu_xsens_processed_data_root_string,           'Xsens_IMU',       'Xsens MTi-G-700 IMU'; ...
  ref_inatm200stn_reference_data_root_string,     'iNat_Reference',  'iNat M200 STN internal EKF (ground truth)'; ...
  speedDist_odometer_processed_data_root_string,  'Odometer',        'Odometer'; ...
  speedDist_correvit_processed_data_root_string,  'Optical_Speed',   'Correvit optical speed sensor'; ...
  speedDist_siemens_processed_data_root_string,   'Radar_Speed',     'Siemens radar speed sensor'; ...
  gnss_inatm200stn_processed_data_root_string,    'iNat_GPS',        'iNat M200 STN GNSS'; ...
  imu_inatm200stn_processed_data_root_string,     'iNat_IMU',        'iNat M200 STN IMU'; ...
  ref_ekfFusion_javad_xsens_reference_data_root_string, 'Dataset_EKF', 'Published EKF output (Javad + Xsens)' ...
};

if exist(output_file, 'file'), delete(output_file); end

% Common start time so every sheet's Time_s starts from the same zero
t_first = inf;
for i = 1:size(files,1)
    if exist(files{i,1},'var')
        d = eval(files{i,1});
        if numel(d) >= session && ~isempty(d{session})
            t_first = min(t_first, seconds(d{session}.Time(1)));
        end
    end
end

info = {};
for i = 1:size(files,1)
    name = files{i,1};
    if ~exist(name,'var'), continue; end
    d = eval(name);
    if numel(d) < session || isempty(d{session}), continue; end
    tt = d{session};

    t = seconds(tt.Time);
    rate = 1 / median(diff(t));

    % Thin high-rate sensors
    step = 1;
    if ~isempty(max_rate_hz) && rate > max_rate_hz
        step = round(rate / max_rate_hz);
        tt = tt(1:step:end, :);
        t  = t(1:step:end);
    end

    T = timetable2table(tt, 'ConvertRowTimes', false);

    % Drop placeholder columns that never contain data
    if drop_empty
        keep = true(1, width(T));
        for v = 1:width(T)
            col = T{:,v};
            if isnumeric(col) || islogical(col)
                keep(v) = any(~isnan(double(col)));
            else
                keep(v) = any(~ismissing(col));
            end
        end
        T = T(:, keep);
    end

    % Readable time columns first
    utc = datetime(t, 'ConvertFrom', 'posixtime', 'TimeZone', 'UTC', ...
                   'Format', 'yyyy-MM-dd HH:mm:ss.SSS');
    T = [table(utc, t - t_first, 'VariableNames', {'UTC_Time', 'Time_s'}), T]; %#ok<AGROW>
    T.UTC_Time.TimeZone = '';   % Excel has no time zones

    fprintf('Writing sheet %-15s  %7i rows, %2i columns ...', files{i,2}, height(T), width(T));
    writetable(T, output_file, 'Sheet', files{i,2});
    fprintf(' done\n');

    info(end+1,:) = {string(files{i,2}), string(files{i,3}), round(rate,1), ...
                     round(rate/step,1), height(T), width(T)-2}; %#ok<SAGROW>
end

Info = cell2table(info, 'VariableNames', {'Sheet','Sensor','OriginalRate_Hz', ...
                                          'ExportedRate_Hz','Rows','DataColumns'});
writetable(Info, output_file, 'Sheet', 'Info');
disp(Info)
fprintf('Saved %s in %s\n', output_file, pwd);
