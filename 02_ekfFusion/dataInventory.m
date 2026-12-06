% RailDriVE data inventory: what is in each file and is it usable?
%
%   Loads the processed and reference data and builds two tables:
%     sensor_summary  - one row per sensor file (samples, rate, duration, role)
%     field_summary   - one row per column (% of samples with real values, usable?)
%   Both are saved as data_inventory.xlsx (two sheets) and as CSV files.
%
%   Put this file in '_scripts/02_ekfFusion' and run it.

usable_pct = 90;   % a column counts as "Usable" if at least this % of values are present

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

%% What each file is and how the project uses it ___________________________
%   {variable name, sensor, role in project}
files = { ...
  gnss_javad_processed_data_root_string,          'Javad GNSS receiver',           'Attack target (spoofed GPS input to EKF)'; ...
  imu_xsens_processed_data_root_string,           'Xsens MTi-G-700 IMU',           'EKF prediction + independent check / fallback'; ...
  ref_inatm200stn_reference_data_root_string,     'iNat M200 STN internal EKF',    'Ground truth (never attacked)'; ...
  speedDist_odometer_processed_data_root_string,  'Odometer',                      'Supporting: true motion, fallback drift'; ...
  speedDist_correvit_processed_data_root_string,  'Correvit optical speed sensor', 'Supporting: cross-check speed/distance'; ...
  speedDist_siemens_processed_data_root_string,   'Siemens radar speed sensor',    'Supporting: cross-check speed/distance'; ...
  gnss_inatm200stn_processed_data_root_string,    'iNat M200 STN GNSS',            'Not used (part of reference system)'; ...
  imu_inatm200stn_processed_data_root_string,     'iNat M200 STN IMU',             'Not used (part of reference system)'; ...
  ref_ekfFusion_javad_xsens_reference_data_root_string, 'Dataset EKF output (Javad+Xsens)', 'Comparison: published clean baseline' ...
};

session = 1;
S = {}; F = {};
for i = 1:size(files,1)
    name = files{i,1};
    if ~exist(name,'var'), continue; end
    data = eval(name);
    if numel(data) < session || isempty(data{session}), continue; end
    tt = data{session};
    t  = seconds(tt.Time);
    n  = height(tt);
    dur_min = (t(end) - t(1)) / 60;
    rate_hz = 1 / median(diff(t));
    t_start = datetime(t(1),  'ConvertFrom','posixtime', 'Format','HH:mm:ss');
    t_end   = datetime(t(end),'ConvertFrom','posixtime', 'Format','HH:mm:ss');

    vars = tt.Properties.VariableNames;
    n_usable = 0;
    for v = 1:numel(vars)
        col = tt.(vars{v});
        if isnumeric(col) || islogical(col)
            pct = 100 * mean(~isnan(double(col)));
        else
            pct = 100 * mean(~ismissing(col));
        end
        if pct >= usable_pct
            status = "Usable"; n_usable = n_usable + 1;
        elseif pct > 0
            status = "Partial";
        else
            status = "Empty";
        end
        F(end+1,:) = {string(files{i,2}), string(vars{v}), round(pct,1), status}; %#ok<SAGROW>
    end
    S(end+1,:) = {string(files{i,2}), string(name), n, round(rate_hz,1), ...
                  string(t_start), string(t_end), round(dur_min,1), ...
                  sprintf('%i / %i', n_usable, numel(vars)), string(files{i,3})}; %#ok<SAGROW>
end

sensor_summary = cell2table(S, 'VariableNames', {'Sensor','File','Samples','Rate_Hz', ...
    'Start_UTC','End_UTC','Duration_min','UsableColumns','RoleInProject'});
field_summary = cell2table(F, 'VariableNames', {'Sensor','Field','PercentPresent','Status'});

disp(sensor_summary)
disp(field_summary)

writetable(sensor_summary, 'data_inventory_sensors.csv');
writetable(field_summary,  'data_inventory_fields.csv');
try
    writetable(sensor_summary, 'data_inventory.xlsx', 'Sheet', 'Sensors');
    writetable(field_summary,  'data_inventory.xlsx', 'Sheet', 'Fields');
catch
end
fprintf('Saved data_inventory.xlsx and CSV files in %s\n', pwd);
