function [dlat_deg, dlon_deg, offset_m] = spoofOffsetLatLon(t_rel_s, lat_deg, attack_start_s, drift_rate_ms, drift_dir_deg)
%% =========================================================================
%  spoofOffsetLatLon.m  -  Create a slow GPS "drag-off" spoofing attack
%  =========================================================================
%  A drag-off attack does not jump the GPS position. It slowly pulls it
%  away from the true position at a constant speed, so the receiver (and
%  the EKF) follow it without noticing a sudden change.
%
%  This function returns how much to ADD to the recorded GPS latitude and
%  longitude at every GPS sample:
%    - before the attack starts: 0
%    - after it starts: an offset that grows by drift_rate_ms every second,
%      in the direction drift_dir_deg
%
%  Used by spoofExperiment.m.
%
%  INPUTS
%    t_rel_s        : GPS sample times since the first GPS sample (s)
%    lat_deg        : GPS latitude at each sample (deg), needed to convert
%                     metres east into degrees of longitude
%    attack_start_s : when the attack starts, seconds after the first GPS sample
%    drift_rate_ms  : how fast the fake position moves away (m/s)
%    drift_dir_deg  : direction of the drift (deg): 0 = East, 90 = North
%
%  OUTPUTS
%    dlat_deg, dlon_deg : add these to Latitude_deg / Longitude_deg
%    offset_m           : total size of the offset at each sample (m)
%  =========================================================================


R = 6378137;                                   % Earth radius (WGS84, m)

% 1) How far the fake position has moved at each sample
elapsed  = max(t_rel_s(:) - attack_start_s, 0); % seconds since the attack started (0 before)
offset_m = drift_rate_ms * elapsed;             % distance = speed x time

% 2) Split the offset into east and north parts
dE = offset_m * cosd(drift_dir_deg);            % metres east
dN = offset_m * sind(drift_dir_deg);            % metres north

% 3) Convert metres to degrees
%    north: 1 degree of latitude is about the same length everywhere
%    east:  1 degree of longitude gets shorter away from the equator,
%           so divide by cos(latitude)
dlat_deg = rad2deg(dN / R);
dlon_deg = rad2deg(dE ./ (R * cosd(lat_deg(:))));

% 4) Rows with no GPS fix (NaN latitude) get no offset
dlat_deg(isnan(dlon_deg)) = 0;
dlon_deg(isnan(dlon_deg)) = 0;
end
