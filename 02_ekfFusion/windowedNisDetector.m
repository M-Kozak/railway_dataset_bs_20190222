function [t_out, ratio, nis] = windowedNisDetector(t, nu, S, window_s, pfa)
%% =========================================================================
%  windowedNisDetector.m  -  The GPS spoofing detector
%  =========================================================================
%  IDEA: every time a GPS position arrives, the EKF compares it with where
%  the IMU says the train should be. The difference is the "innovation".
%  Normally it is small. If the GPS is being spoofed, it keeps being larger
%  than expected.
%
%  HOW
%    1. For each GPS update, compute the NIS (normalized innovation squared):
%       the innovation divided by how big the EKF expected it to be.
%       NIS around 2 is normal; much bigger means "GPS doesn't fit".
%    2. Add up the NIS over the last 10 seconds (sliding window).
%    3. Compare that sum with a chi-square threshold, chosen so a normal,
%       healthy GPS would only pass it with probability pfa.
%    4. ratio = sum / threshold.  ratio > 1  ->  ALARM.
%
%  Used by spoofExperiment.m.
%
%  INPUTS
%    t        : EKF times (s), N x 1
%    nu       : innovations, N x 3 [x y v] (only the x, y position part is used)
%    S        : innovation covariance (expected size of nu), 3 x 3 x N
%    window_s : window length (s), 10 in the experiment
%    pfa      : false-alarm probability per test, 1e-5 in the experiment
%
%  OUTPUTS (one value per GPS update)
%    t_out : time of each GPS update
%    ratio : window sum / threshold (alarm when > 1; NaN until the first window is full)
%    nis   : NIS of each single GPS update
%  =========================================================================


%% 1) KEEP ONLY THE EKF STEPS THAT HAD A GPS UPDATE _________________________
%  The EKF runs every 0.1 s but GPS only arrives at 5 Hz. S is zero on the
%  steps without a GPS update.

t = t(:);
N = numel(t);
valid = false(N,1);
for k = 1:N
    valid(k) = S(1,1,k) > 0;
end
idx = find(valid);          % indices of the GPS update steps
tv  = t(idx);               % their times


%% 2) NIS OF EACH GPS UPDATE ________________________________________________
%  NIS = e' * inv(S) * e : the squared innovation, scaled by its expected size.

nis = zeros(numel(idx),1);
for j = 1:numel(idx)
    k = idx(j);
    e = nu(k,1:2).';                       % position innovation (UTM x, y)
    nis(j) = e.' * (S(1:2,1:2,k) \ e);
end


%% 3) SLIDING 10-SECOND WINDOW AND CHI-SQUARE TEST __________________________

ratio = nan(numel(idx),1);
csum  = [0; cumsum(nis)];      % running total, so any window sum is one subtraction
lo    = 1;                     % first update inside the current window

for j = 1:numel(idx)
    % Move the start of the window forward so it covers only the last window_s seconds
    while tv(lo) <= tv(j) - window_s
        lo = lo + 1;
    end

    % Wait until the first full window is available
    if tv(j) - tv(1) < window_s
        continue
    end

    n    = j - lo + 1;                     % number of GPS updates in the window
    stat = csum(j+1) - csum(lo);           % sum of NIS in the window

    % Threshold: chi-square with 2n degrees of freedom (2 = x and y per update)
    % 2*gammaincinv(1-pfa, n) equals chi2inv(1-pfa, 2n), without needing a toolbox
    thr = 2 * gammaincinv(1 - pfa, n);

    ratio(j) = stat / thr;                 % > 1 means ALARM
end

t_out = tv;
end
