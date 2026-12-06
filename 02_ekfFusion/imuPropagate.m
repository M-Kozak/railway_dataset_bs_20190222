function [state, j] = imuPropagate(state, t_state, t_target, ti, acc, w, j, M)
%% =========================================================================
%  imuPropagate.m  -  Move the train's position forward using ONLY the IMU
%  =========================================================================
%  This is the EKF's "predict" step without the "correct with GPS" step.
%  It uses the dataset's own motion model (stateTransitionFcn), so the IMU
%  is used exactly the way the EKF uses it - just never corrected by GPS.
%
%  It steps through every IMU sample between t_state and t_target. At each
%  sample, the motion model uses the forward acceleration and the turn rate
%  to update speed, heading and position.
%
%  Used by gpsVsImu.m (IMU 1 s prediction and IMU only) and by
%  fallbackRun.m (the 'imu' fallback).
%
%  INPUTS
%    state    : 7x1 EKF state [x y d v a heading turnrate] at time t_state
%               (x, y = position, d = distance, v = speed, a = acceleration)
%    t_state  : time the state refers to (s)
%    t_target : time to move the state forward to (s)
%    ti       : IMU sample times (s)
%    acc      : forward acceleration at each IMU sample (m/s^2)
%    w        : turn rate at each IMU sample (rad/s)
%    j        : index of the first IMU sample after t_state
%    M        : IMU noise covariance (passed on to the motion model)
%
%  OUTPUTS
%    state    : the state moved forward to t_target
%    j        : updated index (first IMU sample after t_target), so the next
%               call can continue from here without searching again
%  =========================================================================


%% 1) STEP THROUGH EVERY IMU SAMPLE UP TO t_target _________________________

while j <= numel(ti) && ti(j) <= t_target
    T = ti(j) - t_state;                   % time since the last update (s)
    if T > 0
        % One prediction step with this IMU sample's acceleration and turn rate
        state   = stateTransitionFcn(state, [], [acc(j); w(j)], M, T);
        t_state = ti(j);
    end
    j = j + 1;                             % next IMU sample
end


%% 2) LAST SMALL STEP FROM THE LAST IMU SAMPLE UP TO EXACTLY t_target _______
%  t_target usually falls between two IMU samples, so finish the gap using
%  the most recent IMU sample.

T = t_target - t_state;
if T > 0
    jj    = min(max(j-1, 1), numel(ti));   % most recent IMU sample (kept within range)
    state = stateTransitionFcn(state, [], [acc(jj); w(jj)], M, T);
end
end
