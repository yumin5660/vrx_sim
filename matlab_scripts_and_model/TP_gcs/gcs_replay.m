function R = gcs_replay(label, show)
%GCS_REPLAY  지난 완주 기록을 GCS 에 다시 흘려 판정을 검증한다 (VRX 불필요)
%
%   R = gcs_replay('M18')          판정만 (그림 없음)
%   R = gcs_replay('M14', true)    GCS 창을 띄우고 다시 그림 (화면 확인용)
%
%   입력 : TP_mission\track_<label>.csv  (rec_track.py, gz 시각 · ground truth ENU)
%          t,E,N,yaw_enu  →  NED x_n = N, y_n = E, psi = pi/2 - yaw_enu
%   모드 기록이 없으므로 상태 추정은 보지 않음 — 접촉·게이트만 검증
%   정답 : WSL python3 TP_test/eval_obs.py <label> ../TP_mission (진입·종료 게이트 시각, 접촉)

if nargin < 2, show = false; end
here = fileparts(mfilename('fullpath'));
T = readtable(fullfile(here, '..', 'TP_mission', ['track_' label '.csv']));

if show
    if ~evalin('base', 'exist(''wp_north'', ''var'')')
        assignin('base', 'wp_north', [-32 10 12 18 0 -14 -39]);
        assignin('base', 'wp_east',  [  0  0  0 -15 -20 -20 -76]);
    end
    gcs_init;
else
    if isappdata(0, 'TP_gcs'), rmappdata(0, 'TP_gcs'); end
end

gcs_update('reset');
t = T.t - T.t(1);
psi = pi/2 - T.yaw_enu;
U = [0; hypot(diff(T.N), diff(T.E)) ./ max(diff(t), 1e-3)];   % 대지 속력 (u 대신 표시용)
for k = 1:height(T)
    gcs_update(t(k), T.N(k), T.E(k), psi(k), U(k), NaN, NaN, NaN, NaN, NaN, NaN);
end
R = gcs_finish(['replay_' label]);
fprintf('  (시각은 기록 첫 샘플 기준. gz 시각 = 표의 시각 + %.2f s)\n', T.t(1));
end
