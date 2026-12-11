function R = gcs_finish(label)
%GCS_FINISH  GCS 마무리 — 요약표를 찍고 그림·기록을 저장한다 (모델 StopFcn 이 부름)
%
%   R = gcs_finish            → TP_gcs\logs\gcs_<날짜시각>.png / .mat
%   R = gcs_finish('M19')     → TP_gcs\logs\gcs_M19.png / .mat
%
%   저장하는 것 (B3 · 보고서 증거)
%     항적 t x y psi u mode dmin, 상태 진입 시각, 게이트 통과 시각·중앙 편차, 접촉 사건
%     GCS 부담 — 판정 호출·다시 그리기 시간 [ms]
%     제어 명령·실제 (D4~D7) 와 RMS 지표 ctrl (2026-12-12)

if nargin < 1 || isempty(label), label = datestr(now, 'yyyymmdd_HHMMSS'); end
S = gcs_update('get');
R = [];
if isempty(S) || S.n == 0
    fprintf('[GCS] 기록 없음\n');  return
end
gcs_update('draw');
W = S.W;  n = S.n;

fprintf('\n[GCS] 요약 — 기록 %.1f s (%d 샘플)\n', S.t(n), n);
st = {'Buoy', 'DP1', 'Dock', 'ToSearch', 'Search', 'ToWP2', 'DP2', 'Obstacle', 'Finish'};
fprintf('  상태 진입 :');
for k = 1:9
    if isfinite(S.stT(k)), fprintf(' %s %.1f', st{k}, S.stT(k)); end
end
fprintf(' s\n');
fprintf('  게이트 통과 %d / %d\n', sum(isfinite(S.gateT)), numel(W.gates));
for k = 1:numel(W.gates)
    if isfinite(S.gateT(k))
        fprintf('    %-10s %7.1f s   중앙에서 %+.2f m\n', W.gates(k).name, S.gateT(k), S.gateOff(k));
    else
        fprintf('    %-10s  통과 안 함\n', W.gates(k).name);
    end
end
fprintf('  접촉 %d 회\n', numel(S.cT));
for k = 1:numel(S.cT)
    fprintf('    t = %7.1f s  %-16s 여유 %+.2f m  (북 %.1f, 동 %.1f)\n', ...
        S.cT(k), W.objName{S.cObj(k)}, S.cD(k), S.cPos(k,1), S.cPos(k,2));
end
[dmn, k] = min(S.dmin(1:n));
fprintf('  전 구간 최소 여유 %+.2f m  (t = %.1f s)\n', dmn, S.t(k));
if ~isempty(S.msCall)
    fprintf('  GCS 부담 : 판정 호출 평균 %.2f ms (최대 %.1f), 다시 그리기 평균 %.1f ms (최대 %.1f, %d 회)\n', ...
        mean(S.msCall), max(S.msCall), mean(S.msDraw), max([S.msDraw; 0]), numel(S.msDraw));
end

%  실시간 제어 플롯 성능 (D4~D7, 정의는 gcs_ctrl_rms)
r = 1:n;
Dc = struct('t', S.t(r), 'psi', S.psi(r), 'pc', S.pc(r), 'u', S.u(r), 'uc', S.uc(r), ...
            'v', S.v(r), 'vc', S.vc(r), 'x', S.x(r), 'y', S.y(r), 'xc', S.xc(r), 'yc', S.yc(r), ...
            'dph', S.dph(r), 'stT', S.stT);
M = gcs_ctrl_rms(Dc);
fprintf('  제어 성능 RMS : 헤딩 %.2f° (≤5) · 전진 %.3f m/s (≤0.2) · 횡속 %.3f m/s (≤0.15) · 위치 %.2f m (≤1.0)\n', ...
    M.psi, M.u, M.v, M.xy);

R = struct('label', label, 't', S.t(1:n), 'x', S.x(1:n), 'y', S.y(1:n), 'psi', S.psi(1:n), ...
    'u', S.u(1:n), 'mode', S.mode(1:n), 'dmin', S.dmin(1:n), 'stName', {st}, 'stT', S.stT, ...
    'gateName', {{W.gates.name}}, 'gateT', S.gateT, 'gateOff', S.gateOff, ...
    'contactT', S.cT, 'contactObj', {W.objName(S.cObj)}, 'contactPos', S.cPos, ...
    'msCall', S.msCall, 'msDraw', S.msDraw, ...
    'psi_cmd', S.pc(r), 'u_cmd', S.uc(r), 'v_cmd', S.vc(r), 'v', S.v(r), ...
    'x_cmd', S.xc(r), 'y_cmd', S.yc(r), 'dock_phase', S.dph(r), 'ctrl', M);

d = fullfile(fileparts(mfilename('fullpath')), 'logs');
if ~exist(d, 'dir'), mkdir(d); end
save(fullfile(d, ['gcs_' label '.mat']), 'R');
H = [];  if isappdata(0, 'TP_gcs'), H = getappdata(0, 'TP_gcs'); end
if ~isempty(H) && isvalid(H.fig)
    try
        exportgraphics(H.fig, fullfile(d, ['gcs_' label '.png']), 'Resolution', 120);
    catch
        print(H.fig, fullfile(d, ['gcs_' label '.png']), '-dpng', '-r120');
    end
end
fprintf('  저장 : %s\n\n', fullfile(d, ['gcs_' label '.*']));
end
