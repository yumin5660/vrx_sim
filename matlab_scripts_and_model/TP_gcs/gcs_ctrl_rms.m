function M = gcs_ctrl_rms(D)
%GCS_CTRL_RMS  실시간 제어 플롯 4 종의 성능 지표 (요구조건 D4~D7) — GCS 화면 · gcs_finish · self_score 공용
%
%   D 의 필드 (같은 길이 열벡터, 시간은 Simulink 시간 [s], 각도 [rad], NED)
%     t psi pc u uc v vc x y xc yc dph    +  stT (상태 진입 시각 9 개, gcs_update 의 순서)
%
%   출발 ~ Finish 상태 진입까지만 봄
%   구간 정의 (요구조건 4-D-2 의 문구를 이렇게 읽음)
%     D4 헤딩  ψcmd vs ψ  — 정상상태: ψcmd 가 5° 넘게 한 번에 바뀐 뒤 5 s 가 지난 표본
%     D5 전진 ucmd vs u   — 정상상태: ucmd 가 0.1 m/s 넘게 한 번에 바뀐 뒤 5 s 가 지난 표본
%     D6 횡속 vcmd vs v   — 옆걸음 도킹 구간 (dock_phase 3 = 베이 앞 → 베이 안)
%     D7 위치 (xcmd,ycmd) vs (x,y) — 위치유지 DP1·DP2 상태에서 목표점 2 m 안에 처음 든 뒤
%   기준 : D4 ≤ 5°, D5 ≤ 0.2 m/s, D6 ≤ 0.15 m/s, D7 ≤ 1.0 m

%  같은 시각이 두 번 들어온 표본(batch 에서 블록이 한 걸음에 두 번 불림)은 첫 것만, 종료(Finish) 뒤는 뺌
[~, iu] = unique(D.t(:), 'first');
tEnd = inf;  if numel(D.stT) >= 9 && isfinite(D.stT(9)), tEnd = D.stT(9); end
iu = iu(D.t(iu) <= tEnd);
for f = {'t','psi','pc','u','uc','v','vc','x','y','xc','yc','dph'}
    z = D.(f{1})(:);  D.(f{1}) = z(iu);
end
t = D.t(:);  n = numel(t);
M = struct('psi', NaN, 'u', NaN, 'v', NaN, 'xy', NaN, 'nPsi', 0, 'nU', 0, 'nV', 0, 'nXY', 0, ...
           'lim', [5 0.2 0.15 1.0]);
if n < 3, return; end

% D4
ep = rad2deg(wrapToPi(D.psi(:) - D.pc(:)));
jp = [false; abs(rad2deg(wrapToPi(diff(D.pc(:))))) > 5];
m4 = sinceJump(t, jp) >= 5 & isfinite(ep);
M.psi = rmsOf(ep(m4));  M.nPsi = sum(m4);

% D5
eu = D.u(:) - D.uc(:);
ju = [false; abs(diff(D.uc(:))) > 0.1];
m5 = sinceJump(t, ju) >= 5 & isfinite(eu);
M.u = rmsOf(eu(m5));  M.nU = sum(m5);

% D6
ev = D.v(:) - D.vc(:);
m6 = round(D.dph(:)) == 3 & isfinite(ev);
M.v = rmsOf(ev(m6));  M.nV = sum(m6);

% D7
exy = hypot(D.x(:) - D.xc(:), D.y(:) - D.yc(:));
m7 = false(n, 1);
st = D.stT;  segs = [2 3; 7 8];                      % DP1 → Dock,  DP2 → Obstacle
for k = 1:2
    a = st(segs(k,1));  if ~isfinite(a), continue; end
    b = st(segs(k,2));  if ~isfinite(b), b = inf; end
    in = t >= a & t < b & isfinite(exy);
    j0 = find(in & exy < 2, 1);
    if ~isempty(j0), m7(j0:end) = m7(j0:end) | in(j0:end); end
end
M.xy = rmsOf(exy(m7));  M.nXY = sum(m7);
end

function s = sinceJump(t, jump)
s = inf(size(t));  last = -inf;
for k = 1:numel(t)
    if jump(k), last = t(k); end
    s(k) = t(k) - last;
end
end

function r = rmsOf(e)
if isempty(e), r = NaN; else, r = sqrt(mean(e.^2)); end
end
