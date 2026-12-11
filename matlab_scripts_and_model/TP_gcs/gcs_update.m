function varargout = gcs_update(t, x, y, psi, u, mode, wp_idx, s_req, oa_flag, loit_turns, dock_phase, ...
                                 psi_c, u_c, v_c, v, x_c, y_c)
%GCS_UPDATE  GCS 한 걸음 — 기록 · 심판 판정(접촉·게이트) · 간격을 둔 다시 그리기
%
%   모델의 GCS 서브시스템(MATLAB Function, coder.extrinsic)이 gcs_Ts 마다 부른다
%       gcs_update(t, x_n, y_n, psi, u, mode_sl, wp_idx, search_req, oa_flag, loit_turns, dock_phase, ...
%                  psi_ref_final, u_ref_final, v_ref_final, v, dp_ncmd, dp_ecmd)
%   위치는 ground truth (모델의 x_n·y_n·psi, NED, 월드 원점 기준)
%   뒤 6 개 (2026-12-12, apply_gcs_ctrl.m) = 실시간 제어 플롯 D4~D7. 빠지면 NaN (gcs_replay)
%
%   S = gcs_update('get')    지금까지의 기록 (gcs_finish · gcs_replay 가 씀)
%       gcs_update('draw')   지금 바로 다시 그림
%       gcs_update('reset')  기록을 비움
%
%   판정은 표시 전용 — 결과를 모델로 돌려보내지 않는다 (규정 4.2(12), 모니터링 전용)
%     접촉 : 선체(길이 방향 5 점 + 반폭 원, TP_test/eval_obs.py 와 같음) ↔ 물체 표면 여유 < 0
%            물체별로 0 위 → 0 아래 로 들어간 순간을 1 회로 셈
%     게이트: 선체 중심이 지난 걸음 → 이번 걸음 사이에 부표 사이 선분을 정해진 방향으로 넘으면 통과

persistent S H

if ischar(t)
    switch t
        case 'get',   varargout{1} = S;
        case 'draw',  if ~isempty(S), S.cache = local_draw(S, H, 0); S.cache = local_draw(S, H, 1); end
        case 'reset', S = [];
    end
    return
end

t0 = tic;
if nargin < 17, psi_c = NaN; u_c = NaN; v_c = NaN; v = NaN; x_c = NaN; y_c = NaN; end
newRun = isempty(S) || t < S.tPrev;
if newRun
    H = [];
    if isappdata(0, 'TP_gcs'), H = getappdata(0, 'TP_gcs'); end
    if ~isempty(H) && ~isvalid(H.fig), H = []; end
    W = gcs_world();
    every = 1.0;
    try, every = evalin('base', 'gcs_every'); catch, end
    NMAX = 20000;
    S = struct('W', W, 'every', every, 'n', 0, 'tPrev', -inf, 'tDraw', -inf, ...
        't', nan(NMAX,1), 'x', nan(NMAX,1), 'y', nan(NMAX,1), 'psi', nan(NMAX,1), ...
        'u', nan(NMAX,1), 'mode', nan(NMAX,1), 'dmin', nan(NMAX,1), ...
        'st', 1, 'stT', [0 nan(1,8)], ...
        'gateT', nan(1, numel(W.gates)), 'gateOff', nan(1, numel(W.gates)), ...
        'inContact', false(1, size(W.circ,1) + size(W.seg,1)), ...
        'cT', zeros(0,1), 'cObj', zeros(0,1), 'cPos', zeros(0,2), 'cD', zeros(0,1), ...
        'who', 0, 'last', [], 'msCall', zeros(0,1), 'msDraw', zeros(0,1), ...
        'lat', nan(NMAX,1), 'lon', nan(NMAX,1), 'phase', 0, 'cache', struct(), ...
        'pc', nan(NMAX,1), 'uc', nan(NMAX,1), 'vc', nan(NMAX,1), 'v', nan(NMAX,1), ...
        'xc', nan(NMAX,1), 'yc', nan(NMAX,1), 'dph', nan(NMAX,1), ...
        'pcU', nan(NMAX,1), 'psU', nan(NMAX,1));    % 헤딩 플롯용: 명령을 펼친 각 · 실제 = 명령 + 오차 [deg]
    %  위경도 환산은 샘플마다 한 번만 (평면 근사 — haeyang_points.m 과 같은 식)
    a = 6378137.0;  f = 1/298.257223563;  e2 = f*(2-f);  ph = deg2rad(W.lla0(1));
    Wq = 1 - e2*sin(ph)^2;
    S.kLat = rad2deg(Wq^1.5/(a*(1-e2)));            % 북 1 m 당 위도 [deg]
    S.kLon = rad2deg(sqrt(Wq)/(a*cos(ph)));          % 동 1 m 당 경도 [deg]
    if ~isempty(H), local_reset_view(H); end
end
W = S.W;
if t == S.tPrev                 % 같은 시각에 두 번 불림 (batch) — 기록·판정은 한 번만
    if nargout, varargout{1} = 0; end
    return
end

%% 기록
n = S.n + 1;
if n > numel(S.t), n = numel(S.t); S.t(1:end-1) = S.t(2:end); end   % 넘치면 밀어냄 (실제로는 안 넘침)
S.n = n;
S.t(n) = t;  S.x(n) = x;  S.y(n) = y;  S.psi(n) = psi;  S.u(n) = u;  S.mode(n) = mode;
S.lat(n) = S.W.lla0(1) + x*S.kLat;  S.lon(n) = S.W.lla0(2) + y*S.kLon;
S.pc(n) = psi_c;  S.uc(n) = u_c;  S.vc(n) = v_c;  S.v(n) = v;  S.dph(n) = dock_phase;
%  DP 유지점은 DP 상태(모드 6)일 때만 의미가 있음 — 다른 때는 비움
if mode == 6, S.xc(n) = x_c;  S.yc(n) = y_c; end
%  헤딩: 명령을 이어 붙여 펼치고(±180° 넘김 없앰), 실제는 명령 + 감싼 오차로 그림
if n >= 2 && isfinite(S.pcU(n-1)) && isfinite(psi_c)
    S.pcU(n) = S.pcU(n-1) + rad2deg(wrapToPi(psi_c - S.pc(n-1)));
else
    S.pcU(n) = rad2deg(psi_c);
end
S.psU(n) = S.pcU(n) + rad2deg(wrapToPi(psi - psi_c));
S.last = struct('t', t, 'x', x, 'y', y, 'psi', psi, 'u', u, 'mode', mode, 'wp_idx', wp_idx, ...
                's_req', s_req, 'oa_flag', oa_flag, 'loit_turns', loit_turns, 'dock_phase', dock_phase);

%% Stateflow 상태 추정 — 사슬 순서가 고정이므로 모드가 다음 상태의 모드로 바뀌면 한 칸 전진
%   Buoy 2 → DP1 6 → Dock 3 → ToSearch 1 → Search 4 → ToWP2 1 → DP2 6 → Obstacle 5 → Finish 6
seqMode = [2 6 3 1 4 1 6 5 6];
if t > 0 && S.st < 9 && mode ~= seqMode(S.st)
    k = find(seqMode(S.st+1:end) == mode, 1);
    if ~isempty(k)
        S.st = S.st + k;
        S.stT(S.st) = t;
    end
end

%% 접촉 — 선체 5 점 ↔ 물체 표면
HB = W.HB;  off = linspace(-W.HL + HB, W.HL - HB, 5);
cx = x + cos(psi)*off;            % 북
cy = y + sin(psi)*off;            % 동
C = W.circ;
dc = min(hypot(cx - C(:,1), cy - C(:,2)), [], 2) - C(:,3) - HB;
G = W.seg;  ds = zeros(size(G,1), 1);
for j = 1:size(G,1)
    a = G(j,1:2);  b = G(j,3:4);  ab = b - a;
    s = ((cx - a(1))*ab(1) + (cy - a(2))*ab(2)) / (ab*ab.');
    s = min(max(s, 0), 1);
    ds(j) = min(hypot(cx - (a(1) + s*ab(1)), cy - (a(2) + s*ab(2)))) - G(j,5) - HB;
end
d = [dc; ds];
[S.dmin(n), S.who] = min(d);
now_in = (d < 0).';
newC = find(now_in & ~S.inContact);
for j = newC
    S.cT(end+1,1) = t;  S.cObj(end+1,1) = j;  S.cPos(end+1,:) = [x y];  S.cD(end+1,1) = d(j);
end
S.inContact = now_in;

%% 게이트 통과
if n >= 2 && isfinite(S.x(n-1))
    P = [S.x(n-1) S.y(n-1)];  Q = [x y];  m = Q - P;
    for k = find(isnan(S.gateT))
        g = W.gates(k);
        if m*g.dir.' <= 0, continue; end
        [hit, s] = local_seg_cross(P, Q, g.p0, g.p1);
        if hit
            S.gateT(k) = t;
            S.gateOff(k) = (s - 0.5) * norm(g.p1 - g.p0);   % 중앙에서 p1(빨강) 쪽 + [m]
        end
    end
end

S.tPrev = t;
S.msCall(end+1,1) = 1e3*toc(t0);

%% 다시 그리기
%   한 번에 다 그리면 시뮬이 그만큼 멎고 가제보는 직전 추력으로 계속 감 (M19: 평균 115 ms)
%   → 지도와 패널을 every/2 마다 번갈아 그림. 각각은 every 마다 한 번씩 갱신됨
if ~isempty(H) && t - S.tDraw >= S.every/2
    S.tDraw = t;
    S.phase = 1 - S.phase;
    t1 = tic;
    S.cache = local_draw(S, H, S.phase);
    S.msDraw(end+1,1) = 1e3*toc(t1);
end
if nargout, varargout{1} = 0; end
end

% =====================================================================
function local_reset_view(H)
        set(H.hGate, 'Color', [1 1 1 0.55], 'LineWidth', 1.0);
        set([H.hTrail H.hHull H.hHead], 'LatitudeData', NaN, 'LongitudeData', NaN);
        set(H.hContact, 'LatitudeData', NaN, 'LongitudeData', NaN);
        set([H.hPc H.hPs H.hUc H.hU H.hVc H.hV H.hXc H.hX H.hYc H.hY], 'XData', NaN, 'YData', NaN);
        set(H.axCtl, 'XLim', [0 900]);
end

function C = local_draw(S, H, part)
%LOCAL_DRAW  part 1 = 지도, part 0 = 패널·시계열. 바뀐 글자만 다시 씀 (S.cache)
C = S.cache;
if isempty(H) || ~isvalid(H.fig), return; end
Wd = S.W;  nn = S.n;  L = S.last;
toLL = @(a, b) deal(Wd.lla0(1) + a*S.kLat, Wd.lla0(2) + b*S.kLon);
if part == 1
    % 항적 — 0.5 s 간격으로 솎음 (gcs_Ts 0.1 이면 5 개에 1 개) + 마지막 점
    st = max(1, round(0.5/max(median(diff(S.t(max(1,nn-20):nn)), 'omitnan'), 1e-3)));
    if ~isfinite(st), st = 1; end
    k = [1:st:nn, nn];
    set(H.hTrail, 'LatitudeData', S.lat(k), 'LongitudeData', S.lon(k));
    bx = Wd.HL*[-1 -1 0.55 1 0.55 -1];  by = Wd.HB*[1 -1 -1 0 1 1];
    c = cos(L.psi);  s_ = sin(L.psi);
    [la, lo] = toLL(L.x + bx*c - by*s_, L.y + bx*s_ + by*c);
    set(H.hHull, 'LatitudeData', la, 'LongitudeData', lo);
    [la, lo] = toLL([L.x, L.x + 8*c], [L.y, L.y + 8*s_]);
    set(H.hHead, 'LatitudeData', la, 'LongitudeData', lo);
    nc = numel(S.cT);
    if nc > 0 && ~isequal(get_c(C, 'nc'), nc)
        [la, lo] = toLL(S.cPos(:,1), S.cPos(:,2));
        set(H.hContact, 'LatitudeData', la, 'LongitudeData', lo);
        C.nc = nc;
    end
    ng = sum(isfinite(S.gateT));
    if ~isequal(get_c(C, 'ng'), ng)
        for kk = find(isfinite(S.gateT))
            set(H.hGate(kk), 'Color', [0.2 1 0.3], 'LineWidth', 2.5);
        end
        C.ng = ng;
    end
    H.gx.Title.String = sprintf('t = %6.1f s   %s   u = %4.2f m/s   (북 %+.1f, 동 %+.1f)', ...
        L.t, strtrim(H.stNames{S.st}), L.u, L.x, L.y);
else
    % 상태 목록 — 상태가 바뀔 때만
    if ~isequal(get_c(C, 'st'), S.st)
        for kk = 1:9
            if kk < S.st,      bg = [0.85 0.95 0.85]; fw = 'normal';
            elseif kk == S.st, bg = [1.00 0.85 0.30]; fw = 'bold';
            else,              bg = [0.94 0.95 0.97]; fw = 'normal';
            end
            if isfinite(S.stT(kk)), ts = sprintf('%6.1f s', S.stT(kk)); else, ts = ''; end
            set(H.hState(kk), 'BackgroundColor', bg, 'FontWeight', fw, ...
                'String', sprintf('  %d  %-22s %s', kk, H.stNames{kk}, ts));
        end
        C.st = S.st;
    end
    modeNm = {'WP 추종', '부표 회피', '도킹', '탐색', '장애물', 'DP'};
    mi = round(L.mode);  if mi >= 1 && mi <= 6, mN = modeNm{mi}; else, mN = '-'; end
    colNm = {'빨강', '초록', '노랑'};
    ci = round(L.s_req);  if ci >= 1 && ci <= 3, cN = colNm{ci}; else, cN = '-'; end
    H.hTime.String = sprintf('경과 %6.1f s / 900 s  (남은 %5.1f s)', L.t, max(0, 900 - L.t));
    info = sprintf('모드 %d  %s     WP 번호 %d\n탐색 색 %s   선회 %.2f 바퀴\n도킹 단계 %d     회피 사용 %d', ...
        mi, mN, round(L.wp_idx), cN, L.loit_turns, round(L.dock_phase), round(L.oa_flag));
    if ~isequal(get_c(C, 'info'), info), H.hInfo.String = info; C.info = info; end
    % 게이트 집계 — 통과 수가 바뀔 때만
    ng = sum(isfinite(S.gateT));
    if ~isequal(get_c(C, 'ngTxt'), ng)
        nG = numel(Wd.gates);  lines = cell(nG + 1, 1);
        lines{1} = sprintf('게이트 통과  %d / %d', ng, nG);
        for kk = 1:nG
            if isfinite(S.gateT(kk))
                lines{kk+1} = sprintf('  ✔ %-10s %6.1f s  (중앙 %+.2f m)', Wd.gates(kk).name, S.gateT(kk), S.gateOff(kk));
            else
                lines{kk+1} = sprintf('  ·  %-10s', Wd.gates(kk).name);
            end
        end
        H.hGateTxt.String = lines;  C.ngTxt = ng;
    end
    % 접촉 집계
    dm = S.dmin(nn);
    cl = {sprintf('접촉  %d 회', numel(S.cT)), sprintf('지금 최소 여유  %+.2f m', dm), ...
          sprintf('  (%s)', Wd.objName{S.who})};
    if ~isempty(S.cT)
        cl{end+1} = sprintf('마지막: %s  t = %.1f s', Wd.objName{S.cObj(end)}, S.cT(end));
    end
    if ~isempty(S.cT),  bg = [1 0.85 0.85];
    elseif dm < 1,      bg = [1 0.95 0.80];
    else,               bg = [0.92 1 0.92];
    end
    H.hCont.String = cl;
    if ~isequal(get_c(C, 'cbg'), bg), H.hCont.BackgroundColor = bg; C.cbg = bg; end
    % 실시간 제어 플롯 D4~D7 — 0.5 s 간격으로 솎음, 축 범위는 고정 (gcs_init), 넘칠 때만 넓힘
    k = [1:5:nn, nn];  tk = S.t(k);
    %  헤딩은 ±180° 로 감싸 그림. 명령이 ±180° 를 넘는 곳에서 선을 끊음 (실제 = 명령 + 오차라 같이 끊김)
    pw = mod(S.pcU(k) + 180, 360) - 180;  aw = pw + (S.psU(k) - S.pcU(k));
    br = [false; abs(diff(pw)) > 180];
    [tP, pP, aP] = deal(tk, pw, aw);  ib = find(br);
    for jj = numel(ib):-1:1
        q = ib(jj);  tP = [tP(1:q-1); NaN; tP(q:end)];  pP = [pP(1:q-1); NaN; pP(q:end)];  aP = [aP(1:q-1); NaN; aP(q:end)];
    end
    set(H.hPc, 'XData', tP, 'YData', pP);  set(H.hPs, 'XData', tP, 'YData', aP);
    set(H.hUc, 'XData', tk, 'YData', S.uc(k));   set(H.hU,  'XData', tk, 'YData', S.u(k));
    set(H.hVc, 'XData', tk, 'YData', S.vc(k));   set(H.hV,  'XData', tk, 'YData', S.v(k));
    xk = S.x(k);  yk = S.y(k);  off = ~isfinite(S.xc(k));  xk(off) = NaN;  yk(off) = NaN;   % DP 일 때만
    set(H.hXc, 'XData', tk, 'YData', S.xc(k));   set(H.hX,  'XData', tk, 'YData', xk);
    set(H.hYc, 'XData', tk, 'YData', S.yc(k));   set(H.hY,  'XData', tk, 'YData', yk);
    if S.t(nn) > H.axCtl(1).XLim(2)
        set(H.axCtl, 'XLim', [0 H.axCtl(1).XLim(2) + 300]);
    end
    % 성능 지표 — 제목에 지금까지의 RMS (정의는 gcs_ctrl_rms)
    Mx = gcs_ctrl_rms(local_ctrl_data(S));
    tt = {sprintf('D4 헤딩 ψ_{cmd} vs ψ   RMS %s°', fmtR(Mx.psi, 1)), ...
          sprintf('D5 전진 u_{cmd} vs u   RMS %s m/s', fmtR(Mx.u, 2)), ...
          sprintf('D6 횡속 v_{cmd} vs v (도킹)   RMS %s m/s', fmtR(Mx.v, 2)), ...
          sprintf('D7 위치 (DP)   RMS %s m', fmtR(Mx.xy, 2))};
    ok = [Mx.psi Mx.u Mx.v Mx.xy] <= Mx.lim;
    for kk = 1:4
        if ~isequal(get_c(C, sprintf('tt%d', kk)), tt{kk})
            H.axCtl(kk).Title.String = tt{kk};
            if ok(kk), H.axCtl(kk).Title.Color = [0.05 0.45 0.15];      % 기준 충족 = 초록
            else,      H.axCtl(kk).Title.Color = [0.15 0.15 0.15]; end
            C.(sprintf('tt%d', kk)) = tt{kk};
        end
    end
end
drawnow limitrate;
end

function D = local_ctrl_data(S)
%LOCAL_CTRL_DATA  gcs_ctrl_rms 입력 (기록된 만큼)
r = 1:S.n;
D = struct('t', S.t(r), 'psi', S.psi(r), 'pc', S.pc(r), 'u', S.u(r), 'uc', S.uc(r), ...
           'v', S.v(r), 'vc', S.vc(r), 'x', S.x(r), 'y', S.y(r), 'xc', S.xc(r), 'yc', S.yc(r), ...
           'dph', S.dph(r), 'stT', S.stT);
end

function s = fmtR(r, d)
if isnan(r), s = '-'; else, s = sprintf(['%.' num2str(d) 'f'], r); end
end

function v = get_c(C, f)
if isfield(C, f), v = C.(f); else, v = []; end
end

% =====================================================================
function [hit, s] = local_seg_cross(P, Q, A, B)
%LOCAL_SEG_CROSS  선분 PQ 가 선분 AB 를 가로지르는가. s = AB 위의 비율 (0 = A, 1 = B)
r = Q - P;  e = B - A;
den = r(1)*e(2) - r(2)*e(1);
hit = false;  s = NaN;
if abs(den) < 1e-12, return; end
w = A - P;
tr = (w(1)*e(2) - w(2)*e(1)) / den;     % PQ 위
s  = (w(1)*r(2) - w(2)*r(1)) / den;     % AB 위
hit = tr >= 0 && tr <= 1 && s >= 0 && s <= 1;
end
