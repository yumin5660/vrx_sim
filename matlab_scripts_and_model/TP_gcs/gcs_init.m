function fig = gcs_init()
%GCS_INIT  텀프로젝트 GCS 창을 **시뮬레이션 전에** 띄운다 (모니터링 전용)
%
%   term_project_script_1.m 끝에서 부름. 모델 InitFcn 도 창이 없을 때만 다시 부름
%   (A2 6단: 시뮬 안에서 창을 만들면 1~3 s 멎고 가제보는 직전 추력으로 계속 감)
%
%   화면
%     왼쪽   위성지도 — 월드 물체(게이트·부표·차단벽·도킹·경계 로프), 임무 WP, 항적, 선체
%     오른쪽 위   임무 상태 — Stateflow 9 상태 · 모드 · 탐색 색 · 경과 시간
%     오른쪽 가운데 집계 — 게이트 n/8 · 접촉 횟수 · 최소 여유
%     오른쪽 아래 실시간 제어 플롯 4 종 (D4 헤딩 · D5 전진 · D6 횡속 · D7 위치) — 2026-12-12
%
%   규정 4.2(12) — 외부 관제는 모니터링 전용. 이 창에는 클릭 콜백·명령 버튼이 **없다**
%
%   베이스에서 읽는 값: wp_north, wp_east, (선택) gcs_every
%   핸들은 getappdata(0, 'TP_gcs') 에 둔다 — gcs_update 가 꺼내 씀

W = gcs_world();
wpN = evalin('base', 'wp_north');  wpE = evalin('base', 'wp_east');
ll  = @(n, e) ned2lla([n(:) e(:) zeros(numel(n),1)], W.lla0, 'flat');

old = findall(0, 'Type', 'figure', 'Tag', 'TP_GCS');
delete(old);

fig = figure('Name', 'GCS — 해양누리 종합임무 모니터링 (모니터링 전용)', ...
    'NumberTitle', 'off', 'Color', 'w', 'Tag', 'TP_GCS', ...
    'Position', [30 40 1560 900], 'MenuBar', 'none', 'ToolBar', 'none');

%% 지도
gx = geoaxes('Parent', fig, 'Position', [0.045 0.06 0.50 0.88]);
hold(gx, 'on');
basemaps = {'satellite', 'topographic', 'streets-light', 'none'};
bmUsed = 'none';
for b = 1:numel(basemaps)
    try
        geobasemap(gx, basemaps{b});
        drawnow;                                   % 타일을 시뮬 전에 받아 둔다
        bmUsed = basemaps{b};
        break
    catch
    end
end
fprintf('[GCS] 바탕지도 : %s\n', bmUsed);

%  범위 — 코스 전체 (북 -52 ~ 36, 동 -78 ~ 18) 를 담음
c1 = ll(-55, -80);  c2 = ll(38, 20);
geolimits(gx, [c1(1) c2(1)], [c1(2) c2(2)]);
disableDefaultInteractivity(gx);                  % 지도 조작도 받지 않음 (모니터링 전용)

%  경계 로프 — 노란 점선
for k = 1:size(W.rope, 1)
    p = ll(W.rope(k, [1 3]), W.rope(k, [2 4]));
    geoplot(gx, p(:,1), p(:,2), '--', 'Color', [1 0.9 0.2], 'LineWidth', 1.2);
end
%  위치유지 링
th = linspace(0, 2*pi, 73);
for k = 1:size(W.wpRing, 1)
    p = ll(W.wpRing(k,1) + W.wpRing(k,3)*cos(th), W.wpRing(k,2) + W.wpRing(k,3)*sin(th));
    geoplot(gx, p(:,1), p(:,2), ':', 'Color', [1 0.6 0.2], 'LineWidth', 1.0);
end
%  막대 물체 — 차단벽(흰색) · 도킹 벽(파랑)
for k = 1:size(W.seg, 1)
    p = ll(W.seg(k, [1 3]), W.seg(k, [2 4]));
    if startsWith(W.segName{k}, '도킹'), c = [0.25 0.45 1.0]; lw = 3; else, c = [0.95 0.95 0.95]; lw = 3; end
    geoplot(gx, p(:,1), p(:,2), '-', 'Color', c, 'LineWidth', lw);
end
%  게이트 판정선 — 통과하면 초록으로 바뀜
hGate = gobjects(numel(W.gates), 1);
for k = 1:numel(W.gates)
    g = W.gates(k);
    p = ll([g.p0(1) g.p1(1)], [g.p0(2) g.p1(2)]);
    hGate(k) = geoplot(gx, p(:,1), p(:,2), '-', 'Color', [1 1 1 0.55], 'LineWidth', 1.0);
end
%  원형 물체 — 실제 크기 원
for k = 1:size(W.circ, 1)
    p = ll(W.circ(k,1) + W.circ(k,3)*cos(th), W.circ(k,2) + W.circ(k,3)*sin(th));
    geoplot(gx, p(:,1), p(:,2), '-', 'Color', W.circCol(k,:), 'LineWidth', 2.2);
end
%  임무 WP — 흰 점선 + 번호
pw = ll(wpN, wpE);
geoplot(gx, pw(:,1), pw(:,2), '--', 'Color', [1 1 1 0.6], 'LineWidth', 1.0);
geoscatter(gx, pw(:,1), pw(:,2), 40, 'w', 'filled', 'MarkerEdgeColor', 'k');
for k = 1:numel(wpN)
    text(gx, pw(k,1), pw(k,2), sprintf('  %d', k), 'Color', 'w', ...
         'FontWeight', 'bold', 'FontSize', 11);
end
%  원점
p0 = W.lla0;
geoplot(gx, p0(1), p0(2), 'x', 'Color', [1 0.85 0.2], 'MarkerSize', 9, 'LineWidth', 2);

%  움직이는 것
hTrail   = geoplot(gx, NaN, NaN, '-', 'Color', [1.00 0.85 0.10], 'LineWidth', 1.8);
hHull    = geoplot(gx, NaN, NaN, '-', 'Color', [0.10 0.95 1.00], 'LineWidth', 2.0);
hHead    = geoplot(gx, NaN, NaN, '-', 'Color', [1.00 0.25 0.25], 'LineWidth', 1.6);
hContact = geoscatter(gx, NaN, NaN, 90, 'r', 'x', 'LineWidth', 2.5);
title(gx, sprintf('위성지도 (%s) — 대기 중', bmUsed), 'FontSize', 12);

%% 임무 상태 · 집계 — 축 위의 글자 (uicontrol 은 exportgraphics PNG 에 안 찍힘)
%  글자만 있는 축이라 클릭해도 아무 일도 없음 (모니터링 전용)
axS = axes('Parent', fig, 'Position', [0.575 0.53 0.205 0.45], 'XLim', [0 1], 'YLim', [0 1], ...
    'XTick', [], 'YTick', [], 'Box', 'on', 'Color', 'w');
title(axS, '임무 상태 (Stateflow)', 'FontSize', 11);
stNames = {'Buoy  항로추종', 'DP1  위치유지', 'Dock  도킹', 'ToSearch  이동', ...
           'Search  탐색 선회', 'ToWP2  이동', 'DP2  위치유지', 'Obstacle  장애물', 'Finish  종료'};
txt = @(ax, x, y, fs, s) text(ax, x, y, s, 'Units', 'normalized', 'FontSize', fs, ...
    'HorizontalAlignment', 'left', 'VerticalAlignment', 'top', 'Margin', 2, 'Interpreter', 'none');
hTime = txt(axS, 0.03, 0.98, 12.5, '경과 0.0 s / 900 s');
set(hTime, 'FontWeight', 'bold');
hState = gobjects(9, 1);
for k = 1:9
    hState(k) = txt(axS, 0.03, 0.90 - 0.072*(k-1), 10.5, sprintf('  %d  %s', k, stNames{k}));
    set(hState(k), 'BackgroundColor', [0.94 0.95 0.97]);
end
hInfo = txt(axS, 0.03, 0.22, 10, '');

axC = axes('Parent', fig, 'Position', [0.79 0.53 0.20 0.45], 'XLim', [0 1], 'YLim', [0 1], ...
    'XTick', [], 'YTick', [], 'Box', 'on', 'Color', 'w');
title(axC, '집계 — 게이트 · 접촉', 'FontSize', 11);
hGateTxt = txt(axC, 0.03, 0.98, 10.5, '');
hCont = txt(axC, 0.03, 0.36, 10.5, '접촉 0 회');
set(hCont, 'BackgroundColor', [0.92 1 0.92]);
disableDefaultInteractivity(axS);  disableDefaultInteractivity(axC);

%% 실시간 제어 플롯 4 종 — 요구조건 D4~D7 (2026-12-12). 이너 루프 셋 + 아우터 루프 하나, 각각 다른 축
%   명령 = 안쪽 루프에 실제로 들어가는 최종 명령 (psi_ref_final · u_ref_final · v_ref_final), 위치 명령 = DP 유지점
%   제목에 지금까지의 RMS (gcs_ctrl_rms). 기준을 넘지 않으면 제목이 초록
cCmd = [0.10 0.10 0.10];  cAct = [0.85 0.15 0.10];
pos = [0.600 0.295 0.180 0.175;  0.810 0.295 0.180 0.175;
       0.600 0.060 0.180 0.175;  0.810 0.060 0.180 0.175];
axCtl = gobjects(4, 1);
for kk = 1:4
    axCtl(kk) = axes('Parent', fig, 'Position', pos(kk,:), 'FontSize', 8);
    hold(axCtl(kk), 'on');  grid(axCtl(kk), 'on');
end
axP = axCtl(1);  axUc = axCtl(2);  axV = axCtl(3);  axXY = axCtl(4);
hPc = plot(axP,  NaN, NaN, '-', 'Color', cCmd, 'LineWidth', 1.0);
hPs = plot(axP,  NaN, NaN, '-', 'Color', cAct, 'LineWidth', 1.0);
ylabel(axP, 'ψ [deg]');  title(axP, 'D4 헤딩 ψ_{cmd} vs ψ', 'FontSize', 9);
hUc = plot(axUc, NaN, NaN, '-', 'Color', cCmd, 'LineWidth', 1.0);
hU  = plot(axUc, NaN, NaN, '-', 'Color', cAct, 'LineWidth', 1.0);
ylabel(axUc, 'u [m/s]');  title(axUc, 'D5 전진 u_{cmd} vs u', 'FontSize', 9);
hVc = plot(axV,  NaN, NaN, '-', 'Color', cCmd, 'LineWidth', 1.0);
hV  = plot(axV,  NaN, NaN, '-', 'Color', cAct, 'LineWidth', 1.0);
ylabel(axV, 'v [m/s]');  xlabel(axV, '시간 [s]');  title(axV, 'D6 횡속 v_{cmd} vs v', 'FontSize', 9);
hXc = plot(axXY, NaN, NaN, '-',  'Color', cCmd, 'LineWidth', 1.0);
hX  = plot(axXY, NaN, NaN, '-',  'Color', cAct, 'LineWidth', 1.0);
hYc = plot(axXY, NaN, NaN, '--', 'Color', cCmd, 'LineWidth', 1.0);
hY  = plot(axXY, NaN, NaN, '--', 'Color', cAct, 'LineWidth', 1.0);
ylabel(axXY, '[m]');  xlabel(axXY, '시간 [s]');  title(axXY, 'D7 위치 (DP) 북 x · 동 y', 'FontSize', 9);
legend(axUc, {'명령', '실제'}, 'Location', 'northeast', 'FontSize', 7, 'Box', 'off', 'AutoUpdate', 'off');
legend(axXY, {'x_{cmd} 북', 'x', 'y_{cmd} 동', 'y'}, 'Location', 'northwest', 'FontSize', 7, 'Box', 'off', ...
       'AutoUpdate', 'off', 'NumColumns', 2);
%  축 범위를 고정 — 자동 범위면 그릴 때마다 눈금·배치를 다시 계산해 느려짐 (M19 실측 평균 115 ms)
set(axCtl, 'XLim', [0 900], 'XLimMode', 'manual', 'YLimMode', 'manual');
set(axP, 'YLim', [-200 200]);  set(axUc, 'YLim', [-1 2.5]);  set(axV, 'YLim', [-1 1]);  set(axXY, 'YLim', [-25 30]);
for kk = 1:4, disableDefaultInteractivity(axCtl(kk)); end

H = struct('fig', fig, 'gx', gx, 'W', W, 'hGate', hGate, 'hTrail', hTrail, 'hHull', hHull, ...
    'hHead', hHead, 'hContact', hContact, 'hState', hState, 'hInfo', hInfo, 'hTime', hTime, ...
    'hGateTxt', hGateTxt, 'hCont', hCont, 'axCtl', axCtl, 'axP', axP, ...
    'hPc', hPc, 'hPs', hPs, 'hUc', hUc, 'hU', hU, 'hVc', hVc, 'hV', hV, ...
    'hXc', hXc, 'hX', hX, 'hYc', hYc, 'hY', hY, ...
    'stNames', {stNames}, 'basemap', bmUsed);
setappdata(0, 'TP_gcs', H);
drawnow;
end
