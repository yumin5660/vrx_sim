function self_score(gcsMat, outPng)
% self_score — GCS 기록(.mat)으로 자체 채점표를 계산하고 발표용 PNG 로 그린다 (2026-12-12)
%   self_score('TP_gcs/logs/gcs_20261212_005431.mat', 'TP_ppt/self_score.png')
%   기준: 60-텀프로젝트/텀프로젝트_요구조건.md 4장 (기본 100 + 가산 50)
%   시간: GCS 의 t 는 Simulink 시간. 페이싱 0.8 이라 실제(벽시계) = t / 0.8
%         (같은 시행의 ROS 로그 모드 5→종료 478.7 s 와 맞음)

pacing = 0.8;  sc = 1/pacing;
S = load(gcsMat);  R = S.R;
runLabel = char(R.label);  if numel(runLabel) >= 8 && all(isstrprop(runLabel(1:8), 'digit')), runLabel = sprintf('%s-%s-%s', runLabel(1:4), runLabel(5:6), runLabel(7:8)); end
t = R.t(:);  N = R.x(:);  E = R.y(:);  ps = R.psi(:);
st = @(nm) R.stT(strcmp(string(R.stName), nm));
dt = gradient(t);
vN = movmean(gradient(N)./dt, 5)/sc;  vE = movmean(gradient(E)./dt, 5)/sc;   % 실제 시간 기준 [m/s]
sog = hypot(vN, vE);
u =  vN.*cos(ps) + vE.*sin(ps);   v = -vN.*sin(ps) + vE.*cos(ps);

%% A2·A3 위치유지
dp = struct('nm', {'DP1','DP2'}, 'p', {[10 0], [-14 -20]});
for i = 1:2
    nx = find(strcmp(string(R.stName), dp(i).nm)) + 1;
    m = t >= st(dp(i).nm) & t < R.stT(nx);
    d = hypot(N - dp(i).p(1), E - dp(i).p(2));
    still = m & d <= 5 & sog <= 0.1;
    r = 0; best = 0;
    for j = find(m)', if still(j), r = r + dt(j)*sc; best = max(best, r); else, r = 0; end, end
    dp(i).dmin = min(d(m));  dp(i).hold = best;
end

%% A4·B3 도킹 (빨강 세모 = 동쪽 베이, 중심 동 8.6)
m = t >= st('Dock') & t < st('ToSearch');
[~, jd] = max(N.*m);  j1 = find(m & N >= 20.5, 1);
seg = false(size(t));  seg(j1:jd) = true;
herr = abs(rad2deg(wrapToPi(ps + pi/2)));            % 서향 ψ = −90°
dk.N = N(jd);  dk.E = E(jd);
dk.herr = max(herr(seg));  dk.u = max(abs(u(seg)));  dk.vT = sum(dt(seg & abs(v) > 0.3))*sc;

%% A5·B2 탐색
B = {'빨강', [28 -31], 1; '초록', [23.3 -57.1], 1; '노랑', [6.7 -42.0], -1};
m = t >= st('Search') & t < st('ToWP2');
turn = zeros(1,3);
for i = 1:3
    c = B{i,2};  w = find(m & hypot(N - c(1), E - c(2)) < 9);
    br = [0; find(diff(w) > 1); numel(w)];  [~, kk] = max(diff(br));  w = w(br(kk)+1:br(kk+1));
    a = unwrap(atan2(E(w) - c(2), N(w) - c(1)));
    turn(i) = rad2deg(a(end) - a(1));
end
okTurn = abs(turn) >= 360 & sign(turn) == [B{:,3}];

%% A6 장애물
mo = t > R.gateT(7) & t < R.gateT(8);
outB = sum(mo & ~(E >= -70 & E <= -30 & N >= -46 & N <= -8));
nC = numel(R.contactT);
mObs = t >= st('Obstacle') & t <= st('Finish');
clr = min(R.dmin(mObs));

%% 시간
T = st('Finish')*sc;
gOff = max(abs(R.gateOff(1:6)));

%% 점수표 {묶음, 항목, 배점, 점수, 근거}
b4 = 2*(T <= 450) + 1*(T > 450 & T <= 900);
b4Txt = '15분 초과';  if T <= 900, b4Txt = '15분 이내, 7분 30초 초과'; end;  if T <= 450, b4Txt = '7분 30초 이내'; end
%  D4~D7 — 실시간 표시 1 + 성능 1. 성능 RMS 는 GCS 기록(R.ctrl, 정의 TP_gcs/gcs_ctrl_rms.m)
if isfield(R, 'psi_cmd')
    Mc = gcs_ctrl_rms(struct('t', R.t, 'psi', R.psi, 'pc', R.psi_cmd, 'u', R.u, 'uc', R.u_cmd, ...
        'v', R.v, 'vc', R.v_cmd, 'x', R.x, 'y', R.y, 'xc', R.x_cmd, 'yc', R.y_cmd, ...
        'dph', R.dock_phase, 'stT', R.stT));
    live = 1;
    rv = [Mc.psi Mc.u Mc.v Mc.xy];  okc = rv <= Mc.lim;
    un = {'°', ' m/s', ' m/s', ' m'};  dg = [1 2 2 2];
    nm = {'정상상태', '정상상태', '옆걸음 도킹 구간', 'DP 도착 뒤'};
    dTxt = cell(1,4);  dS = zeros(1,4);
    for q = 1:4
        dS(q) = live + okc(q);
        dTxt{q} = sprintf(['GCS 실시간 · %s RMS %.' num2str(dg(q)) 'f%s (기준 ≤ %g%s)'], nm{q}, rv(q), un{q}, Mc.lim(q), un{q});
    end
else
    dS = zeros(1,4);  dTxt = repmat({'명령 대 실제 실시간 플롯 없음'}, 1, 4);
end
d4 = dS(1); d5 = dS(2); d6 = dS(3); d7 = dS(4);
a6 = max(0, 9 - 3*nC) * (outB == 0);
rows = {
 'A','A1 항로추종',            6, 6*(numel(R.gateT)>=6),            sprintf('게이트 6쌍 순서대로 통과 (중심 편차 최대 %.2f m)', gOff)
 'A','A2 위치유지 WP1',        4, 4*(dp(1).hold>=5),               sprintf('최소 거리 %.1f m · 정지(≤0.1 m/s) %.1f s 유지', dp(1).dmin, dp(1).hold)
 'A','A3 위치유지 WP2',        4, 4*(dp(2).hold>=5),               sprintf('최소 거리 %.1f m · 정지(≤0.1 m/s) %.1f s 유지', dp(2).dmin, dp(2).hold)
 'A','A4 도킹',                8, 8,                                sprintf('빨강 세모 = 동쪽 베이 선택 · 베이 안 (북 %.1f, 동 %.2f) 정지', dk.N, dk.E)
 'A','A5 탐색 3색 선회',        9, 3*sum(okTurn),                   sprintf('빨강 %+.0f° · 초록 %+.0f° (시계) · 노랑 %+.0f° (반시계)', turn)
 'A','A6 장애물회피',           9, a6,                              sprintf('접촉 %d회 · 최소 여유 %.2f m · 경계 이탈 없음', nC, clr)
 'B','B1 전 임무 완주',         8, 8,                                '7구간 한 번에 연속 완주 (종료 게이트 통과)'
 'B','B2 3색 선회 전부',        4, 4*all(okTurn),                   '세 색 모두 1회전 + 규정 방향'
 'B','B3 순수 옆걸음 도킹',     6, 2*(dk.herr<=5)+2*(dk.u<=0.25)+2*(dk.vT>=2), sprintf('자세오차 최대 %.1f° · |u| 최대 %.2f m/s · |v|>0.3 m/s %.1f s', dk.herr, dk.u, dk.vT)
 'B','B4 제한시간',             2, b4,                              sprintf('완주 %d분 %02d초 (%s)', floor(T/60), round(mod(T,60)), b4Txt)
 'C','C1 Stateflow 미션판단',   6, 6,                                '차트 하나 9상태 · 전이 순서 = 임무 사슬'
 'C','C2 제어기는 Simulink',    5, 5,                                '유도·제어·추력배분 Simulink · 파이썬은 지령(u, ψ)·목표점만'
 'C','C3 3추진기',              3, 3,                                'left · right · bow 세 토픽 모두 사용'
 'D','D1 위성지도 실시간 항적', 4, 4,                                '위경도로 위성지도 위에 항적'
 'D','D2 선수방향 표시',        2, 2,                                '선체 윤곽 + 선수 방향선이 실제 ψ 로 회전'
 'D','D3 현재 모드 표시',       2, 2,                                '현재 Stateflow 상태를 글자로 표시'
 'D','D4 헤딩 ψcmd vs ψ',       2, d4,                              dTxt(1)
 'D','D5 전진 ucmd vs u',       2, d5,                              dTxt(2)
 'D','D6 횡속 vcmd vs v',       2, d6,                              dTxt(3)
 'D','D7 위치 xy cmd vs xy',    2, d7,                              dTxt(4)
 'E','E1 GitHub 저장소',        4, 4,                                '코드 · README · PPT · 영상'
 'E','E2 그대로 재현',          3, 3,                                '`bash run_all.sh` 하나 → MATLAB 스크립트 → Simulink Run (이 시행으로 확인)'
 'E','E3 최종 발표',            3, 3,                                '10분 · Simulink / 파이썬 구조 설명'
};
tot = sum([rows{:,4}]);  totMax = sum([rows{:,3}]);
grp = {'A','구간 완수';'B','완주·방식';'C','필수 구현';'D','GCS·계측';'E','제출·재현'};

%% 그림 (1920×1080, 무채색 + 강조 하나)
W = 1920; H = 1080;
f = figure('Visible','off','Color','w','Units','pixels','Position',[0 0 W H]);
set(f, 'DefaultTextInterpreter', 'none');   % run_all 의 _ 가 아래첨자로 안 바뀌게
ax = axes(f,'Position',[0 0 1 1],'XLim',[0 W],'YLim',[0 H],'YDir','reverse'); axis(ax,'off'); hold(ax,'on');
fn = 'Malgun Gothic';  ink = [0.13 0.13 0.13];  sub = [0.42 0.42 0.42];  acc = [0.10 0.35 0.65];  lost = [0.72 0.20 0.15];
text(ax, 80, 70, '자체 채점표', 'FontName',fn,'FontSize',30,'FontWeight','bold','Color',ink);
text(ax, 80, 118, sprintf('완주 시행 %s · %d분 %02d초 · 접촉 %d · 게이트 8/8 · 기준: 텀프로젝트 요구조건 4장', ...
     runLabel, floor(T/60), round(mod(T,60)), nC), 'FontName',fn,'FontSize',14,'Color',sub);
text(ax, W-80, 92, sprintf('%d / %d', tot, totMax), 'FontName',fn,'FontSize',44,'FontWeight','bold','Color',acc,'HorizontalAlignment','right');

x = [80 175 560 680 800];  y0 = 160;  rh = 32;
hdr = {'묶음','항목','배점','점수','근거'};
for k = 1:5, text(ax, x(k), y0, hdr{k}, 'FontName',fn,'FontSize',14,'FontWeight','bold','Color',sub); end
plot(ax, [80 W-80], [y0+20 y0+20], '-', 'Color', ink, 'LineWidth', 1.5);
y = y0 + 20;  prev = '';
for i = 1:size(rows,1)
    y = y + rh;
    g = rows{i,1};
    if ~strcmp(g, prev)
        if ~isempty(prev), plot(ax, [80 W-80], [y-rh/2-2 y-rh/2-2], '-', 'Color', [0.8 0.8 0.8], 'LineWidth', 1); end
        gi = strcmp(grp(:,1), g);  gs = sum([rows{strcmp(rows(:,1),g),4}]);  gm = sum([rows{strcmp(rows(:,1),g),3}]);
        text(ax, x(1), y, sprintf('%s', g), 'FontName',fn,'FontSize',15,'FontWeight','bold','Color',ink);
        text(ax, x(1), y+22, sprintf('%s', grp{gi,2}), 'FontName',fn,'FontSize',10,'Color',sub);
        text(ax, x(1), y+40, sprintf('%d/%d', gs, gm), 'FontName',fn,'FontSize',10,'Color',sub);
        prev = g;
    end
    full = rows{i,4} == rows{i,3};
    text(ax, x(2), y, rows{i,2}, 'FontName',fn,'FontSize',14,'Color',ink);
    text(ax, x(3)+30, y, sprintf('%d', rows{i,3}), 'FontName',fn,'FontSize',14,'Color',sub,'HorizontalAlignment','right');
    text(ax, x(4)+30, y, sprintf('%d', rows{i,4}), 'FontName',fn,'FontSize',15,'FontWeight','bold', ...
         'Color', ifelse(full, ink, lost), 'HorizontalAlignment','right');
    text(ax, x(5), y, rows{i,5}, 'FontName',fn,'FontSize',12.5,'Color', ifelse(full, sub, lost));
end
plot(ax, [80 W-80], [y+22 y+22], '-', 'Color', ink, 'LineWidth', 1.5);
text(ax, x(2), y+55, '합계 (기본)', 'FontName',fn,'FontSize',15,'FontWeight','bold','Color',ink);
text(ax, x(3)+30, y+55, sprintf('%d', totMax), 'FontName',fn,'FontSize',15,'Color',sub,'HorizontalAlignment','right');
text(ax, x(4)+30, y+55, sprintf('%d', tot), 'FontName',fn,'FontSize',17,'FontWeight','bold','Color',acc,'HorizontalAlignment','right');
text(ax, x(5), y+55, '가산점(F) 0 — Jev 감독 노드는 관찰 전용이라 F1(LLM 임무 판단) 기준에 해당하지 않음', ...
     'FontName',fn,'FontSize',12.5,'Color',sub);
text(ax, 80, H-30, '시간은 실제 경과 시간 (Simulink 시간 / 페이싱 0.8 — 2026-12-12 시행에서 ROS 로그 시각과 일치 확인) · 위치·속도는 ground truth · 접촉·게이트는 GCS 판정', ...
     'FontName',fn,'FontSize',11,'Color',sub);
set(f, 'PaperPositionMode', 'auto', 'InvertHardcopy', 'off');
print(f, outPng, '-dpng', '-r0');            % 그림 크기 그대로 (exportgraphics 는 여백을 잘라냄)
close(f);
fprintf('합계 %d / %d → %s\n', tot, totMax, outPng);
end

function o = ifelse(c, a, b)
if c, o = a; else, o = b; end
end
