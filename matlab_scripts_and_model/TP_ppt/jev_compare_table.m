function jev_compare_table(outPng)
%JEV_COMPARE_TABLE  부록 — Jev(LLM) 갇힘 판단 대 규칙 판정 비교표 그림 (PPT 부록 장)
%
%   jev_compare_table('TP_ppt/jev_compare.png')
%
%   숫자는 WSL ~/capstone_ws/logs/jev/jev_*.csv (감독 노드 기록) 에서 TP_ppt/jev/*.py 로 뽑은 것:
%     jev_compare.py  trap 주입 구간 감지·지연, API 가용성·지연
%     jev_events.py   trap 밖 경보 사건 목록 → 실제 끼임 / 의도한 감속 으로 나눔 (세션 기록과 대조)
%     jev_onset.py    실제 끼임 사건의 첫 경보 시각, 감속 오경보 길이
%   규칙 = rule_stuck (|10 s 평균 전진 추력| > 100 N 이고 효율 < 0.3 이 5 s 계속), Jev = stuck_p ≥ 0.7. 두 판정은 같은 tick 의 같은 특징으로 냄.
%   가산점 F1(자연어 지시 → Stateflow) 이 아님 — 그래서 채점표 F 는 0.

if nargin < 1, outPng = fullfile(fileparts(mfilename('fullpath')), 'jev_compare.png'); end
W = 1920; H = 1080;
f = figure('Visible','off','Color','w','Units','pixels','Position',[0 0 W H]);
set(f, 'DefaultTextInterpreter', 'none');
ax = axes(f,'Position',[0 0 1 1],'XLim',[0 W],'YLim',[0 H],'YDir','reverse'); axis(ax,'off'); hold(ax,'on');
fn = 'Malgun Gothic';  ink = [0.13 0.13 0.13];  sub = [0.42 0.42 0.42];  acc = [0.10 0.35 0.65];  bad = [0.72 0.20 0.15];

text(ax, 80, 70, '부록 — Jev(LLM) 갇힘 판단 대 규칙 판정', 'FontName',fn,'FontSize',28,'FontWeight','bold','Color',ink);
text(ax, 80, 115, ['감독 노드 기록 18 시행 (2026-12-01 ~ 12-12, 응답 45,009 회) · 1 Hz · 같은 특징(추력·이동 효율·라이다)으로 두 판정을 나란히 기록 · ' ...
    '가산점 F 미신청 (F1 은 자연어 지시 → Stateflow)'], 'FontName',fn,'FontSize',12.5,'Color',sub);

%% 표 1 — 감지
y = 175;
y = hdr(ax, y, '① 감지 — 실제로 갇힌 사건', {'사건', '규칙', 'Jev', '비고'}, [80 560 820 1080], fn, sub, ink, W);
R1 = {
 'M14 (12-04)  DP2 에서 부표에 끼임',          '감지',            '감지 · 6 s 먼저',   ''
 'M19 (12-06)  게이트 부표 충돌',              '감지',            '감지 · 5 s 먼저',   ''
 'M19 (12-11)  탐색 중 도크 벽',               '감지',            '감지 · 6 s 먼저',   ''
 '갇힘 주입 #1 (12-01, push 25 s)',            '18 s 뒤',         '13 s 뒤',           'trap 주입기가 장애물 쪽으로 밀어붙임'
 '갇힘 주입 #2 (12-02, push 23 s)',            '놓침',            '22 s 뒤',           ''
 '맴돌기 주입 ×2 (wiggle 30 s)',               '놓침 2',          '놓침 2',            '둘 다 못 잡음'
};
for i = 1:size(R1,1)
    y = y + 34;
    text(ax, 80,  y, R1{i,1}, 'FontName',fn,'FontSize',13,'Color',ink);
    text(ax, 560, y, R1{i,2}, 'FontName',fn,'FontSize',13,'Color',col(R1{i,2}));
    text(ax, 820, y, R1{i,3}, 'FontName',fn,'FontSize',13,'FontWeight','bold','Color',col(R1{i,3}));
    text(ax, 1080, y, R1{i,4}, 'FontName',fn,'FontSize',12,'Color',sub);
end
y = y + 36;
text(ax, 80, y, '갇힘 감지  규칙 4 / 5 · Jev 5 / 5     맴돌기 감지  규칙 0 / 2 · Jev 0 / 2', 'FontName',fn,'FontSize',13.5,'FontWeight','bold','Color',acc);

%% 표 2 — 오경보
y = y + 58;
y = hdr(ax, y, '② 오경보 — 갇히지 않았는데 울림 (감독 노드 v2·v3)', {'상황', '규칙', 'Jev', '비고'}, [80 560 820 1080], fn, sub, ink, W);
R2 = {
 'DP1 · 도킹 도착 때 후진 제동 (5 시행)',   '4 건 · 41 s',  '5 건 · 75 s',  '의도한 감속을 갇힘으로 봄 — Jev 가 더 오래 울림'
 '부표 게이트 통과 중',                     '0 건',         '1 건 · 1 s',   ''
 '맴돌기 판정',                             '1 건',         '4 건',         ''
 '(v1, 12-01) 도킹 관찰점 대기',            '0 건',         '6 건',         'v2 에서 추력 특징을 넣어 없앰'
};
for i = 1:size(R2,1)
    y = y + 34;
    text(ax, 80,  y, R2{i,1}, 'FontName',fn,'FontSize',13,'Color',ink);
    text(ax, 560, y, R2{i,2}, 'FontName',fn,'FontSize',13,'Color',ink);
    text(ax, 820, y, R2{i,3}, 'FontName',fn,'FontSize',13,'FontWeight','bold','Color',ink);
    text(ax, 1080, y, R2{i,4}, 'FontName',fn,'FontSize',12,'Color',sub);
end

%% 표 3 — 운용
y = y + 58;
y = hdr(ax, y, '③ 운용', {'항목', '규칙', 'Jev', '비고'}, [80 560 820 1080], fn, sub, ink, W);
R3 = {
 '응답 지연 (중앙값 / 95%)',  '0 ms',     '12-01~06  약 400 / 460 ms · 12-11~12  약 200 / 320 ms', ''
 '물어본 tick 중 답 받음',    '100 %',    '99.2 %  (45,009 / 45,385)',   '못 받음: 앞 호출 대기로 건너뜀 0.7 % · 연결 오류 13 회'
};
for i = 1:size(R3,1)
    y = y + 34;
    text(ax, 80,  y, R3{i,1}, 'FontName',fn,'FontSize',13,'Color',ink);
    text(ax, 560, y, R3{i,2}, 'FontName',fn,'FontSize',13,'Color',ink);
    text(ax, 820, y, R3{i,3}, 'FontName',fn,'FontSize',13,'FontWeight','bold','Color',ink);
    if ~isempty(R3{i,4}), text(ax, 1180, y, R3{i,4}, 'FontName',fn,'FontSize',12,'Color',sub); end
end

%% 결론
y = y + 62;
plot(ax, [80 W-80], [y-26 y-26], '-', 'Color', ink, 'LineWidth', 1.2);
text(ax, 80, y, ['정리 — Jev 는 실제 끼임 3 건을 모두 5~6 s 먼저 잡았는데, 이것은 거의 규칙의 5 s 지속 조건 만큼임. 규칙이 놓친 주입 1 건은 잡음. ' ...
    '대신 의도한 감속에서 더 자주·오래 울림.'], 'FontName',fn,'FontSize',13.5,'Color',ink);
text(ax, 80, y+30, ['→ 단독으로 제어에 쓰지 않고, 갇힘 회복(rw_front) 시작 조건을 "규칙 AND Jev stuck_p ≥ 0.7" 교차 확인으로만 씀 ' ...
    '(Jev 응답이 3 s 넘게 없으면 규칙만).'], 'FontName',fn,'FontSize',13.5,'Color',ink);
text(ax, 80, H-30, ['사건 수가 적음 (실제 끼임 3 · 주입 4) · 정답은 trap 주입 구간과 세션 기록(사고 시각)으로 붙임 · ' ...
    '두 판정이 같은 특징을 봄 · 규칙은 |추력| > 100 N · 효율 < 0.3 이 5 s 계속될 때 · 모드 바뀐 뒤 10 s 는 둘 다 판정 안 함'], 'FontName',fn,'FontSize',11,'Color',sub);

set(f, 'PaperPositionMode', 'auto', 'InvertHardcopy', 'off');
print(f, outPng, '-dpng', '-r0');  close(f);
fprintf('→ %s\n', outPng);

    function c = col(s)
        if contains(s, '놓침'), c = bad; else, c = ink; end
    end
end

function y = hdr(ax, y, ttl, cols, xs, fn, sub, ink, W)
text(ax, 80, y, ttl, 'FontName',fn,'FontSize',16,'FontWeight','bold','Color',ink);
y = y + 36;
for k = 1:numel(cols), text(ax, xs(k), y, cols{k}, 'FontName',fn,'FontSize',12,'FontWeight','bold','Color',sub); end
plot(ax, [80 W-80], [y+14 y+14], '-', 'Color', ink, 'LineWidth', 1.2);
y = y + 4;
end
