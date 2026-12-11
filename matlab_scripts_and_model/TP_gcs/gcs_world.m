function W = gcs_world()
%GCS_WORLD  해양누리 월드의 물체 표 — GCS 표시·심판 판정 전용 (제어에는 쓰지 않음)
%
%   W = gcs_world();
%
%   좌표는 전부 NED [북 동] [m], 월드 원점 기준 (origin_* = path_*0 = 0 이라 모델의 x_n·y_n 과 같음)
%   원본: WSL ~/capstone_ws/src/term_project/TP_haeyang/make_haeyang_world.py
%         (GATES 385행 · SEARCH 408 · WP2 412 · OBS 415~451 · 도킹 214~236 · 반경 86~132)
%   월드 원점 위경도: haeyangnuri.sdf 321~328 행
%
%   돌려주는 것
%     lla0            [위도 경도 0]
%     circ   [n 3]    원형 물체 [북 동 반경]      circName{n}, circCol(n,:)
%     seg    [m 5]    막대 물체 [북0 동0 북1 동1 반폭] (차단벽·도킹 벽)   segName{m}
%     gates  struct   통과 판정선 — name, p0, p1 ([북 동]), dir (통과 방향 단위벡터 NED)
%     rope   [k 4]    장애물 경계 로프 [북0 동0 북1 동1] (충돌체 없음, 표시만)
%     wpRing [2 3]    WP1·WP2 위치유지 링 [북 동 반경]
%     HL, HB          선체 반길이·반폭 [m] (TP_test/eval_obs.py 와 같은 값)

RED = [0.85 0.05 0.05];  GREEN = [0.05 0.60 0.10];  YELLOW = [0.95 0.85 0.05];
ORANGE = [0.95 0.45 0.10];  WHITE = [0.93 0.93 0.93];

W.lla0 = [35.1862095 128.5665903 0];
W.HL = 2.45;  W.HB = 1.23;

circ = zeros(0,3);  name = {};  col = zeros(0,3);
    function add(n_, e_, r_, nm_, c_)
        circ(end+1,:) = [n_ e_ r_];  name{end+1} = nm_;  col(end+1,:) = c_;
    end

%% 항로추종 게이트 6쌍 — (북, 반폭, 중심 동). 우현 빨강 = 동쪽
GATES = [-26.0 4.5  0.0
         -20.5 4.0  2.6
         -15.0 4.0  2.6
          -9.5 4.0  0.0
          -4.0 4.0 -2.6
           1.5 4.5 -2.6];
gates = struct('name',{},'p0',{},'p1',{},'dir',{});
for i = 1:6
    gy = GATES(i,1);  hw = GATES(i,2);  cx = GATES(i,3);
    add(gy, cx+hw, 0.75, sprintf('게이트%d 빨강', i), RED);
    add(gy, cx-hw, 0.75, sprintf('게이트%d 초록', i), GREEN);
    gates(end+1) = struct('name', sprintf('게이트 %d', i), ...
        'p0', [gy cx-hw], 'p1', [gy cx+hw], 'dir', [1 0]);   %#ok<AGROW> 북진
end

%% WP 표식 부표 (r 0.5, 충돌체 있음) + 위치유지 링 (r 5, 충돌체 없음)
add(10, 0, 0.5, 'WP1 부표', ORANGE);
add(-14, -20, 0.5, 'WP2 부표', ORANGE);
W.wpRing = [10 0 5; -14 -20 5];

%% 탐색 부표 — 원기둥 r 0.6
add(28, -31, 0.6, '탐색 빨강', RED);
add(23, -57, 0.6, '탐색 초록', GREEN);
add(7, -42, 0.6, '탐색 노랑', YELLOW);

%% 장애물 구간 — 돔 r 0.9, 기둥 r 0.7
DOMES = [-34.5 -12.0; -43.5 -42.0; -52.5 -12.0; -61.5 -42.0; -32.3 -26.0; ...
         -32.3 -40.0; -48.0 -44.8; -57.0 -10.2; -66.0 -14.0];      % (동, 북)
for i = 1:size(DOMES,1), add(DOMES(i,2), DOMES(i,1), 0.9, sprintf('돔%d', i), WHITE); end
PILLARS = [-38.0 -8.6; -57.0 -45.4; -66.0 -8.6];
for i = 1:size(PILLARS,1), add(PILLARS(i,2), PILLARS(i,1), 0.7, sprintf('기둥%d', i), ORANGE); end

%% 진입·종료 게이트 (서진: 빨강이 북)
GATE_IN  = [-30 -10 -30 -20];   % (빨강 동, 북, 초록 동, 북)
GATE_OUT = [-70 -34 -70 -44];
add(GATE_IN(2),  GATE_IN(1),  0.75, '진입 빨강', RED);
add(GATE_IN(4),  GATE_IN(3),  0.75, '진입 초록', GREEN);
add(GATE_OUT(2), GATE_OUT(1), 0.75, '종료 빨강', RED);
add(GATE_OUT(4), GATE_OUT(3), 0.75, '종료 초록', GREEN);
gates(end+1) = struct('name', '진입 게이트', 'p0', [GATE_IN(4) GATE_IN(3)], ...
                      'p1', [GATE_IN(2) GATE_IN(1)], 'dir', [0 -1]);      % 서진
gates(end+1) = struct('name', '종료 게이트', 'p0', [GATE_OUT(4) GATE_OUT(3)], ...
                      'p1', [GATE_OUT(2) GATE_OUT(1)], 'dir', [0 -1]);

%% 차단벽 4 (동, 북, yaw[deg], 길이) — 각재 폭 0.9, 양 끝 펜더 r 0.9
BARRIERS = [-34.5 -33.5 91.2 22.0
            -43.5 -20.5 88.6 22.0
            -52.5 -33.5 91.6 22.0
            -61.5 -20.5 88.8 22.0];
seg = zeros(0,5);  segName = {};
for i = 1:4
    x = BARRIERS(i,1);  y = BARRIERS(i,2);  a = deg2rad(BARRIERS(i,3));  L = BARRIERS(i,4);
    dx = cos(a)*L/2;  dy = sin(a)*L/2;                           % ENU
    seg(end+1,:) = [y-dy x-dx y+dy x+dx 0.45];                   %#ok<AGROW> NED 로
    segName{end+1} = sprintf('차단벽%d', i);                     %#ok<AGROW>
    add(y-dy, x-dx, 0.9, sprintf('차단벽%d 펜더', i), WHITE);
    add(y+dy, x+dx, 0.9, sprintf('차단벽%d 펜더', i), WHITE);
end

%% 도킹 스테이션 — 베이 8 × 7, 벽 두께 0.6, 입구 북 22.5
BAY_W = 8.0;  BAY_D = 7.0;  WT = 0.6;  YIN = 22.5;
back_y = YIN + BAY_D + WT/2;  full_w = 3*BAY_W + 4*WT;
seg(end+1,:) = [back_y -full_w/2 back_y full_w/2 WT/2];  segName{end+1} = '도킹 뒷벽';
for off = [-1.5 -0.5 0.5 1.5]
    lx = off*(BAY_W + WT);
    seg(end+1,:) = [YIN lx YIN+BAY_D lx WT/2];               %#ok<AGROW>
    segName{end+1} = sprintf('도킹 칸막이(동 %+.1f)', lx);    %#ok<AGROW>
end

%% 장애물 경계 로프 (동, 북) — 넘으면 실격. 표시만
OX0 = -70; OX1 = -30; OY0 = -46; OY1 = -8;
R = [OX1 OY1 OX0 OY1; OX1 OY0 OX0 OY0; OX1 OY0 OX1 -21; OX1 -9 OX1 OY1; ...
     OX0 OY0 OX0 -45; OX0 -33 OX0 OY1];
W.rope = R(:, [2 1 4 3]);

W.circ = circ;  W.circName = name;  W.circCol = col;
W.seg = seg;    W.segName = segName;
W.gates = gates;
W.objName = [name, segName];          % 접촉 판정 순서 = circ 다음 seg
end
