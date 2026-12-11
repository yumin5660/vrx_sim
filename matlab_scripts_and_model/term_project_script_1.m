clc; clear all; close all;

%% Waypoint coordinates
%           출발   WP1   도킹관찰  도크서쪽  경유   WP2    종료게이트 너머
wp_north = [ -32    10    12        18        0     -14    -39 ];   % 웨이포인트 x (북쪽) [m]
wp_east  = [   0     0     0       -15      -20     -20    -76 ];   % 웨이포인트 y (동쪽) [m]
%   2026-12-05: 경유점 ENU (-20, 0) 추가 (사용자 결정). M14 노랑 → WP2 이동 중 진입 게이트 빨강 부표(동 -30, 북 -10) 접촉
%   경유 → WP2 직선(동 -20)은 그 부표에서 10 m. WP2 번호 5 → 6, 종료 6 → 7 (TP_mission/apply_via_wp.m)
wp_via = 5;   % 실제로 지나야 하는 WP 번호: 그 구간은 점 정조준 + 원(R_LOS) 판정 (GuidanceLaw)
%   (이전 W09 값: wp_north = [0 60 125], wp_east = [0 -9 -9])

%% Guidance coeff
guidance_mode = 2;      % 1 = atan2 유도,  2 = LOS 유도
Delta         = 10;     % lookahead distance [m]  (LOS 만 사용)
R_LOS         = 5;      % 웨이포인트 수락반경 [m]
sw_mode       = 1;      % 전환 판정.  1 = 경로 방향 (d - x_e < R),  2 = 수락 원
u_ref         = 1.5;    % 목표 속도 [m/s]
oa_timeout = 0.5;       % /vfh/command 를 몇 초 못 받으면 LOS 로 되돌릴 것인가 [s]


%% Heading controller coeff
%   tau_N = Kp_psi * ssa(psi_ref - psi) - Kd_psi * r
Kp_psi = 400;   Kd_psi = 200;

%% Surge velocity controller coeff
Kp_u = 300;     Ki_u = 100;
Kb   = Ki_u / Kp_u;     % anti-windup 되감기 이득 [1/s]

%% Sway velocity controller coeff
Kp_v = 500;

%% Main thruster coeff
half_beam = 1.027135;   % 선미 좌·우 추진기의 좌우 반폭 [m]
F_max     = 500;        % 선미 추진기 추력 포화 [N]

%% Bow thruster coeff
l_bow     = 0.75;       % 선수추진기의 x 위치 [m] (무게중심에서 앞으로)
F_bow_max = 250;        % 선수추진기 추력 포화 [N]

%% Control allocation parameters
alloc_prm = [half_beam; l_bow; F_max; F_bow_max];

m_usv  = 226.5;  Izz = 653;
Xu = 100;  Xuu = 150;
Yv = 100;  Yvv = 100;
Nr = 800;  Nrr = 800;

current_speed     = 0.0;
current_direction = 0.0;

origin_north =  0;
origin_east  = 0;

path_north0 =  0;   % 경로 원점의 월드 좌표 (ENU y = NED 북쪽) [m]
path_east0  = 0;   % 경로 원점의 월드 좌표 (ENU x = NED 동쪽) [m]

psi_init = atan2(wp_east(2)-wp_east(1), wp_north(2)-wp_north(1));
x0 = [0.1; 0; 0; 0; 0; psi_init];

Ts_ctrl = 0.05;                          % 제어 주기 [s]
beta_c  = deg2rad(current_direction);

usv_p = [m_usv; Izz; Xu; Xuu; Yv; Yvv; Nr; Nrr; half_beam; l_bow];

%% Guidance mode switch
if guidance_mode == 1
    mode_name = 'atan2';
else
    mode_name = 'LOS';
end

%% ROS domain
ros_domain_id = '11';
setenv('ROS_DOMAIN_ID', ros_domain_id);

%% Docking (sway, starboard side)
dock_obs = [14 0  wp_north(2) wp_east(2) 4.5];   % 관찰점 [북 동], 피할 WP1 부표 [북 동 반경] [m]


%% Dynamic positioning (WP1·WP2) — 2026-11-26 (TP_mission/apply_dp_offset.m)
%      [Kx   Ky   umax vmax d_off d_pass]
P_dp = [0.3  0.3  0.4  0.3  4.0   2.3];   % d_off 3.5 → 4.0 (오프라인: 3.5 는 WP2 접근 때 선체 모서리 여유가 거의 없음)
%   목표점 = 들어온 쪽 d_off. 거기서 다음 WP 로 가는 직선이 부표에서 d_pass 안이면 옆(다음 WP 쪽)
%   선수각 = 목표점에서 다음 WP 쪽 (M5: 남향 유지 → WP2 뒤 진입 게이트를 못 봄)
%   결과: WP1 = 서쪽 옆 (다음이 정북 관찰점), WP2 = 북쪽 + 서남서를 봄
%   d_off 3.5 : WP 중심(표시 부표 r 0.5, 충돌체 있음) 앞에 섬. 선체 반길이 2.45 + 0.5 + 여유 0.55. 판정 반경 5 m 안
%        [Kx   Ky   u_far u_dock v_max v_enter d_wall]
P_dock = [0.4  0.5  0.5   0.15   0.6   0.55    3.3];   % 2026-11-25 VRX: v_enter 0.40 은 실제 v 평균 0.27 (P 만이라 처짐) → 0.55
%   u_dock 0.15 : 채점 max|u| ≤ 0.25 여유,  v_enter 0.4 : |v|>0.3 이 2 s 이상
%   d_wall 3.3  : 안쪽 벽에서 배 중심까지 (반폭 1.23 + 여유 2 m)

%% Loitering (탐색 부표 1바퀴) — 2026-11-26
%   어느 부표·방향은 Python(/usv/search/target, 월드 ENU [valid E N dir color])이 준다. 여기 값은 유도용
%   pc 는 TP_loiter/loiter_sim_offline.m 비교(0.15/0.2/0.3) → 0.2: 반경 오차 평균 0.48 m, 1바퀴 52 s
%        [rd  pc   u_orbit u_far req_turns tol_frac scan_deg]
P_loit = [3.75 0.3 1.2     2.0   1.05      0.4      30];
%   2026-12-05 최고 속도 (TP_loiter/loiter_speed_sweep.m, 사용자 요청): u_orbit 1.5 부터는 반경이 4.1~6.9 m 로 출렁여 탈락 → 1.2 가 최고
%     빠를수록 선수각 지연으로 궤도가 부풂 → 명령 반경 rd 3.75 로 실제 평균 5.27~5.39 m (오프라인, 0.7 일 때 오프라인 5.47 = VRX 5.48)
%     tol 0.4 × 3.75 = 1.5 m (세기 시작 띠는 그대로). 3색 done 합 251 → 146 s (오프라인), 한 바퀴 52 → 28 s
%     VRX 에서 반경이 어긋나면 한 단계 아래: [4.0 0.3 1.0 2.0 1.05 0.375 30]
%   이전 값: [5 0.2 0.7 1.0 1.05 0.3 30]
%   3색 선회 (2026-12-04, 요구조건 A5·B2): 부표 셋을 차례로 1바퀴씩. 색 번호 1 빨강 2 초록 3 노랑
%   차트가 /usv/cmd/search_color 로 지금 색을 보내고, ROS vrx_search_target 이 그 색을 찾음 (TP_mission/apply_search3.m)
search_order = [1 2 3];   % 빨강 → 초록 → 노랑 (빨강 다음 초록이 26 m, 노랑 다음 WP2 가 23 m)
%   rd 5 : 규정 궤도 반경.  req 1.05 : 1바퀴(채점) + 여유.  scan 30° : 목표를 못 봤을 때 제자리 회전

%% 실행 시간 · 종료 (모델 StopTime = T_run, AutoStop 이 stop_hold 를 씀) — 2026-11-25 추가
% T_run     = 900;    % 규정 제한시간 15분 [s]
T_run = 600;
stop_hold = 10;     % 임무가 끝난 뒤 더 도는 시간 [s] (W09_setup 값)

%% Docking 잠금 검사 — 2026-11-25 (움직이는 중 잠기면 엉뚱한 베이 · 기운 축이 나와 벽에 부딪혔음)
%         [축 허용 deg, 안쪽벽 북 최소, 최대 m, 관찰점 정착 시간 s]
dock_chk = [15        26            32           3];

%% GCS
addpath(fullfile(fileparts(mfilename('fullpath')), 'TP_gcs'));
gcs_on    = double(usejava('desktop') || strcmp(getenv('TP_GCS'), '1'));   % matlab -batch 에서는 0 (TP_GCS=1 이면 켬)
gcs_Ts    = 0.1;                          % 기록·판정 주기 [s] (ground truth 10 Hz 와 같음)
gcs_every = 2.0;                          % 다시 그리는 주기 [s] — 시뮬이 처지면 2.0
if gcs_on, gcs_init; end

%% 실시간 페이싱 — 2026-11-26 (M6 과 같은 조건)
%   저장된 모델은 EnablePacing off → 그대로 돌리면 Simulink 가 실시간보다 빨리 돌아 ROS·Gazebo 와 어긋남
%   0.8 : 시험(M1~M6)에서 쓴 값. 모델을 메모리에 올려 설정만 바꿈 (저장 안 함)
pacing_rate = 0.8;
load_system('term_project_simulink_1');
set_param('term_project_simulink_1', 'EnablePacing', 'on', 'PacingRate', num2str(pacing_rate));
