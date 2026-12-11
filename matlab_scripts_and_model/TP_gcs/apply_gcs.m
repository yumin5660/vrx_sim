% apply_gcs.m — term_project_simulink_1 에 GCS 블록을 한 번 넣는다 (2026-12-11, B3)
%   >> cd TermProject;  run('TP_gcs/apply_gcs.m')
%
%   넣는 것 (맨 위 계층, 회색 = 로깅·표시)
%     From 10 개  x_n y_n psi u mode_sl wp_idx search_req oa_flag loit_turns dock_phase
%     Digital Clock (gcs_Ts) → MATLAB Function 'GCS'
%       gcs_on 이 0 이면 바로 돌아감. 아니면 coder.extrinsic('gcs_update') — 그림·판정은 MATLAB 쪽
%       샘플 시간 gcs_Ts (0.1 s). 출력 없음 → 제어 신호에 아무것도 안 들어감 (모니터링 전용)
%   모델 콜백
%     InitFcn  : 창이 없으면 gcs_init (시뮬 밖이므로 창을 만들어도 VRX 와 안 어긋남)
%     StopFcn  : gcs_finish (요약·PNG·MAT 저장)
%   백업 : term_project_simulink_1.slx.bak_20261211_pre_gcs
%   update / compile 은 하지 않음 (MCP 세션에서 ros2server 가 안 뜸)

mdl  = 'term_project_simulink_1';
root = fileparts(fileparts(mfilename('fullpath')));
src  = fullfile(root, [mdl '.slx']);
bak  = [src '.bak_20261211_pre_gcs'];
if ~exist(bak, 'file'), copyfile(src, bak); fprintf('백업 %s\n', bak); end
load_system(src);

if getSimulinkBlockHandle([mdl '/GCS']) > 0
    fprintf('이미 GCS 블록이 있음 — 지우고 다시 넣음\n');
    old = [find_system(mdl, 'SearchDepth', 1, 'Regexp', 'on', 'Name', '^GCS')];
    for k = 1:numel(old)
        lh = get_param(old{k}, 'LineHandles');
        delete_line([lh.Inport(lh.Inport > 0) lh.Outport(lh.Outport > 0)]);
    end
    for k = 1:numel(old), delete_block(old{k}); end
end

tags = {'x_n', 'y_n', 'psi', 'u', 'mode_sl', 'wp_idx', 'search_req', 'oa_flag', 'loit_turns', 'dock_phase'};
gotos = find_system(mdl, 'LookUnderMasks', 'all', 'BlockType', 'Goto');
gtag  = get_param(gotos, 'GotoTag');
gpar  = get_param(gotos, 'Parent');
gvis  = get_param(gotos, 'TagVisibility');
for k = 1:numel(tags)
    %  맨 위 계층의 From 이 읽으려면 Goto 가 맨 위에 있거나 global 이어야 함
    hit = strcmp(gtag, tags{k}) & (strcmp(gpar, mdl) | strcmp(gvis, 'global'));
    if ~any(hit), error('apply_gcs:tag', 'Goto 태그 %s 가 맨 위 계층에 없음', tags{k}); end
end

X0 = -900;  Y0 = 1200;
add_block('simulink/Sources/Digital Clock', [mdl '/GCS_clk'], 'SampleTime', 'gcs_Ts', ...
    'Position', [X0 Y0 X0+60 Y0+25]);
for k = 1:numel(tags)
    y = Y0 + 40*k;
    add_block('simulink/Signal Routing/From', sprintf('%s/GCS_f%d', mdl, k), ...
        'GotoTag', tags{k}, 'Position', [X0 y X0+60 y+20], 'BackgroundColor', 'gray');
end
yb = Y0;
add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/GCS'], ...
    'Position', [X0+200 yb X0+330 yb+40*(numel(tags)+1)], 'BackgroundColor', 'gray');

code = sprintf([ ...
    'function GCS(t, x_n, y_n, psi, u, mode_sl, wp_idx, search_req, oa_flag, loit_turns, dock_phase)\n' ...
    '%%#codegen\n' ...
    '%% GCS 모니터링 — 그림과 심판 판정은 TP_gcs/gcs_update.m (MATLAB 쪽). 출력 없음 = 제어와 무관\n' ...
    'coder.extrinsic(''gcs_update'');\n' ...
    'if gcs_on == 0\n    return\nend\n' ...
    'gcs_update(double(t(1)), double(x_n(1)), double(y_n(1)), double(psi(1)), double(u(1)), ...\n' ...
    '           double(mode_sl(1)), double(wp_idx(1)), double(search_req(1)), double(oa_flag(1)), ...\n' ...
    '           double(loit_turns(1)), double(dock_phase(1)));\n']);
rt  = sfroot;
emc = rt.find('-isa', 'Stateflow.EMChart', 'Path', [mdl '/GCS']);
emc.Script = code;
emc.SampleTime = 'gcs_Ts';
p = emc.find('-isa', 'Stateflow.Data', 'Name', 'gcs_on');
if isempty(p), p = Stateflow.Data(emc); p.Name = 'gcs_on'; end
p.Scope = 'Parameter';

add_line(mdl, 'GCS_clk/1', 'GCS/1', 'autorouting', 'on');
for k = 1:numel(tags)
    add_line(mdl, sprintf('GCS_f%d/1', k), sprintf('GCS/%d', k+1), 'autorouting', 'on');
end

%% 콜백 — 기존 내용 뒤에 붙임 (이미 있으면 건너뜀)
initAdd = sprintf('\n%% GCS (TP_gcs/apply_gcs.m)\nif exist(''gcs_on'',''var'') && gcs_on && isempty(findall(0,''Tag'',''TP_GCS''))\n    gcs_init;\nend\n');
stopAdd = sprintf('\n%% GCS (TP_gcs/apply_gcs.m)\nif exist(''gcs_on'',''var'') && gcs_on\n    gcs_finish;\nend\n');
ic = get_param(mdl, 'InitFcn');  sc = get_param(mdl, 'StopFcn');
if ~contains(ic, 'gcs_init'),   set_param(mdl, 'InitFcn', [ic initAdd]); end
if ~contains(sc, 'gcs_finish'), set_param(mdl, 'StopFcn', [sc stopAdd]); end

save_system(mdl);
fprintf('GCS 블록·콜백 넣고 저장함: %s\n', src);
