% apply_gcs_ctrl.m — GCS 에 실시간 제어 플롯 4 종(요구조건 D4~D7)용 신호를 넣는다 (2026-12-12)
%   >> cd TermProject;  run('TP_gcs/apply_gcs.m');  run('TP_gcs/apply_gcs_ctrl.m')
%
%   바꾸는 것
%     1) Dynamic positioning/MATLAB Function1 (PosHold) 에 출력 hold_n · hold_e (유지 목표점, NED) 추가
%        → 서브시스템 출력 포트 hold_n · hold_e → 맨 위 global Goto 'dp_ncmd' · 'dp_ecmd' (액션 서브시스템이라 Goto 가 경계를 못 넘음)
%        제어 계산은 그대로 (출력만 더 냄)
%     2) 맨 위 GCS 블록 입력 6 개 추가 — From  psi_ref_final u_ref_final v_ref_final v dp_ncmd dp_ecmd
%        (안쪽 루프에 실제로 들어가는 최종 명령. GCS 는 출력이 없어 제어와 무관)
%   백업 : term_project_simulink_1.slx.bak_20261212_pre_ctrlplot

mdl  = 'term_project_simulink_1';
root = fileparts(fileparts(mfilename('fullpath')));
src  = fullfile(root, [mdl '.slx']);
bak  = [src '.bak_20261212_pre_ctrlplot'];
if ~exist(bak, 'file'), copyfile(src, bak); fprintf('백업 %s\n', bak); end
load_system(src);
rt = sfroot;

%% 1) PosHold 출력 추가
dp  = [mdl '/Dynamic positioning'];
fh  = [dp '/MATLAB Function1'];
emc = rt.find('-isa', 'Stateflow.EMChart', 'Path', fh);
code = emc.Script;
if ~contains(code, 'hold_n')
    code = strrep(code, 'function [u_ref, v_ref, psi_ref] = PosHold(', ...
                        'function [u_ref, v_ref, psi_ref, hold_n, hold_e] = PosHold(');
    code = [strtrim(code) newline ...
        'hold_n = hn;  hold_e = he;                    % 유지 목표점 — GCS 위치 플롯(D7)용 (apply_gcs_ctrl.m)' newline];
    emc.Script = code;
end
for nm = {'hold_n', 'hold_e'}
    if isempty(emc.find('-isa', 'Stateflow.Data', 'Name', nm{1}))
        d = Stateflow.Data(emc); d.Name = nm{1}; d.Scope = 'Output';
    end
end
%  액션 서브시스템(비가상)이라 Goto 가 경계를 못 넘음 → 서브시스템 출력 포트로 내보내고 Goto 는 맨 위에 둠
pos = get_param(fh, 'Position');
tagsDP = {'dp_ncmd', 'dp_ecmd'};  opName = {'hold_n', 'hold_e'};
opNum = zeros(1, 2);
for k = 1:2
    ob = sprintf('%s/%s', dp, opName{k});
    if getSimulinkBlockHandle(ob) <= 0
        y = pos(4) + 20 + 40*(k-1);
        add_block('simulink/Sinks/Out1', ob, 'Position', [pos(3)+60 y pos(3)+90 y+14], 'BackgroundColor', 'gray');
        add_line(dp, sprintf('MATLAB Function1/%d', k+3), sprintf('%s/1', opName{k}), 'autorouting', 'on');
    end
    opNum(k) = str2double(get_param(ob, 'Port'));
end
dpp = get_param(dp, 'Position');
for k = 1:2
    gb = sprintf('%s/GCS_goto_%s', mdl, tagsDP{k});
    if getSimulinkBlockHandle(gb) > 0
        lh = get_param(gb, 'LineHandles'); if lh.Inport > 0, delete_line(lh.Inport); end
        delete_block(gb);
    end
    y = dpp(4) + 10 + 30*(k-1);
    add_block('simulink/Signal Routing/Goto', gb, 'GotoTag', tagsDP{k}, 'TagVisibility', 'global', ...
        'Position', [dpp(3)+80 y dpp(3)+160 y+20], 'BackgroundColor', 'gray');
    add_line(mdl, sprintf('Dynamic positioning/%d', opNum(k)), sprintf('GCS_goto_%s/1', tagsDP{k}), 'autorouting', 'on');
end

%% 2) GCS 블록 입력 확장
tags0 = {'x_n', 'y_n', 'psi', 'u', 'mode_sl', 'wp_idx', 'search_req', 'oa_flag', 'loit_turns', 'dock_phase'};
tags1 = {'psi_ref_final', 'u_ref_final', 'v_ref_final', 'v', 'dp_ncmd', 'dp_ecmd'};
gcsB = [mdl '/GCS'];
emcG = rt.find('-isa', 'Stateflow.EMChart', 'Path', gcsB);
%  블록 안 입력 이름은 g_ 를 붙임 — 작업공간 변수(v 등)와 이름이 겹치면 파라미터로 잡히거나 구문 분석이 깨짐
in1  = cellfun(@(s) ['g_' s], tags1, 'UniformOutput', false);
args = strjoin([{'t'} tags0 in1], ', ');
call = strjoin(cellfun(@(s) sprintf('double(%s(1))', s), [{'t'} tags0 in1], 'UniformOutput', false), [', ...' newline '           ']);
emcG.Script = sprintf([ ...
    'function GCS(%s)\n' ...
    '%%#codegen\n' ...
    '%% GCS 모니터링 — 그림과 심판 판정은 TP_gcs/gcs_update.m (MATLAB 쪽). 출력 없음 = 제어와 무관\n' ...
    '%% 뒤 6 개 (apply_gcs_ctrl.m): 최종 명령 psi·u·v, 실제 v, DP 유지 목표점 → 실시간 제어 플롯 D4~D7\n' ...
    'coder.extrinsic(''gcs_update'');\n' ...
    'if gcs_on == 0\n    return\nend\n' ...
    'gcs_update(%s);\n'], args, call);
%  이름이 작업공간 변수와 겹치면 Parameter 로 잡힘 (psi_ref_final 이 그랬음) → 전부 입력으로, 순서대로
allIn = [{'t'} tags0 in1];
for k = 1:numel(allIn)
    d = emcG.find('-isa', 'Stateflow.Data', 'Name', allIn{k});
    if ~strcmp(d.Scope, 'Input'), d.Scope = 'Input'; end
end
for k = 1:numel(allIn)
    d = emcG.find('-isa', 'Stateflow.Data', 'Name', allIn{k});  d.Port = k;
end
%  코드를 통째로 바꾸면 gcs_on 파라미터가 사라질 수 있음 → 다시 만듦 (없으면 batch 구문 분석이 깨짐)
pg = emcG.find('-isa', 'Stateflow.Data', 'Name', 'gcs_on');
if isempty(pg), pg = Stateflow.Data(emcG); pg.Name = 'gcs_on'; end
pg.Scope = 'Parameter';
gp = get_param(gcsB, 'Position');
X0 = gp(1) - 200;
n0 = numel(tags0);
for k = 1:numel(tags1)
    fb = sprintf('%s/GCS_f%d', mdl, n0 + k);
    if getSimulinkBlockHandle(fb) > 0
        lh = get_param(fb, 'LineHandles'); if lh.Outport > 0, delete_line(lh.Outport); end
        delete_block(fb);
    end
    y = gp(4) + 20 + 40*(k-1);
    add_block('simulink/Signal Routing/From', fb, 'GotoTag', tags1{k}, ...
        'Position', [X0 y X0+80 y+20], 'BackgroundColor', 'gray');
end
gp(4) = gp(4) + 40*numel(tags1) + 20;
set_param(gcsB, 'Position', gp);
ph = get_param(gcsB, 'PortHandles');
fprintf('GCS 입력 포트 %d 개\n', numel(ph.Inport));
for k = 1:numel(tags1)
    add_line(mdl, sprintf('GCS_f%d/1', n0 + k), sprintf('GCS/%d', 1 + n0 + k), 'autorouting', 'on');
end

save_system(mdl);
fprintf('제어 플롯 신호 넣고 저장함: %s\n', src);
