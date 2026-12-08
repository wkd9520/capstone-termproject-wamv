function u = tp_settings(mdl)
% TP_SETTINGS  모델 맨 위 '설정' 블록 (마스크) 의 값을 tp_params 가 받는 구조체로 읽는다.
%
%   >> u = tp_settings('TP_vrx')       % 블록이 없거나 모델이 안 열렸으면 빈 구조체
%
%   설정 블록을 MATLAB 에서 바꾸려면 (블록 더블클릭과 같음):
%   >> set_param('TP_vrx/설정', 'dock_bay', '3 동쪽 — 빨강 삼각형')
%   >> set_param('TP_vrx/설정', 'rl_gate', 'off', 'T_end', '300')
%   이름: dock_bay · rl_mode · rl_gate · rl_dock · dock_guard_on · dock_in_on · gate_guard_on · rl_recover · gate_psi_k · gate_u_k · dock_psi_k · dock_u_k · wp_psi_k · wp_u_k · turn_psi_k · turn_u_k · turn_u · gate_sway · wp1_aim · dock_sway · rl_dock_from · rl_dock_T · T_end · avoid_on · avoid_u · avoid_sway · start_seg · vrx_teleport · gcs_on · llm_on · llm_text
u = struct();
mdl = char(mdl);
blk = [mdl '/설정'];
if ~bdIsLoaded(mdl) || getSimulinkBlockHandle(blk) < 0
    return
end
G  = @(p) get_param(blk, p);
on = @(p) double(strcmp(G(p), 'on'));
u.dock_bay      = sscanf(G('dock_bay'), '%d', 1);      % 팝업 글 '2 가운데 — …' 의 첫 숫자
u.rl_mode       = sscanf(G('rl_mode'), '%d', 1);
u.rl_use        = [on('rl_gate') on('rl_dock')];
u.dock_guard_on = on('dock_guard_on');
u.rl_dock_T     = num(G('rl_dock_T'), 'RL 도킹 시간 한계');
names = get_param(blk, 'MaskNames');                              % 2026-11-30 에 더한 항목 (예전 모델엔 없음)
if any(strcmp(names, 'rl_dock_from')), u.rl_dock_from = sscanf(G('rl_dock_from'), '%d', 1); end
if any(strcmp(names, 'gate_sway')),    u.gate_sway = on('gate_sway'); end
if any(strcmp(names, 'gate_guard_on')), u.gate_guard_on = on('gate_guard_on'); end
if any(strcmp(names, 'dock_in_on')),    u.dock_in_on = on('dock_in_on'); end   % 2026-12-01
if any(strcmp(names, 'rl_recover')),    u.rl_recover = on('rl_recover'); end   % 2026-12-01
if any(strcmp(names, 'wp1_aim')),       u.wp1_aim = on('wp1_aim'); end      % 2026-12-02
if any(strcmp(names, 'dock_sway')),     u.dock_sway = on('dock_sway'); end  % 2026-12-07 (B3)
if any(strcmp(names, 'llm_on')),        u.llm_on = on('llm_on');  u.llm_text = G('llm_text'); end   % 2026-12-07 (F1)
if any(strcmp(names, 'start_seg')),     u.start_seg = sscanf(G('start_seg'), '%d', 1); end   % 2026-12-01 (P6)
if any(strcmp(names, 'avoid_on')),      u.avoid_on = on('avoid_on'); end    % 2026-12-01 (P6)
if any(strcmp(names, 'avoid_sway')),    u.avoid_sway = on('avoid_sway'); end    % 2026-12-01 (P6)
kn = {'gate_psi_k', '게이트 헤딩'; 'gate_u_k', '게이트 속도'; 'dock_psi_k', '도킹 헤딩'; 'dock_u_k', '도킹 속도'; ...
      'wp_psi_k', '웨이포인트 헤딩'; 'wp_u_k', '웨이포인트 속도'; 'turn_psi_k', '선회 헤딩'; 'turn_u_k', '선회 속도'};
for i = 1:size(kn, 1)                                              % 구간별 게인 배수 (2026-11-30 · 12-01)
    if any(strcmp(names, kn{i,1})), u.(kn{i,1}) = num(G(kn{i,1}), [kn{i,2} ' 게인 배수']); end
end
if any(strcmp(names, 'turn_u')),  u.turn_u  = num(G('turn_u'), '탐색 선회 속력'); end        % 2026-12-02
if any(strcmp(names, 'avoid_u')), u.avoid_u = num(G('avoid_u'), '장애물 구간 속력 상한'); end   % 2026-12-02
u.T_end         = num(G('T_end'), '실행 시간');
u.vrx_teleport  = on('vrx_teleport');
if any(strcmp(names, 'gcs_on')), u.gcs_on = on('gcs_on'); end          % 2026-12-07 (P5 GCS)
end

function v = num(s, what)
v = str2double(s);
if ~isfinite(v) || v <= 0
    error('tp:settings', '설정 블록 "%s" 값이 숫자가 아니다: %s', what, s);
end
end
