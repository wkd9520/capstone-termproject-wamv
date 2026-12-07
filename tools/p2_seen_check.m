% P2 — 탐색 구간에서 목표와 다른 색으로 확정된 관측을 찾는다 (가장 최근 VRX 결과)
root = fileparts(fileparts(mfilename('fullpath')));
f = dir(fullfile(root, 'results', 'TP_vrx_*.mat'));
[~, i] = max([f.datenum]);
s = load(fullfile(f(i).folder, f(i).name), 'D', 'col');
c = @(n) s.D(:, strcmp(s.col, n));
t = c('t');  md = round(c('mode'));  seen = round(c('seen_c'));
bb = c('blob_b');  ba = c('blob_a');  bc = round(c('blob_c'));
xn = c('x_n');  yn = c('y_n');  ps = rad2deg(c('psi'));
tgt = {[6 7], 8, 9};
fprintf('%s\n', f(i).name);
for k = 1:3
    j = find(ismember(md, tgt{k}) & seen > 0 & seen ~= k);
    fprintf('목표 %d: 다른 색 확정 %d 회\n', k, numel(j));
    for q = j(1:min(end, 8))'
        fprintf('   t=%.2f mode=%d seen=%d bear=%.1f area=%.0f  N=%.1f E=%.1f psi=%.0f\n', ...
                t(q), md(q), seen(q), bb(q), ba(q), xn(q), yn(q), ps(q));
    end
end

% 맞는 색으로 확정된 관측의 면적 / 거리 기대 면적 비율 (7497·(8/d)^2)
addpath(fullfile(root, 'simulink'));  tp_params;  C = search_c;
for k = 1:3
    j = find(ismember(md, tgt{k}) & seen == k);
    if isempty(j), continue; end
    dd = hypot(C(k,1) - xn(j), C(k,2) - yn(j));
    rt = ba(j) ./ (7497 * (8 ./ dd).^2);
    fprintf('색 %d 정상 %d 회: 거리 %.1f~%.1f m, 비율 최소 %.2f · 5%% %.2f · 중앙 %.2f\n', k, numel(j), ...
            min(dd), max(dd), min(rt), prctile(rt, 5), median(rt));
end
j = find(md == 9 & seen == 1);
dd = hypot(C(3,1) - xn(j), C(3,2) - yn(j));
fprintf('잘못 확정 비율: %s\n', mat2str(round(ba(j) ./ (7497 * (8 ./ dd).^2), 2)'));
