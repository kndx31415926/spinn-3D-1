% SPINN3D_COMPARE_V2 —— 一键对比：PID vs NN_v2（同参，同输入）
% 兼容旧/新版 spinn3d_energy_check：
%   - 旧版字段：monotone_ratio
%   - 新版字段：monotone_ratio_raw / monotone_ratio_decim / p_over_ratio
%
% 输出：两套静态三联图 + 控制台表格（到达时间、峰/均功率、能量单调率、门控违例）
clear; clc;
if ~(exist('params','var')&&exist('sim','var')&&exist('caps','var')&&exist('Kp','var')&&exist('Kd','var')&&exist('Ki','var'))
    run('spinn3d_params_block.m');
end
if ~(exist('MODEL_MAT','var')&&exist(MODEL_MAT,'file')==2)
    error('未找到 NN 模型文件：%s（请先运行 spinn3d_run_v2 训练）', MODEL_MAT);
end
if ~exist('gate','var'), gate = struct('enable', true, 'Pmin', 20, 'kE', 5.0); end

% ===== 共同对象 =====
[robot, kin] = spinn3d_robot(params);
opts_fig = struct('q_goal', sim.q_ref, 'goal_radius',0.03, 'Pmax', caps.Pmax, ...
                  'trim_t0',0.02, 'robust_pct',0.995, 'show_raw', false);
eval_opts = struct('tolW',1.0,'decim',5);   % +1W 容差，5点抽样统计

%% ===== (1) PID =====
pid = spinn3d_controller_pid(Kp, Ki, Kd, pid_opts);
controllerFcn_pid = @(t,q,dq,qr,dqr,robot) pid.step(t,q,dq,qr,dqr,robot);
log_pid = spinn3d_simulate(robot, controllerFcn_pid, sim);
spinn3d_power_check(log_pid);
spinn3d_static_figure(kin, log_pid, opts_fig);
% 体检（PID 不执行门控，gate 置为禁用，仅评估能量）
try
    rptE_pid = spinn3d_energy_check(robot, log_pid, sim.q_ref, struct('enable',false), caps, eval_opts);
catch
    rptE_pid = spinn3d_energy_check(robot, log_pid, sim.q_ref, struct('enable',false), caps);
end
[mono_raw_pid, mono_dec_pid] = local_get_mono(rptE_pid);
reach_pid = local_reach_time(log_pid, sim.q_ref);

%% ===== (2) NN_v2 =====
model = load(MODEL_MAT);
pid_ref = spinn3d_controller_pid(Kp, Ki, Kd, pid_opts);
nnctl   = spinn3d_controller_nn_v2(model, @spinn3d_features_v2, caps, gate);
controllerFcn_nn = @(t,q,dq,qr,dqr,robot) nnctl.step(t,q,dq,qr,dqr,robot,kin,pid_ref);
log_nn = spinn3d_simulate(robot, controllerFcn_nn, sim);
spinn3d_power_check(log_nn);
spinn3d_static_figure(kin, log_nn, opts_fig);
try
    rptE_nn = spinn3d_energy_check(robot, log_nn, sim.q_ref, gate, caps, eval_opts);
catch
    rptE_nn = spinn3d_energy_check(robot, log_nn, sim.q_ref, gate, caps);
end
[mono_raw_nn, mono_dec_nn] = local_get_mono(rptE_nn);
reach_nn = local_reach_time(log_nn, sim.q_ref);

%% ===== 控制台汇总 =====
maxP_pid = max(log_pid.P); meanP_pid = mean(log_pid.P);
maxP_nn  = max(log_nn.P);  meanP_nn  = mean(log_nn.P);

fprintf('\n=== SPINN3D Compare (PID vs NN_v2) ===\n');
fprintf('%-8s | %-8s | %-9s | %-9s | %-21s | %-16s\n', ...
        'Method','Reach(s)','maxP(W)','meanP(W)','dH mono raw/decim','P<=Pbud viol(%)');
fprintf('%-8s | %-8s | %-9.1f | %-9.1f | %6.1f%% / %-6.1f%% | %-16s\n', ...
        'PID', local_fmt_time(reach_pid), maxP_pid, meanP_pid, 100*mono_raw_pid, 100*mono_dec_pid, 'n/a');
fprintf('%-8s | %-8s | %-9.1f | %-9.1f | %6.1f%% / %-6.1f%% | %-16s\n', ...
        'NN_v2', local_fmt_time(reach_nn), maxP_nn, meanP_nn, 100*mono_raw_nn, 100*mono_dec_nn, ...
        local_fmt_ratio(getfield_safe(rptE_nn,'p_over_ratio')));

save('spinn3d_compare_v2.mat', 'log_pid','log_nn','rptE_pid','rptE_nn','params','caps','sim','gate');
fprintf('Saved: spinn3d_compare_v2.mat\n');

%% ==== helpers ====
function [raw, dec] = local_get_mono(rpt)
if isfield(rpt,'monotone_ratio_raw')
    raw = rpt.monotone_ratio_raw;
else
    raw = rpt.monotone_ratio;
end
if isfield(rpt,'monotone_ratio_decim')
    dec = rpt.monotone_ratio_decim;
else
    dec = raw;
end
end

function txt = local_fmt_ratio(x)
if isempty(x) || isnan(x), txt='n/a'; else, txt=sprintf('%.1f', 100*max(0,x)); end
end

function txt = local_fmt_time(t)
if isempty(t) || isnan(t), txt='n/a'; else, txt=sprintf('%.3f', t); end
end

function rt = local_reach_time(log, q_ref)
% reach when |e_q|≤0.3 deg && |dq|≤0.1 deg/s (2-norm) and stays for 0.2 s
qe = vecnorm(log.q - q_ref(:).', 2, 2);
we = vecnorm(log.dq, 2, 2);
th_q = deg2rad(0.3); th_w = deg2rad(0.1);
ok = (qe<=th_q) & (we<=th_w);
% require hold for 0.2s
dt = mean(diff(log.t));
win = max(1, round(0.2/dt));
rt = NaN;
for k=1:numel(ok)-win
    if all(ok(k:k+win))
        rt = log.t(k);
        return;
    end
end
end

function v = getfield_safe(S, name)
if isfield(S, name), v = S.(name); else, v = NaN; end
end
