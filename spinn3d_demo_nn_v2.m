% SPINN3D_DEMO_NN_V2 —— 用统一参数块 + SPINN 能量门控的 NN_v2 推理（无动画）
clear; clc;
if ~(exist('params','var')&&exist('sim','var')&&exist('caps','var')&&exist('Kp','var')&&exist('Kd','var')&&exist('Ki','var')&&exist('MODEL_MAT','var')&&exist('gate','var'))
    run('spinn3d_params_block.m');
end
assert(exist(MODEL_MAT,'file')==2, '未找到模型文件：%s', MODEL_MAT);

model = load(MODEL_MAT);
[robot, kin] = spinn3d_robot(params);
pid  = spinn3d_controller_pid(Kp, Ki, Kd, pid_opts);
nnctl= spinn3d_controller_nn_v2(model, @spinn3d_features_v2, caps, gate);

controllerFcn = @(t,q,dq,qr,dqr,robot) nnctl.step(t,q,dq,qr,dqr,robot,kin,pid);
log = spinn3d_simulate(robot, controllerFcn, sim);
rpt = spinn3d_power_check(log); %#ok<NASGU>

opts_fig = struct('q_goal', sim.q_ref, 'goal_radius',0.03, 'Pmax', caps.Pmax, ...
                  'trim_t0',0.02,'robust_pct',0.995,'show_raw', false);
stats = spinn3d_static_figure(kin, log, opts_fig); %#ok<NASGU>
