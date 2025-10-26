% SPINN3D_RUN_V2 —— 一键“生成数据 + 训练”（不做仿真出图）
% 说明：本脚本只完成 v2 数据集生成与模型训练；
%       之后你再运行 spinn3d_demo_train_v2 做推理仿真/出图。
%
% 依赖：spinn3d_make_dataset_v2.m, spinn3d_train_v2.m
%
% 建议：每次替换文件后先 clear functions; rehash;

%% ===== 可调参数 =====
RNG_SEED       = 42;        % 随机种子
N_TRAJ         = 3000;       % 生成轨迹条数
DT_GEN         = 0.02;      % 数据采样步长 [s]
T_FINAL_GEN    = 6.0;       % 每条轨迹时长 [s]
DATASET_MAT    = 'spinn3d_v2_dataset.mat';  % 数据集文件名
MODEL_MAT      = 'spinn3d_v2_net.mat';      % 训练后模型文件名

%% ===== 机器人/功率约束（训练和推理尽量一致） =====
params = struct('L',[0.24 0.214 0.324], 'gravity',[0 0 -9.81], ...
                'base_mass',6.0,'base_radius',0.15,'base_height',0.04);
caps   = struct('Pmax',200,'Prated',[100 100 100 60],'tauMax',[120 90 70 50]);

%% ===== 数据覆盖域与 PID（仅用于生成 tau_raw） =====
simgen = struct();
simgen.nTraj   = N_TRAJ;
simgen.t_final = T_FINAL_GEN;
simgen.dt      = DT_GEN;
simgen.q0_range   = [-30 30; -20 20; -20 20; -20 20];
simgen.qref_range = [ 15 45;  10 30; -40 -10;  10 40];
simgen.Kp = [120 100 80 60];
simgen.Kd = [6 5 4 3];
simgen.damping = [0.06 0.05 0.05 0.04];

%% ===== 跑：生成 -> 训练（不做仿真） =====
close all; clc; rng(RNG_SEED);

assert(exist('spinn3d_make_dataset_v2','file')==2, '缺少 spinn3d_make_dataset_v2.m');
assert(exist('spinn3d_train_v2','file')==2,       '缺少 spinn3d_train_v2.m');

fprintf('== [1/2] 生成数据（N_TRAJ=%d, dt=%.3f, T=%.1f） ==\n', N_TRAJ, DT_GEN, T_FINAL_GEN);
ds = spinn3d_make_dataset_v2(params, caps, simgen);
if ~strcmp(DATASET_MAT,'spinn3d_v2_dataset.mat') && exist('spinn3d_v2_dataset.mat','file')==2
    movefile('spinn3d_v2_dataset.mat', DATASET_MAT, 'f');
end
fprintf('数据已写入：%s（样本数 M=%d，特征维 D=%d）\n', DATASET_MAT, size(ds.X,1), size(ds.X,2));

fprintf('== [2/2] 训练模型 ==\n');
model = spinn3d_train_v2(DATASET_MAT, MODEL_MAT);
fprintf('模型已保存：%s\n', MODEL_MAT);

fprintf('== 完成：请运行 spinn3d_demo_train_v2 做推理仿真与出图 ==\n');
