function x = spinn3d_features_v2(robot, kin, q, dq, q_ref, dq_ref, tau_raw)
% FEATURE VECTOR (row) for NN_v2.
% Shapes are normalized to 1x* to avoid horzcat dimension mismatch.
q = double(q(:).');              % 1x4
dq = double(dq(:).');            % 1x4
q_ref  = double(q_ref(:).');     % 1x4
dq_ref = double(dq_ref(:).');    % 1x4
tau_raw = double(tau_raw(:).');  % 1x4

% basic signals
e  = q_ref - q;                  % 1x4
ed = dq_ref - dq;                % 1x4
sc = [sin(q), cos(q)];           % 1x8

% gravity torque (reshape to row)
try
    gtmp = gravityTorque(robot, q);
    G = reshape(double(gtmp), 1, []);
catch
    G = zeros(1, numel(q));
end

% energies (scalars)
S = spinn3d_state_energy(robot, q, dq);  % .T .U .H scalars

% EE position error (row 1x3)
try
    [~,Tq] = spinn3d_fkine(kin, q);
    [~,Tr] = spinn3d_fkine(kin, q_ref);
    dx = (Tq(1:3,4) - Tr(1:3,4)).';
    dx = reshape(dx, 1, 3);
catch
    dx = [0 0 0];
end

% concatenate (row)
x = [ q, dq, e, ed, sc, abs(dq), abs(tau_raw), G, S.T, S.U, S.H, dx ];
x = double(reshape(x, 1, []));
end
