function S = spinn3d_state_energy(robot, q, dq)
% Compute kinetic T, potential U, total H for the rigidBodyTree state.
% Robust to single inputs: we cast to double for RST functions.
q  = double(q(:).');          % 1xN double row
dq = double(dq(:).');         % 1xN double row

% kinetic energy
T = 0.5 * dq * massMatrix(robot, q) * dq.';   % scalar

% potential from link COMs
g = robot.Gravity(:);
U = 0;
for i = 1:numel(robot.Bodies)
    bi = robot.Bodies{i};
    if bi.Mass > 0
        Ti = getTransform(robot, q, bi.Name);  % world->body
        p  = Ti(1:3,4);                         % COM pos in world
        U  = U - bi.Mass * (g.' * p);
    end
end

S = struct('T', double(T), 'U', double(U), 'H', double(T+U));
end
