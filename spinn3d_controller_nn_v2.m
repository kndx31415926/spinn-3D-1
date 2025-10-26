function ctl = spinn3d_controller_nn_v2(model, featureFcn, caps, gate, epsw)
% SPINN3D_CONTROLLER_NN_V2 (patched)
% - Predicts [alpha(1..n), g_net], applies energy gate gH with min()
% - Adds terminal static-hold: near target, output τ_raw (saturated) directly
%
% gate fields used here (optional):
%   .enable (bool, default true)
%   .staticHold (bool, default true)
%   .q_eps_deg (deg, default 0.5)
%   .w_eps_deg (deg/s, default 0.1)
%   .H_eps     (J, default 0.05)  % shared with energy gate
%
if nargin < 4, gate = struct(); end
if nargin < 5 || isempty(epsw), epsw = 1e-3; end

% defaults for hold
g_enable = true;
if isfield(gate,'enable') && ~isempty(gate.enable), g_enable = logical(gate.enable); end
staticHold = true;
if isfield(gate,'staticHold') && ~isempty(gate.staticHold), staticHold = logical(gate.staticHold); end
q_eps = deg2rad(0.5); w_eps = deg2rad(0.1); H_eps = 0.05;
if isfield(gate,'q_eps_deg') && ~isempty(gate.q_eps_deg), q_eps = deg2rad(gate.q_eps_deg); end
if isfield(gate,'w_eps_deg') && ~isempty(gate.w_eps_deg), w_eps = deg2rad(gate.w_eps_deg); end
if isfield(gate,'H_eps')     && ~isempty(gate.H_eps),     H_eps = gate.H_eps; end

net = model.net;

    function tau = step(t, q, dq, q_ref, dq_ref, robot, kin, pid)
        % Reference torque (direction provider)
        tau_raw = pid.step(t, q, dq, q_ref, dq_ref, robot);

        % ---- Terminal static hold (before NN & gating) ----
        if staticHold
            % compute Delta-H (without applying gate)
            [~, ~, dH_now] = spinn3d_energy_gate(robot, q, dq, q_ref, caps, struct('enable',false));
            if (norm(q - q_ref) <= q_eps) && (norm(dq) <= w_eps) && (dH_now <= H_eps)
                tau = sign(tau_raw(:).') .* min(abs(tau_raw(:).'), caps.tauMax(:).');
                return;
            end
        end

        % Features & NN prediction
        x = featureFcn(robot, kin, q, dq, q_ref, dq_ref, tau_raw);
        y = predict(net, x);                 % [a1..an, g_net]
        a = max(0, y(1:numel(q))); s = sum(a);
        if s > 0, a = a / s; else, a = ones(1, numel(q))/numel(q); end
        g_net = max(0, min(1, y(numel(q)+1)));

        % Energy gate
        gH = 1.0;
        if g_enable
            [Pbud, gH] = spinn3d_energy_gate(robot, q, dq, q_ref, caps, gate);
        end
        g = min(g_net, gH);

        % Allocation -> torque under constraints
        Pbudget = g * caps.Pmax;
        w = abs(dq(:).') + epsw;
        Paxis = a * Pbudget;
        if isfield(caps,'Prated') && ~isempty(caps.Prated)
            Paxis = min(Paxis, caps.Prated(:).');
        end
        tau_cap_fromP = Paxis ./ w;
        tau_lim = tau_cap_fromP;
        if isfield(caps,'tauMax') && ~isempty(caps.tauMax)
            tau_lim = min(tau_lim, caps.tauMax(:).');
        end
        tau = sign(tau_raw(:).') .* min(abs(tau_raw(:).'), tau_lim);
    end

ctl = struct(); ctl.step = @step;
end
