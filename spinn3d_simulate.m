function log = spinn3d_simulate(robot, controllerFcn, sim)
% Physics-consistent simulate: power computed BEFORE integration using dq(t).
if nargin < 3, sim = struct(); end
if ~isfield(sim,'dt'),         sim.dt = 0.002;    end
if ~isfield(sim,'t_final'),    sim.t_final = 6.0; end
if ~isfield(sim,'integrator'), sim.integrator = 'semi'; end

nq = numel(homeConfiguration(robot));
if ~isfield(sim,'q0'),     sim.q0     = zeros(1,nq); end
if ~isfield(sim,'dq0'),    sim.dq0    = zeros(1,nq); end
if ~isfield(sim,'q_ref'),  sim.q_ref  = zeros(1,nq); end
if ~isfield(sim,'dq_ref'), sim.dq_ref = zeros(1,nq); end
if ~isfield(sim,'damping'), sim.damping = 0; end

N = max(1, round(sim.t_final/sim.dt));
log.t   = zeros(N,1);
log.q   = zeros(N,nq);
log.dq  = zeros(N,nq);
log.ddq = zeros(N,nq);

log.tau      = zeros(N,nq);
log.tau_raw  = zeros(N,nq);

log.P3        = zeros(N,nq);
log.P         = zeros(N,1);
log.P3_raw    = zeros(N,nq);
log.P_raw     = zeros(N,1);
log.Pmax_eff  = zeros(N,1);
log.scaledTotal = false(N,1);
log.cappedAxis  = false(N,nq);

log.reached   = false(N,1);
log.eeTform   = repmat(eye(4),1,1,N);

q  = sim.q0; dq = sim.dq0;

for k = 1:N
    t = (k-1)*sim.dt; log.t(k)=t;

    % reference (supports optional time-varying refFcn)
    if isfield(sim,'refFcn') && ~isempty(sim.refFcn)
        [qr, dqr] = sim.refFcn(t);
    else
        qr = sim.q_ref; dqr = sim.dq_ref;
    end

    % controller torque (raw)
    tau_raw = controllerFcn(t, q, dq, qr, dqr, robot);

    % power BEFORE caps/integration
    P3_raw = abs(dq(:)'.*tau_raw(:)'); P_raw = sum(P3_raw);

    % caps (axis, then total)
    tau = tau_raw;
    if isfield(sim,'caps') && ~isempty(sim.caps)
        c = sim.caps; c.time = t;
        [tau, capinfo] = spinn3d_caps(tau, dq, c);
        log.scaledTotal(k)  = capinfo.scaledTotal;
        log.cappedAxis(k,:) = capinfo.cappedAxis;
        log.Pmax_eff(k)     = capinfo.Pmax_eff;
    else
        log.Pmax_eff(k)     = 0;
    end

    % power AFTER caps (still BEFORE integration)
    P3 = abs(dq(:)'.*tau(:)'); P = sum(P3);

    % forward dynamics + integrate
    if isfield(sim,'friction')
        fr = sim.friction;
    else
        fr = [];
    end
    [ddq, ~, ~, ~] = spinn3d_fd(robot, q, dq, tau, sim.damping, fr);
    if strcmpi(sim.integrator,'semi')        % semi-implicit Euler
        dq = dq + ddq*sim.dt;
        q  = q  + dq *sim.dt;
    else                                     % RK2 midpoint
        dq_mid = dq + 0.5*ddq*sim.dt; 
        q_mid  = q  + 0.5*dq*sim.dt;
        [ddq_mid,~,~,~] = spinn3d_fd(robot, q_mid, dq_mid, tau, sim.damping, fr);
        dq = dq + ddq_mid*sim.dt;
        q  = q  + dq_mid *sim.dt;
    end

    % joint limits
    if isfield(sim,'jointLimit') && ~isempty(sim.jointLimit)
        [q, dq] = spinn3d_joint_limit(robot, q, dq, sim.jointLimit);
    end

    % log state (AFTER integration) and power/torques (BEFORE)
    log.q(k,:)     = q;     log.dq(k,:)    = dq;   log.ddq(k,:)   = ddq;
    log.tau_raw(k,:)= tau_raw;             log.tau(k,:)    = tau;
    log.P3_raw(k,:)= P3_raw;               log.P_raw(k)    = P_raw;
    log.P3(k,:)    = P3;                   log.P(k)        = P;

    try, log.eeTform(:,:,k) = getTransform(robot, q, 'tool'); catch, log.eeTform(:,:,k)=eye(4); end
    if norm(qr - q) < deg2rad(2) && norm(dq) < deg2rad(1), log.reached(k)=true; end
end

% Post-check (warn if still exceeding)
if any(log.Pmax_eff > 0)
    exceed = (log.P - log.Pmax_eff) > max(1.0, 1e-6);
    if any(exceed)
        max_ov = max(log.P(exceed) - log.Pmax_eff(exceed));
        pct    = 100*nnz(exceed)/N;
        warning('Total power exceeded Pmax on %d/%d steps (%.1f%%), worst overshoot = %.1f W.', ...
                nnz(exceed), N, pct, max_ov);
    end
end
end
