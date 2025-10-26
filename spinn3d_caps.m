function [tau_capped, info] = spinn3d_caps(tau, dq, caps)
% Power/torque caps applied in physically sensible order:
%  (0) torque hard cap
%  (1) per-axis rated power caps
%  (2) total power cap (scaled uniformly)
if nargin<3, caps=struct(); end
if ~isfield(caps,'epsw'), caps.epsw = 1e-3; end
if ~isfield(caps,'useTotalPowerCap'), caps.useTotalPowerCap = true; end
if ~isfield(caps,'useAxisPowerCap'),  caps.useAxisPowerCap  = true; end

tau_capped = tau(:).'; dq = dq(:).';
info = struct('scaledTotal',false, 'cappedAxis',false(size(tau_capped)), 'Pmax_eff', 0);

% 0) torque hard cap
if isfield(caps,'tauMax') && ~isempty(caps.tauMax)
    tau_capped = sign(tau_capped).*min(abs(tau_capped), caps.tauMax(:).');
end

% 1) per-axis rated power caps
if caps.useAxisPowerCap && isfield(caps,'Prated') && ~isempty(caps.Prated)
    w = abs(dq(:).') + caps.epsw;
    tau_axis_cap = caps.Prated(:).' ./ w;
    info.cappedAxis = abs(tau_capped) > tau_axis_cap + 1e-12;
    tau_capped = sign(tau_capped).*min(abs(tau_capped), tau_axis_cap);
end

% 2) total power cap (uniform scaling)
if caps.useTotalPowerCap && (isfield(caps,'Pmax_eff') || isfield(caps,'Pmax'))
    if isfield(caps,'Pmax_eff') && ~isempty(caps.Pmax_eff)
        if isa(caps.Pmax_eff,'function_handle')
            t = getfield(caps,'time',0);
            info.Pmax_eff = caps.Pmax_eff(t);
        else
            info.Pmax_eff = caps.Pmax_eff;
        end
    elseif isfield(caps,'Pmax') && ~isempty(caps.Pmax)
        info.Pmax_eff = caps.Pmax;
    end
    if info.Pmax_eff > 0
        denom = sum(abs(tau_capped(:).*dq(:))) + 1e-12;
        s_tot = min(1.0, info.Pmax_eff / denom);
        if s_tot < 1.0
            tau_capped = s_tot * tau_capped;
            info.scaledTotal = true;
        end
    end
end
end
