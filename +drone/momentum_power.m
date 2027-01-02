function out = momentum_power(T, p, opts)
%MOMENTUM_POWER Actuator-disc momentum power, Glauert climb inflow, and endurance.
%   OUT = DRONE.MOMENTUM_POWER(T, P) evaluates induced hover velocity v_h,
%   Glauert axial climb inflow v_i(v_c), ideal/shaft/electrical power,
%   static endurance, and ideal battery current for total thrust T [N] and
%   parameter struct P from DRONE.PARAMS.
%
%   OUT = DRONE.MOMENTUM_POWER(T, P, Name=Value) supports optional overrides:
%       v_c     - Axial climb rate [m/s], v_c >= 0 (default: 0)
%       V_nom   - Nominal battery pack voltage [V] (default: 11.1 for 3S)
%       E0      - Usable battery energy [J] (default: p.E0)
%       A_total - Total rotor disc area [m^2] (default: p.A_total)
%       FM      - Rotor Figure of Merit [-] (default: p.FM)
%       eta     - Propulsion electrical efficiency [-] (default: p.eta)
%
%   Reference:
%       Dr. Ma Mohin, "Mathematical Modelling of Drones for Beginners" (2026),
%       Chapter 4: Modelling Power and Flight Time.

arguments
    T (1,1) double {mustBeReal, mustBeFinite, mustBeNonnegative}
    p (1,1) struct
    opts.v_c (1,1) double {mustBeReal, mustBeFinite, mustBeNonnegative} = 0
    opts.V_nom (1,1) double {mustBeReal, mustBeFinite, mustBePositive} = 11.1
    opts.E0 (1,1) double {mustBeReal} = NaN
    opts.A_total (1,1) double {mustBeReal} = NaN
    opts.FM (1,1) double {mustBeReal} = NaN
    opts.eta (1,1) double {mustBeReal} = NaN
end

E0 = p.E0;
if ~isnan(opts.E0)
    E0 = opts.E0;
end

A_total = p.A_total;
if ~isnan(opts.A_total)
    A_total = opts.A_total;
end

FM = p.FM;
if ~isnan(opts.FM)
    FM = opts.FM;
end

eta = p.eta;
if ~isnan(opts.eta)
    eta = opts.eta;
end

v_h = sqrt(T/(2*p.rho*A_total));
v_c = opts.v_c;

% Glauert axial climb momentum theory (v_c >= 0)
v_i = -0.5*v_c + sqrt((0.5*v_c)^2 + v_h^2);

P_ideal_hover = T*v_h;
P_ideal = T*(v_c + v_i);
P_shaft = P_ideal/FM;
P_elec = P_shaft/eta;

if P_elec > 0
    t_static_s = E0/P_elec;
    t_static_min = t_static_s/60;
else
    t_static_s = Inf;
    t_static_min = Inf;
end

I_ideal = P_elec/opts.V_nom;

if v_h > 0
    climb_multiplier = (v_c + v_i)/v_h;
else
    climb_multiplier = 1.0;
end

out = struct( ...
    "T", T, ...
    "v_c", v_c, ...
    "v_h", v_h, ...
    "v_i", v_i, ...
    "P_ideal_hover", P_ideal_hover, ...
    "P_ideal", P_ideal, ...
    "P_shaft", P_shaft, ...
    "P_elec", P_elec, ...
    "t_static_s", t_static_s, ...
    "t_static_min", t_static_min, ...
    "I_ideal", I_ideal, ...
    "climb_multiplier", climb_multiplier, ...
    "V_nom", opts.V_nom, ...
    "E0", E0, ...
    "A_total", A_total);
end
