function out = rotor_model(omega, p, opts)
%ROTOR_MODEL Quadcopter rotor thrust, hover speed, yaw torque, and yaw trim.
%   OUT = DRONE.ROTOR_MODEL(OMEGA, P) computes individual and total rotor
%   thrust, hover rotor speed omega_h, datasheet TWR, and net yaw torque
%   Q_net for either a scalar rotor speed or a 4-element vector [w1;w2;w3;w4]
%   in rad/s, using parameter struct P from DRONE.PARAMS.
%
%   OUT = DRONE.ROTOR_MODEL(OMEGA, P, Name=Value) supports:
%       km       - Rotor drag torque coefficient [N*m*s^2/rad^2] (default: 3.6e-7)
%       omega_13 - Prescribed speed [rad/s] for rotor pair (1, 3) to solve
%                  pure-yaw trim speed omega_24 keeping T_total = m*g.
%
%   Reference:
%       Dr. Ma Mohin, "Mathematical Modelling of Drones for Beginners" (2026),
%       Chapter 3: Modelling the Rotors.

arguments
    omega (:,1) double {mustBeReal, mustBeFinite, mustBeNonnegative}
    p (1,1) struct
    opts.km (1,1) double {mustBeReal, mustBeFinite, mustBePositive} = 3.6e-7
    opts.omega_13 (1,1) double {mustBeReal} = NaN
end

if isscalar(omega)
    wVec = omega*ones(4, 1);
elseif numel(omega) == 4
    wVec = omega(:);
else
    error("drone:rotor_model:InvalidOmegaSize", ...
        "Input omega must be a scalar or a 4-element rotor speed vector in rad/s.");
end

% Hover speed and datasheet rotor parameters
omega_h = sqrt(p.W/(4*p.kf));
rpm_h = omega_h*60/(2*pi);
w_max_exact = p.rpm_max*2*pi/60;
T_max_rotor = p.T_max/4;
kf_datasheet = T_max_rotor/(w_max_exact^2);
TWR = p.T_max/p.W;

% Individual & total thrust and drag torque (rotors 1,3 vs 2,4 counter-rotating)
T_rotors = p.kf*(wVec.^2);
T_total = sum(T_rotors);
Q_rotors = opts.km*(wVec.^2);
Q_net = opts.km*(wVec(1)^2 + wVec(3)^2 - wVec(2)^2 - wVec(4)^2);

% Pure-yaw trim solver: given omega_13, find omega_24 such that T_total = W
if isnan(opts.omega_13)
    w13 = omega_h;
else
    w13 = opts.omega_13;
end

w24Sq = 2*(omega_h^2) - w13^2;
isTrimFeasible = (w13 >= 0) && (w24Sq >= 0);
if isTrimFeasible
    w24 = sqrt(w24Sq);
else
    w24 = NaN;
end

wTrimVec = [w13; w24; w13; w24];
T_trim = p.kf*sum(wTrimVec.^2);
Q_trim = opts.km*(2*w13^2 - 2*w24^2);

yaw_trim = struct( ...
    "omega_13", w13, ...
    "omega_24", w24, ...
    "omega_vec", wTrimVec, ...
    "T_total", T_trim, ...
    "Q_net", Q_trim, ...
    "is_feasible", isTrimFeasible);

out = struct( ...
    "omega", wVec, ...
    "T_rotors", T_rotors, ...
    "T_total", T_total, ...
    "omega_h", omega_h, ...
    "rpm_h", rpm_h, ...
    "T_max_rotor", T_max_rotor, ...
    "kf_datasheet", kf_datasheet, ...
    "TWR", TWR, ...
    "km", opts.km, ...
    "Q_rotors", Q_rotors, ...
    "Q_net", Q_net, ...
    "yaw_trim", yaw_trim);
end
