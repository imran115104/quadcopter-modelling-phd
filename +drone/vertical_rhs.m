function [x_dot, y, aux] = vertical_rhs(x, T, d_z, p, opts)
%VERTICAL_RHS Control-affine vertical quadcopter state-space dynamics.
%   [X_DOT, Y, AUX] = DRONE.VERTICAL_RHS(X, T, D_Z, P) evaluates the
%   vertical flight right-hand side for state X = [z; v_z], total rotor
%   thrust T [N], vertical disturbance force D_Z [N], and parameter struct
%   P from DRONE.PARAMS.
%
%   [X_DOT, Y, AUX] = DRONE.VERTICAL_RHS(..., Name=Value) specifies
%   optional tilt angles and variable-mass (Meshchersky) terms:
%       phi     - Roll angle [rad] (default: 0)
%       theta   - Pitch angle [rad] (default: 0)
%       psi     - Yaw angle [rad] (default: 0)
%       m_dot   - Mass rate of change dm/dt [kg/s] (default: 0)
%       v_rel_z - Relative exhaust/payload ejection velocity in z [m/s] (default: 0)
%
%   Outputs:
%       x_dot - State derivative [v_z; a_z] (2x1)
%       y     - Measured altitude output z (scalar)
%       aux   - Diagnostic struct containing F_net, b, T_hover_tilt, R_BI,
%               A, B, C, D, sys, C_mat, O_mat, and det_C.

arguments
    x (2,1) double {mustBeReal, mustBeFinite}
    T (1,1) double {mustBeReal, mustBeFinite, mustBeNonnegative}
    d_z (1,1) double {mustBeReal, mustBeFinite}
    p (1,1) struct
    opts.phi (1,1) double {mustBeReal, mustBeFinite} = 0
    opts.theta (1,1) double {mustBeReal, mustBeFinite} = 0
    opts.psi (1,1) double {mustBeReal, mustBeFinite} = 0
    opts.m_dot (1,1) double {mustBeReal, mustBeFinite} = 0
    opts.v_rel_z (1,1) double {mustBeReal, mustBeFinite} = 0
end

cPsi = cos(opts.psi);
sPsi = sin(opts.psi);
cTh = cos(opts.theta);
sTh = sin(opts.theta);
cPhi = cos(opts.phi);
sPhi = sin(opts.phi);

Rz = [cPsi, -sPsi, 0;
      sPsi,  cPsi, 0;
      0,     0,    1];
Ry = [ cTh, 0, sTh;
       0,   1, 0;
      -sTh, 0, cTh];
Rx = [1, 0,     0;
      0, cPhi, -sPhi;
      0, sPhi,  cPhi];
R_BI = Rz*Ry*Rx;

cosTilt = cPhi*cTh;
b = cosTilt/p.m;

a_z = b*T - p.g + d_z/p.m + (opts.m_dot*opts.v_rel_z)/p.m;
F_net = p.m*a_z;
T_hover_tilt = p.W/cosTilt;

x_dot = [x(2); a_z];
y = x(1);

A = [0, 1; 0, 0];
B = [0; b];
C = [1, 0];
D = 0;

sys = ss(A, B, C, D);
C_mat = ctrb(A, B);
O_mat = obsv(A, C);
det_C = det(C_mat);

aux = struct( ...
    "F_net", F_net, ...
    "b", b, ...
    "T_hover_tilt", T_hover_tilt, ...
    "R_BI", R_BI, ...
    "A", A, ...
    "B", B, ...
    "C", C, ...
    "D", D, ...
    "sys", sys, ...
    "C_mat", C_mat, ...
    "O_mat", O_mat, ...
    "det_C", det_C);
end
