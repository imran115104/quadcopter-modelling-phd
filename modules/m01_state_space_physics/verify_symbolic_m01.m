%% Module 01: Symbolic Verification of Quadcopter Vertical State-Space Physics
% Derives the body-to-inertial ZYX rotation matrix, confirms the inertial
% vertical thrust projection, cross-checks numerically against Aerospace
% Toolbox angle2dcm, and verifies transfer function, controllability, and
% observability properties using Symbolic Math Toolbox.

%% 1. Symbolic Variables & Body-to-Inertial Rotation Matrix (ZYX Euler)
syms psi theta phi m T g d_z m_dot v_rel_z real
syms s

Rz = [cos(psi), -sin(psi), 0;
      sin(psi),  cos(psi), 0;
      0,         0,        1];

Ry = [cos(theta),  0, sin(theta);
      0,           1, 0;
      -sin(theta), 0, cos(theta)];

Rx = [1, 0,         0;
      0, cos(phi), -sin(phi);
      0, sin(phi),  cos(phi)];

R_BI = simplify(Rz*Ry*Rx);
thrustInertial = simplify(R_BI*[sym(0); sym(0); T]);
Tz_inertial = simplify(thrustInertial(3));

expectedTz = T*cos(phi)*cos(theta);
assert(isequal(simplify(Tz_inertial - expectedTz), sym(0)), ...
    "Inertial z-thrust projection mismatch.");

fprintf("=========================================================================\n");
fprintf("MODULE 01: SYMBOLIC VERIFICATION (Symbolic Math + Aerospace Toolboxes)\n");
fprintf("=========================================================================\n\n");

fprintf("1) Body-to-Inertial Rotation Matrix R_BI = Rz(psi)*Ry(theta)*Rx(phi):\n");
disp(R_BI);

fprintf("   Inertial Thrust Vector R_BI * [0; 0; T]:\n");
disp(thrustInertial);

fprintf("   Inertial z-Thrust Component Tz = %s  [EXACT MATCH]\n\n", char(Tz_inertial));

%% 2. Numerical Cross-Check Against Aerospace Toolbox angle2dcm
rng(42, "twister");
numTrials = 5;
psiSamples = -pi + 2*pi*rand(numTrials, 1);
thetaSamples = -pi/2.2 + (2*pi/2.2)*rand(numTrials, 1);
phiSamples = -pi + 2*pi*rand(numTrials, 1);

R_BI_func = matlabFunction(R_BI, Vars=[psi, theta, phi]);
maxMatrixErr = 0;

fprintf("2) Numerical Cross-Check vs. Aerospace Toolbox angle2dcm(psi,theta,phi,'ZYX')':\n");
fprintf("   %-6s  %-10s  %-10s  %-10s  %-14s\n", "Trial", "psi [rad]", "theta [rad]", "phi [rad]", "Max |Delta R|");
fprintf("   %s\n", repmat('-', 1, 58));

for idx = 1:numTrials
    R_sym_num = R_BI_func(psiSamples(idx), thetaSamples(idx), phiSamples(idx));
    R_aero = angle2dcm(psiSamples(idx), thetaSamples(idx), phiSamples(idx), "ZYX")';
    trialErr = max(abs(R_sym_num - R_aero), [], "all");
    maxMatrixErr = max(maxMatrixErr, trialErr);
    fprintf("   %-6d  %+10.6f  %+10.6f  %+10.6f  %14.3e\n", ...
        idx, psiSamples(idx), thetaSamples(idx), phiSamples(idx), trialErr);
end

assert(maxMatrixErr < 1e-12, ...
    "Symbolic R_BI disagreed with Aerospace Toolbox angle2dcm' (max error = %.3e).", maxMatrixErr);
fprintf("   Overall Max Matrix Error = %.3e (< 1e-12)  [PASS]\n\n", maxMatrixErr);

%% 3. Symbolic Control-Affine State-Space, Transfer Function, and Rank Collapse
b_sym = cos(phi)*cos(theta)/m;
a_z_sym = simplify(b_sym*T - g + d_z/m + (m_dot*v_rel_z)/m);

A_sym = sym([0, 1; 0, 0]);
B_sym = [sym(0); b_sym];
C_sym = sym([1, 0]);

G_s = simplify(C_sym*((s*eye(2) - A_sym)^(-1))*B_sym);
expectedG = cos(phi)*cos(theta)/(m*s^2);
assert(isequal(simplify(G_s - expectedG), sym(0)), ...
    "Symbolic transfer function G(s) mismatch.");

% Symbolic Kalman controllability & observability matrices
% (Control System Toolbox ctrb/obsv preallocate double arrays, so we build
% the exact symbolic [B, A*B] and [C; C*A] matrices and cross-check
% numerically against ctrb/obsv at a reference tilt.)
C_mat_sym = simplify([B_sym, A_sym*B_sym]);
det_C_sym = simplify(localDet(C_mat_sym));
O_mat_sym = simplify([C_sym; C_sym*A_sym]);

% Cross-check symbolic C_mat and O_mat against Control System Toolbox ctrb/obsv
A_num = double(A_sym);
B_num = double(subs(B_sym, [m, phi, theta], [0.75, 0.2, 0.4]));
C_num = double(C_sym);
assert(max(abs(double(subs(C_mat_sym, [m, phi, theta], [0.75, 0.2, 0.4])) - ctrb(A_num, B_num)), [], "all") < 1e-15, ...
    "Symbolic controllability matrix disagreed with ctrb(A, B).");
assert(max(abs(double(O_mat_sym) - obsv(A_num, C_num)), [], "all") < 1e-15, ...
    "Symbolic observability matrix disagreed with obsv(A, C).");

C_mat_90 = subs(C_mat_sym, theta, sym(pi)/2);
rank_C_90 = rank(C_mat_90);
rank_O_90 = rank(subs(O_mat_sym, theta, sym(pi)/2));

assert(rank_C_90 == 0, "Expected exact controllability rank 0 at theta = pi/2.");
assert(rank_O_90 == 2, "Expected exact observability rank 2 at theta = pi/2.");

fprintf("3) Symbolic Vertical Dynamics & State-Space Analysis:\n");
fprintf("   a_z(T, d_z, m_dot, v_rel_z) = %s\n", char(a_z_sym));
fprintf("   Transfer Function G(s)      = %s  [EXACT MATCH]\n\n", char(G_s));

fprintf("   Controllability Matrix C_mat = ctrb(A, B):\n");
disp(C_mat_sym);
fprintf("   det(ctrb(A, B))             = %s\n\n", char(det_C_sym));

fprintf("   Observability Matrix O_mat = obsv(A, C):\n");
disp(O_mat_sym);

fprintf("   Exact rank(subs(C_mat, theta, pi/2)) = %d  [COLLAPSED TO 0]\n", double(rank_C_90));
fprintf("   Exact rank(subs(O_mat, theta, pi/2)) = %d  [FULLY OBSERVABLE]\n", double(rank_O_90));
fprintf("\nAll symbolic verifications passed.\n");

%% Local Helper Function
function dVal = localDet(M)
%LOCALDET Compute determinant in isolated function scope (avoids workspace shadowing).
dVal = det(M);
end
