%% Module 01: Vertical State-Space Physics — Verification & Publication Figures
% Reproduces and extends Chapters 1-2 of Dr. Ma Mohin's "Mathematical
% Modelling of Drones for Beginners" (2026) using +drone/params.m and
% +drone/vertical_rhs.m, printing a hand-vs-MATLAB verification table and
% exporting 3 publication-grade figures (600 DPI PNG + vector PDF).

%% 1. Environment Setup & Paths
scriptDir = fileparts(mfilename("fullpath"));
repoRoot = fileparts(fileparts(scriptDir));
if ~contains(path, repoRoot)
    addpath(repoRoot);
end

figDir = fullfile(scriptDir, "figures");
if ~exist(figDir, "dir")
    mkdir(figDir);
end

close all;

% Colorblind-safe Okabe-Ito palette
oiBlue = [0.000, 0.447, 0.698];      % #0072B2
oiVermillion = [0.835, 0.369, 0.000]; % #D55E00
oiGreen = [0.000, 0.620, 0.451];      % #009E73
oiOrange = [0.902, 0.624, 0.000];     % #E69F00
oiPurple = [0.800, 0.475, 0.655];     % #CC79A7
oiBlack = [0.102, 0.102, 0.102];      % #1A1A1A
oiGrey = [0.550, 0.550, 0.550];

%% 2. Hand-Calculation vs. MATLAB Verification Table
pStd = drone.params("standard");
pThm = drone.params("thermal");

% Worked Ex. 1.1: m = 0.75 kg, T = 8.00 N, d_z = 0
[xdot11, ~, aux11] = drone.vertical_rhs([0; 0], 8.00, 0, pStd);

% Worked Ex. 2.1: x = [2.40; 0.80], T = 7.80 N, d_z = -0.15 N
[xdot21, y21, ~] = drone.vertical_rhs([2.40; 0.80], 7.80, -0.15, pStd);

% Listing 2.2: Hover manifold divergence over t = 3 s
tDiv = 3.0;
xA0 = [10; 2];
xB0 = [10; -2];
[xdotA, ~, ~] = drone.vertical_rhs(xA0, pStd.W, 0, pStd);
[xdotB, ~, ~] = drone.vertical_rhs(xB0, pStd.W, 0, pStd);
zA_3 = xA0(1) + xA0(2)*tDiv + 0.5*xdotA(2)*tDiv^2;
zB_3 = xB0(1) + xB0(2)*tDiv + 0.5*xdotB(2)*tDiv^2;
sep_3 = abs(zA_3 - zB_3);

% Strong downdraft reversal: T = 7.80 N, d_z = -0.45 N
[xdotDown, ~, ~] = drone.vertical_rhs([2.40; 0.80], 7.80, -0.45, pStd);

% Meshchersky variable-mass sign check: m_dot = -0.01 kg/s, v_rel_z = -5 m/s
[xdotBase, ~, ~] = drone.vertical_rhs([0; 0], pStd.W, 0, pStd);
[xdotMesh, ~, ~] = drone.vertical_rhs([0; 0], pStd.W, 0, pStd, m_dot=-0.01, v_rel_z=-5.0);
deltaAzMesh = xdotMesh(2) - xdotBase(2);

% Hover thrust multipliers at phi = 0 for theta = 20, 30, 45 deg
[~, ~, aux20] = drone.vertical_rhs([0; 0], pStd.W, 0, pStd, theta=deg2rad(20));
[~, ~, aux30] = drone.vertical_rhs([0; 0], pStd.W, 0, pStd, theta=deg2rad(30));
[~, ~, aux45] = drone.vertical_rhs([0; 0], pStd.W, 0, pStd, theta=deg2rad(45));
mult20 = aux20.T_hover_tilt/pStd.W;
mult30 = aux30.T_hover_tilt/pStd.W;
mult45 = aux45.T_hover_tilt/pStd.W;

% Controllability & observability ranks at theta = 0, pi/4, pi/2
rankTol = 1e-12;
[~, ~, auxR0] = drone.vertical_rhs([0; 0], pStd.W, 0, pStd, theta=0);
[~, ~, auxR45] = drone.vertical_rhs([0; 0], pStd.W, 0, pStd, theta=pi/4);
[~, ~, auxR90] = drone.vertical_rhs([0; 0], pStd.W, 0, pStd, theta=pi/2);

rows = {
    "Worked Ex. 1.1: Weight W [N]",                   7.3575,      pStd.W;
    "Worked Ex. 1.1: Net Force F_net [N]",            0.6425,      aux11.F_net;
    "Worked Ex. 1.1: Vertical Accel z_ddot [m/s^2]",  0.8566667,   xdot11(2);
    "Worked Ex. 2.1: Velocity z_dot [m/s]",           0.8000000,   xdot21(1);
    "Worked Ex. 2.1: Accel z_ddot [m/s^2]",           0.3900000,   xdot21(2);
    "Worked Ex. 2.1: Output y = z [m]",               2.4000000,   y21;
    "Listing 2.2: z_A(3 s) [m]",                     16.0000000,   zA_3;
    "Listing 2.2: z_B(3 s) [m]",                      4.0000000,   zB_3;
    "Listing 2.2: Separation |z_A - z_B| [m]",       12.0000000,   sep_3;
    "Strong Downdraft: a_z (d_z = -0.45 N) [m/s^2]", -0.0100000,   xdotDown(2);
    "Datasheet Standard: T_max [N]",                 14.7150000,   pStd.T_max;
    "Datasheet Standard: TWR [-]",                    2.0000000,   pStd.TWR;
    "Datasheet Standard: theta_max [deg]",           60.0000000,   pStd.theta_max_deg;
    "Datasheet Thermal: TWR [-]",                     1.6666667,   pThm.TWR;
    "Datasheet Thermal: theta_max [deg]",            53.1301024,   pThm.theta_max_deg;
    "Hover Multiplier (phi=0, theta=20 deg) [-]",     1.0641778,   mult20;
    "Hover Multiplier (phi=0, theta=30 deg) [-]",     1.1547005,   mult30;
    "Hover Multiplier (phi=0, theta=45 deg) [-]",     1.4142136,   mult45;
    "Meshchersky Reaction: delta a_z [m/s^2]",        0.05/0.75,   deltaAzMesh;
    "Rank C_mat (theta = 0 deg, tol=1e-12)",          2.0,         rank(auxR0.C_mat, rankTol);
    "Rank C_mat (theta = 45 deg, tol=1e-12)",         2.0,         rank(auxR45.C_mat, rankTol);
    "Rank C_mat (theta = 90 deg, tol=1e-12)",         0.0,         rank(auxR90.C_mat, rankTol);
    "Rank O_mat (theta = 90 deg, tol=1e-12)",         2.0,         rank(auxR90.O_mat, rankTol)
};

fprintf("============================================================================================\n");
fprintf("MODULE 01: HAND CALCULATION VS. MATLAB VERIFICATION TABLE\n");
fprintf("============================================================================================\n");
fprintf("%-47s  %12s  %12s  %12s\n", "Quantity", "Hand Math", "MATLAB", "|Error|");
fprintf("%s\n", repmat('-', 1, 92));
for k = 1:size(rows, 1)
    handVal = rows{k, 2};
    matlabVal = rows{k, 3};
    absErr = abs(matlabVal - handVal);
    fprintf("%-47s  %12.6f  %12.6f  %12.3e\n", rows{k, 1}, handVal, matlabVal, absErr);
end
fprintf("%s\n\n", repmat('=', 1, 92));

%% 3. Figure 1: Tilt & Payload Acceleration Envelope + Hover Thrust Multiplier
fig1 = figure(Color="w", Units="inches", Position=[1, 1, 12.2, 4.9]);
tl1 = tiledlayout(fig1, 1, 2, TileSpacing="compact", Padding="compact");

% Left panel: z_ddot_max(m, theta) contourf
ax1 = nexttile(tl1, 1);
mVec = linspace(0.50, 1.50, 240);
thetaDegVec = linspace(0, 70, 240);
[M_grid, Th_grid] = meshgrid(mVec, thetaDegVec);
Zddot_max = (pStd.T_max.*cosd(Th_grid))./M_grid - pStd.g;

levels = -10:2:20;
contourf(ax1, M_grid, Th_grid, Zddot_max, levels, LineColor="none");
hold(ax1, "on");
colormap(ax1, parula(256));

% Zero-margin climb boundary (z_ddot_max = 0)
contour(ax1, M_grid, Th_grid, Zddot_max, [0, 0], ...
    LineColor=oiBlack, LineWidth=2.2, LineStyle="-");
contour(ax1, M_grid, Th_grid, Zddot_max, [2, 5, 10], ...
    LineColor=[1, 1, 1], LineWidth=0.8, LineStyle=":", ShowText="on", ...
    LabelFormat="%+.0f");

% Standard and Thermal operating ceiling markers
plot(ax1, pStd.m, pStd.theta_max_deg, "o", MarkerSize=9, ...
    MarkerFaceColor=oiVermillion, MarkerEdgeColor="w", LineWidth=1.4);
plot(ax1, pThm.m, pThm.theta_max_deg, "s", MarkerSize=9, ...
    MarkerFaceColor=oiOrange, MarkerEdgeColor=oiBlack, LineWidth=1.3);

text(ax1, pStd.m + 0.03, pStd.theta_max_deg + 3.2, ...
    "Standard $(0.75\;\mathrm{kg},\;60.0^\circ)$", ...
    Interpreter="latex", FontSize=9.5, Color="w", ...
    BackgroundColor=[0.1, 0.1, 0.1, 0.65], Margin=2);
text(ax1, pThm.m + 0.03, pThm.theta_max_deg + 3.2, ...
    "Thermal $(0.90\;\mathrm{kg},\;53.1^\circ)$", ...
    Interpreter="latex", FontSize=9.5, Color="w", ...
    BackgroundColor=[0.1, 0.1, 0.1, 0.65], Margin=2);
text(ax1, 1.07, 46.5, "$\ddot{z}_{\max} = 0$ (hover ceiling)", ...
    Interpreter="latex", FontSize=9.5, Color=oiBlack, ...
    BackgroundColor=[1, 1, 1, 0.78], Margin=2);

cb1 = colorbar(ax1);
cb1.Label.String = "$\ddot{z}_{\max}\;[\mathrm{m/s^2}]$";
cb1.Label.Interpreter = "latex";
cb1.Label.FontSize = 11;
cb1.TickLabelInterpreter = "latex";

xlabel(ax1, "Total Mass $m\;[\mathrm{kg}]$", Interpreter="latex", FontSize=11);
ylabel(ax1, "Pitch Angle $\theta\;[\mathrm{deg}]$", Interpreter="latex", FontSize=11);
title(ax1, "(a) Max Vertical Accel. Envelope ($T_{\max}=14.715\;\mathrm{N}$)", ...
    Interpreter="latex", FontSize=11.5);
xlim(ax1, [0.50, 1.50]);
ylim(ax1, [0, 70]);
set(ax1, TickLabelInterpreter="latex", FontSize=10, Box="on", Layer="top");

% Right panel: Hover thrust multiplier 1/(cos(phi)*cos(theta))
ax2 = nexttile(tl1, 2);
thetaPlot = linspace(0, 62, 300);
phiList = [0, 15, 30];
phiColors = {oiBlue, oiGreen, oiVermillion};
phiStyles = {"-", "--", "-."};

hold(ax2, "on");
for i = 1:numel(phiList)
    multCurve = 1./(cosd(phiList(i)).*cosd(thetaPlot));
    plot(ax2, thetaPlot, multCurve, Color=phiColors{i}, ...
        LineStyle=phiStyles{i}, LineWidth=2.1, ...
        DisplayName=sprintf("$\\phi = %d^\\circ$", phiList(i)));
end

% Reference lines for Standard and Thermal TWR limits
yline(ax2, pStd.TWR, ":", Color=oiBlack, LineWidth=1.3, ...
    DisplayName="Standard $\mathrm{TWR}=2.00$");
yline(ax2, pThm.TWR, ":", Color=oiPurple, LineWidth=1.3, ...
    DisplayName="Thermal $\mathrm{TWR}=1.67$");

% Annotate +6.4% (20 deg), +15.5% (30 deg), +41.4% (45 deg) on phi = 0 curve
annotAngles = [20, 30, 45];
annotLabels = ["$+6.4\%\;(20^\circ)$", "$+15.5\%\;(30^\circ)$", "$+41.4\%\;(45^\circ)$"];
annotOffsets = [2.2, -0.09; 2.2, -0.09; 2.2, -0.06];
for i = 1:numel(annotAngles)
    thA = annotAngles(i);
    valA = 1/cosd(thA);
    plot(ax2, thA, valA, "o", MarkerSize=6.5, ...
        MarkerFaceColor=oiBlue, MarkerEdgeColor="w", LineWidth=1.1, ...
        HandleVisibility="off");
    text(ax2, thA + annotOffsets(i, 1), valA + annotOffsets(i, 2), ...
        annotLabels(i), Interpreter="latex", FontSize=9.5, Color=oiBlue);
end

xlabel(ax2, "Pitch Angle $\theta\;[\mathrm{deg}]$", Interpreter="latex", FontSize=11);
ylabel(ax2, "Hover Thrust Multiplier $1/(\cos\phi\cos\theta)\;[-]$", ...
    Interpreter="latex", FontSize=11);
title(ax2, "(b) Tilt Hover Thrust Penalty Across Roll Angles", ...
    Interpreter="latex", FontSize=11.5);
xlim(ax2, [0, 62]);
ylim(ax2, [0.90, 2.55]);
grid(ax2, "on");
ax2.GridAlpha = 0.25;
legend(ax2, Location="northwest", Interpreter="latex", FontSize=9.5, Box="on");
set(ax2, TickLabelInterpreter="latex", FontSize=10, Box="on");

exportFigurePair(fig1, figDir, "fig01_tilt_payload_envelope");

%% 4. Figure 2: Phase Portrait & Hover Manifold Divergence
fig2 = figure(Color="w", Units="inches", Position=[1.2, 1.2, 12.2, 4.9]);
tl2 = tiledlayout(fig2, 1, 2, TileSpacing="compact", Padding="compact");

[Z_q, V_q] = meshgrid(linspace(0.5, 19.5, 15), linspace(-2.7, 2.7, 13));

% Left panel: Forced vertical dynamics (Ex 1.1, Ex 2.1, Strong downdraft reversal)
ax21 = nexttile(tl2, 1);
hold(ax21, "on");

% Vector field corresponding to Worked Ex. 2.1 (a_z = +0.39 m/s^2)
dZ_q = V_q;
dV_q = xdot21(2)*ones(size(V_q));
normQ = hypot(dZ_q/20, dV_q/6);
normQ(normQ == 0) = 1;
quiver(ax21, Z_q, V_q, (dZ_q/20)./normQ, (dV_q/6)./normQ, 0.45, ...
    Color=[0.72, 0.72, 0.72], LineWidth=0.8, HandleVisibility="off");

% Trajectory 1: Worked Ex. 1.1 (T = 8.00 N, d_z = 0, a_z = +0.8567 m/s^2) from (0, 0)
a11 = xdot11(2);
v11 = linspace(0, 3.0, 200);
z11 = 0 + (v11.^2)/(2*a11);
plot(ax21, z11, v11, Color=oiBlue, LineWidth=2.3, ...
    DisplayName="Ex. 1.1: $T=8.00\;\mathrm{N},\;a_z=+0.857\;\mathrm{m/s^2}$");
plot(ax21, 0, 0, "o", MarkerSize=7, MarkerFaceColor=oiBlue, ...
    MarkerEdgeColor="w", HandleVisibility="off");

% Trajectory 2: Worked Ex. 2.1 (T = 7.80 N, d_z = -0.15 N, a_z = +0.39 m/s^2) from (2.40, 0.80)
a21 = xdot21(2);
v21 = linspace(0.80, 3.0, 200);
z21 = 2.40 + (v21.^2 - 0.80^2)/(2*a21);
plot(ax21, z21, v21, Color=oiGreen, LineWidth=2.3, LineStyle="--", ...
    DisplayName="Ex. 2.1: $T=7.80\;\mathrm{N},\;d_z=-0.15\;\mathrm{N},\;a_z=+0.39\;\mathrm{m/s^2}$");
plot(ax21, 2.40, 0.80, "s", MarkerSize=7.5, MarkerFaceColor=oiGreen, ...
    MarkerEdgeColor="w", HandleVisibility="off");

% Trajectory 3: Strong downdraft reversal (T = 7.80 N, d_z = -0.45 N, a_z = -0.01 m/s^2)
% Starting at (10.0, 0.40) so apex reversal occurs cleanly at z = 18.0 m inside [0, 20] m
aDown = xdotDown(2);
z0Down = 10.0;
v0Down = 0.40;
vDown = linspace(v0Down, -0.60, 250);
zDown = z0Down + (vDown.^2 - v0Down^2)/(2*aDown);
plot(ax21, zDown, vDown, Color=oiVermillion, LineWidth=2.3, LineStyle="-.", ...
    DisplayName="Downdraft: $T=7.80\;\mathrm{N},\;d_z=-0.45\;\mathrm{N},\;a_z=-0.01\;\mathrm{m/s^2}$");
plot(ax21, z0Down, v0Down, "^", MarkerSize=7.5, MarkerFaceColor=oiVermillion, ...
    MarkerEdgeColor="w", HandleVisibility="off");
zApex = z0Down - (v0Down^2)/(2*aDown);
plot(ax21, zApex, 0, "d", MarkerSize=8, MarkerFaceColor=oiOrange, ...
    MarkerEdgeColor=oiBlack, HandleVisibility="off");
text(ax21, zApex - 4.7, -0.78, sprintf("Apex reversal\n$(%.1f\\;\\mathrm{m},\\;0)$", zApex), ...
    Interpreter="latex", FontSize=9.2, Color=oiVermillion, ...
    BackgroundColor=[1, 1, 1, 0.85], Margin=2);

yline(ax21, 0, ":", Color=oiBlack, LineWidth=1.0, HandleVisibility="off");
xlabel(ax21, "Altitude $z\;[\mathrm{m}]$", Interpreter="latex", FontSize=11);
ylabel(ax21, "Vertical Velocity $v_z\;[\mathrm{m/s}]$", Interpreter="latex", FontSize=11);
title(ax21, "(a) Forced Vertical Phase Portrait (Exact Parabolas)", ...
    Interpreter="latex", FontSize=11.5);
xlim(ax21, [0, 20]);
ylim(ax21, [-3, 3]);
grid(ax21, "on");
ax21.GridAlpha = 0.25;
legend(ax21, Location="southwest", Interpreter="latex", FontSize=8.6, Box="on");
set(ax21, TickLabelInterpreter="latex", FontSize=10, Box="on");

% Right panel: Hover manifold (T = mg, v_z = 0) & Listing 2.2 divergence
ax22 = nexttile(tl2, 2);
hold(ax22, "on");

% Horizontal drift vector field (z_dot = v_z, v_z_dot = 0)
quiver(ax22, Z_q, V_q, sign(V_q).*abs(V_q)/3, zeros(size(V_q)), 0.55, ...
    Color=[0.74, 0.74, 0.74], LineWidth=0.8, HandleVisibility="off");

% Equilibrium hover manifold v_z = 0
plot(ax22, [0, 20], [0, 0], Color=oiBlack, LineWidth=2.5, ...
    DisplayName="Hover manifold ($T=mg,\;v_z=0$)");

% Listing 2.2 trajectories over t in [0, 3] s
tVec = linspace(0, 3, 100);
zA_traj = xA0(1) + xA0(2)*tVec;
zB_traj = xB0(1) + xB0(2)*tVec;

plot(ax22, zA_traj, 2*ones(size(tVec)), Color=oiBlue, LineWidth=2.8, ...
    DisplayName="$x_A(0)=[10;\;+2]^\top \rightarrow [16;\;+2]^\top$");
plot(ax22, zB_traj, -2*ones(size(tVec)), Color=oiVermillion, LineWidth=2.8, ...
    DisplayName="$x_B(0)=[10;\;-2]^\top \rightarrow [4;\;-2]^\top$");

% Start and end markers
plot(ax22, 10, 2, "o", MarkerSize=8, MarkerFaceColor="w", ...
    MarkerEdgeColor=oiBlue, LineWidth=1.8, HandleVisibility="off");
plot(ax22, 16, 2, ">", MarkerSize=9, MarkerFaceColor=oiBlue, ...
    MarkerEdgeColor="w", LineWidth=1.0, HandleVisibility="off");
plot(ax22, 10, -2, "o", MarkerSize=8, MarkerFaceColor="w", ...
    MarkerEdgeColor=oiVermillion, LineWidth=1.8, HandleVisibility="off");
plot(ax22, 4, -2, "<", MarkerSize=9, MarkerFaceColor=oiVermillion, ...
    MarkerEdgeColor="w", LineWidth=1.0, HandleVisibility="off");

% Visual separation guide at t = 3 s
plot(ax22, [4, 4], [-2, 0.9], ":", Color=oiGrey, LineWidth=1.2, HandleVisibility="off");
plot(ax22, [16, 16], [0.9, 2], ":", Color=oiGrey, LineWidth=1.2, HandleVisibility="off");
plot(ax22, [4, 16], [0.9, 0.9], "-", Color=oiPurple, LineWidth=1.8, HandleVisibility="off");
plot(ax22, [4, 16], [0.9, 0.9], "|", MarkerSize=10, Color=oiPurple, ...
    LineWidth=1.8, HandleVisibility="off");
text(ax22, 10, 1.25, "$\Delta z(3\;\mathrm{s}) = 12.0\;\mathrm{m}$", ...
    Interpreter="latex", FontSize=10, Color=oiPurple, ...
    HorizontalAlignment="center", BackgroundColor=[1, 1, 1, 0.85], Margin=2);

text(ax22, 10, -0.42, "Equilibrium line: neutrally stable ($\lambda_{1,2}=0$)", ...
    Interpreter="latex", FontSize=9.2, Color=oiBlack, ...
    HorizontalAlignment="center", BackgroundColor=[1, 1, 1, 0.82], Margin=2);

xlabel(ax22, "Altitude $z\;[\mathrm{m}]$", Interpreter="latex", FontSize=11);
ylabel(ax22, "Vertical Velocity $v_z\;[\mathrm{m/s}]$", Interpreter="latex", FontSize=11);
title(ax22, "(b) Open-Loop Hover Manifold \& Listing 2.2 Divergence", ...
    Interpreter="latex", FontSize=11.5);
xlim(ax22, [0, 20]);
ylim(ax22, [-3, 3]);
grid(ax22, "on");
ax22.GridAlpha = 0.25;
legend(ax22, Location="southeast", Interpreter="latex", FontSize=8.8, Box="on");
set(ax22, TickLabelInterpreter="latex", FontSize=10, Box="on");

exportFigurePair(fig2, figDir, "fig02_phase_portrait");

%% 5. Figure 3: Controllability Collapse & Downdraft Sensitivity (+ s-Plane Inset)
fig3 = figure(Color="w", Units="inches", Position=[1.4, 1.4, 12.2, 4.9]);
tl3 = tiledlayout(fig3, 1, 2, TileSpacing="compact", Padding="compact");

% Left panel: Normalized |det(C)|/b0^2 and singular value sigma(C) vs theta
ax31 = nexttile(tl3, 1);
thetaDeg90 = linspace(0, 90, 300);

detNorm0 = (cosd(0).*cosd(thetaDeg90)).^2;
detNorm30 = (cosd(30).*cosd(thetaDeg90)).^2;
sigma0 = (cosd(0).*cosd(thetaDeg90))/pStd.m;
sigma30 = (cosd(30).*cosd(thetaDeg90))/pStd.m;

yyaxis(ax31, "left");
p1 = plot(ax31, thetaDeg90, detNorm0, Color=oiBlue, LineStyle="-", LineWidth=2.3);
hold(ax31, "on");
p2 = plot(ax31, thetaDeg90, detNorm30, Color=oiVermillion, LineStyle="-", LineWidth=2.3);
ylabel(ax31, "Normalized $|\det(\mathcal{C})|/b_0^2 = \cos^2\phi\cos^2\theta\;[-]$", ...
    Interpreter="latex", FontSize=10.5);
ylim(ax31, [0, 1.08]);
ax31.YColor = oiBlack;

yyaxis(ax31, "right");
p3 = plot(ax31, thetaDeg90, sigma0, Color=oiBlue, LineStyle="--", LineWidth=1.9);
p4 = plot(ax31, thetaDeg90, sigma30, Color=oiVermillion, LineStyle="--", LineWidth=1.9);
ylabel(ax31, "Singular Value $\sigma(\mathcal{C}) = \cos\phi\cos\theta/m\;[\mathrm{kg}^{-1}]$", ...
    Interpreter="latex", FontSize=10.5);
ylim(ax31, [0, 1.44]);
ax31.YColor = oiBlack;

% Tilt ceilings and collapse point
yyaxis(ax31, "left");
xline(ax31, pThm.theta_max_deg, ":", Color=oiOrange, LineWidth=1.4, HandleVisibility="off");
xline(ax31, pStd.theta_max_deg, ":", Color=oiGreen, LineWidth=1.4, HandleVisibility="off");
plot(ax31, 90, 0, "p", MarkerSize=12, MarkerFaceColor=oiVermillion, ...
    MarkerEdgeColor=oiBlack, LineWidth=1.2, HandleVisibility="off");

text(ax31, pThm.theta_max_deg - 1.5, 0.92, "$53.1^\circ$ (Thermal)", ...
    Interpreter="latex", FontSize=8.8, Color=oiOrange, HorizontalAlignment="right");
text(ax31, pStd.theta_max_deg + 1.5, 0.82, "$60.0^\circ$ (Std.)", ...
    Interpreter="latex", FontSize=8.8, Color=oiGreen, HorizontalAlignment="left");
text(ax31, 88.5, 0.24, ["Collapse at $90^\circ$", "$\mathrm{rank}(\mathcal{C})=0$"], ...
    Interpreter="latex", FontSize=9.2, Color=oiVermillion, ...
    HorizontalAlignment="right", BackgroundColor=[1, 1, 1, 0.88], Margin=2);

xlabel(ax31, "Pitch Angle $\theta\;[\mathrm{deg}]$", Interpreter="latex", FontSize=11);
title(ax31, "(a) Controllability Degradation \& Rank Collapse ($m=0.75\;\mathrm{kg}$)", ...
    Interpreter="latex", FontSize=11.5);
xlim(ax31, [0, 92]);
grid(ax31, "on");
ax31.GridAlpha = 0.25;
legend(ax31, [p1, p2, p3, p4], ...
    {"$|\det(\mathcal{C})|/b_0^2$ ($\phi=0^\circ$)", ...
     "$|\det(\mathcal{C})|/b_0^2$ ($\phi=30^\circ$)", ...
     "$\sigma(\mathcal{C})$ ($\phi=0^\circ$)", ...
     "$\sigma(\mathcal{C})$ ($\phi=30^\circ$)"}, ...
    Location="southwest", Interpreter="latex", FontSize=8.8, Box="on");
set(ax31, TickLabelInterpreter="latex", FontSize=10, Box="on");

% Right panel: Vertical accel loss per 1 N downdraft across m = 0.75, 0.90, 1.20 kg
ax32 = nexttile(tl3, 2);
masses = [0.75, 0.90, 1.20];
accelLoss = 1./masses;
barColors = [oiBlue; oiOrange; oiGreen];

bHandle = bar(ax32, 1:3, accelLoss, 0.52, FaceColor="flat", EdgeColor=oiBlack, LineWidth=1.1);
bHandle.CData = barColors;
hold(ax32, "on");
stem(ax32, 1:3, accelLoss, Color=oiBlack, LineWidth=1.2, Marker="o", ...
    MarkerFaceColor="w", MarkerSize=6.5, LineStyle="none");

for i = 1:numel(masses)
    text(ax32, i, accelLoss(i) + 0.055, sprintf("$%.3f\\;\\mathrm{m/s^2}$", accelLoss(i)), ...
        Interpreter="latex", FontSize=10, HorizontalAlignment="center", Color=oiBlack);
end

xticks(ax32, 1:3);
xticklabels(ax32, {"$0.75\;\mathrm{kg}$ (Std.)", "$0.90\;\mathrm{kg}$ (Thermal)", "$1.20\;\mathrm{kg}$ (Heavy)"});
xlabel(ax32, "Quadcopter Mass Configuration $m$", Interpreter="latex", FontSize=11);
ylabel(ax32, "Accel. Loss per $1\;\mathrm{N}$ Downdraft $|\Delta a_z|=1/m\;[\mathrm{m/s^2}]$", ...
    Interpreter="latex", FontSize=10.5);
title(ax32, "(b) Gust Sensitivity vs. Mass \& Open-Loop Poles", ...
    Interpreter="latex", FontSize=11.5);
ylim(ax32, [0, 1.85]);
xlim(ax32, [0.4, 3.6]);
grid(ax32, "on");
ax32.GridAlpha = 0.25;
set(ax32, TickLabelInterpreter="latex", FontSize=10, Box="on");

% Pole-zero inset showing double pole at s = 0
axInset = axes(fig3, Position=[0.79, 0.65, 0.155, 0.22]);
hold(axInset, "on");
xline(axInset, 0, "-", Color=oiGrey, LineWidth=0.9);
yline(axInset, 0, "-", Color=oiGrey, LineWidth=0.9);
plot(axInset, 0, 0, "x", Color=oiVermillion, MarkerSize=11, LineWidth=2.2);
plot(axInset, 0, 0, "o", Color=oiVermillion, MarkerSize=14, LineWidth=1.0);
text(axInset, 0.12, 0.56, ["Double pole", "$s_{1,2}=0$"], ...
    Interpreter="latex", FontSize=8.0, Color=oiVermillion);
text(axInset, -0.92, -0.68, "$G(s)=\frac{b}{s^2}$", ...
    Interpreter="latex", FontSize=8.5, Color=oiBlack);
xlim(axInset, [-1, 1]);
ylim(axInset, [-1, 1]);
xticks(axInset, [-1, 0, 1]);
yticks(axInset, [-1, 0, 1]);
xlabel(axInset, "$\mathrm{Re}(s)$", Interpreter="latex", FontSize=8.0);
ylabel(axInset, "$\mathrm{Im}(s)$", Interpreter="latex", FontSize=8.0);
title(axInset, "Open-Loop $s$-Plane", Interpreter="latex", FontSize=8.5);
set(axInset, TickLabelInterpreter="latex", FontSize=7.5, Box="on", Color="w");

exportFigurePair(fig3, figDir, "fig03_controllability_collapse");

fprintf("Saved 3 figures (600 DPI PNG + vector PDF) to:\n  %s\n", figDir);

%% Local Helper Function
function exportFigurePair(figHandle, outputDir, baseName)
%EXPORTFIGUREPAIR Export figure as 600 DPI PNG and vector PDF.
pngFile = fullfile(outputDir, baseName + ".png");
pdfFile = fullfile(outputDir, baseName + ".pdf");
exportgraphics(figHandle, pngFile, Resolution=600);
exportgraphics(figHandle, pdfFile, ContentType="vector");
end
