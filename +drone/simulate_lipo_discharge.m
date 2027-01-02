function sim = simulate_lipo_discharge(T, p, opts)
%SIMULATE_LIPO_DISCHARGE Dynamic ODE45 electro-mechanical LiPo discharge model.
%   SIM = DRONE.SIMULATE_LIPO_DISCHARGE(T, P) couples constant electrical
%   propulsion power P_elec(T, v_c) to the shared piecewise-linear LiPo
%   open-circuit voltage table from DRONE.LIPO_PACK_PARAMS (3.30 V/cell at
%   0% SoC to 4.20 V/cell at 100% SoC, exact 3.70 V/cell mean over [0.2, 1.0])
%   with cell internal resistance R_int_cell, quadratic current solve I(t),
%   Joule heating I^2*R_pack, and ODE45 event termination at:
%       1) SoC <= SoC_min (default 0.20, 80% usable rule)
%       2) V_term <= n_cells*V_cutoff_cell (default 3.30 V/cell)
%       3) Voltage collapse (V_oc^2 - 4*R_pack*P_elec <= 0)
%
%   SIM = DRONE.SIMULATE_LIPO_DISCHARGE(T, P, Name=Value) supports:
%       v_c           - Axial climb rate [m/s] (default: 0)
%       n_cells       - Series LiPo cell count (default: bp.n_series = 3)
%       Q_Ah          - Pack capacity [Ah] (default: bp.C_Ah = 2.2)
%       R_int_cell    - Internal resistance per cell [ohm] (default: bp.R0_cell = 0.035)
%       SoC_init      - Initial State of Charge in [0, 1] (default: 1.0)
%       SoC_min       - Minimum allowable SoC (default: bp.soc_min = 0.20)
%       V_cutoff_cell - Terminal cutoff voltage per cell [V] (default: bp.V_cutoff_cell = 3.30)
%       A_total       - Optional override for total rotor disc area [m^2]
%       t_max_s       - Maximum integration horizon [s] (default: 7200)

arguments
    T (1,1) double {mustBeReal, mustBeFinite, mustBePositive}
    p (1,1) struct
    opts.v_c (1,1) double {mustBeReal, mustBeFinite, mustBeNonnegative} = 0
    opts.n_cells (1,1) double {mustBeInteger, mustBePositive} = 3
    opts.Q_Ah (1,1) double {mustBeReal, mustBeFinite, mustBePositive} = 2.2
    opts.R_int_cell (1,1) double {mustBeReal, mustBeFinite, mustBeNonnegative} = 0.035
    opts.SoC_init (1,1) double {mustBeBetween(opts.SoC_init, 0, 1)} = 1.0
    opts.SoC_min (1,1) double {mustBeBetween(opts.SoC_min, 0, 1)} = 0.20
    opts.V_cutoff_cell (1,1) double {mustBeReal, mustBeFinite, mustBePositive} = 3.30
    opts.A_total (1,1) double {mustBeReal} = NaN
    opts.t_max_s (1,1) double {mustBeReal, mustBeFinite, mustBePositive} = 7200
end

% Pull shared LiPo lookup table and pack constants (zero parameter drift with Simscape)
bp = drone.lipo_pack_params( ...
    n_series=opts.n_cells, ...
    C_Ah=opts.Q_Ah, ...
    R0_cell=opts.R_int_cell, ...
    V_cutoff_cell=opts.V_cutoff_cell, ...
    soc_min=opts.SoC_min);

E0_pack = (opts.SoC_init - bp.soc_min)*bp.V_nom_pack*bp.C_Ah*3600;
pwr = drone.momentum_power(T, p, v_c=opts.v_c, V_nom=bp.V_nom_pack, ...
    E0=E0_pack, A_total=opts.A_total);

P_elec = pwr.P_elec;
R_pack = bp.R0_pack;
V_cutoff = bp.V_cutoff_pack;
Q_coulombs = bp.C_Ah*3600;
socVec = bp.soc_vec;
vocPackVec = bp.v_oc_pack;

% Check immediate cutoff or collapse at t = 0
voc0 = evalVocPack(opts.SoC_init, socVec, vocPackVec);
[I0, vTerm0, disc0, isCollapsed0] = solvePackCurrent(voc0, P_elec, R_pack);

if isCollapsed0 || vTerm0 <= V_cutoff || opts.SoC_init <= bp.soc_min
    if isCollapsed0
        stopReason = "voltage_collapse";
    elseif vTerm0 <= V_cutoff
        stopReason = "voltage_cutoff";
    else
        stopReason = "soc_limit";
    end

    sim = packageResult(0, opts.SoC_init, voc0, vTerm0, I0, P_elec, R_pack, ...
        pwr.t_static_min, bp.n_series, bp.C_Ah, bp.R0_cell, stopReason, disc0);
    return;
end

% Integrate SoC(t) via ode45 with 3-condition terminal event detection
odeOpts = odeset( ...
    RelTol=1e-8, ...
    AbsTol=1e-10, ...
    MaxStep=5.0, ...
    Events=@(~, soc) dischargeEvents(soc, socVec, vocPackVec, P_elec, R_pack, ...
        bp.soc_min, V_cutoff));

odeFun = @(~, soc) socDerivative(soc, socVec, vocPackVec, P_elec, R_pack, Q_coulombs);
[tOut, socOut, ~, ~, ie] = ode45(odeFun, [0, opts.t_max_s], opts.SoC_init, odeOpts);

% Reconstruct full electrical telemetry along solution trajectory
nPts = numel(tOut);
vocOut = evalVocPack(socOut, socVec, vocPackVec);
IOut = zeros(nPts, 1);
vTermOut = zeros(nPts, 1);
discOut = zeros(nPts, 1);
for k = 1:nPts
    [IOut(k), vTermOut(k), discOut(k)] = solvePackCurrent(vocOut(k), P_elec, R_pack);
end

if isempty(ie)
    stopReason = "max_time";
else
    evCode = ie(end);
    switch evCode
        case 1
            stopReason = "soc_limit";
        case 2
            stopReason = "voltage_cutoff";
        case 3
            stopReason = "voltage_collapse";
        otherwise
            % Guaranteed unreachable for 3 defined events.
            stopReason = "unknown";
    end
end

sim = packageResult(tOut, socOut, vocOut, vTermOut, IOut, P_elec, R_pack, ...
    pwr.t_static_min, bp.n_series, bp.C_Ah, bp.R0_cell, stopReason, discOut);
end

%% Local Helper Functions
function voc = evalVocPack(soc, socVec, vocPackVec)
%EVALVOCPACK Piecewise-linear OCV lookup matching Simscape Battery (Table-Based).
sClamped = min(max(soc, 0.0), 1.0);
voc = interp1(socVec, vocPackVec, sClamped, "linear");
end

function [I, vTerm, disc, isCollapsed] = solvePackCurrent(voc, P_elec, R_pack)
%SOLVEPACKCURRENT Solve R_pack*I^2 - voc*I + P_elec = 0 for pack current I.
disc = voc^2 - 4*R_pack*P_elec;
if R_pack < 1e-12
    I = P_elec/voc;
    vTerm = voc;
    isCollapsed = false;
elseif disc <= 0
    isCollapsed = true;
    I = voc/(2*R_pack);
    vTerm = 0.5*voc;
else
    isCollapsed = false;
    I = (voc - sqrt(disc))/(2*R_pack);
    vTerm = voc - I*R_pack;
end
end

function dsoc = socDerivative(soc, socVec, vocPackVec, P_elec, R_pack, Q_coulombs)
%SOCDERIVATIVE Coulomb-counting SoC rate d(SoC)/dt = -I(t) / (3600*Q_Ah).
voc = evalVocPack(soc, socVec, vocPackVec);
I = solvePackCurrent(voc, P_elec, R_pack);
dsoc = -I/Q_coulombs;
end

function [value, isterminal, direction] = dischargeEvents(soc, socVec, vocPackVec, P_elec, R_pack, socMin, vCutoff)
%DISCHARGEEVENTS Terminate ode45 at SoC floor, terminal cutoff, or collapse.
voc = evalVocPack(soc, socVec, vocPackVec);
[~, vTerm, disc] = solvePackCurrent(voc, P_elec, R_pack);

value = [ ...
    soc - socMin; ...
    vTerm - vCutoff; ...
    disc - 1e-9];
isterminal = [1; 1; 1];
direction = [-1; -1; -1];
end

function sim = packageResult(tOut, socOut, vocOut, vTermOut, IOut, P_elec, R_pack, ...
    tStaticMin, nCells, QAh, RIntCell, stopReason, discOut)
%PACKAGERESULT Assemble structured telemetry output for LiPo simulation.
P_joule = (IOut.^2)*R_pack;
tEndS = tOut(end);
tEndMin = tEndS/60;

if numel(tOut) > 1
    E_joule_J = trapz(tOut, P_joule);
else
    E_joule_J = 0;
end
E_delivered_J = P_elec*tEndS;
lossMin = tStaticMin - tEndMin;
lossPct = 100*lossMin/tStaticMin;

sim = struct( ...
    "t_s", tOut, ...
    "t_min", tOut/60, ...
    "SoC", socOut, ...
    "V_oc", vocOut, ...
    "V_oc_cell", vocOut/nCells, ...
    "V_term", vTermOut, ...
    "V_term_cell", vTermOut/nCells, ...
    "I", IOut, ...
    "P_elec", P_elec, ...
    "P_joule", P_joule, ...
    "P_joule_mean", mean(P_joule), ...
    "E_delivered_J", E_delivered_J, ...
    "E_joule_J", E_joule_J, ...
    "discriminant", discOut, ...
    "t_end_s", tEndS, ...
    "t_end_min", tEndMin, ...
    "t_static_min", tStaticMin, ...
    "endurance_loss_min", lossMin, ...
    "endurance_loss_pct", lossPct, ...
    "SoC_end", socOut(end), ...
    "V_term_end_cell", vTermOut(end)/nCells, ...
    "stop_reason", stopReason, ...
    "n_cells", nCells, ...
    "Q_Ah", QAh, ...
    "R_int_cell", RIntCell, ...
    "R_pack", R_pack);
end
