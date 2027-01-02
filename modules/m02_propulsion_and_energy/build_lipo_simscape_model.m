function mdlPath = build_lipo_simscape_model()
%BUILD_LIPO_SIMSCAPE_MODEL Programmatically build quad_lipo_companion.slx.
%   MDLPATH = BUILD_LIPO_SIMSCAPE_MODEL() verifies R2026a Simscape Battery
%   and Foundation library block paths, programmatically constructs
%   modules/m02_propulsion_and_energy/quad_lipo_companion.slx using shared
%   parameters from +drone/params.m and +drone/lipo_pack_params.m, arranges
%   the diagram via Simulink.BlockDiagram.arrangeSystem, and saves the .slx.
%
%   Model Architecture:
%     - Mission_Power subsystem: switchable mission_mode_id
%         1 = "hover_std"     (0.75 kg, v_c = 0)
%         2 = "hover_thermal" (0.90 kg, v_c = 0)
%         3 = "climb_pulse"   (0.90 kg, three 20 s climbs at 2 m/s, 3 min apart)
%       computing exact Glauert electrical power P_elec(t).
%     - ESC_Bridge subsystem: P_elec / max(V_term, 6.0 V) through an
%       initialized 1 ms LPF (1/(0.001*s + 1)) to break the algebraic loop.
%     - Simscape Battery (Table-Based): shared 11-point LiPo OCV table,
%       exposed SOC port, thermal port wired to Convective Heat Transfer +
%       25 deg C ambient Temperature Source + Temperature Sensor.
%       Stage A toggles prm_dyn = off (isothermal pure-R0);
%       Stage B toggles prm_dyn = rc1 with R1, tau1, and convective cooling.
%     - Cutoff_Logic subsystem: stops simulation cleanly when SoC <= 0.20 OR
%       V_term <= n_series*3.30 V.
%     - Logs V_term, I_pack, SoC, P_elec, and T_pack (deg C) to out.logsout.

scriptDir = fileparts(mfilename("fullpath"));
repoRoot = fileparts(fileparts(scriptDir));
if ~contains(path, repoRoot)
    addpath(repoRoot);
end

mdlName = "quad_lipo_companion";
mdlPath = fullfile(scriptDir, mdlName + ".slx");

%% 1. Query & Verify Installed R2026a Simscape Libraries
requiredLibs = ["batt_lib", "ee_lib", "fl_lib", "nesl_utility", "simulink"];
for i = 1:numel(requiredLibs)
    load_system(requiredLibs(i));
end

blkBattery = resolveLibBlock("batt_lib", "Battery (Table-Based)");
blkCCS     = resolveLibBlock("fl_lib", "Controlled Current Source");
blkVSens   = resolveLibBlock("fl_lib", "Voltage Sensor");
blkElecRef = resolveLibBlock("fl_lib", "Electrical Reference");
blkConv    = resolveLibBlock("fl_lib", "Convective Heat Transfer");
blkTSrc    = resolveLibBlock("fl_lib", "Temperature Source");
blkTSens   = resolveLibBlock("fl_lib", "Temperature Sensor");
blkSolver  = resolveLibBlock("nesl_utility", "Solver Configuration");
blkSPS     = resolveLibBlock("nesl_utility", "Simulink-PS Converter");
blkPSS     = resolveLibBlock("nesl_utility", "PS-Simulink Converter");

fprintf("Verified R2026a Simscape block paths:\n");
fprintf("  Battery:  %s\n", blkBattery);
fprintf("  CCS:      %s\n", blkCCS);
fprintf("  VSensor:  %s\n", blkVSens);
fprintf("  ElecRef:  %s\n", blkElecRef);
fprintf("  ConvHT:   %s\n", blkConv);
fprintf("  TempSrc:  %s\n", blkTSrc);
fprintf("  TempSens: %s\n", blkTSens);
fprintf("  Solver:   %s\n", blkSolver);

%% 2. Create Fresh Model & Populate ModelWorkspace Defaults
if bdIsLoaded(mdlName)
    close_system(mdlName, 0);
end
if exist(mdlPath, "file")
    delete(mdlPath);
end

new_system(mdlName);
load_system(mdlName);

pStd = drone.params("standard");
pThm = drone.params("thermal");
bp = drone.lipo_pack_params();

% Compute exact initial current for default Stage A Standard hover
pwr0 = drone.momentum_power(pStd.W, pStd, v_c=0);
voc0 = bp.v_oc_pack(end);
I_init_default = (voc0 - sqrt(voc0^2 - 4*bp.R0_pack*pwr0.P_elec))/(2*bp.R0_pack);

mws = get_param(mdlName, "ModelWorkspace");
assignin(mws, "mission_mode_id", 1); % 1=hover_std, 2=hover_thermal, 3=climb_pulse
assignin(mws, "W_std", pStd.W);
assignin(mws, "W_thm", pThm.W);
assignin(mws, "rho_air", pStd.rho);
assignin(mws, "A_total", pStd.A_total);
assignin(mws, "FM_val", pStd.FM);
assignin(mws, "eta_val", pStd.eta);
assignin(mws, "bp_soc_vec", bp.soc_vec);
assignin(mws, "bp_v_oc_pack", bp.v_oc_pack);
assignin(mws, "bp_R0_pack_vec", bp.R0_pack_vec);
assignin(mws, "bp_R1_pack_vec", bp.R1_pack_vec);
assignin(mws, "bp_tau1_vec", bp.tau1_vec);
assignin(mws, "bp_C_Ah", bp.C_Ah);
assignin(mws, "bp_soc_min", bp.soc_min);
assignin(mws, "bp_V_cutoff_pack", bp.V_cutoff_pack);
assignin(mws, "bp_C_th_pack", bp.C_th_pack);
assignin(mws, "bp_T_amb", bp.T_amb);
assignin(mws, "hA_conv_sim", bp.hA_conv);
assignin(mws, "I_init", I_init_default);

% Configure solver & signal logging (ode23t, RelTol=1e-6, MaxStep=1.0)
set_param(mdlName, ...
    SolverType="Variable-step", ...
    Solver="ode23t", ...
    RelTol="1e-6", ...
    AbsTol="1e-8", ...
    MaxStep="1.0", ...
    StopTime="3600", ...
    ReturnWorkspaceOutputs="on", ...
    SignalLogging="on", ...
    SignalLoggingName="logsout");

%% 3. Build Subsystems: Mission_Power, ESC_Bridge, and Cutoff_Logic
buildMissionPowerSubsystem(mdlName);
buildEscBridgeSubsystem(mdlName);
buildCutoffLogicSubsystem(mdlName);

%% 4. Add Top-Level Simscape Physical Network (Electrical + Thermal)
battPath = mdlName + "/LiPo_Battery";
ccsPath  = mdlName + "/Controlled_Current_Source";
vsPath   = mdlName + "/Voltage_Sensor";
erefPath = mdlName + "/Electrical_Reference";
slvPath  = mdlName + "/Solver_Configuration";
spsPath  = mdlName + "/SL_to_PS_Current";
pssVPath = mdlName + "/PS_to_SL_Vterm";
pssSPath = mdlName + "/PS_to_SL_SoC";
convPath = mdlName + "/Convective_Cooling";
tsrcPath = mdlName + "/Ambient_25C";
tsnsPath = mdlName + "/Pack_Temp_Sensor";
pssTPath = mdlName + "/PS_to_SL_Temp";
biasTPath = mdlName + "/Kelvin_to_degC";

add_block(blkBattery, battPath, Position=[540, 180, 620, 270]);
set_param(battPath, ...
    T_dependence="simscape.enum.tablebattery.temperature_dependence.no", ...
    SOC_port="simscape.enum.tablebattery.enable.yes", ...
    prm_dyn="simscape.enum.tablebattery.prm_dyn.off", ...
    thermal_port="simscape.enum.thermaleffects.model", ...
    SOC_vec="bp_soc_vec", ...
    V0_vec="bp_v_oc_pack", ...
    R0_vec="bp_R0_pack_vec", ...
    R1_vec="bp_R1_pack_vec", ...
    tau1_vec="bp_tau1_vec", ...
    AH="bp_C_Ah", ...
    thermal_mass="bp_C_th_pack", ...
    thermal_mass_unit="J/K", ...
    stateOfCharge_specify="on", ...
    stateOfCharge="1", ...
    cell_temperature_specify="on", ...
    cell_temperature="bp_T_amb", ...
    cell_temperature_unit="K");

add_block(blkCCS, ccsPath, Position=[400, 185, 450, 245]);
add_block(blkVSens, vsPath, Position=[680, 185, 730, 245]);
add_block(blkElecRef, erefPath, Position=[560, 330, 600, 370]);
add_block(blkSolver, slvPath, Position=[410, 335, 470, 370]);

add_block(blkSPS, spsPath, Position=[310, 225, 345, 255]);
set_param(spsPath, Unit="A");

add_block(blkPSS, pssVPath, Position=[780, 215, 815, 245]);
set_param(pssVPath, Unit="V");

add_block(blkPSS, pssSPath, Position=[680, 110, 715, 140]);
set_param(pssSPath, Unit="1");

% Thermal convection branch (H -> Convective Heat Transfer -> 25 deg C Ambient + Temp Sensor)
add_block(blkConv, convPath, Position=[670, 310, 730, 350]);
set_param(convPath, area="1", area_unit="m^2", ...
    heat_tr_coeff="hA_conv_sim", heat_tr_coeff_unit="W/(m^2*K)");

add_block(blkTSrc, tsrcPath, Position=[780, 310, 825, 350]);
set_param(tsrcPath, temperature="bp_T_amb", temperature_unit="K");

add_block(blkTSens, tsnsPath, Position=[670, 390, 720, 430]);
set_param(tsnsPath, temperature_measure="foundation.enum.MeasurementReference.absolute");

add_block(blkPSS, pssTPath, Position=[770, 395, 805, 425]);
set_param(pssTPath, Unit="K");

add_block("simulink/Math Operations/Bias", biasTPath, Position=[845, 395, 905, 425]);
set_param(biasTPath, Bias="-273.15");

% Terminators / logging taps so top-level logged signals have clean named lines
add_block("simulink/Sinks/Terminator", mdlName + "/Log_T_pack", Position=[960, 398, 985, 422]);

%% 5. Wire Physical Ports & Simulink Signals
% Electrical conserving connections (verified from .ssc definitions):
%   Discharge I > 0 flows from CCS tail (RConn2) -> CCS head (LConn1).
%   Battery (+) = LConn1, Battery (SOC) = LConn2, Battery (-) = RConn1, Battery (H) = RConn2
%   VS (+) = LConn1, VS (V) = RConn1, VS (-) = RConn2
add_line(mdlName, "LiPo_Battery/LConn1", "Controlled_Current_Source/RConn2", autorouting="smart");
add_line(mdlName, "LiPo_Battery/LConn1", "Voltage_Sensor/LConn1", autorouting="smart");

add_line(mdlName, "LiPo_Battery/RConn1", "Controlled_Current_Source/LConn1", autorouting="smart");
add_line(mdlName, "LiPo_Battery/RConn1", "Voltage_Sensor/RConn2", autorouting="smart");
add_line(mdlName, "LiPo_Battery/RConn1", "Electrical_Reference/LConn1", autorouting="smart");
add_line(mdlName, "LiPo_Battery/RConn1", "Solver_Configuration/RConn1", autorouting="smart");

% Physical signal conversions
add_line(mdlName, "SL_to_PS_Current/RConn1", "Controlled_Current_Source/RConn1", autorouting="smart");
add_line(mdlName, "Voltage_Sensor/RConn1", "PS_to_SL_Vterm/LConn1", autorouting="smart");
add_line(mdlName, "LiPo_Battery/LConn2", "PS_to_SL_SoC/LConn1", autorouting="smart");

% Thermal conserving & temperature sensing connections
add_line(mdlName, "LiPo_Battery/RConn2", "Convective_Cooling/LConn1", autorouting="smart");
add_line(mdlName, "Convective_Cooling/RConn1", "Ambient_25C/LConn1", autorouting="smart");
add_line(mdlName, "LiPo_Battery/RConn2", "Pack_Temp_Sensor/LConn1", autorouting="smart");
add_line(mdlName, "Pack_Temp_Sensor/RConn1", "PS_to_SL_Temp/LConn1", autorouting="smart");
add_line(mdlName, "PS_to_SL_Temp/1", "Kelvin_to_degC/1", autorouting="smart");

% Simulink control & sensing interconnections with signal logging
hPelec = add_line(mdlName, "Mission_Power/1", "ESC_Bridge/1", autorouting="smart");
hIpack = add_line(mdlName, "ESC_Bridge/1", "SL_to_PS_Current/1", autorouting="smart");
hVterm = add_line(mdlName, "PS_to_SL_Vterm/1", "ESC_Bridge/2", autorouting="smart");
add_line(mdlName, "PS_to_SL_Vterm/1", "Cutoff_Logic/2", autorouting="smart");
hSoC   = add_line(mdlName, "PS_to_SL_SoC/1", "Cutoff_Logic/1", autorouting="smart");
hTpack = add_line(mdlName, "Kelvin_to_degC/1", "Log_T_pack/1", autorouting="smart");

enableSignalLog(hPelec, "P_elec");
enableSignalLog(hIpack, "I_pack");
enableSignalLog(hVterm, "V_term");
enableSignalLog(hSoC,   "SoC");
enableSignalLog(hTpack, "T_pack");

%% 6. Auto-Arrange Layout & Save Model
Simulink.BlockDiagram.arrangeSystem(mdlName);
save_system(mdlName, mdlPath);
fprintf("Successfully built and saved Simscape companion model:\n  %s\n", mdlPath);
end

%% Local Helper Functions
function blkPath = resolveLibBlock(libName, blockName)
%RESOLVELIBBLOCK Locate exact block path in an installed Simscape library.
matches = find_system(libName, MatchFilter=@Simulink.match.allVariants, Name=blockName);
if isempty(matches)
    error("build_lipo_simscape_model:BlockNotFound", ...
        "Could not find block '%s' in library '%s'.", blockName, libName);
end
blkPath = string(matches{1});
end

function enableSignalLog(lineHandle, sigName)
%ENABLESIGNALLOG Name a Simulink signal and enable Dataset logging.
set_param(lineHandle, Name=sigName);
srcPort = get_param(lineHandle, "SrcPortHandle");
set_param(srcPort, DataLogging="on", DataLoggingNameMode="Custom", ...
    DataLoggingName=sigName);
end

function buildMissionPowerSubsystem(mdlName)
%BUILDMISSIONPOWERSUBSYSTEM Build Glauert climb & hover electrical power block.
sub = mdlName + "/Mission_Power";
add_block("simulink/Ports & Subsystems/Subsystem", sub, Position=[40, 150, 155, 225]);
delete_line(sub, "In1/1", "Out1/1");
delete_block(sub + "/In1");
set_param(sub + "/Out1", Name="P_elec", Position=[640, 168, 670, 182]);

% Mode selector constant (1=hover_std, 2=hover_thermal, 3=climb_pulse)
add_block("simulink/Sources/Constant", sub + "/Mode_ID", ...
    Value="mission_mode_id", Position=[30, 35, 110, 65]);

% Thrust selector: 1->W_std, 2->W_thm, 3->W_thm
add_block("simulink/Sources/Constant", sub + "/W_Std", Value="W_std", Position=[30, 95, 95, 125]);
add_block("simulink/Sources/Constant", sub + "/W_Thm1", Value="W_thm", Position=[30, 135, 95, 165]);
add_block("simulink/Sources/Constant", sub + "/W_Thm2", Value="W_thm", Position=[30, 175, 95, 205]);
add_block("simulink/Signal Routing/Multiport Switch", sub + "/T_Switch", ...
    Inputs="3", Position=[175, 85, 215, 185]);

add_line(sub, "Mode_ID/1", "T_Switch/1", autorouting="smart");
add_line(sub, "W_Std/1", "T_Switch/2", autorouting="smart");
add_line(sub, "W_Thm1/1", "T_Switch/3", autorouting="smart");
add_line(sub, "W_Thm2/1", "T_Switch/4", autorouting="smart");

% Climb velocity pulse train: three 20 s climbs at 2 m/s spaced 3 min (180 s) apart
% Pulses at [30, 50] s, [210, 230] s, and [390, 410] s
pulseTimes = [30, 50, 210, 230, 390, 410];
pulseVals  = [2.0, -2.0, 2.0, -2.0, 2.0, -2.0];
add_block("simulink/Math Operations/Sum", sub + "/Pulse_Sum", ...
    Inputs="++++++", Position=[155, 275, 185, 405]);

for idx = 1:numel(pulseTimes)
    sName = sprintf("Step_%d", idx);
    yTop = 250 + (idx - 1)*35;
    add_block("simulink/Sources/Step", sub + "/" + sName, ...
        Time=string(pulseTimes(idx)), Before="0", After=string(pulseVals(idx)), ...
        Position=[30, yTop, 80, yTop + 24]);
    add_line(sub, sName + "/1", sprintf("Pulse_Sum/%d", idx), autorouting="smart");
end

add_block("simulink/Sources/Constant", sub + "/Zero_vc1", Value="0", Position=[155, 215, 195, 240]);
add_block("simulink/Sources/Constant", sub + "/Zero_vc2", Value="0", Position=[155, 245, 195, 270]);
add_block("simulink/Signal Routing/Multiport Switch", sub + "/vc_Switch", ...
    Inputs="3", Position=[245, 215, 285, 315]);

add_line(sub, "Mode_ID/1", "vc_Switch/1", autorouting="smart");
add_line(sub, "Zero_vc1/1", "vc_Switch/2", autorouting="smart");
add_line(sub, "Zero_vc2/1", "vc_Switch/3", autorouting="smart");
add_line(sub, "Pulse_Sum/1", "vc_Switch/4", autorouting="smart");

% Exact Glauert formula via Mux + Fcn block:
%   u(1) = T [N], u(2) = v_c [m/s]
%   v_h = sqrt(u(1)/(2*rho_air*A_total))
%   P_elec = u(1)*(0.5*u(2) + sqrt((0.5*u(2))^2 + u(1)/(2*rho_air*A_total)))/(FM_val*eta_val)
add_block("simulink/Signal Routing/Mux", sub + "/Mux_Tv", ...
    Inputs="2", Position=[345, 145, 355, 205]);
add_block("simulink/User-Defined Functions/Fcn", sub + "/Glauert_Pelec", ...
    Expr="u(1)*(0.5*u(2) + sqrt((0.5*u(2))^2 + u(1)/(2*rho_air*A_total)))/(FM_val*eta_val)", ...
    Position=[405, 158, 595, 192]);

add_line(sub, "T_Switch/1", "Mux_Tv/1", autorouting="smart");
add_line(sub, "vc_Switch/1", "Mux_Tv/2", autorouting="smart");
add_line(sub, "Mux_Tv/1", "Glauert_Pelec/1", autorouting="smart");
add_line(sub, "Glauert_Pelec/1", "P_elec/1", autorouting="smart");

Simulink.BlockDiagram.arrangeSystem(sub);
end

function buildEscBridgeSubsystem(mdlName)
%BUILDESCBRIDGESUBSYSTEM Divide P_elec by clamped V_term + initialized 1 ms LPF.
sub = mdlName + "/ESC_Bridge";
add_block("simulink/Ports & Subsystems/Subsystem", sub, Position=[195, 185, 285, 270]);
delete_line(sub, "In1/1", "Out1/1");
set_param(sub + "/In1", Name="P_elec", Position=[30, 68, 60, 82]);
add_block("simulink/Ports & Subsystems/In1", sub + "/V_term", Position=[30, 128, 60, 142]);
set_param(sub + "/Out1", Name="I_pack", Position=[560, 83, 590, 97]);

% Clamp sensed V_term strictly above 6.0 V
add_block("simulink/Discontinuities/Saturation", sub + "/V_Clamp_6V", ...
    LowerLimit="6.0", UpperLimit="100.0", Position=[105, 120, 145, 150]);

% Algebraic current command I_cmd = P_elec / V_clamped
add_block("simulink/Math Operations/Divide", sub + "/Power_to_Current", ...
    Inputs="*/", Position=[200, 70, 235, 110]);

% Initialized 1 ms LPF: dI/dt = (I_cmd - I)/0.001, I(0) = I_init
% Breaks algebraic loop cleanly with zero t = 0 startup transient.
add_block("simulink/Math Operations/Sum", sub + "/LPF_Sum", ...
    Inputs="+-", Position=[290, 78, 315, 102]);
add_block("simulink/Math Operations/Gain", sub + "/LPF_InvTau", ...
    Gain="1/0.001", Position=[355, 75, 415, 105]);
add_block("simulink/Continuous/Integrator", sub + "/LPF_State", ...
    InitialCondition="I_init", Position=[455, 75, 495, 105]);

add_line(sub, "V_term/1", "V_Clamp_6V/1", autorouting="smart");
add_line(sub, "P_elec/1", "Power_to_Current/1", autorouting="smart");
add_line(sub, "V_Clamp_6V/1", "Power_to_Current/2", autorouting="smart");
add_line(sub, "Power_to_Current/1", "LPF_Sum/1", autorouting="smart");
add_line(sub, "LPF_Sum/1", "LPF_InvTau/1", autorouting="smart");
add_line(sub, "LPF_InvTau/1", "LPF_State/1", autorouting="smart");
add_line(sub, "LPF_State/1", "I_pack/1", autorouting="smart");
add_line(sub, "LPF_State/1", "LPF_Sum/2", autorouting="smart");

Simulink.BlockDiagram.arrangeSystem(sub);
end

function buildCutoffLogicSubsystem(mdlName)
%BUILDCUTOFFLOGICSUBSYSTEM Stop simulation cleanly at SoC <= 0.20 OR V_term <= V_cut.
sub = mdlName + "/Cutoff_Logic";
add_block("simulink/Ports & Subsystems/Subsystem", sub, Position=[865, 145, 965, 225]);
delete_line(sub, "In1/1", "Out1/1");
delete_block(sub + "/Out1");
set_param(sub + "/In1", Name="SoC", Position=[30, 58, 60, 72]);
add_block("simulink/Ports & Subsystems/In1", sub + "/V_term", Position=[30, 148, 60, 162]);

add_block("simulink/Sources/Constant", sub + "/SoC_Min", ...
    Value="bp_soc_min", Position=[30, 95, 105, 120]);
add_block("simulink/Sources/Constant", sub + "/V_Cut", ...
    Value="bp_V_cutoff_pack", Position=[30, 185, 115, 210]);

add_block("simulink/Logic and Bit Operations/Relational Operator", sub + "/Check_SoC", ...
    Operator="<=", Position=[165, 60, 200, 105]);
add_block("simulink/Logic and Bit Operations/Relational Operator", sub + "/Check_Vterm", ...
    Operator="<=", Position=[165, 150, 200, 195]);
add_block("simulink/Logic and Bit Operations/Logical Operator", sub + "/Stop_OR", ...
    Operator="OR", Position=[260, 105, 295, 150]);
add_block("simulink/Sinks/Stop Simulation", sub + "/Stop_Sim", ...
    Position=[350, 110, 395, 145]);

add_line(sub, "SoC/1", "Check_SoC/1", autorouting="smart");
add_line(sub, "SoC_Min/1", "Check_SoC/2", autorouting="smart");
add_line(sub, "V_term/1", "Check_Vterm/1", autorouting="smart");
add_line(sub, "V_Cut/1", "Check_Vterm/2", autorouting="smart");
add_line(sub, "Check_SoC/1", "Stop_OR/1", autorouting="smart");
add_line(sub, "Check_Vterm/1", "Stop_OR/2", autorouting="smart");
add_line(sub, "Stop_OR/1", "Stop_Sim/1", autorouting="smart");

Simulink.BlockDiagram.arrangeSystem(sub);
end
