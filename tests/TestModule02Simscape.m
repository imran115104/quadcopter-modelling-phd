classdef TestModule02Simscape < matlab.unittest.TestCase
    %TESTMODULE02SIMSCAPE Cross-validation tests for ODE45 vs. Simscape Battery.
    %   Verifies Stage A isothermal pure-R0 parity between
    %   +drone/simulate_lipo_discharge.m and quad_lipo_companion.slx for both
    %   Standard (0.75 kg) and Thermal (0.90 kg) hover, and Stage B physical
    %   sanity (1-RC transient climb sag & bounded convective heating).

    properties (Access = private)
        ModelName (1,1) string = "quad_lipo_companion"
    end

    methods (TestClassSetup)
        function setupPathsAndModel(testCase)
            testDir = fileparts(mfilename("fullpath"));
            repoRoot = fileparts(testDir);
            m02Dir = fullfile(repoRoot, "modules", "m02_propulsion_and_energy");

            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(repoRoot));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(m02Dir));

            mdlPath = fullfile(m02Dir, testCase.ModelName + ".slx");
            if ~exist(mdlPath, "file")
                build_lipo_simscape_model();
            end
            if ~bdIsLoaded(testCase.ModelName)
                load_system(mdlPath);
            end
        end
    end

    methods (Test)
        function testStageAStandardHoverParity(testCase)
            pStd = drone.params("standard");
            bp = drone.lipo_pack_params();

            odeRes = drone.simulate_lipo_discharge(pStd.W, pStd, v_c=0);
            simRes = testCase.runSimscape(1, "stageA", pStd, bp);

            [dtEndMin, rmsVmV, rmsSocPct] = testCase.computeParity(odeRes, simRes);

            testCase.verifyLessThan(dtEndMin, 0.02);
            testCase.verifyLessThan(rmsVmV, 5.0);
            testCase.verifyLessThan(rmsSocPct, 0.1);
        end

        function testStageAThermalHoverParity(testCase)
            pThm = drone.params("thermal");
            bp = drone.lipo_pack_params();

            odeRes = drone.simulate_lipo_discharge(pThm.W, pThm, v_c=0);
            simRes = testCase.runSimscape(2, "stageA", pThm, bp);

            [dtEndMin, rmsVmV, rmsSocPct] = testCase.computeParity(odeRes, simRes);

            testCase.verifyLessThan(dtEndMin, 0.02);
            testCase.verifyLessThan(rmsVmV, 5.0);
            testCase.verifyLessThan(rmsSocPct, 0.1);
        end

        function testStageBThermalAnd1RcSagSanity(testCase)
            pThm = drone.params("thermal");
            bp = drone.lipo_pack_params();

            simR0 = testCase.runSimscape(3, "stageA", pThm, bp);
            simRC = testCase.runSimscape(3, "stageB", pThm, bp);

            % Pack temperature strictly rises above 25 deg C and stays bounded < 65 deg C
            testCase.verifyGreaterThan(simRC.T_pack(end), 25.0);
            testCase.verifyLessThan(simRC.T_pack(end), 65.0);
            testCase.verifyGreaterThan(simRC.T_pack(end), simRC.T_pack(1));

            % 1-RC climb pulse (Pulse 1: t in [30, 50] s) produces deeper sag than pure-R0
            maskR0 = (simR0.t_s >= 30) & (simR0.t_s <= 50);
            maskRC = (simRC.t_s >= 30) & (simRC.t_s <= 50);
            vMinR0 = min(simR0.V_term(maskR0));
            vMinRC = min(simRC.V_term(maskRC));
            testCase.verifyLessThan(vMinRC, vMinR0);

            % Post-pulse voltage rebound immediately after t = 50 s release
            maskPost = (simRC.t_s >= 50.2) & (simRC.t_s <= 60.0);
            testCase.verifyGreaterThan(max(simRC.V_term(maskPost)), vMinRC);

            % 1-RC polarization shortens voltage-limited endurance vs. pure-R0
            testCase.verifyLessThan(simRC.t_end_min, simR0.t_end_min);
        end
    end

    methods (Access = private)
        function res = runSimscape(testCase, modeId, stageMode, pDrone, bp)
            mdl = testCase.ModelName;
            battBlk = mdl + "/LiPo_Battery";

            if stageMode == "stageA"
                set_param(battBlk, prm_dyn="simscape.enum.tablebattery.prm_dyn.off");
                hAConv = 1e6;
            else
                set_param(battBlk, prm_dyn="simscape.enum.tablebattery.prm_dyn.rc1");
                hAConv = bp.hA_conv;
            end

            pwr0 = drone.momentum_power(pDrone.W, pDrone, v_c=0);
            voc0 = bp.v_oc_pack(end);
            I_init_val = (voc0 - sqrt(voc0^2 - 4*bp.R0_pack*pwr0.P_elec))/(2*bp.R0_pack);

            simIn = Simulink.SimulationInput(mdl);
            simIn = setVariable(simIn, "mission_mode_id", modeId, Workspace=mdl);
            simIn = setVariable(simIn, "I_init", I_init_val, Workspace=mdl);
            simIn = setVariable(simIn, "hA_conv_sim", hAConv, Workspace=mdl);

            out = sim(simIn);

            vtTs = out.logsout.getElement("V_term").Values;
            socTs = out.logsout.getElement("SoC").Values;
            tpTs = out.logsout.getElement("T_pack").Values;

            res = struct( ...
                "t_s", vtTs.Time, ...
                "t_end_s", vtTs.Time(end), ...
                "t_end_min", vtTs.Time(end)/60, ...
                "V_term", vtTs.Data, ...
                "SoC", socTs.Data, ...
                "T_pack", tpTs.Data);
        end

        function [dtEndMin, rmsVmV, rmsSocPct] = computeParity(~, odeRes, simRes)
            tEnd = min(odeRes.t_end_s, simRes.t_end_s);
            tGrid = linspace(0, tEnd, 1000)';

            [tO, iaO] = unique(odeRes.t_s);
            [tS, iaS] = unique(simRes.t_s);

            vO = interp1(tO, odeRes.V_term(iaO), tGrid, "linear");
            vS = interp1(tS, simRes.V_term(iaS), tGrid, "linear");
            sO = interp1(tO, odeRes.SoC(iaO), tGrid, "linear");
            sS = interp1(tS, simRes.SoC(iaS), tGrid, "linear");

            dtEndMin = abs(odeRes.t_end_min - simRes.t_end_min);
            rmsVmV = sqrt(mean((1e3*(vO - vS)).^2));
            rmsSocPct = sqrt(mean((100*(sO - sS)).^2));
        end
    end
end
