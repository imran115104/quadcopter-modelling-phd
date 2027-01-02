classdef TestModule02Propulsion < matlab.unittest.TestCase
    %TESTMODULE02PROPULSION Formal verification suite for Module 02 propulsion & energy.
    %   Verifies +drone/rotor_model.m, +drone/momentum_power.m,
    %   +drone/simulate_lipo_discharge.m, Chapters 3-4 worked examples from
    %   Dr. Ma Mohin (2026), thrust-stand OLS/WLS fits, Glauert climb power,
    %   and dynamic LiPo voltage-sag convergence to the static limit.

    methods (TestClassSetup)
        function addRepositoryRootToPath(testCase)
            testDir = fileparts(mfilename("fullpath"));
            repoRoot = fileparts(testDir);
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(repoRoot));
        end
    end

    methods (Test)
        function testSiUnitConversionAnd91_2xBug(testCase)
            p = drone.params("standard");
            rpmVal = 3000;
            omegaVal = rpmVal*(2*pi/60);

            T_si = p.kf*(omegaVal^2);
            T_rpm_bug = p.kf*(rpmVal^2);
            bugFactor = T_rpm_bug/T_si;

            testCase.verifyEqual(omegaVal, 314.159265, AbsTol=1e-5);
            testCase.verifyEqual(bugFactor, (60/(2*pi))^2, AbsTol=1e-12);
            testCase.verifyEqual(bugFactor, 91.2, AbsTol=0.05);
        end

        function testWorkedExample3_1(testCase)
            p = drone.params("standard");
            out = drone.rotor_model(p.w_max, p);

            testCase.verifyEqual(out.T_max_rotor, 3.6787, AbsTol=1e-3);
            testCase.verifyEqual(out.kf_datasheet, 1.7975e-5, AbsTol=1e-8);
            testCase.verifyEqual(out.omega_h, 319.67, AbsTol=0.05);
            testCase.verifyEqual(out.TWR, 2.00, AbsTol=1e-3);
        end

        function testTable3_1OlsFitAndResidualMinimum(testCase)
            p = drone.params("standard");
            rpm = [1000; 1500; 2000; 2500; 3000; 3500; 4000];
            thrustG = [21; 44; 82; 125; 183; 245; 324];
            omega = rpm*(2*pi/60);
            T_N = (thrustG/1000)*p.g;

            kf_fit = (omega.^2)\T_N;
            S_best = sum((T_N - kf_fit*(omega.^2)).^2);
            S_lower = sum((T_N - (0.98*kf_fit)*(omega.^2)).^2);
            S_upper = sum((T_N - (1.02*kf_fit)*(omega.^2)).^2);

            testCase.verifyEqual(kf_fit, 1.805e-5, AbsTol=1e-7);
            testCase.verifyLessThan(S_best, S_lower);
            testCase.verifyLessThan(S_best, S_upper);
        end

        function testChapter3Stage5PureYawTrim(testCase)
            p = drone.params("standard");
            out = drone.rotor_model(319.67, p, omega_13=330.0);
            yt = out.yaw_trim;

            testCase.verifyTrue(yt.is_feasible);
            testCase.verifyEqual(yt.omega_24, 309.0, AbsTol=0.1);
            testCase.verifyEqual(yt.T_total, p.W, AbsTol=1e-9);
            testCase.verifyGreaterThan(yt.Q_net, 0);
        end

        function testWorkedExample4_1(testCase)
            p = drone.params("standard");
            pwr = drone.momentum_power(p.W, p, v_c=0);

            testCase.verifyEqual(pwr.v_h, 3.8492, AbsTol=1e-3);
            testCase.verifyEqual(pwr.P_ideal, 28.3207, AbsTol=1e-3);
            testCase.verifyEqual(pwr.P_elec, 62.9348, AbsTol=1e-3);
            testCase.verifyEqual(pwr.t_static_min, 18.6250, AbsTol=1e-3);
            testCase.verifyEqual(pwr.I_ideal, 5.6698, AbsTol=1e-3);
        end

        function testThermalCameraLossAndMaxExtraPayload(testCase)
            pStd = drone.params("standard");
            pThm = drone.params("thermal");

            pwrStd = drone.momentum_power(pStd.W, pStd, v_c=0);
            pwrThm = drone.momentum_power(pThm.W, pThm, v_c=0);
            lossPct = 100*(1 - pwrThm.t_static_min/pwrStd.t_static_min);
            maxExtraKg = pStd.T_max/(1.50*pStd.g) - pStd.m;

            testCase.verifyEqual(pwrThm.t_static_min, 14.1685, AbsTol=1e-3);
            testCase.verifyEqual(lossPct, 23.9274, AbsTol=1e-3);
            testCase.verifyEqual(maxExtraKg, 0.25, AbsTol=1e-6);
        end

        function testGlauertClimbPowerAt2ms(testCase)
            p = drone.params("standard");
            pwrClimb = drone.momentum_power(p.W, p, v_c=2.0);

            testCase.verifyEqual(pwrClimb.P_ideal, 36.6, AbsTol=0.1);
            testCase.verifyGreaterThan(pwrClimb.climb_multiplier, 1.25);
        end

        function testDynamicLipoVoltageSagAndZeroResistanceLimit(testCase)
            p = drone.params("standard");
            simZero = drone.simulate_lipo_discharge(p.W, p, R_int_cell=0.0);
            simLow = drone.simulate_lipo_discharge(p.W, p, R_int_cell=0.02);
            simMid = drone.simulate_lipo_discharge(p.W, p, R_int_cell=0.05);
            simHigh = drone.simulate_lipo_discharge(p.W, p, R_int_cell=0.10);

            % Exact convergence to static Chapter 4 constant-voltage limit as R_int -> 0
            testCase.verifyEqual(simZero.t_end_min, simZero.t_static_min, AbsTol=1e-3);

            % Strict monotonic degradation with increasing internal resistance R_int > 0
            testCase.verifyLessThan(simLow.t_end_min, simZero.t_static_min);
            testCase.verifyLessThan(simMid.t_end_min, simLow.t_end_min);
            testCase.verifyLessThan(simHigh.t_end_min, simMid.t_end_min);
            testCase.verifyGreaterThan(simMid.E_joule_J, 0);
        end

        function testWlsHeteroscedasticEstimatorConsistency(testCase)
            p = drone.params("standard");
            rpm = [1000; 1500; 2000; 2500; 3000; 3500; 4000];
            thrustG = [21; 44; 82; 125; 183; 245; 324];
            omega = rpm*(2*pi/60);
            T_N = (thrustG/1000)*p.g;

            mdlWLS = fitlm(omega.^2, T_N, Intercept=false, Weights=1./(omega.^4));
            kf_analytic_wls = mean(T_N./(omega.^2));

            testCase.verifyEqual(mdlWLS.Coefficients.Estimate(1), kf_analytic_wls, AbsTol=1e-12);
        end
    end
end
