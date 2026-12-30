classdef TestModule01Physics < matlab.unittest.TestCase
    %TESTMODULE01PHYSICS Formal verification suite for Module 01 physics.
    %   Verifies +drone/params.m, +drone/vertical_rhs.m, benchmark worked
    %   examples from Dr. Ma Mohin (2026), Meshchersky variable-mass sign,
    %   rank collapse under tilt, and symbolic-vs-Aerospace rotation checks.

    methods (TestClassSetup)
        function addRepositoryRootToPath(testCase)
            testDir = fileparts(mfilename("fullpath"));
            repoRoot = fileparts(testDir);
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(repoRoot));
        end
    end

    methods (Test)
        function testWorkedExample1_1(testCase)
            p = drone.params("standard");
            [x_dot, ~, aux] = drone.vertical_rhs([0; 0], 8.00, 0, p);

            testCase.verifyEqual(p.W, 7.3575, AbsTol=1e-4);
            testCase.verifyEqual(aux.F_net, 0.6425, AbsTol=1e-4);
            testCase.verifyEqual(x_dot(2), 0.8566667, AbsTol=1e-4);
        end

        function testWorkedExample2_1(testCase)
            p = drone.params("standard");
            [x_dot, y, ~] = drone.vertical_rhs([2.40; 0.80], 7.80, -0.15, p);

            testCase.verifyEqual(x_dot, [0.80; 0.39], AbsTol=1e-6);
            testCase.verifyEqual(y, 2.40, AbsTol=1e-6);
        end

        function testListing2_2HoverDivergence(testCase)
            p = drone.params("standard");
            tEnd = 3.0;
            xA0 = [10; 2];
            xB0 = [10; -2];

            [xdotA, ~, ~] = drone.vertical_rhs(xA0, p.W, 0, p);
            [xdotB, ~, ~] = drone.vertical_rhs(xB0, p.W, 0, p);

            zA = xA0(1) + xA0(2)*tEnd + 0.5*xdotA(2)*tEnd^2;
            zB = xB0(1) + xB0(2)*tEnd + 0.5*xdotB(2)*tEnd^2;
            separation = abs(zA - zB);

            testCase.verifyEqual(xdotA(2), 0, AbsTol=1e-12);
            testCase.verifyEqual(xdotB(2), 0, AbsTol=1e-12);
            testCase.verifyEqual(zA, 16, AbsTol=1e-9);
            testCase.verifyEqual(zB, 4, AbsTol=1e-9);
            testCase.verifyEqual(separation, 12, AbsTol=1e-9);
        end

        function testStrongDowndraftReversal(testCase)
            p = drone.params("standard");
            [x_dot, ~, ~] = drone.vertical_rhs([2.40; 0.80], 7.80, -0.45, p);

            testCase.verifyEqual(x_dot(2), -0.01, AbsTol=1e-6);
        end

        function testDatasheetTwrAndTiltCeiling(testCase)
            pStd = drone.params("standard");
            pThm = drone.params("thermal");

            testCase.verifyEqual(pStd.TWR, 2.00, AbsTol=1e-2);
            testCase.verifyEqual(pStd.theta_max_deg, 60.0, AbsTol=1e-2);

            testCase.verifyEqual(pThm.TWR, 1.6667, AbsTol=1e-2);
            testCase.verifyEqual(pThm.theta_max_deg, 53.13, AbsTol=1e-2);
        end

        function testMeshcherskySignCheck(testCase)
            p = drone.params("standard");
            [xdotZero, ~, ~] = drone.vertical_rhs([0; 0], p.W, 0, p);
            [xdotVar, ~, ~] = drone.vertical_rhs([0; 0], p.W, 0, p, ...
                m_dot=-0.01, v_rel_z=-5.0);

            deltaAz = xdotVar(2) - xdotZero(2);
            testCase.verifyEqual(deltaAz, 0.05/0.75, AbsTol=1e-9);
        end

        function testControllabilityObservabilityRanks(testCase)
            p = drone.params("standard");
            rankTol = 1e-12;

            [~, ~, aux0] = drone.vertical_rhs([0; 0], p.W, 0, p, theta=0);
            [~, ~, aux45] = drone.vertical_rhs([0; 0], p.W, 0, p, theta=pi/4);
            [~, ~, aux90] = drone.vertical_rhs([0; 0], p.W, 0, p, theta=pi/2);

            testCase.verifyEqual(rank(aux0.C_mat, rankTol), 2);
            testCase.verifyEqual(rank(aux0.O_mat, rankTol), 2);

            testCase.verifyEqual(rank(aux45.C_mat, rankTol), 2);
            testCase.verifyEqual(rank(aux45.O_mat, rankTol), 2);

            % Explicit 1e-12 tolerance prevents IEEE-754 cos(pi/2) ~ 6.1e-17
            % from falsely reporting full rank.
            testCase.verifyEqual(rank(aux90.C_mat, rankTol), 0);
            testCase.verifyEqual(rank(aux90.O_mat, rankTol), 2);
        end

        function testSymbolicVsAngle2DcmRotation(testCase)
            psiSym = sym("psi", "real");
            thetaSym = sym("theta", "real");
            phiSym = sym("phi", "real");

            Rz = [cos(psiSym), -sin(psiSym), 0;
                  sin(psiSym),  cos(psiSym), 0;
                  0,            0,           1];
            Ry = [cos(thetaSym),  0, sin(thetaSym);
                  0,              1, 0;
                  -sin(thetaSym), 0, cos(thetaSym)];
            Rx = [1, 0,            0;
                  0, cos(phiSym), -sin(phiSym);
                  0, sin(phiSym),  cos(phiSym)];

            R_BI_func = matlabFunction(simplify(Rz*Ry*Rx), ...
                Vars=[psiSym, thetaSym, phiSym]);

            rng(42, "twister");
            for idx = 1:5
                psiVal = -pi + 2*pi*rand();
                thetaVal = -pi/2.2 + (2*pi/2.2)*rand();
                phiVal = -pi + 2*pi*rand();

                R_sym = R_BI_func(psiVal, thetaVal, phiVal);
                R_aero = angle2dcm(psiVal, thetaVal, phiVal, "ZYX")';
                testCase.verifyEqual(R_sym, R_aero, AbsTol=1e-12);
            end
        end
    end
end
