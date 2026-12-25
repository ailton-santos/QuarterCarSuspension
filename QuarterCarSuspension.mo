package QuarterCarSuspension
  "High-Fidelity Multiphysics 2-DOF Quarter-Car Suspension Library featuring Bouc-Wen MR Damper hysteresis, RL coil dynamics, thermomechanical fluid fade, Clipped-Optimal LQR control, washout velocity observer, nonlinear tire, and ISO 2631-1 Wk comfort weighting."

  // =========================================================================
  // 1. PARAMETERS & RECORDS
  // =========================================================================
  package Parameters
    "Vehicle, MR actuator, thermal, tire, and control parameter records."

    record VehicleParams "Passenger sedan quarter-car parameters (multiphysics)"
      // Masses
      parameter Modelica.Units.SI.Mass m_s = 320.0 "Sprung mass (1/4 chassis)";
      parameter Modelica.Units.SI.Mass m_u = 45.0  "Unsprung mass (wheel, hub, brake, arm)";

      // Suspension spring (nonlinear progressive)
      parameter Modelica.Units.SI.TranslationalSpringConstant k_s = 22000.0 "Nominal linear stiffness";
      parameter Real k_s3(unit="N/m3") = 5.0e6 "Cubic progressive hardening coefficient";

      // Bump stops (jounce / rebound limits)
      parameter Modelica.Units.SI.Length s_jounce  = 0.08  "Compression limit (> 0)";
      parameter Modelica.Units.SI.Length s_rebound = -0.07 "Extension limit (< 0)";
      parameter Modelica.Units.SI.TranslationalSpringConstant k_stop = 2.5e5 "Bump stop stiffness";
      parameter Modelica.Units.SI.TranslationalDampingConstant c_stop = 3000.0 "Bump stop damping";

      // Passive damper (asymmetric compression vs. rebound)
      parameter Modelica.Units.SI.TranslationalDampingConstant c_comp = 1200.0 "Compression damping";
      parameter Modelica.Units.SI.TranslationalDampingConstant c_reb  = 2400.0 "Rebound damping";

      // Tire (nonlinear progressive with unilateral contact)
      parameter Modelica.Units.SI.TranslationalSpringConstant k_t1 = 190000.0 "Linear radial stiffness";
      parameter Real k_t3(unit="N/m3") = 1.5e8 "Cubic radial hardening stiffness";
      parameter Modelica.Units.SI.TranslationalDampingConstant c_t = 250.0 "Tire structural damping";

      // Thermal parameters (lumped damper node)
      parameter Modelica.Units.SI.HeatCapacity C_th = 420.0 "Damper fluid + housing thermal capacitance (J/K)";
      parameter Modelica.Units.SI.ThermalConductance G_amb = 12.0 "Convective dissipation to ambient air (W/K)";
      parameter Modelica.Units.SI.Temperature T_amb = 298.15 "Ambient temperature (25 degC)";
      parameter Real beta_th(unit="1/K") = 0.012 "Viscosity thermal degradation coefficient";

      // Gravity & static equilibrium
      parameter Modelica.Units.SI.Acceleration g = 9.81 "Gravitational acceleration";
      final parameter Modelica.Units.SI.Force F_static_tire = (m_s + m_u) * g "Static vertical load on tire";
    end VehicleParams;

    record MRDamperParams "Bouc-Wen Magnetorheological damper & RL coil parameters"
      // Electrical RL coil
      parameter Modelica.Units.SI.Resistance R_coil = 5.0 "Coil electrical resistance (Ohm)";
      parameter Modelica.Units.SI.Inductance L_coil = 0.04 "Coil inductance (H)";
      parameter Modelica.Units.SI.Voltage V_max = 12.0 "Maximum driver supply voltage (V)";
      parameter Modelica.Units.SI.Current I_max = 2.0 "Maximum rated coil current (A)";

      // Current-dependent Bouc-Wen coefficients: X(I) = X_a + X_b * I
      parameter Real c0_a(unit="N.s/m") = 600.0   "Off-state viscous damping";
      parameter Real c0_b(unit="N.s/(m.A)") = 1100.0 "Current-dependent viscous damping gain";
      parameter Real alpha_a(unit="N/m") = 3500.0  "Off-state hysteresis yield scaling";
      parameter Real alpha_b(unit="N/(m.A)") = 28000.0 "Current-dependent yield stress scaling";
      parameter Modelica.Units.SI.TranslationalSpringConstant k0 = 500.0 "Accumulator/seal stiffness";

      // Bouc-Wen shape parameters
      parameter Real gamma_bw(unit="1/m2") = 300.0 "Loop closing shape parameter";
      parameter Real beta_bw(unit="1/m2")  = 300.0 "Loop width/skewness parameter";
      parameter Real A_bw = 120.0 "Restoring force slope parameter";
      parameter Real n_bw = 2.0   "Transition sharpness exponent";
      parameter Modelica.Units.SI.Velocity v_eps = 1e-3 "Smooth abs() regularization";
    end MRDamperParams;

  end Parameters;

  // =========================================================================
  // 2. PHYSICAL & MULTIPHYSICS COMPONENTS
  // =========================================================================
  package Components
    "Nonlinear mechanical, electromagnetic, thermal, and ISO 2631-1 evaluation components."

    // -----------------------------------------------------------------------
    // 2.1 Nonlinear Progressive Spring (with thermal-independent preload)
    // -----------------------------------------------------------------------
    model NonlinearSpring
      extends Modelica.Mechanics.Translational.Interfaces.PartialCompliant;
      parameter Modelica.Units.SI.TranslationalSpringConstant k1 = 22000.0;
      parameter Real k3(unit="N/m3") = 5.0e6;
      parameter Modelica.Units.SI.Force F_preload = 0.0;
      parameter Modelica.Units.SI.Length s_rel0 = 0.0;
    protected
      Modelica.Units.SI.Length deflection;
    equation
      deflection = s_rel - s_rel0;
      f = -F_preload + k1 * deflection + k3 * deflection^3;
    end NonlinearSpring;

    // -----------------------------------------------------------------------
    // 2.2 Asymmetric Passive Damper with Thermal Viscosity Fade
    // -----------------------------------------------------------------------
    model AsymmetricThermalDamper
      "Asymmetric passive damper with lumped 1-node self-heating and exponential oil viscosity fade."
      extends Modelica.Mechanics.Translational.Interfaces.PartialCompliantWithRelativeStates;
      parameter Modelica.Units.SI.TranslationalDampingConstant c_comp = 1200.0;
      parameter Modelica.Units.SI.TranslationalDampingConstant c_reb  = 2400.0;
      parameter Modelica.Units.SI.HeatCapacity C_th = 420.0;
      parameter Modelica.Units.SI.ThermalConductance G_amb = 12.0;
      parameter Modelica.Units.SI.Temperature T_amb = 298.15;
      parameter Real beta_th(unit="1/K") = 0.012;
      parameter Modelica.Units.SI.Velocity v_eps = 1e-3;

      output Modelica.Units.SI.Temperature T_fluid(start=298.15, fixed=true) "Internal damper oil temperature (K)";
      output Modelica.Units.SI.Power P_diss "Instantaneous dissipated mechanical power (W)";
    protected
      Real blend;
      Real thermal_factor;
      Modelica.Units.SI.TranslationalDampingConstant c_eff;
    equation
      blend = 0.5 * (1.0 + tanh(v_rel / v_eps));
      thermal_factor = exp(-beta_th * (T_fluid - T_amb));
      c_eff = thermal_factor * (c_comp * (1.0 - blend) + c_reb * blend);
      f = c_eff * v_rel;

      P_diss = max(0.0, f * v_rel);
      C_th * der(T_fluid) = P_diss - G_amb * (T_fluid - T_amb);
    end AsymmetricThermalDamper;

    // -----------------------------------------------------------------------
    // 2.3 Bouc-Wen Magnetorheological Damper (Electro-Thermo-Mechanical)
    // -----------------------------------------------------------------------
    model BoucWenMRDamper
      "Coupled RL coil + Bouc-Wen hysteresis + thermal viscosity fade MR damper."
      extends Modelica.Mechanics.Translational.Interfaces.PartialCompliantWithRelativeStates;

      parameter Parameters.MRDamperParams mr;
      parameter Modelica.Units.SI.HeatCapacity C_th = 420.0;
      parameter Modelica.Units.SI.ThermalConductance G_amb = 12.0;
      parameter Modelica.Units.SI.Temperature T_amb = 298.15;
      parameter Real beta_th(unit="1/K") = 0.012;

      Modelica.Blocks.Interfaces.RealInput V_cmd(unit="V") "Commanded coil voltage";
      output Modelica.Units.SI.Current I_coil(start=0.0, fixed=true) "Actual coil current (A)";
      output Modelica.Units.SI.Temperature T_fluid(start=298.15, fixed=true) "MR fluid temperature (K)";
      output Modelica.Units.SI.Power P_diss "Instantaneous dissipated power (W)";
      output Real z_bw(start=0.0, fixed=true) "Internal Bouc-Wen hysteresis state (m)";
    protected
      Modelica.Units.SI.Voltage V_sat;
      Real I_eff "Clamped effective current for magnetic saturation";
      Real c0_eff;
      Real alpha_eff;
      Real thermal_factor;
      Real abs_v "Smooth approximation of |v_rel|";
      Real abs_z "Smooth approximation of |z_bw|";
      parameter Real z_eps = 1e-6;
    equation
      // Electrical RL coil dynamics with voltage clamping
      V_sat = max(0.0, min(mr.V_max, V_cmd));
      mr.L_coil * der(I_coil) + mr.R_coil * I_coil = V_sat;
      I_eff = max(0.0, min(mr.I_max, I_coil));

      // Thermal degradation factor for base oil viscosity
      thermal_factor = exp(-beta_th * (T_fluid - T_amb));
      c0_eff    = thermal_factor * (mr.c0_a + mr.c0_b * I_eff);
      alpha_eff = mr.alpha_a + mr.alpha_b * I_eff;

      // Smooth absolute values for numerical robustness with stiff/variable-step solvers
      abs_v = sqrt(v_rel^2 + mr.v_eps^2);
      abs_z = sqrt(z_bw^2 + z_eps^2);

      // Bouc-Wen evolutionary hysteresis ODE
      der(z_bw) = -mr.gamma_bw * abs_v * z_bw * (abs_z^(mr.n_bw - 1.0))
                  -mr.beta_bw  * v_rel * (abs_z^mr.n_bw)
                  +mr.A_bw     * v_rel;

      // Total MR damper force
      f = c0_eff * v_rel + mr.k0 * s_rel + alpha_eff * z_bw;

      // Lumped thermal energy balance
      P_diss = max(0.0, f * v_rel);
      C_th * der(T_fluid) = P_diss - G_amb * (T_fluid - T_amb);
    end BoucWenMRDamper;

    // -----------------------------------------------------------------------
    // 2.4 Progressive Bump Stop (Jounce and Rebound Limits)
    // -----------------------------------------------------------------------
    model BumpStop
      extends Modelica.Mechanics.Translational.Interfaces.PartialCompliantWithRelativeStates;
      parameter Modelica.Units.SI.Length s_jounce  = 0.08;
      parameter Modelica.Units.SI.Length s_rebound = -0.07;
      parameter Modelica.Units.SI.TranslationalSpringConstant k_stop = 2.5e5;
      parameter Modelica.Units.SI.TranslationalDampingConstant c_stop = 3000.0;
    protected
      Modelica.Units.SI.Length pen_jounce;
      Modelica.Units.SI.Length pen_rebound;
    equation
      pen_jounce  = max(0.0, (-s_jounce) - s_rel);
      pen_rebound = max(0.0, s_rel - (-s_rebound));

      if pen_jounce > 0.0 then
        f = -(k_stop * pen_jounce) + c_stop * min(0.0, v_rel);
      elseif pen_rebound > 0.0 then
        f =  (k_stop * pen_rebound) + c_stop * max(0.0, v_rel);
      else
        f = 0.0;
      end if;
    end BumpStop;

    // -----------------------------------------------------------------------
    // 2.5 Nonlinear Progressive Unilateral Tire Model
    // -----------------------------------------------------------------------
    model NonlinearTireModel
      "Nonlinear progressive tire (k1*d + k3*d^3) with unilateral ground contact (lift-off)."
      extends Modelica.Mechanics.Translational.Interfaces.PartialCompliantWithRelativeStates;
      parameter Modelica.Units.SI.TranslationalSpringConstant k_t1 = 190000.0;
      parameter Real k_t3(unit="N/m3") = 1.5e8;
      parameter Modelica.Units.SI.TranslationalDampingConstant c_t = 250.0;
      parameter Modelica.Units.SI.Force F_static = 3580.65;
      output Modelica.Units.SI.Force F_contact "Vertical contact force (0 = lift-off)";
      output Boolean lift_off "True when tire is airborne";
    protected
      Modelica.Units.SI.Length z_eq_offset;
      Modelica.Units.SI.Length delta_t "Total radial compression from unloaded shape";
    equation
      z_eq_offset = F_static / k_t1;
      delta_t = z_eq_offset - s_rel;

      if delta_t > 0.0 then
        F_contact = max(0.0, k_t1 * delta_t + k_t3 * delta_t^3 - c_t * v_rel);
      else
        F_contact = 0.0;
      end if;
      lift_off = (F_contact <= 1e-3);
      f = -F_contact;
    end NonlinearTireModel;

    // -----------------------------------------------------------------------
    // 2.6 ISO 2631-1 Wk Frequency Weighting Filter & KPI Evaluator
    // -----------------------------------------------------------------------
    model ISO2631PerformanceMetrics
      "Computes ISO 2631-1 Wk-weighted RMS acceleration, Dynamic Load Ratio (DLR), and peak suspension travel."
      Modelica.Blocks.Interfaces.RealInput a_body(unit="m/s2");
      Modelica.Blocks.Interfaces.RealInput F_tire(unit="N");
      Modelica.Blocks.Interfaces.RealInput s_susp(unit="m");
      parameter Modelica.Units.SI.Force F_static = 3580.65;

      output Modelica.Units.SI.Acceleration a_w(start=0.0) "Wk-weighted vertical acceleration";
      output Modelica.Units.SI.Acceleration a_w_rms "ISO 2631-1 Wk-weighted RMS acceleration";
      output Real dlr_rms "Running RMS Dynamic Load Ratio";
      output Modelica.Units.SI.Length s_susp_peak(start=0.0, fixed=true) "Peak absolute suspension deflection";
    protected
      // Band-pass + resonant weighting approximating ISO 2631-1 Wk (peak sensitivity ~4-8 Hz)
      Modelica.Blocks.Continuous.TransferFunction wk_filter(
        b={0.0, 81.9, 650.0, 0.0},
        a={1.0, 62.8, 1580.0, 950.0});
      Real int_aw2(start=0.0, fixed=true);
      Real int_dlr2(start=0.0, fixed=true);
      Real dlr;
      parameter Modelica.Units.SI.Time t_eps = 1e-3;
    equation
      connect(a_body, wk_filter.u);
      a_w = wk_filter.y;

      dlr = (F_tire - F_static) / F_static;
      der(int_aw2)  = a_w^2;
      der(int_dlr2) = dlr^2;

      a_w_rms = sqrt(int_aw2 / max(time, t_eps));
      dlr_rms = sqrt(int_dlr2 / max(time, t_eps));

      der(s_susp_peak) = max(0.0, abs(s_susp) - s_susp_peak)/1e-3;
    end ISO2631PerformanceMetrics;

  end Components;

  // =========================================================================
  // 3. SENSORS, OBSERVERS & ADVANCED CONTROLLERS
  // =========================================================================
  package Controllers
    "Washout velocity observer and Clipped-Optimal LQR controller for Bouc-Wen MR damper."

    model WashoutVelocityObserver
      "Estimates sprung mass vertical velocity from measured acceleration via a leaky (washout) integrator."
      Modelica.Blocks.Interfaces.RealInput a_meas(unit="m/s2");
      Modelica.Blocks.Interfaces.RealOutput v_est(unit="m/s");
      parameter Modelica.Units.SI.Frequency f_cut = 0.25 "Washout corner frequency (Hz)";
    protected
      final parameter Real w_c = 2.0 * Modelica.Constants.pi * f_cut;
      Real x(start=0.0, fixed=true);
    equation
      // Transfer function: s / (s + w_c) applied to integrated acceleration => 1 / (s + w_c)
      der(x) + w_c * x = a_meas;
      v_est = x;
    end WashoutVelocityObserver;

    model ClippedOptimalLQR
      "Clipped-Optimal LQR controller converting desired active force into coil voltage command."
      Modelica.Blocks.Interfaces.RealInput z_s(unit="m")   "Sprung mass displacement";
      Modelica.Blocks.Interfaces.RealInput v_s(unit="m/s") "Estimated sprung mass velocity";
      Modelica.Blocks.Interfaces.RealInput z_u(unit="m")   "Unsprung mass displacement";
      Modelica.Blocks.Interfaces.RealInput v_u(unit="m/s") "Unsprung mass velocity";
      Modelica.Blocks.Interfaces.RealOutput V_cmd(unit="V") "Commanded MR coil voltage";

      // State feedback gains K for state vector x = [z_s, v_s, z_u, v_u]'
      parameter Real K1 = 1850.0  "Sprung displacement gain (N/m)";
      parameter Real K2 = 3400.0  "Sprung velocity gain (N.s/m)";
      parameter Real K3 = -950.0  "Unsprung displacement gain (N/m)";
      parameter Real K4 = -450.0  "Unsprung velocity gain (N.s/m)";

      parameter Modelica.Units.SI.Voltage V_max = 12.0 "Max coil voltage (V)";
      parameter Modelica.Units.SI.Force F_sat = 1800.0 "Force scaling saturation (N)";
    protected
      Modelica.Units.SI.Force F_opt "Optimal active force demand";
      Modelica.Units.SI.Velocity v_rel;
    equation
      v_rel = v_s - v_u;
      F_opt = -(K1 * z_s + K2 * v_s + K3 * z_u + K4 * v_u);

      // Dissipativity / clipping law: only energize coil if optimal force opposes relative motion
      if (F_opt * v_rel) < 0.0 then
        V_cmd = min(V_max, V_max * (abs(F_opt) / F_sat));
      else
        V_cmd = 0.0;
      end if;
    end ClippedOptimalLQR;

  end Controllers;

  // =========================================================================
  // 4. ROAD EXCITATION PROFILES
  // =========================================================================
  package RoadProfiles
    "Deterministic speed bump, chirp sweep, and ISO 8608 stochastic multi-sine profiles."

    model SpeedBump
      Modelica.Blocks.Interfaces.RealOutput z_r(unit="m");
      parameter Modelica.Units.SI.Time t_start = 0.5;
      parameter Modelica.Units.SI.Length height = 0.08;
      parameter Modelica.Units.SI.Length length = 1.2;
      parameter Modelica.Units.SI.Velocity v_car = 8.33;
    protected
      Modelica.Units.SI.Time duration;
      Modelica.Units.SI.Time t_local;
    equation
      duration = length / max(v_car, 0.1);
      t_local = time - t_start;
      if t_local >= 0.0 and t_local <= duration then
        z_r = 0.5 * height * (1.0 - cos(2.0 * Modelica.Constants.pi * t_local / duration));
      else
        z_r = 0.0;
      end if;
    end SpeedBump;

    model ISO8608Road
      Modelica.Blocks.Interfaces.RealOutput z_r(unit="m");
      parameter Integer roadClass(min=1, max=4) = 3 "1=A, 2=B, 3=C, 4=D";
      parameter Modelica.Units.SI.Velocity v_car = 22.22;
      parameter Integer N = 24;
      parameter Real n_min(unit="1/m") = 0.02;
      parameter Real n_max(unit="1/m") = 2.5;
      parameter Real w = 2.0;
    protected
      final parameter Real n0 = 0.1;
      final parameter Real Gd_n0 = if roadClass == 1 then 16e-6
                              else if roadClass == 2 then 64e-6
                              else if roadClass == 3 then 256e-6
                              else 1024e-6;
      final parameter Real dn = (n_max - n_min) / N;
      Real n_k[N];
      Real amp_k[N];
      Real phase_k[N];
    equation
      for i in 1:N loop
        n_k[i]     = n_min + (i - 0.5) * dn;
        amp_k[i]   = sqrt(2.0 * Gd_n0 * (n_k[i] / n0)^(-w) * dn);
        phase_k[i] = mod(i * 2.399963229728653, 2.0 * Modelica.Constants.pi);
      end for;
      z_r = sum(amp_k[i] * sin(2.0 * Modelica.Constants.pi * n_k[i] * v_car * time + phase_k[i]) for i in 1:N);
    end ISO8608Road;

  end RoadProfiles;

  // =========================================================================
  // 5. FULL QUARTER-CAR ASSEMBLIES
  // =========================================================================
  package Assemblies
    "Complete multiphysics quarter-car architectures."

    partial model PartialQuarterCar
      parameter Parameters.VehicleParams p;
      Modelica.Blocks.Interfaces.RealInput z_road(unit="m");

      Modelica.Blocks.Interfaces.RealOutput a_body(unit="m/s2");
      Modelica.Blocks.Interfaces.RealOutput s_susp(unit="m");
      Modelica.Blocks.Interfaces.RealOutput F_tire(unit="N");
      output Boolean lift_off;

      Modelica.Mechanics.Translational.Components.Mass m_sprung(m=p.m_s, s(start=0.0, fixed=true), v(start=0.0, fixed=true));
      Modelica.Mechanics.Translational.Components.Mass m_unsprung(m=p.m_u, s(start=0.0, fixed=true), v(start=0.0, fixed=true));
      Modelica.Mechanics.Translational.Sources.Position road_actuator(exact=false, f_crit=80.0);

      Modelica.Mechanics.Translational.Sources.ConstantForce g_sprung(f_constant=-p.m_s * p.g);
      Modelica.Mechanics.Translational.Sources.ConstantForce g_unsprung(f_constant=-p.m_u * p.g);

      Components.NonlinearSpring spring(k1=p.k_s, k3=p.k_s3, F_preload=p.m_s * p.g, s_rel0=0.0);
      Components.BumpStop bump_stop(s_jounce=p.s_jounce, s_rebound=p.s_rebound, k_stop=p.k_stop, c_stop=p.c_stop);
      Components.NonlinearTireModel tire(k_t1=p.k_t1, k_t3=p.k_t3, c_t=p.c_t, F_static=p.F_static_tire);
      Components.ISO2631PerformanceMetrics kpi(F_static=p.F_static_tire);
    equation
      connect(z_road, road_actuator.s_ref);
      connect(g_sprung.flange, m_sprung.flange_b);
      connect(g_unsprung.flange, m_unsprung.flange_b);

      connect(road_actuator.flange, tire.flange_a);
      connect(tire.flange_b, m_unsprung.flange_a);

      connect(m_unsprung.flange_b, spring.flange_a);
      connect(m_unsprung.flange_b, bump_stop.flange_a);
      connect(spring.flange_b, m_sprung.flange_a);
      connect(bump_stop.flange_b, m_sprung.flange_a);

      a_body   = der(m_sprung.v);
      s_susp   = m_sprung.s - m_unsprung.s;
      F_tire   = tire.F_contact;
      lift_off = tire.lift_off;

      connect(a_body, kpi.a_body);
      connect(F_tire, kpi.F_tire);
      connect(s_susp, kpi.s_susp);
    end PartialQuarterCar;

    model PassiveThermalQuarterCar
      "Baseline passive suspension with asymmetric damper and thermal fade."
      extends PartialQuarterCar;
      Components.AsymmetricThermalDamper damper(
        c_comp=p.c_comp, c_reb=p.c_reb, C_th=p.C_th, G_amb=p.G_amb, T_amb=p.T_amb, beta_th=p.beta_th);
    equation
      connect(m_unsprung.flange_b, damper.flange_a);
      connect(damper.flange_b, m_sprung.flange_a);
    end PassiveThermalQuarterCar;

    model SemiActiveBoucWenLQR
      "High-fidelity semi-active suspension: Bouc-Wen MR damper + RL coil + thermal fade + Washout observer + Clipped-Optimal LQR."
      extends PartialQuarterCar;
      parameter Parameters.MRDamperParams mr;

      Components.BoucWenMRDamper mr_damper(
        mr=mr, C_th=p.C_th, G_amb=p.G_amb, T_amb=p.T_amb, beta_th=p.beta_th);
      Controllers.WashoutVelocityObserver v_obs(f_cut=0.25);
      Controllers.ClippedOptimalLQR lqr(V_max=mr.V_max);
    equation
      connect(m_unsprung.flange_b, mr_damper.flange_a);
      connect(mr_damper.flange_b, m_sprung.flange_a);

      connect(a_body, v_obs.a_meas);
      lqr.z_s = m_sprung.s;
      connect(v_obs.v_est, lqr.v_s);
      lqr.z_u = m_unsprung.s;
      lqr.v_u = m_unsprung.v;
      connect(lqr.V_cmd, mr_damper.V_cmd);
    end SemiActiveBoucWenLQR;

  end Assemblies;

  // =========================================================================
  // 6. SIMULATION EXPERIMENTS
  // =========================================================================
  package Experiments
    "Benchmark experiments comparing thermal passive vs. Bouc-Wen Clipped-Optimal LQR."

    model CompareSevereISO8608ClassD
      "Severe ISO 8608 Class D road at 60 km/h for 30 s to reveal Bouc-Wen hysteresis and thermal fade."
      extends Modelica.Icons.Example;

      Parameters.VehicleParams params;
      Parameters.MRDamperParams mr_params;
      RoadProfiles.ISO8608Road road(roadClass=4, v_car=16.67, N=24);

      Assemblies.PassiveThermalQuarterCar passive(p=params);
      Assemblies.SemiActiveBoucWenLQR semi_active(p=params, mr=mr_params);
    equation
      connect(road.z_r, passive.z_road);
      connect(road.z_r, semi_active.z_road);

      annotation(experiment(StartTime=0, StopTime=30.0, Tolerance=1e-6, Interval=0.005));
    end CompareSevereISO8608ClassD;

    model CompareSpeedBump
      "8 cm speed bump at 30 km/h."
      extends Modelica.Icons.Example;

      Parameters.VehicleParams params;
      Parameters.MRDamperParams mr_params;
      RoadProfiles.SpeedBump road(t_start=0.5, height=0.08, length=1.2, v_car=8.33);

      Assemblies.PassiveThermalQuarterCar passive(p=params);
      Assemblies.SemiActiveBoucWenLQR semi_active(p=params, mr=mr_params);
    equation
      connect(road.z_r, passive.z_road);
      connect(road.z_r, semi_active.z_road);

      annotation(experiment(StartTime=0, StopTime=4.0, Tolerance=1e-6, Interval=0.002));
    end CompareSpeedBump;

  end Experiments;

end QuarterCarSuspension;