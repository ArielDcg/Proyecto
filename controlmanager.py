import math
import utime
from kinematic import dls_solve

def constrain(val, min_val, max_val):
    return max(min_val, min(max_val, val))

# =================================================================
# UTILIDADES VECTORIALES 3D EN PYTHON NATIVO
# =================================================================

def v3_add(a, b):
    return [a[0] + b[0], a[1] + b[1], a[2] + b[2]]

def v3_sub(a, b):
    return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]

def v3_scale(a, s):
    return [a[0] * s, a[1] * s, a[2] * s]

def v3_dot(a, b):
    return a[0]*b[0] + a[1]*b[1] + a[2]*b[2]

def v3_cross(a, b):
    return [
        a[1]*b[2] - a[2]*b[1],
        a[2]*b[0] - a[0]*b[2],
        a[0]*b[1] - a[1]*b[0]
    ]

def v3_norm(v):
    return math.sqrt(v[0]**2 + v[1]**2 + v[2]**2)


# =================================================================
# ESTRUCTURAS DE ESTADO
# =================================================================

class IntegratorState:
    def __init__(self):
        self.I_prev = 0.0
        self.e1 = 0.0

class JointState:
    def __init__(self):
        self.q_dot_ref = 0.0
        self.Kp_ang = 5.0
        self.Kp_vel = 1.0
        self.Ki_vel = 0.5
        self.fric_up_pwm = 0.0
        self.fric_down_pwm = 0.0
        self.int_vel_state = IntegratorState()


# =================================================================
# CONTROLADOR MAESTRO
# =================================================================

class ControlManager:
    def __init__(self, kinematic_ptr, sys_ptr):
        self._kinematic = kinematic_ptr
        self._sys = sys_ptr

        # Listas nativas de sensores
        self.sensor_q = [0.0] * 4
        self.sensor_q_dot = [0.0] * 4
        self.sensor_i_meas = [0.0] * 4
        self.sensor_v_fuente = 0.0

        # --- Filtro de Kalman Escalar (Sin matrices ni allocs de RAM) ---
        self._kalman_q = [0.0] * 4
        self._kalman_q_dot = [0.0] * 4
        self._P00 = [1.0] * 4
        self._P01 = [0.0] * 4
        self._P11 = [1.0] * 4
        self._Q00 = 0.001
        self._Q11 = 0.01
        self._R = 0.01

        # --- CONSTANTES DEL SISTEMA ---
        self._dt_pos_us = 10000 # 100 Hz
        self._dt_vel_us = 2500  # 400 Hz
        self._dt_tune_us = 5000 # 200 Hz
        
        self._max_vel_rad = 30.0 * (math.pi / 180.0)
        self._max_pwm = 100.0
        self._max_int_pwm = 80.0
        self._k_grav_hombro = 15.6
        self._k_grav_codo = 9.8
        self._k_grav_mun = 9.8

        self.joints = [JointState() for _ in range(4)]
        self.joints[0].Kp_vel, self.joints[0].Ki_vel, self.joints[0].fric_up_pwm, self.joints[0].fric_down_pwm, self.joints[0].Kp_ang = 20.67, 6.17, 23.6, 15.8, 1.2
        self.joints[1].Kp_vel, self.joints[1].Ki_vel, self.joints[1].fric_up_pwm, self.joints[1].fric_down_pwm, self.joints[1].Kp_ang = 16.14, 4.82, 21.8, 22.4, 2.5
        self.joints[2].Kp_vel, self.joints[2].Ki_vel, self.joints[2].fric_up_pwm, self.joints[2].fric_down_pwm, self.joints[2].Kp_ang = 19.23, 5.74, 14.6, 16.3, 1.2
        self.joints[3].Kp_vel, self.joints[3].Ki_vel, self.joints[3].fric_up_pwm, self.joints[3].fric_down_pwm, self.joints[3].Kp_ang = 18.85, 5.63, 15.8, 14.3, 1.2

        self._min_angles = [-175.0 * (math.pi/180.0), -3.0 * (math.pi/180.0), -160.0 * (math.pi/180.0), -100.0 * (math.pi/180.0)]
        self._max_angles = [ 175.0 * (math.pi/180.0), 135.0 * (math.pi/180.0), 160.0 * (math.pi/180.0),  100.0 * (math.pi/180.0)]

        # --- Variables de Estado y Control ---
        self.traj_space = 'S'
        self.enable_interpolation = False
        self.control_mode = 0
        
        self.is_tuning = False
        self.last_time_tune = 0
        self.last_time_pos = 0
        self.last_time_vel = 0

        # --- Trayectorias ---
        self.traj_duration = 0.0
        self.traj_time = 0.0
        self.traj_profile = 'i'
        
        self.start_XYZ = [0.0, 0.0, 0.0]
        self.final_target_XYZ = [0.0, 0.0, 0.0]
        self.start_Phi = 0.0
        self.final_target_Phi = 0.0
        self.start_Theta4 = 0.0
        self.final_target_Theta4 = 0.0
        
        self.Kp_pos_cartesian = 2.0
        self.Kp_pos_phi = 1.0
        self.Kp_pos_theta4 = 1.0

        # Geometría Circular
        self.circ_center = [0.0, 0.0, 0.0]
        self.circ_vx = [0.0, 0.0, 0.0]
        self.circ_vy = [0.0, 0.0, 0.0]
        self.circ_radius = 0.0
        self.circ_total_angle = 0.0

        self.start_Q = [0.0] * 4
        self.final_target_Q = [0.0] * 4

        self._adc_channel = 0
        
        # Estado del AutoTune
        self._tune_state = 0
        self._tune_last_state = -1
        self._tune_motor = 0
        self._tune_timer = 0.0
        self._tune_test_pwm = 0.0
        self._tune_fric_up = 0.0
        self._tune_fric_down = 0.0
        self._tune_sum_amp = 0.0

    def updateVelocityKalman(self, id, z_measured, dt):
        """
        Filtro de Kalman 1D escalar de orden 2 (posición y velocidad).
        Optimizado para ejecutarse en ~1 microsegundo sin invocar al Garbage Collector.
        """
        # 1. Predicción del estado
        x0 = self._kalman_q[id] + dt * self._kalman_q_dot[id]
        x1 = self._kalman_q_dot[id]
        
        # 2. Predicción de covarianza P_pred = A*P*A^T + Q
        p00 = self._P00[id] + dt * (self._P01[id] * 2.0) + (dt * dt) * self._P11[id] + self._Q00
        p01 = self._P01[id] + dt * self._P11[id]
        p11 = self._P11[id] + self._Q11
        
        # 3. Innovación y ganancia de Kalman
        y = z_measured - x0
        S = p00 + self._R
        K0 = p00 / S
        K1 = p01 / S
        
        # 4. Actualización del estado
        self._kalman_q[id] = x0 + K0 * y
        self._kalman_q_dot[id] = x1 + K1 * y
        
        # 5. Actualización de covarianza P = (I - K*H)*P_pred
        self._P00[id] = (1.0 - K0) * p00
        self._P01[id] = (1.0 - K0) * p01
        self._P11[id] = p11 - K1 * p01

    def updateSensors(self, dt):
        if dt <= 0.0001 or not self._sys: return
        
        for i in range(4):
            q_raw = self._sys.getAngle(i)
            self.updateVelocityKalman(i, q_raw, dt)
            self.sensor_q[i] = self._kalman_q[i]
            self.sensor_q_dot[i] = self._kalman_q_dot[i]
            
        self.sensor_i_meas[self._adc_channel] = self._sys.getCurrent(self._adc_channel)
        self._adc_channel = (self._adc_channel + 1) % 4
        self.sensor_v_fuente = self._sys.getSourceVoltage()

    def setMotor(self, id, pwm, dr):
        if not self._sys: return
        if pwm > 0.0: self.traj_space = 'M'
        if dr == 'S': self.stopRobot()
        
        if dr == 'H' or dr == 'A':
            if self.sensor_q[id] >= self._max_angles[id] and dr == 'A':
                pwm, dr = 0.0, 'S'
            elif self.sensor_q[id] <= self._min_angles[id] and dr == 'H':
                pwm, dr = 0.0, 'S'
                
        self._sys.applyMotor(id, pwm, dr)

    def angleLimits(self):
        for i in range(4):
            if self.sensor_q[i] < self._min_angles[i] or self.sensor_q[i] > self._max_angles[i]:
                return False
        return True

    def stopRobot(self):
        self.is_tuning = False; self.traj_space = 'S'; self.enable_interpolation = False
        for i in range(4):
            self.joints[i].q_dot_ref = 0.0
            if self._sys: self._sys.applyMotor(i, 0.0, 'S')

    def applyVirtualWalls(self, dt):
        margin = 1.5 * (math.pi / 180.0)
        limit_hit = False
        for i in range(4):
            if (self.sensor_q[i] >= (self._max_angles[i] - margin) and self.joints[i].q_dot_ref > 0.0) or \
               (self.sensor_q[i] <= (self._min_angles[i] + margin) and self.joints[i].q_dot_ref < 0.0):
                limit_hit = True; break
                
        if limit_hit:
            self.stopRobot()
            print("\n[!] ALARMA: Pared virtual alcanzada. Trayectoria cancelada por seguridad.")

    # =================================================================
    # Controlador Maestro en Cascada
    # =================================================================
    def CascadeControl(self):
        if not self._kinematic: return False
        t_now = utime.ticks_us()
        status = True

        if self.is_tuning:
            diff = utime.ticks_diff(t_now, self.last_time_tune)
            if diff >= self._dt_tune_us:
                self.AutoTuneLoop(diff / 1000000.0)
                self.last_time_tune = t_now
            return True
            
        if self.traj_space == 'M': return True

        # 1. Lazo Externo: Generador de Velocidades
        diff_pos = utime.ticks_diff(t_now, self.last_time_pos)
        if diff_pos >= self._dt_pos_us:
            dt_real = diff_pos / 1000000.0
            
            if self.traj_space in ('C', 'D'):
                status = status and self.PositionLoop(dt_real)
            elif self.traj_space in ('Q', 'L', 'O'):
                status = status and self.AngleLoop(dt_real)
            else:
                for i in range(4): self.joints[i].q_dot_ref = 0.0
                
            self.applyVirtualWalls(dt_real)
            self.last_time_pos = t_now

        # 2. Lazo Interno: Ejecutor de Velocidad a PWM
        diff_vel = utime.ticks_diff(t_now, self.last_time_vel)
        if diff_vel >= self._dt_vel_us:
            status = status and self.VelocityLoop(diff_vel / 1000000.0)
            self.last_time_vel = t_now
            
        return status

    # =================================================================
    # Lazo: PositionLoop (DLS Cartesiano)
    # =================================================================
    def PositionLoop(self, dt):
        q_dot_target = [0.0] * 4
        s, ds_dt = 1.0, 0.0
        
        if self.enable_interpolation and self.traj_duration > 0.0:
            self.traj_time += dt
            if self.traj_time >= self.traj_duration:
                self.traj_time = self.traj_duration
                self.enable_interpolation = False
            tau = self.traj_time / self.traj_duration
            s = self.evaluateProfile(self.traj_profile, tau)
            ds_dt = self.evaluateVelocityProfile(self.traj_profile, tau, self.traj_duration)

        q0, q1, q2, q3 = [self.sensor_q[i] * 180.0 / math.pi for i in range(4)]
        T_current = self._kinematic.angle2Pos(q0, q1, q2, q3)
        current_XYZ = [T_current[0][3], T_current[1][3], T_current[2][3]]

        if self.traj_space == 'C':
            current_interpolated_XYZ = [self.start_XYZ[i] + (self.final_target_XYZ[i] - self.start_XYZ[i]) * s for i in range(3)]
            v_ff_XYZ = [(self.final_target_XYZ[i] - self.start_XYZ[i]) * ds_dt for i in range(3)]
        elif self.traj_space == 'D':
            theta = self.circ_total_angle * s
            dtheta_dt = self.circ_total_angle * ds_dt
            rcos = self.circ_radius * math.cos(theta)
            rsin = self.circ_radius * math.sin(theta)
            current_interpolated_XYZ = [
                self.circ_center[i] + rcos * self.circ_vx[i] + rsin * self.circ_vy[i] for i in range(3)
            ]
            vr_x = self.circ_radius * (-math.sin(theta) * dtheta_dt)
            vr_y = self.circ_radius * (math.cos(theta) * dtheta_dt)
            v_ff_XYZ = [
                vr_x * self.circ_vx[i] + vr_y * self.circ_vy[i] for i in range(3)
            ]

        pos_error_mm = v3_norm(v3_sub(current_interpolated_XYZ, current_XYZ))

        if not self.enable_interpolation and pos_error_mm < 0.5:
            q_dot_target = [0.0] * 4
        else:
            v_cartesian = [
                v_ff_XYZ[i] + self.Kp_pos_cartesian * (current_interpolated_XYZ[i] - current_XYZ[i]) for i in range(3)
            ]

            if self.control_mode == 1:
                current_interpolated_Phi = self.start_Phi + (self.final_target_Phi - self.start_Phi) * s
                v_phi = ((self.final_target_Phi - self.start_Phi) * ds_dt) + (self.Kp_pos_phi * (current_interpolated_Phi - sum(self.sensor_q[1:])))
                
                J4x4 = self._kinematic.Jacobian4x4(q0, q1, q2, q3)
                V_cart_4D = [v_cartesian[0], v_cartesian[1], v_cartesian[2], v_phi]
                q_dot_target = dls_solve(J4x4, V_cart_4D, lambda_sq=0.01)
                
            elif self.control_mode == 2:
                current_interpolated_Theta4 = self.start_Theta4 + (self.final_target_Theta4 - self.start_Theta4) * s
                q_dot_target[3] = ((self.final_target_Theta4 - self.start_Theta4) * ds_dt) + self.Kp_pos_theta4 * (current_interpolated_Theta4 - self.sensor_q[3])
                
                J3x4 = self._kinematic.Jacobian3x4(q0, q1, q2, q3)
                J3x3 = [row[:3] for row in J3x4]
                col3 = [J3x4[0][3], J3x4[1][3], J3x4[2][3]]
                v_compensated = [
                    v_cartesian[0] - (col3[0] * q_dot_target[3]),
                    v_cartesian[1] - (col3[1] * q_dot_target[3]),
                    v_cartesian[2] - (col3[2] * q_dot_target[3])
                ]
                q_dot_123 = dls_solve(J3x3, v_compensated, lambda_sq=0.01)
                q_dot_target[0], q_dot_target[1], q_dot_target[2] = q_dot_123[0], q_dot_123[1], q_dot_123[2]
                
            else:
                J3x4 = self._kinematic.Jacobian3x4(q0, q1, q2, q3)
                q_dot_target = dls_solve(J3x4, v_cartesian, lambda_sq=0.01)

        for i in range(4): 
            self.joints[i].q_dot_ref = constrain(q_dot_target[i], -self._max_vel_rad, self._max_vel_rad)
        return True

    # =================================================================
    # Lazo: AngleLoop (IK Continua y Articular Pura)
    # =================================================================
    def AngleLoop(self, dt):
        s, ds_dt = 1.0, 0.0
        if self.enable_interpolation and self.traj_duration > 0.0:
            self.traj_time += dt
            if self.traj_time >= self.traj_duration:
                self.traj_time, self.enable_interpolation = self.traj_duration, False
            tau = self.traj_time / self.traj_duration
            s = self.evaluateProfile(self.traj_profile, tau)
            ds_dt = self.evaluateVelocityProfile(self.traj_profile, tau, self.traj_duration)

        if self.traj_space in ('L', 'O'):
            if self.traj_space == 'L':
                current_target_XYZ = [self.start_XYZ[i] + (self.final_target_XYZ[i] - self.start_XYZ[i]) * s for i in range(3)]
            else:
                theta = self.circ_total_angle * s
                rcos = self.circ_radius * math.cos(theta)
                rsin = self.circ_radius * math.sin(theta)
                current_target_XYZ = [
                    self.circ_center[i] + rcos * self.circ_vx[i] + rsin * self.circ_vy[i] for i in range(3)
                ]
            
            if self.control_mode == 1:
                current_target_Phi = self.start_Phi + (self.final_target_Phi - self.start_Phi) * s
                phi_deg = current_target_Phi * 180.0 / math.pi
                success, t1, t2, t3, t4 = self._kinematic.pos2Angle_relative(
                    current_target_XYZ[0], current_target_XYZ[1], current_target_XYZ[2], phi_deg, True)
            else:
                success, t1, t2, t3 = self._kinematic.pos2Angle_abs(
                    current_target_XYZ[0], current_target_XYZ[1], current_target_XYZ[2], 0.0, True)
                t4 = 0.0

            if not success:
                self.stopRobot()
                print("\n[!] ALARMA: Trayectoria abortada. Singularidad en IK Cartesiana.")
                return False

            self.final_target_Q = [t1 * math.pi/180.0, t2 * math.pi/180.0, t3 * math.pi/180.0, t4 * math.pi/180.0]
            for i in range(4): self.start_Q[i] = self.final_target_Q[i]
            s = 1.0

        for i in range(4):
            current_interpolated_Q = self.start_Q[i] + (self.final_target_Q[i] - self.start_Q[i]) * s
            error_pos = current_interpolated_Q - self.sensor_q[i]
            
            tol_in, tol_out = 0.12 * math.pi/180.0, 0.35 * math.pi/180.0
            active_tolerance = tol_out if self.joints[i].q_dot_ref == 0.0 else tol_in
            
            if not self.enable_interpolation and abs(error_pos) < active_tolerance:
                self.joints[i].q_dot_ref = 0.0; self.joints[i].int_vel_state.I_prev = 0.0
            else:
                v_ff = (self.final_target_Q[i] - self.start_Q[i]) * ds_dt if self.traj_space == 'Q' else 0.0
                q_dot_target = v_ff + (self.joints[i].Kp_ang * error_pos)
                
                joint_boost = [0.035, 0.095, 0.025, 0.025]
                if not self.enable_interpolation and abs(error_pos) >= active_tolerance:
                    boost = joint_boost[i]
                    q_dot_target += boost if error_pos > 0 else -boost
                
                self.joints[i].q_dot_ref = constrain(q_dot_target, -self._max_vel_rad, self._max_vel_rad)
        return True

    # =================================================================
    # Lazo: VelocityLoop -> PWM
    # =================================================================
    def VelocityLoop(self, dt):
        status = True
        for i in range(4):
            error_vel = self.joints[i].q_dot_ref - self.sensor_q_dot[i]
            
            # Integrador Trapezoidal
            I_new = self.joints[i].int_vel_state.I_prev + (dt / 2.0) * (error_vel + self.joints[i].int_vel_state.e1)
            if math.isnan(I_new) or math.isinf(I_new): status = False
            I_new = constrain(I_new, -self._max_int_pwm, self._max_int_pwm)
            self.joints[i].int_vel_state.I_prev = I_new
            self.joints[i].int_vel_state.e1 = error_vel
            int_vel_val = I_new
            
            tau_mec, tau_c = 0.15, 0.80
            Kv_estimado = tau_mec / (self.joints[i].Kp_vel * tau_c)
            
            pwm_ff_vel = self.joints[i].q_dot_ref / Kv_estimado
            pwm_pid = (self.joints[i].Kp_vel * error_vel) + (self.joints[i].Ki_vel * int_vel_val)
            pwm_crudo = pwm_ff_vel + pwm_pid
            
            pwm_grav, pwm_fric = 0.0, 0.0
            
            if abs(self.joints[i].q_dot_ref) > 0.0:
                suavizador = min(1.0, abs(self.joints[i].q_dot_ref) / 0.01)
                pwm_grav = self.computeGravityPWM(i, self.sensor_q) * suavizador
                
                Fs = self.joints[i].fric_up_pwm if self.joints[i].q_dot_ref > 0 else self.joints[i].fric_down_pwm
                Fc = Fs * 0.75
                ws = 0.15
                f_stribeck = Fc + (Fs - Fc) * math.exp(-pow(abs(self.joints[i].q_dot_ref) / ws, 2))
                fric_pura = f_stribeck if self.joints[i].q_dot_ref > 0 else -f_stribeck
                pwm_fric = fric_pura * suavizador

            pwm_final = pwm_crudo + pwm_grav + pwm_fric
            
            if self.joints[i].q_dot_ref == 0.0:
                pwm_final, self.joints[i].int_vel_state.I_prev = 0.0, 0.0

            pwm_out = constrain(abs(pwm_final), 0.0, self._max_pwm)
            dr = 'A' if pwm_final >= 0 else 'H'
            
            if self.sensor_q[i] >= self._max_angles[i] and pwm_final > 0.0:
                pwm_out, dr, self.joints[i].int_vel_state.I_prev = 0.0, 'S', 0.0
            if self.sensor_q[i] <= self._min_angles[i] and pwm_final < 0.0:
                pwm_out, dr, self.joints[i].int_vel_state.I_prev = 0.0, 'S', 0.0

            if self._sys: self._sys.applyMotor(i, pwm_out, dr)
        return status

    # =================================================================
    # Auxiliares Matemáticos
    # =================================================================
    def evaluateProfile(self, profile, tau):
        tau = constrain(tau, 0.0, 1.0)
        if profile == 's': return 0.5 * (1.0 - math.cos(math.pi * tau))
        elif profile == 'c': return tau * tau * (3.0 - 2.0 * tau)
        elif profile == 'i': return tau * tau * tau * (tau * (tau * 6.0 - 15.0) + 10.0)
        return tau

    def computeGravityPWM(self, id, q):
        if id == 1: return self._k_grav_hombro * math.cos(q[1])
        if id == 2: return self._k_grav_codo * math.cos(q[1] + q[2])
        if id == 3: return self._k_grav_mun * math.cos(q[1] + q[2] + q[3])
        return 0.0

    def evaluateVelocityProfile(self, profile, tau, duration):
        if duration <= 0.0001: return 0.0
        tau = constrain(tau, 0.0, 1.0)
        if profile == 's': ds_dtau = 0.5 * math.pi * math.sin(math.pi * tau)
        elif profile == 'c': ds_dtau = 6.0 * tau * (1.0 - tau)
        elif profile == 'i': ds_dtau = 30.0 * tau * tau * (1.0 - 2.0*tau + tau*tau)
        else: ds_dtau = 1.0
        return ds_dtau / duration

    def setupCircleMath(self, P1, P2, P3):
        u = v3_sub(P2, P1)
        w = v3_sub(P3, P1)
        N = v3_cross(u, w)
        normN2 = v3_dot(N, N)
        
        if normN2 < 1e-6: return False

        u_sq = v3_dot(u, u)
        w_sq = v3_dot(w, w)
        diff = v3_sub(v3_scale(w, u_sq), v3_scale(u, w_sq))
        self.circ_center = v3_add(P1, v3_scale(v3_cross(diff, N), 1.0 / (2.0 * normN2)))
        self.circ_radius = v3_norm(v3_sub(P1, self.circ_center))
        
        self.circ_vx = v3_scale(v3_sub(P1, self.circ_center), 1.0 / self.circ_radius)
        vz = v3_scale(N, 1.0 / math.sqrt(normN2))
        self.circ_vy = v3_cross(vz, self.circ_vx)
        vy_norm = v3_norm(self.circ_vy)
        if vy_norm > 1e-9:
            self.circ_vy = v3_scale(self.circ_vy, 1.0 / vy_norm)

        p3_local = v3_sub(P3, self.circ_center)
        self.circ_total_angle = math.atan2(v3_dot(p3_local, self.circ_vy), v3_dot(p3_local, self.circ_vx))
        if self.circ_total_angle < 0.0: self.circ_total_angle += 2.0 * math.pi
        return True

    # =================================================================
    # Sintonizador Automático
    # =================================================================
    def startAutoTune(self):
        self.is_tuning = True
        self.last_time_tune = utime.ticks_us()

    def AutoTuneLoop(self, dt):
        ramp_rate, vel_threshold = 10.0, 0.03

        if not self.angleLimits():
            self.is_tuning, self._tune_state, self._tune_motor = False, 0, 0
            self.stopRobot()
            print("\n[-] [AUTO-TUNE] ABORTADO: Limite articular excedido.")
            return

        limite_peligroso = (self.sensor_q[self._tune_motor] >= self._max_angles[self._tune_motor] - 0.15) or \
                           (self.sensor_q[self._tune_motor] <= self._min_angles[self._tune_motor] + 0.15)

        if self._tune_state != self._tune_last_state:
            print(f"\n[TUNE] M{self._tune_motor + 1} | ", end="")
            msg = {0:"Iniciando...", 1:"Estabilizando...", 2:"Buscando Friccion UP...",
                   3:"Buscando Friccion DOWN...", 4:"Ejecutando Rele Astrom-Hagglund...",
                   5:"Calculando Ganancias y Guardando...", 6:"Descanso post-prueba...",
                   7:"Transicion de motor..."}
            print(msg.get(self._tune_state, ""))
            self._tune_last_state = self._tune_state

        if self._tune_state == 0:
            if self._tune_motor == 0 and self._tune_timer == 0.0:
                self._tune_test_pwm, self._tune_fric_up, self._tune_fric_down = 0.0, 0.0, 0.0
                print("\n>> [AUTO-TUNE] Iniciando evaluacion In-Situ...")
            if self._sys: self._sys.applyMotor(self._tune_motor, 0, 'S')
            self._tune_state = 1

        elif self._tune_state == 1:
            if self._sys: self._sys.applyMotor(self._tune_motor, 0, 'S')
            self._tune_timer += dt
            if self._tune_timer > 0.5:
                self._tune_timer, self._tune_test_pwm, self._tune_state = 0.0, 0.0, 2

        elif self._tune_state == 2:
            if limite_peligroso:
                self._tune_fric_up, self._tune_state, self._tune_test_pwm = self._tune_test_pwm, 3, 0.0
                return
            self._tune_test_pwm += ramp_rate * dt
            if self._sys: self._sys.applyMotor(self._tune_motor, int(self._tune_test_pwm), 'A')

            if abs(self.sensor_q_dot[self._tune_motor]) > vel_threshold or self._tune_test_pwm >= 60.0:
                self._tune_fric_up = self._tune_test_pwm
                if self._sys: self._sys.applyMotor(self._tune_motor, 0, 'S')
                print(f" LISTO ({self._tune_fric_up:.1f} PWM)", end="")
                self._tune_timer, self._tune_test_pwm, self._tune_state = 0.0, 0.0, 3

        elif self._tune_state == 3:
            self._tune_timer += dt
            if self._tune_timer < 0.5: return
            if limite_peligroso:
                self._tune_fric_down, self._tune_state, self._tune_timer = self._tune_test_pwm, 4, 0.0
                return
            self._tune_test_pwm += ramp_rate * dt
            if self._sys: self._sys.applyMotor(self._tune_motor, int(self._tune_test_pwm), 'H')

            if abs(self.sensor_q_dot[self._tune_motor]) > vel_threshold or self._tune_test_pwm >= 60.0:
                self._tune_fric_down = self._tune_test_pwm
                if self._sys: self._sys.applyMotor(self._tune_motor, 0, 'S')
                print(f" LISTO ({self._tune_fric_down:.1f} PWM)", end="")
                self._tune_sum_amp, self._tune_timer, self._tune_state = 0.0, 0.0, 4

        elif self._tune_state == 4:
            self._tune_timer += dt
            step_amp = 20.0
            pwm_prueba = min(self._tune_fric_up + step_amp, 95.0)
            if self._sys: self._sys.applyMotor(self._tune_motor, int(pwm_prueba), 'A')

            vel = abs(self.sensor_q_dot[self._tune_motor])
            if vel > self._tune_sum_amp: self._tune_sum_amp = vel

            if self._tune_timer > 1.0 or limite_peligroso:
                self._tune_state = 5

        elif self._tune_state == 5:
            if self._sys: self._sys.applyMotor(self._tune_motor, 0, 'S')
            
            if self._tune_sum_amp > 0.01:
                Kv = self._tune_sum_amp / 20.0
                tau_mec, tau_c = 0.15, 0.80
                kp_raw = tau_mec / (Kv * tau_c)
                Ti = tau_mec + (4.0 * tau_c)
                ki_raw = kp_raw / Ti
                
                self.joints[self._tune_motor].Kp_vel = constrain(kp_raw, 0.1, 50.0)
                self.joints[self._tune_motor].Ki_vel = constrain(ki_raw, 0.1, 80.0)
                self.joints[self._tune_motor].fric_up_pwm = self._tune_fric_up
                self.joints[self._tune_motor].fric_down_pwm = self._tune_fric_down

                print(f"\n    -> EXITOSO! (Metodo Lambda Relajado)")
                print(f"    -> Kv: {Kv:.4f} | Kp: {self.joints[self._tune_motor].Kp_vel:.2f} | Ki: {self.joints[self._tune_motor].Ki_vel:.2f} | Fric: {self._tune_fric_up:.1f}/{self._tune_fric_down:.1f}")
                
                if self._sys: self._sys.saveGains(self._tune_motor, self.joints[self._tune_motor].Kp_vel, self.joints[self._tune_motor].Ki_vel, self._tune_fric_up, self._tune_fric_down)
            else:
                print("\n    -> FALLO! Motor atascado, el escalon de PWM no rompio la friccion estatica.")
            self._tune_timer, self._tune_state = 0.0, 6
        
        elif self._tune_state == 6:
            if self._sys: self._sys.applyMotor(self._tune_motor, 0, 'S')
            self._tune_timer += dt
            if self._tune_timer > 1.0: self._tune_timer, self._tune_state = 0.0, 7
            
        elif self._tune_state == 7:
            if self._sys: self._sys.applyMotor(self._tune_motor, 0, 'S')
            self._tune_timer += dt
            if self._tune_timer > 0.5:
                self._tune_motor += 1; self._tune_timer = 0.0
                if self._tune_motor > 3:
                    self.is_tuning, self._tune_state, self._tune_motor, self._tune_last_state = False, 0, 0, -1
                    self.stopRobot()
                    print("\n\n[=== AUTO-TUNE COMPLETADO ===]")
                else:
                    self._tune_state = 1

    def setGains(self, id, kp, ki, fup, fdown):
        if 0 <= id < 4:
            self.joints[id].Kp_vel, self.joints[id].Ki_vel = kp, ki
            self.joints[id].fric_up_pwm, self.joints[id].fric_down_pwm = fup, fdown
            if self._sys: self._sys.saveGains(id, kp, ki, fup, fdown)

    def loadAllGains(self):
        if not self._sys: return
        for i in range(4):
            kp, ki, fup, fdown = self._sys.loadGains(i, self.joints[i].Kp_vel, self.joints[i].Ki_vel, self.joints[i].fric_up_pwm, self.joints[i].fric_down_pwm)
            self.joints[i].Kp_vel, self.joints[i].Ki_vel, self.joints[i].fric_up_pwm, self.joints[i].fric_down_pwm = kp, ki, fup, fdown

    def printGains(self):
        print("\n================ GANANCIAS NVS Y FRICCION ================")
        for i in range(4):
            print(f"Motor {i+1} -> Kp: {self.joints[i].Kp_vel:6.2f} | Ki: {self.joints[i].Ki_vel:6.2f} | F_Up: {self.joints[i].fric_up_pwm:5.1f} | F_Dn: {self.joints[i].fric_down_pwm:5.1f}")

    def syncJointZero(self, joint_id=None):
        """Sincroniza Kalman, targets e integradores al fijar cero de uno o todos los encoders."""
        ids = range(4) if joint_id is None else ([joint_id] if 0 <= joint_id < 4 else [])
        for i in ids:
            self._kalman_q[i] = 0.0
            self._kalman_q_dot[i] = 0.0
            self._P00[i] = 1.0
            self._P01[i] = 0.0
            self._P11[i] = 1.0
            self.sensor_q[i] = 0.0
            self.sensor_q_dot[i] = 0.0
            self.start_Q[i] = 0.0
            self.final_target_Q[i] = 0.0
            self.joints[i].q_dot_ref = 0.0
            self.joints[i].int_vel_state.I_prev = 0.0
            self.joints[i].int_vel_state.e1 = 0.0
            if self._sys:
                self._sys.applyMotor(i, 0.0, 'S')
        self.traj_space = 'S'
        self.enable_interpolation = False
        self.traj_time = 0.0

    # =================================================================
    # COMANDOS DE INICIALIZACIÓN DE MOVIMIENTO
    # =================================================================
    def movMPWM(self, id, pwm, dr):
        if 0 <= id <= 3: self.setMotor(id, pwm, dr)

    def movMPWMT(self, id, pwm, dr, ms):
        if 0 <= id <= 3 and dr in ('H', 'A'):
            ms = constrain(ms, 5, 2000)
            self.setMotor(id, pwm, dr)
            utime.sleep_ms(ms)
            self.setMotor(id, 0.0, 'S')

    def movA(self, q1, q2, q3, q4, speed_deg_s):
        target_rad = [q1, q2, q3, q4]
        max_diff = 0.0
        for i in range(4):
            if target_rad[i] < self._min_angles[i] or target_rad[i] > self._max_angles[i]: return False
            self.start_Q[i] = self.sensor_q[i]
            self.final_target_Q[i] = target_rad[i]
            max_diff = max(max_diff, abs(self.final_target_Q[i] - self.start_Q[i]))
            
        speed_rad_s = constrain(speed_deg_s * math.pi/180.0, 0.05, self._max_vel_rad)
        self.traj_duration = max(0.1, max_diff / speed_rad_s)
        self.traj_space, self.traj_time, self.enable_interpolation = 'Q', 0.0, True
        return True

    def _setup_cartesian(self, target_rad, x, y, z, speed_mm_s):
        q0, q1, q2, q3 = [self.sensor_q[i]*180.0/math.pi for i in range(4)]
        T = self._kinematic.angle2Pos(q0, q1, q2, q3)
        dist = v3_norm([x - T[0][3], y - T[1][3], z - T[2][3]])
        max_diff = max([abs(target_rad[i] - self.sensor_q[i]) for i in range(4)])
        
        self.traj_duration = max(0.1, max(dist / max(1.0, speed_mm_s), max_diff / (30.0 * math.pi / 180.0)))
        for i in range(4):
            self.start_Q[i] = self.sensor_q[i]
            self.final_target_Q[i] = target_rad[i]
            
        self.traj_space, self.traj_time, self.enable_interpolation = 'Q', 0.0, True
        return True

    def movJ(self, x, y, z, speed_mm_s, phi_val=None, elbowUp=True):
        if phi_val is not None:
            success, th1, th2, th3, th4 = self._kinematic.pos2Angle_relative(x, y, z, phi_val, elbowUp)
            if not success: return False
            target_rad = [th1*math.pi/180.0, th2*math.pi/180.0, th3*math.pi/180.0, th4*math.pi/180.0]
        else:
            success, th1, th2, th3 = self._kinematic.pos2Angle_abs(x, y, z, 0.0, elbowUp)
            if not success: return False
            target_rad = [th1*math.pi/180.0, th2*math.pi/180.0, th3*math.pi/180.0, 0.0]
        return self._setup_cartesian(target_rad, x, y, z, speed_mm_s)

    def _setup_linear(self, x, y, z, speed_mm_s, mode, phi_rad=0.0, space='L'):
        q0, q1, q2, q3 = [self.sensor_q[i]*180.0/math.pi for i in range(4)]
        T = self._kinematic.angle2Pos(q0, q1, q2, q3)
        self.start_XYZ = [T[0][3], T[1][3], T[2][3]]
        self.final_target_XYZ = [float(x), float(y), float(z)]
        
        if mode == 1:
            self.start_Phi = sum(self.sensor_q[1:])
            self.final_target_Phi = phi_rad
            
        self.traj_duration = max(0.1, v3_norm(v3_sub(self.final_target_XYZ, self.start_XYZ)) / max(1.0, speed_mm_s))
        self.traj_space, self.control_mode, self.traj_time, self.enable_interpolation = space, mode, 0.0, True
        return True

    def movLJc(self, x, y, z, speed_mm_s, phi_rad=None):
        if phi_rad is not None: return self._setup_linear(x, y, z, speed_mm_s, 1, phi_rad, 'C')
        else: return self._setup_linear(x, y, z, speed_mm_s, 0, 0.0, 'C')

    def movL(self, x, y, z, speed_mm_s, phi_rad=None, elbowUp=True):
        if phi_rad is not None:
            success, th1, th2, th3, th4 = self._kinematic.pos2Angle_relative(x, y, z, math.degrees(phi_rad), elbowUp)
            if not success: return False
            return self._setup_linear(x, y, z, speed_mm_s, 1, phi_rad, 'L')
        else:
            success, th1, th2, th3 = self._kinematic.pos2Angle_abs(x, y, z, 0.0, elbowUp)
            if not success: return False
            return self._setup_linear(x, y, z, speed_mm_s, 0, 0.0, 'L')

    def _setup_circle(self, x_via, y_via, z_via, x_end, y_end, z_end, speed_mm_s, mode, phi_rad=0.0, space='O'):
        q0, q1, q2, q3 = [self.sensor_q[i]*180.0/math.pi for i in range(4)]
        T = self._kinematic.angle2Pos(q0, q1, q2, q3)
        self.start_XYZ = [T[0][3], T[1][3], T[2][3]]
        via = [float(x_via), float(y_via), float(z_via)]
        self.final_target_XYZ = [float(x_end), float(y_end), float(z_end)]
        
        if not self.setupCircleMath(self.start_XYZ, via, self.final_target_XYZ): return False
        
        if mode == 1:
            self.start_Phi = sum(self.sensor_q[1:])
            self.final_target_Phi = phi_rad
            
        self.traj_duration = max(0.1, (self.circ_radius * self.circ_total_angle) / max(1.0, speed_mm_s))
        self.traj_space, self.control_mode, self.traj_time, self.enable_interpolation = space, mode, 0.0, True
        return True

    def movC(self, x_via, y_via, z_via, x_end, y_end, z_end, speed_mm_s, phi_rad=None, elbowUp=True):
        if phi_rad is not None:
            p_deg = math.degrees(phi_rad)
            s1, _,_,_,_ = self._kinematic.pos2Angle_relative(x_via, y_via, z_via, p_deg, elbowUp)
            s2, _,_,_,_ = self._kinematic.pos2Angle_relative(x_end, y_end, z_end, p_deg, elbowUp)
            if not s1 or not s2: return False
            return self._setup_circle(x_via, y_via, z_via, x_end, y_end, z_end, speed_mm_s, 1, phi_rad, 'O')
        else:
            s1, _,_,_ = self._kinematic.pos2Angle_abs(x_via, y_via, z_via, 0.0, elbowUp)
            s2, _,_,_ = self._kinematic.pos2Angle_abs(x_end, y_end, z_end, 0.0, elbowUp)
            if not s1 or not s2: return False
            return self._setup_circle(x_via, y_via, z_via, x_end, y_end, z_end, speed_mm_s, 0, 0.0, 'O')

    def movCJc(self, x_via, y_via, z_via, x_end, y_end, z_end, speed_mm_s, phi_rad=None):
        if phi_rad is not None: return self._setup_circle(x_via, y_via, z_via, x_end, y_end, z_end, speed_mm_s, 1, phi_rad, 'D')
        else: return self._setup_circle(x_via, y_via, z_via, x_end, y_end, z_end, speed_mm_s, 0, 0.0, 'D')

    def movZ(self, z, speed_mm_s, phi_rad):
        q0, q1, q2, q3 = [self.sensor_q[i]*180.0/math.pi for i in range(4)]
        T = self._kinematic.angle2Pos(q0, q1, q2, q3)
        return self.movL(T[0][3], T[1][3], z, speed_mm_s, phi_rad)

    def movZJc(self, z, speed_mm_s, phi_rad):
        q0, q1, q2, q3 = [self.sensor_q[i]*180.0/math.pi for i in range(4)]
        T = self._kinematic.angle2Pos(q0, q1, q2, q3)
        return self.movLJc(T[0][3], T[1][3], z, speed_mm_s, phi_rad)

    def homZ(self, speed_deg_s=30.0):
        return self.movA(0.0, 0.0, 0.0, 0.0, speed_deg_s)

    def hom(self, speed_deg_s=30.0):
        q1, q2, q3, q4 = -90.0, 90.0, -90.0, 90.0
        return self.movA(q1 * math.pi/180.0, q2 * math.pi/180.0, q3 * math.pi/180.0, q4 * math.pi/180.0, speed_deg_s)
