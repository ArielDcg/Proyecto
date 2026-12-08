import math

# =================================================================
# UTILIDADES MATRICIALES EN PYTHON PURO (Reemplazo de ulab / Eigen)
# =================================================================

def mat_mul(A, B):
    """Multiplicación de matrices 2D en Python nativo."""
    rows_A = len(A)
    cols_A = len(A[0])
    cols_B = len(B[0])
    C = [[0.0] * cols_B for _ in range(rows_A)]
    for i in range(rows_A):
        for k in range(cols_A):
            aik = A[i][k]
            if aik != 0.0:
                for j in range(cols_B):
                    C[i][j] += aik * B[k][j]
    return C

def mat_transpose(A):
    """Transpuesta de matriz 2D."""
    return [[A[r][c] for r in range(len(A))] for c in range(len(A[0]))]

def mat_inv(A):
    """
    Inversión matricial por eliminación Gauss-Jordan con pivoteo parcial.
    Funciona para matrices 2x2, 3x3, 4x4 de forma exacta y sin librerías externas.
    """
    n = len(A)
    # Crear matriz aumentada [A | I]
    M = [A[i][:] + [1.0 if i == j else 0.0 for j in range(n)] for i in range(n)]
    
    for i in range(n):
        # Pivoteo parcial
        max_row = i
        max_val = abs(M[i][i])
        for k in range(i + 1, n):
            if abs(M[k][i]) > max_val:
                max_val = abs(M[k][i])
                max_row = k
        if max_val < 1e-12:
            return None # Matriz singular (no invertible)
            
        if max_row != i:
            M[i], M[max_row] = M[max_row], M[i]

        pivot = M[i][i]
        for j in range(2 * n):
            M[i][j] /= pivot

        for k in range(n):
            if k != i:
                factor = M[k][i]
                if factor != 0.0:
                    for j in range(2 * n):
                        M[k][j] -= factor * M[i][j]
                        
    return [row[n:] for row in M]

def dls_solve(J, V, lambda_sq=0.01):
    """
    Resuelve q_dot = J^T * (J * J^T + lambda^2 * I)^-1 * V
    (Mínimos Cuadrados Amortiguados - DLS) directamente sin allocs innecesarios.
    J: Matriz m x n (ej. 3x4 o 4x4)
    V: Vector de velocidades cartesianas (longitud m)
    Retorna: q_dot (lista de longitud n)
    """
    m = len(J)
    n = len(J[0])
    
    # A = J * J^T + lambda^2 * I_m
    A = [[0.0] * m for _ in range(m)]
    for i in range(m):
        for j in range(m):
            s = 0.0
            for k in range(n):
                s += J[i][k] * J[j][k]
            A[i][j] = s
        A[i][i] += lambda_sq

    A_inv = mat_inv(A)
    if A_inv is None:
        return [0.0] * n

    # w = A_inv * V
    w = [0.0] * m
    for i in range(m):
        s = 0.0
        for j in range(m):
            s += A_inv[i][j] * V[j]
        w[i] = s

    # q_dot = J^T * w
    q_dot = [0.0] * n
    for k in range(n):
        s = 0.0
        for i in range(m):
            s += J[i][k] * w[i]
        q_dot[k] = s
        
    return q_dot


# =================================================================
# CLASE CINEMÁTICA 4-DOF
# =================================================================

class Kinematic:
    def __init__(self, l1, l2, l3, w1, w2, w3, l4, w4):
        self.l1 = float(l1)
        self.l2 = float(l2)
        self.l3 = float(l3)
        self.w1 = float(w1)
        self.w2 = float(w2)
        self.w3 = float(w3)
        self.l4 = float(l4)
        self.w4 = float(w4)

    # Cinemática Inversa 4-DOF con muñeca con ángulo fijo
    def pos2Angle_abs(self, x, y, z, theta4_in=0.0, elbowUp=True):
        W = self.w2 + self.w3 + self.w4
        r_xy_sq = (x * x) + (y * y)
        if r_xy_sq < (W * W):
            return False, 0.0, 0.0, 0.0
            
        raiz_w = math.sqrt(r_xy_sq - (W * W))
        t1 = math.atan2(y, x) + math.atan2(W, raiz_w)
        
        zRel = z - self.l1
        R = (x * math.cos(t1)) + (y * math.sin(t1)) - self.w1
        
        theta4_rad = math.radians(theta4_in)
        L_virt = math.sqrt((self.l3**2) + (self.l4**2) + (2.0 * self.l3 * self.l4 * math.cos(theta4_rad)))
        
        D = ((R**2) + (zRel**2) - (self.l2**2) - (L_virt**2)) / (2.0 * self.l2 * L_virt)
        if abs(D) > 1.0:
            return False, 0.0, 0.0, 0.0
            
        elbowSign = -1.0 if elbowUp else 1.0
        gamma = math.atan2(elbowSign * math.sqrt(1.0 - (D * D)), D)
        beta = math.atan2(self.l4 * math.sin(theta4_rad), self.l3 + self.l4 * math.cos(theta4_rad))
        
        t3 = gamma - beta
        t2 = math.atan2(zRel, R) - math.atan2(L_virt * math.sin(gamma), self.l2 + L_virt * math.cos(gamma))
        
        return True, math.degrees(t1), math.degrees(t2), math.degrees(t3)

    # Cinemática Inversa 4-DOF con muñeca con ángulo relativo al suelo
    def pos2Angle_relative(self, x, y, z, phi_val, elbowUp=True):
        W = self.w2 + self.w3 + self.w4
        r_xy_sq = (x * x) + (y * y)
        if r_xy_sq < (W * W):
            return False, 0.0, 0.0, 0.0, 0.0
            
        raiz_w = math.sqrt(r_xy_sq - (W * W))
        t1 = math.atan2(y, x) + math.atan2(W, raiz_w)

        zRel = z - self.l1
        R = (x * math.cos(t1)) + (y * math.sin(t1)) - self.w1
        phi_rad = math.radians(phi_val)
        
        Rj = R - self.l4 * math.cos(phi_rad)
        zj = zRel - self.l4 * math.sin(phi_rad)
        
        D = ((Rj**2) + (zj**2) - (self.l2**2) - (self.l3**2)) / (2.0 * self.l2 * self.l3)
        if abs(D) > 1.0:
            return False, 0.0, 0.0, 0.0, 0.0
            
        elbowSign = -1.0 if elbowUp else 1.0
        t3 = math.atan2(elbowSign * math.sqrt(1.0 - (D * D)), D)
        t2 = math.atan2(zj, Rj) - math.atan2(self.l3 * math.sin(t3), self.l2 + self.l3 * math.cos(t3))
        t4_rad = phi_rad - (t2 + t3)
        
        th4_deg = math.degrees(math.atan2(math.sin(t4_rad), math.cos(t4_rad)))
        return True, math.degrees(t1), math.degrees(t2), math.degrees(t3), th4_deg

    # Denavit-Hartenberg estandarizado
    def getDH(self, theta, alpha, d, a):
        ct = math.cos(theta)
        st = math.sin(theta)
        ca = math.cos(alpha)
        sa = math.sin(alpha)
        
        return [
            [ct,  -ca*st,   sa*st,  a*ct],
            [st,   ca*ct,  -sa*ct,  a*st],
            [0.0,  sa,      ca,     d   ],
            [0.0,  0.0,     0.0,    1.0 ]
        ]

    # Cinemática Directa (Multiplica las 4 matrices DH)
    def angle2Pos(self, theta1, theta2, theta3, theta4_val):
        t1, t2, t3, t4 = map(math.radians, (theta1, theta2, theta3, theta4_val))
        
        m1 = self.getDH(t1, math.pi/2.0, self.l1, self.w1)
        m2 = self.getDH(t2, 0.0, self.w2, self.l2)
        m3 = self.getDH(t3, 0.0, self.w3, self.l3)
        m4 = self.getDH(t4, 0.0, self.w4, self.l4)
        
        return mat_mul(mat_mul(mat_mul(m1, m2), m3), m4)

    # Jacobiano Analítico 3x4
    def Jacobian3x4(self, th1, th2, th3, th4):
        t1, t2, t3, t4 = map(math.radians, (th1, th2, th3, th4))
        
        s1, c1 = math.sin(t1), math.cos(t1)
        s2, c2 = math.sin(t2), math.cos(t2)
        s23, c23 = math.sin(t2 + t3), math.cos(t2 + t3)
        s234, c234 = math.sin(t2 + t3 + t4), math.cos(t2 + t3 + t4)
        
        W = self.w2 + self.w3 + self.w4
        R = self.l2 * c2 + self.l3 * c23 + self.l4 * c234
        
        X = (R + self.w1) * c1 - W * s1
        Y = (R + self.w1) * s1 + W * c1
        
        dR_dt2 = -self.l2 * s2 - self.l3 * s23 - self.l4 * s234
        dR_dt3 = -self.l3 * s23 - self.l4 * s234
        dR_dt4 = -self.l4 * s234
        
        return [
            [-Y,  dR_dt2 * c1,  dR_dt3 * c1,  dR_dt4 * c1],
            [ X,  dR_dt2 * s1,  dR_dt3 * s1,  dR_dt4 * s1],
            [0.0, self.l2 * c2 + self.l3 * c23 + self.l4 * c234,
                  self.l3 * c23 + self.l4 * c234,
                  self.l4 * c234]
        ]

    # Jacobiano Analítico 4x4
    def Jacobian4x4(self, th1, th2, th3, th4):
        J3 = self.Jacobian3x4(th1, th2, th3, th4)
        return [
            J3[0],
            J3[1],
            J3[2],
            [0.0, 1.0, 1.0, 1.0] # Fila 4: derivadas respecto a phi
        ]

    # Pseudoinversa DLS
    def pseudoInverse(self, M, lambda_sq=1e-4):
        m = len(M)
        n = len(M[0])
        M_T = mat_transpose(M)
        MMT = mat_mul(M, M_T)
        for i in range(m):
            MMT[i][i] += lambda_sq
        term_inv = mat_inv(MMT)
        if term_inv is None:
            return M_T
        return mat_mul(M_T, term_inv)
