"""
M-MPC 多参考点非线性模型预测控制器求解器
对应论文 Section 3，公式 (19)~(38)

机器人运动学模型（差速驱动）：
  ẋ = v·cos(θ)
  ẏ = v·sin(θ)
  θ̇ = ω

控制输入约束（论文 Table 1）：
  v ∈ [0, 1.2] m/s
  ω ∈ [-1.2, 1.2] rad/s
"""
import numpy as np
import casadi as ca


class MMPCSolver:
    def __init__(self,
                 Np: int = 20,
                 Nc: int = 2,
                 T: float = 0.05,
                 Q: list = None,
                 R: list = None,
                 v_max: float = 1.2,
                 v_min: float = 0.0,
                 omega_max: float = 1.2,
                 omega_min: float = -1.2):
        """
        Np: 预测步数，对应论文 Np=20
        Nc: 控制步数，对应论文 Nc=2
        T:  采样时间(s)，对应论文 T=0.05s
        Q:  状态权重矩阵对角元素 [qx, qy, qtheta]
        R:  控制权重矩阵对角元素 [rv, romega]
        """
        self.Np = Np
        self.Nc = Nc
        self.T  = T

        # 权重矩阵，对应论文公式(28)(29)
        self.Q = np.diag(Q if Q else [10.0, 10.0, 1.0])
        self.R = np.diag(R if R else [0.1, 0.1])

        # 控制约束，对应论文公式(35)~(38)
        self.v_max     = v_max
        self.v_min     = v_min
        self.omega_max = omega_max
        self.omega_min = omega_min

        self._build_solver()

    def _robot_model(self, state, control):
        """
        差速机器人运动学模型（RK4 离散化）
        对应论文公式(19)~(21)
        state:   [x, y, theta]
        control: [v, omega]
        """
        x, y, theta = state[0], state[1], state[2]
        v, omega    = control[0], control[1]

        # RK4 积分，对应公式(22)
        def f(s):
            return ca.vertcat(
                v * ca.cos(s[2]),
                v * ca.sin(s[2]),
                omega
            )

        k1 = f(state)
        k2 = f(state + self.T / 2 * k1)
        k3 = f(state + self.T / 2 * k2)
        k4 = f(state + self.T * k3)

        return state + self.T / 6 * (k1 + 2*k2 + 2*k3 + k4)

    def _build_solver(self):
        """
        构建 CasADi NLP 优化问题
        对应论文公式(27)~(38) M-MPC 优化问题
        """
        Np, Nc, T = self.Np, self.Nc, self.T

        # 决策变量：Nc 步控制序列
        U = ca.MX.sym('U', 2, Nc)   # [v; omega] x Nc

        # 参数：当前状态 + Np 个参考点
        # P = [x0, y0, theta0, x_ref0, y_ref0, theta_ref0, ..., x_refNp, y_refNp, theta_refNp]
        P = ca.MX.sym('P', 3 + 3 * Np)

        x0 = P[:3]

        # 前向预测，对应论文公式(30)~(32)
        cost = 0.0
        state = x0

        for k in range(Np):
            # 控制输入：超出 Nc 步后保持最后一步
            u_idx = min(k, Nc - 1)
            u = U[:, u_idx]

            # 对应论文公式(33)：多参考点误差
            ref = P[3 + 3*k : 3 + 3*k + 3]
            error = state - ref

            # 航向角误差归一化到 [-pi, pi]
            # 对应论文公式(34)
            e_theta = error[2]
            e_theta = ca.atan2(ca.sin(e_theta), ca.cos(e_theta))
            error_norm = ca.vertcat(error[0], error[1], e_theta)

            # 状态代价，对应论文公式(28)
            cost += ca.mtimes([error_norm.T, self.Q, error_norm])

            # 控制代价，对应论文公式(29)
            cost += ca.mtimes([u.T, self.R, u])

            # 状态更新
            state = self._robot_model(state, u)

        # 终端代价（使用最后一个参考点）
        ref_final = P[3 + 3*(Np-1) : 3 + 3*Np]
        e_final = state - ref_final
        e_theta_f = ca.atan2(ca.sin(e_final[2]), ca.cos(e_final[2]))
        e_final_norm = ca.vertcat(e_final[0], e_final[1], e_theta_f)
        cost += ca.mtimes([e_final_norm.T, 10.0 * self.Q, e_final_norm])

        # 决策变量展平
        U_flat = ca.reshape(U, -1, 1)

        # 约束：控制输入上下界，对应论文公式(35)~(38)
        lbx = []
        ubx = []
        for _ in range(Nc):
            lbx += [self.v_min, self.omega_min]
            ubx += [self.v_max, self.omega_max]

        # NLP 问题
        nlp = {
            'x': U_flat,
            'f': cost,
            'p': P,
        }

        opts = {
            'ipopt.print_level': 0,
            'ipopt.max_iter': 100,
            'ipopt.tol': 1e-4,
            'print_time': 0,
        }

        self.solver = ca.nlpsol('mpc_solver', 'ipopt', nlp, opts)
        self.lbx = lbx
        self.ubx = ubx
        self.U_prev = np.zeros(2 * Nc)  # 热启动初值

    def solve(self, current_state: np.ndarray, ref_traj: np.ndarray):
        """
        求解 MPC 优化问题
        current_state: [x, y, theta]
        ref_traj:      (Np, 3) array，Np 个参考点 [x, y, theta]
        返回: (v, omega) 最优控制输入
        """
        assert ref_traj.shape == (self.Np, 3), \
            f"ref_traj shape must be ({self.Np}, 3), got {ref_traj.shape}"

        # 构建参数向量
        p = np.concatenate([current_state, ref_traj.flatten()])

        try:
            sol = self.solver(
                x0=self.U_prev,
                lbx=self.lbx,
                ubx=self.ubx,
                p=p,
            )
            U_opt = np.array(sol['x']).flatten()
            self.U_prev = U_opt  # 热启动

            v     = float(U_opt[0])
            omega = float(U_opt[1])
            return v, omega

        except Exception as e:
            import traceback
            print(f'[MPC] solver failed: {e}')
            traceback.print_exc()
            return 0.0, 0.0
