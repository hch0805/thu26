import numpy as np
import mujoco
import mujoco.viewer
from src.robot import UR5e
from spatialmath import SE3
import cvxpy as cp


def compute_cbf_z_constraint(q, dq, robot, k0=1.0, k1=1.0):
    """
    CBF约束：末端高度 z >= 0
    """
    T = robot.fkine(q)
    p = T.t
    J6 = robot.jacob0(q)
    J = J6[0:3, :]

    z = p[2]
    h = z
    h_dot = J[2, :].dot(dq)  # z方向速度

    # 动力学
    M = robot.inertia(q)
    C = robot.coriolis(q, dq)
    G = robot.gravload(q)

    Jdot = np.zeros_like(J)  # 简化处理
    Minv = np.linalg.inv(M)

    a = J[2, :] @ Minv  # 1 x n
    Lf2h = J[2, :] @ Minv @ (-C @ dq - G)  # scalar
    A = a.reshape((1, -1))
    b = -(Lf2h + k1 * h_dot + k0 * h)

    return A, b, h, h_dot


def compute_cbf_constraint(q, dq, p_obs, r_safe, robot, k0=1.0, k1=1.0, dt_jac=1e-4):
    T = robot.fkine(q)
    p = T.t
    J6 = robot.jacob0(q)
    J = J6[0:3, :]
    r = p - p_obs

    h = float(r.dot(r) - r_safe**2)
    pdot = J.dot(dq)
    h_dot = 2.0 * r.dot(pdot)

    q_forward = q + dq * dt_jac / 2
    q_backward = q - dq * dt_jac / 2
    J_forward = robot.jacob0(q_forward)[0:3, :]
    J_backward = robot.jacob0(q_backward)[0:3, :]
    Jdot = (J_forward - J_backward) / dt_jac

    M = robot.inertia(q)
    C = robot.coriolis(q, dq)
    G = robot.gravload(q)

    Minv = np.linalg.inv(M)
    a = 2.0 * (r.T @ J @ Minv)  # 1 x n

    partA = 2.0 * (dq.T @ J.T @ J @ dq)
    partB = 2.0 * r.T @ J @ (Minv @ (-C @ dq - G))
    partC = 2.0 * r.T @ (Jdot @ dq)
    Lf2h = float(partA + partB + partC)

    A = a.reshape((1, -1))
    b = -(Lf2h + k1 * h_dot + k0 * h)

    return A, b, h, h_dot


def computed_torque_cbf(robot, q, dq, q_goal, p_obs, r_safe, dt,
                        Kp=None, Kd=None, k0=1.0, k1=1.0):
    n = len(q)
    if Kp is None:
        Kp = np.ones(n) * 100.0
    if Kd is None:
        Kd = np.ones(n) * 20.0

    # --- reference CTC torque ---
    q_des = q_goal
    qd_des = np.zeros(n)
    qdd_des = np.zeros(n)
    err = q_des - q
    derr = qd_des - dq
    v = qdd_des + Kp * err + Kd * derr
    M = robot.inertia(q)
    C = robot.coriolis(q, dq)
    G = robot.gravload(q)
    tau_ref = M @ v + C @ dq + G

    # --- compute CBF constraint for obstacle ---
    A_obs, b_obs, h_obs, h_dot_obs = compute_cbf_constraint(q, dq, p_obs, r_safe, robot, k0, k1)

    # --- compute CBF constraint for z >= 0 ---
    # A_z, b_z, h_z, h_dot_z = compute_cbf_z_constraint(q, dq, robot, k0, k1)

    # --- QP to minimally modify tau_ref ---
    tau = cp.Variable(n)
    objective = cp.Minimize(cp.sum_squares(tau - tau_ref))
    # constraints = [A_obs @ tau >= b_obs, A_z @ tau >= b_z]
    constraints = [A_obs @ tau >= b_obs]
    prob = cp.Problem(objective, constraints)
    prob.solve(solver=cp.OSQP)

    # return tau_ref, h_obs, h_dot_obs  # fallback
    if tau.value is None:
        return tau_ref, h_obs, h_dot_obs  # fallback
    else:
        return tau.value, h_obs, h_dot_obs


def run_cbf_ctc():
    ur5 = UR5e()

    q0 = np.zeros(6)
    ee_goal_pos = np.array([0.5, 0.3, 0.62])
    T_goal = SE3(ee_goal_pos)
    q_goal = ur5.ikine(T_goal)

    p_obs = np.array([0.5, 0.3, 0.7])
    r_safe = 0.12

    model = mujoco.MjModel.from_xml_path("../assets/universal_robots_ur5e/scene.xml")
    data = mujoco.MjData(model)

    for i in range(6):
        data.qpos[i] = q0[i]
    mujoco.mj_forward(model, data)
    model.opt.timestep = 0.002
    viewer = mujoco.viewer.launch_passive(model, data)
    # 设置相机位置和朝向
    viewer.cam.lookat[:] = np.array([0.35, 0, 0.3])  # 观察点
    viewer.cam.distance = 2  # 相机到 lookat 点的距离
    viewer.cam.elevation = -30  # 上下旋转角度
    viewer.cam.azimuth = 75  # 左右旋转角度
    dt = 0.02
    while viewer.is_running():
        q = data.qpos[:6].copy()
        dq = data.qvel[:6].copy()

        tau, h_val, h_dot_val = computed_torque_cbf(ur5.robot, q, dq, q_goal, p_obs, r_safe, dt)
        print(f"tau: {tau}, h: {h_val:.4f}, h_dot: {h_dot_val:.4f}")
        data.ctrl[:6] = tau

        mujoco.mj_step(model, data)
        viewer.sync()


if __name__ == "__main__":
    run_cbf_ctc()
