# Kinematics

For every revolute joint the implementation multiplies a fixed origin transform and an axis-angle rotation. The tool pose is

`T_base_tool = T_1(q1) T_2(q2) T_3(q3) T_4(q4) T_5(q5) T_6(q6) T_tool`.

Each homogeneous transform has rotation `R` and translation `p`: `T = [[R,p],[0,1]]`. For joint axis `z_i` and origin `p_i`, the geometric Jacobian column is `[z_i × (p_tool − p_i); z_i]`. Differential velocity is `x_dot = J(q) q_dot`.

IK minimizes six-dimensional position/orientation error. The update uses damped least squares:

`Δq = Jᵀ (J Jᵀ + λ² I)⁻¹ e`.

Every step is bounded and clamped to canonical limits. Converged candidates are verified by FK. Manipulability is the product of singular values; condition number and smallest singular value classify normal, warning, near-singular and singular states. Thresholds are diagnostics, not certified constraints.
