# 推導筆記（clean-room 紀錄，規格 2.1 第 4 點）

本文件保存實作中使用的數學推導。來源只有規格書與其第 14 節列出的公開文獻。

## 1. SE(2) 慣例

- 切空間座標 ξ = (v_x, v_y, ω)，平移在前。
- Exp(ξ) = (V·v, ω)，其中 V = [[A, −B], [B, A]]，A = sin ω / ω，B = (1 − cos ω) / ω；|ω| < 1e-5 時改用泰勒展開 A ≈ 1 − ω²/6、B ≈ ω/2 − ω³/24。
- Log 為其反函數：v = V⁻¹·t，V⁻¹ = [[A, B], [−B, A]] / (A² + B²)。
- 伴隨矩陣：由 T·ξ^·T⁻¹ 展開得到 Ad(T) = [[R, (t_y, −t_x)ᵀ], [0, 0, 1]]，滿足 Exp(Ad(T)ξ) = T·Exp(ξ)·T⁻¹（單元測試 se2_adjoint_identity）。
- 一律使用右擾動 T ← T·Exp(δ)。

## 2. 外參轉換

- 光達系增量：ΔT_L = T_BL⁻¹ · ΔT_B · T_BL。
- 擾動對應：T_BL⁻¹·ΔT_B·Exp(δ_B)·T_BL = ΔT_L·Exp(Ad(T_BL⁻¹)·δ_B)，所以 Σ_L = Ad(T_BL⁻¹)·Σ_B·Ad(T_BL⁻¹)ᵀ，反之亦然。
- 光達在里程計系的位姿 = T_body · T_BL。

## 3. Deskew（M1）

在等速假設下 T(t) = T_end·Exp(ξ·(t − t_end))，所以第 i 束（相對時間 τ_i ≤ 0）的點在掃描結束時刻本體系中的座標為 Exp(ξ·τ_i)·T_BL·p_i^L。

## 4. Range flow 約束（M3）

靜止點在光達系中的極座標為 (r, α)。光達以 (v_x, v_y, ω) 運動時，點在光達系中的速度為 ṗ = −v − ω × p，即

- ṗ = (−v_x + ω r sin α, −v_y − ω r cos α)
- 徑向：ṙ = ṗ·(cos α, sin α) = −v_x cos α − v_y sin α（ω 項相消）
- 切向：r α̇ = ṗ·(−sin α, cos α) = v_x sin α − v_y cos α − ω r

range image 沿點軌跡的全微分：ṙ = R_α·α̇ + R_t。代入後整理為

a·ξ = −R_t，a = (cos α + R_α sin α / r, sin α − R_α cos α / r, −R_α)

驗算：
- 正前方垂直牆（α = 0、R_α = 0）、純前進：a = (1, 0, 0)，R_t = −v_x ⇒ a·ξ = v_x ✓
- 純逆時針旋轉時 α̇ = −ω，點在影像中順時針移動 ✓

離散化（規格差異第 1 項）：以 warp 後的參考影像 R_w 為線性化點，未知數取增量 δ（單位 m 與 rad），殘差為 e = a·δ + (R_cur − R_w)。正規方程 (Σ w ψ a aᵀ + P)·δ = −(Σ w ψ a e + P·e_p)，其中 P 為先驗資訊矩陣，e_p = Log(prior⁻¹·est)，ψ 為 Cauchy IRLS 權重 1/(1 + (e/(c·s))²)。更新方式為 est ← est·Exp(δ)。

**相關文獻：** 上面的約束式 a·ξ = −R_t 與下列論文的 range flow 約束相同，由粗到細流程與 Cauchy IRLS 也屬同一類方法：

> M. Jaimez, J. G. Monroy, J. Gonzalez-Jimenez, "Planar Odometry from a Radial Laser Scanner. A Range Flow-based Approach," IEEE International Conference on Robotics and Automation (ICRA), 2016.

該論文的官方實作 `rf2o_laser_odometry` 採 GPLv3 授權；HyFLO 只引用論文的方法，不包含其程式碼。

## 5. Point-to-line Jacobian（M4）

p_w = T·s；在右擾動 Exp(δ) 下的一階近似：s + (δ_x, δ_y) + δ_θ·(−s_y, s_x)，再乘以 R。

∂p_w/∂δ = [R·e_x, R·e_y, R·(−s_y, s_x)]

- point-to-line：e = nᵀ(p_w − q)，J = nᵀ·∂p_w/∂δ
- point-to-point：兩列分別取 ∂p_w/∂δ 的 x 列與 y 列

Geman-McClure IRLS 權重：w = κ⁴/(κ² + e²)²，κ = τ/3。

## 6. 運動學約束 Jacobian（M4 8.6）

常曲率圓弧的條件為 Δy = Δx·tan(Δθ/2)。ΔT 右擾動時：Δx' ≈ Δx + cos Δθ·δ_x − sin Δθ·δ_y，Δy' ≈ Δy + sin Δθ·δ_x + cos Δθ·δ_y，Δθ' = Δθ + δ_θ。

e = Δy − Δx·tan(Δθ/2)

J = (sin Δθ − tan(Δθ/2) cos Δθ, cos Δθ + tan(Δθ/2) sin Δθ, −Δx / (2 cos²(Δθ/2)))

## 7. 退化方向（M5）

H̄ = S·H·S，S = diag(1, 1, 1/L)。由 δᵀHδ = zᵀH̄z 可得 z = S⁻¹δ = (δ_x, δ_y, L·δ_θ)。在 z 空間沿單位向量 v 放大：Σ_z' = Σ_z + (γ − 1)(vᵀΣ_z v)·v vᵀ，再換回 Σ' = S·Σ_z'·S。

正規化特徵值 = λ·σ_icp² / N_corr。一條平直的點對線約束對其法向最多貢獻 1/σ²，所以完全約束的方向約為 0.3–1，退化方向接近 0。

## 8. 位姿共變異數傳遞

T_k = T_{k−1}·ΔT_k，右擾動：T_{k−1}·Exp(δ₁)·ΔT·Exp(δ₂) = T_k·Exp(Ad(ΔT⁻¹)·δ₁ + δ₂)，所以

Σ_T,k = Ad(ΔT⁻¹)·Σ_T,k−1·Ad(ΔT⁻¹)ᵀ + Σ_Δ,k
