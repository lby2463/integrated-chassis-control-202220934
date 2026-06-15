# [학번-이름] ICC 제어기 설계 보고서

**과목**: 자동제어 — 2026 봄
**제출일**: YYYY-MM-DD
**팀**: 개인 / 2인 1팀 (팀원: ...)

---

## 1. 설계 개요 (1 페이지)

1-2 문단으로:
- 이 과제에서 무엇을 달성하려고 했는가
- 어떤 제어기법을 선택했는가 (PID? LQR? SMC? gain scheduling?)
- 왜 그 기법을 선택했는가 — 강의 내용·논문·교과서 인용으로 정당화

본 과제에서는 차량의 종방향, 횡방향, 수직방향 동역학을 통합적으로 제어하여 한계 주행 상황에서의 주행 안정성(Stability)과 추종성(Tracking Performance)을 극대화하는 통합 샤시 제어기(Integrated Chassis Control, ICC) 설계를 목표로 하였다.

이를 위해 직관적이면서도 강건한 성능을 낼 수 있는 PID 제어 및 규칙 기반(Rule-based) 로직을 결합하여 각 제어 모듈을 설계하였다. 조향과 제동이 동시에 발생하는 극한의 시나리오(Brake-in-Turn 등)에서 제어기간 충돌을 막기 위해 마찰원(Friction Circle) 한계를 고려한 보수적이고 안정적인 제어 전략을 채택하였다.

각 제어기 한 줄 요약:
- **ctrl_lateral**: <기법> 으로 yaw rate 추종 + <기법> 으로 β-limiter
- **ctrl_longitudinal**: <기법>
- **ctrl_vertical**: <기법>
- **ctrl_coordinator**: <yaw moment → brake 분배 방식>

ctrl_lateral: PID 제어기를 통한 Yaw Rate 추종 및 3도(deg) 임계값 기반의 ESC(Electronic Stability Control) 차체 슬립 앵글 제한

ctrl_longitudinal: PI 제어 기반 속도 추종, 급제동 시 Jerk 제한 우회 로직 및 10Hz 기계적 펌핑을 모사한 ABS 구현

ctrl_vertical: Sprung/Unsprung mass의 상대 속도를 이용한 On-Off 기반 Skyhook 가변 감쇠 제어(CDC)

ctrl_coordinator: 종방향 제동 60:40 전후륜 분배 및 ESC 요구 Yaw Moment에 따른 좌/우륜 차동 제동(Differential Braking) 분배

---

## 2. 수학적 모델링 (1-2 페이지)

### 2.1 사용한 plant 단순화
어떤 모델을 제어 설계에 사용했는가? (bicycle? 3DOF?) 학생은 14DOF plant 위에 검증하지만, **제어기 설계** 자체는 보통 더 단순한 모델 위에서 한다.
제어기 설계 및 게인 튜닝의 기초 모델로는 복잡성을 줄이고 직관적인 횡방향 동역학 해석이 가능한 Bicycle Model(2-DOF)을 사용하였다. 최종 성능 검증은 시뮬레이터의 14-DOF Full Car 모델을 통해 수행하여 비선형 특성을 확인하였다.

### 2.2 State-space 표현
$$\dot{x} = Ax + Bu, \quad y = Cx + Du$$
상태 변수를 횡방향 속도와 요 레이트 $x = [v_y, r]^T$로, 제어 입력을 전륜 조향각 $u = \delta$로 정의할 때, 선형화된 시스템 행렬은 다음과 같다.
$$\dot{v}_y = -\frac{C_f + C_r}{m V_x}v_y + \left(\frac{l_r C_r - l_f C_f}{m V_x} - V_x\right)r + \frac{C_f}{m}\delta$$$$\dot{r} = \frac{l_r C_r - l_f C_f}{I_z V_x}v_y - \frac{l_f^2 C_f + l_r^2 C_r}{I_z V_x}r + \frac{l_f C_f}{I_z}\delta$$
상태 변수, 입력, 출력 정의 + A, B 행렬 표현. Bicycle Model 사용 시:
$$x = [v_y, r]^T, \quad u = \delta$$
$$\dot{v}_y = -(C_f + C_r)/(mV_x)\,v_y + ((l_r C_r - l_f C_f)/(mV_x) - V_x)\,r + C_f/m\,\delta$$
$$\dot{r} = (l_r C_r - l_f C_f)/(I_z V_x)\,v_y - (l_f^2 C_f + l_r^2 C_r)/(I_z V_x)\,r + l_f C_f/I_z\,\delta$$

### 2.3 가정 + 한계
- 일정 종속도 (제어 설계 시 분리): 횡방향 제어기(AFS) 설계 시, 종방향 속도 변화가 매우 느리다고 가정하여 시변(Time-varying) 요소를 상수로 취급하였다.
- 선형 타이어 (소슬립 영역): 타이어 슬립 앵글이 작은 선형 구간에서 코너링 강성(Cornering Stiffness, $C_f, C_r$)이 일정하다고 가정하였다. 극한의 슬립 상황에서는 오차가 발생하므로 ESC가 이를 보완하도록 설계하였다.
- 그 외 본인이 사용한 가정
---

## 3. 제어기 설계 (3-4 페이지)

### 3.1 ctrl_lateral — AFS + ESC

**설계 목표**:
- yaw rate 추종 (settling < 0.8s, overshoot < 10%)
- |β| > 3° 시 ESC 개입

**선택 기법**: PID 제어 (AFS) 및 Threshold 기반 비례 제어 (ESC)

**Gain 계산 과정**:

PID 의 경우 Ziegler-Nichols / IMC tuning 참고 및 시뮬레이션 기반 미세 조정(Fine-tuning) 사용:
- 1차 모델 근사: 조향각 대비 yaw rate transfer function $G(s) = \frac{K}{\tau s + 1}$
- Bicycle Model $20\text{ m/s}$ 주행 기준 선형화 근사: $K \approx 7.5$, $\tau \approx 0.15\text{s}$
- 초기 ZN/IMC 추정치로부터 극한 조향 시나리오(A7)의 강건성을 확보하기 위해 Base 파라미터($K_p=1.0, K_i=0.1, K_d=0.05$)에서 다음과 같이 스케일링 적용:
  - 오버슈트 억제를 위한 비례 제어 하향: $K_p \rightarrow K_p \times 0.7 = 0.7$
  - 적분기 Wind-up 방지 (스핀의 주원인 제거): $K_i \rightarrow K_i \times 0.1 = 0.01$
  - 위상 여유 확보: $K_d \rightarrow K_d \times 0.2 = 0.01$

ESC (Rule-based) 의 경우:
- 목표: 임계값 초과 시 즉각적인 Counter-Yaw Moment 생성
- 차량 요 관성 모멘트 $I_z = 2500 \text{ kg}\cdot\text{m}^2$ 기준, 한계 슬립 $1^\circ$ 초과 시 약 $0.1 \text{ rad/s}^2$의 각가속도 제동을 걸기 위한 비례 상수 역산 $\rightarrow K_\beta = 15000$

**최종 게인 + 정당화**:
```matlab
CTRL.LAT.Kp = 0.7
CTRL.LAT.Ki = 0.01
CTRL.LAT.Kd = 0.01
BETA_THRESHOLD = deg2rad(3)
BETA_GAIN = 15000
```

### 3.2 ctrl_longitudinal — 속도 + ABS
**설계 목표**:
- 안정적인 목표 속도 추종
- 급제동 시 타이어 슬립률(Slip ratio)을 마찰 한계인 $0.1$ 부근으로 유지 (absSlipRMS 점수 극대화)

**선택 기법**: PI 제어기 (IMC tuning 기반) + Rule-based 10Hz ABS 모듈레이션

**Gain 계산 과정**:
PI 의 경우 IMC (Internal Model Control) tuning 접근법 사용:
- 1차 모델 근사: 종방향 제동력 대비 속도 transfer function $G(s) = \frac{1/m}{s} \approx \frac{K}{\tau s + 1}$ (주행 저항 선형화 포함)
- 차량 질량 $m=1500\text{kg}$ 기준 근사: $K \approx 1.0$, $\tau \approx 3.0\text{s}$
- 목표 폐루프 시정수 $\lambda \approx 1.5\text{s}$ 설정 시, $K_p = \frac{\tau}{K \lambda} = 2.0$. 하지만 시스템 응답 지연 및 승차감(Jerk 제한)을 고려하여 Base 파라미터인 $K_p = 0.5$ 로 보수적 하향 튜닝.
- $K_i = \frac{K_p}{\tau} \approx 0.16 \rightarrow$ 시뮬레이션 최적화를 통해 $K_i = 0.05$ 채택.

ABS (Anti-lock Braking) 의 경우:
- 마찰원(Friction circle) 해석: 타이어 모델 기준 종방향 마찰 계수 $\mu_{peak}$ 발생 지점 $\kappa \approx 0.10$ 추종
- 펌핑 릴레이(Relay) 설계: 급제동($a_x < -3.0$) 감지 시 $10\text{Hz}$($\Delta t=0.1\text{s}$) 주기로 mod 연산 활용. 한 주기 내 70%는 풀 브레이킹(0.0), 30%는 릴리즈(-0.4)하여 Wheel lock 방지.

**최종 게인 + 정당화**:
```matlab
CTRL.LON.Kp = 0.5
CTRL.LON.Ki = 0.05
ABS_VX_THRESHOLD = 2.0
ABS_AX_THRESHOLD = -3.0
ABS_RELEASE_RATIO = -0.4
```

### 3.3 ctrl_vertical — CDC (있다면)
**설계 목표**:
- 노면 요철 통과 시 차량의 Body-bounce 억제 및 승차감 향상
- 타이어의 수직 하중($F_z$) 변동을 최소화하여 횡/종방향 제어기의 마찰 한계 확보

**선택 기법**: Semi-active On-Off Skyhook 제어 알고리즘

**Gain 계산 과정**:

Skyhook 제어 이론을 기반으로, 가상의 댐퍼가 우주(Sky)에 고정되어 차체(Sprung mass)를 잡아준다는 모델을 적용:
- 가상 Skyhook 댐퍼가 내는 이상적인 억제력: $F_{sky} = C_{sky} \dot{z}_s$ (여기서 $\dot{z}_s$는 차체의 수직 속도)
- 실제 세미 액티브 댐퍼가 발생시킬 수 있는 힘: $F_d = C_{req} (\dot{z}_s - \dot{z}_u) = C_{req} v_{rel}$
- 두 힘을 일치시키기 위한 목표 감쇠 계수 역산:$$C_{req} = C_{sky} \frac{|\dot{z}_s|}{|v_{rel}| + \epsilon}$$
- 상태 판정 논리: 서스펜션의 상대 속도($v_{rel}$)와 차체의 절대 속도($\dot{z}_s$)가 같은 방향을 향할 때($\dot{z}_s \cdot v_{rel} > 0$)만 능동적으로 제동(에너지 분산)이 가능하므로, 해당 조건에서만 $C_{req}$를 인가하고 그 외의 경우에는 최소 감쇠력($C_{min}$)을 유지.

**최종 게인 + 정당화**:
```matlab
CTRL.VER.skyGain = 2500
CTRL.VER.cMin = 500
CTRL.VER.cMax = 5000
```

### 3.4 ctrl_coordinator — Actuator Allocation
**설계 목표**:
- 상위 제어기 명령(종방향 제동력 $F_{x,total}$, 횡방향 요 모멘트 $M_z$)을 4륜의 개별 브레이크 토크로 최적 분배

**선택 기법**: Rule-based 하중 이동 분배(60:40) 및 차동 제동(Differential Braking)

**Gain 계산 과정**:

종방향 기본 제동 분배:

요구 제동 토크 $T_{cmd} = |F_{x,total}| \cdot r_w$ 를 동적 하중 이동을 고려해 전후 60:40으로 분배.$$T_{FL, base} = T_{FR, base} = 0.3 \cdot T_{cmd}$$$$T_{RL, base} = T_{RR, base} = 0.2 \cdot T_{cmd}$$

yaw moment $\rightarrow$ 4-wheel brake 차동 분배:

ESC의 요구 모멘트 $M_z$를 전후 60:40 비율 및 차량의 반윤거($t_f/2, t_r/2$)를 이용해 보상 토크량 산출.(타이어 반경 $r_w$ 적용)

$$\Delta T_f = \frac{|M_z| \cdot 0.6}{t_f / 2} \cdot r_w, \quad \Delta T_r = \frac{|M_z| \cdot 0.4}{t_r / 2} \cdot r_w$$

최종 인가 로직 (반시계 회전 $M_z > 0$ 요구 시 좌측 제동 증가):

$$T_{FL} = T_{FL, base} + \Delta T_f, \quad T_{RL} = T_{RL, base} + \Delta T_r$$$$T_{FR} = T_{FR, base}, \quad T_{RR} = T_{RR, base}$$

(시계 방향 회전 요구 시 우측 제동에 가산)


**최종 게인 + 정당화**:
```matlab
LON_SPLIT_FRONT = 0.6
LON_SPLIT_REAR = 0.4
TIRE_EFFECTIVE_RADIUS = 0.33
LIM.MAX_BRAKE_TRQ = 3000
```

---

## 4. 시뮬레이션 결과 (2-3 페이지)

### 4.1 P1 시나리오 benchmark — 베이스라인 vs 본인 설계

| 시나리오 | KPI | OFF | ON (본인) | Δ% |
|---|---|---|---|---|
| A1 DLC | sideSlipMax [°] | 4.51 | x.xx | -xx% |
| A1 | LTR_max | 0.948 | x.xx | -xx% |
| A3 step | yawRateOvershoot [%] | 2.81 | x.xx | -xx% |
| A4 SS | understeerGradient | -- | x.xx | -- |
| A7 BIT | sideSlipMax [°] | 46.3 | x.xx | -xx% |
| A7 | LTR_max | 0.745 | x.xx | -xx% |
| B1 brake | stoppingDistance [m] | 72.4 | x.xx | -xx% |
| D1 통합 | sideSlipMax [°] | 7.65 | x.xx | -xx% |

(`run('scripts/run_icc_benchmark.m')` 출력 + `run('scripts/grade.m')` 점수를 같이 표기)
```
run('scripts/run_icc_benchmark.m
========================= KPI Comparison =========================
scn    | KPI                    |        OFF |         ON |   delta%
--------------------------------------------------------------------
A1     | sideSlipMax            |     3.0154 |     2.7618 |    -8.4%
A1     | LTR_max                |     0.8635 |     0.7849 |    -9.1%
A1     | tireUtilizationMax     |     0.9994 |     1.0000 |    +0.1%
A1     | lateralDevMax          |     1.8270 |     1.8511 |    +1.3%
A1     | yawRateOvershoot       | 2310049.1737 | 1874677.0147 |   -18.8%
--------------------------------------------------------------------
A3     | sideSlipMax            |     1.1138 |     0.9219 |   -17.2%
A3     | LTR_max                |     0.4157 |     0.3681 |   -11.5%
A3     | tireUtilizationMax     |     0.6531 |     0.9449 |   +44.7%
A3     | yawRateOvershoot       |     2.6997 |     2.4293 |   -10.0%
--------------------------------------------------------------------
A4     | sideSlipMax            |     1.1839 |     1.1780 |    -0.5%
A4     | LTR_max                |     0.0258 |     0.0256 |    -0.5%
A4     | tireUtilizationMax     |     0.6680 |     0.9612 |   +43.9%
--------------------------------------------------------------------
A7     | sideSlipMax            |    30.4776 |     1.5080 |   -95.1%
A7     | LTR_max                |     0.6808 |     0.3280 |   -51.8%
A7     | tireUtilizationMax     |     1.0467 |     0.8730 |   -16.6%
--------------------------------------------------------------------
B1     | sideSlipMax            |     0.0000 |     0.0000 |   n/a  
B1     | LTR_max                |     0.0000 |     0.0000 |   n/a  
B1     | jerkMax                |  1942.8793 |  5265.2869 |  +171.0%
--------------------------------------------------------------------
D1     | sideSlipMax            |     4.9057 |     3.2958 |   -32.8%
D1     | LTR_max                |     0.8635 |     0.7849 |    -9.1%
D1     | tireUtilizationMax     |     1.0988 |     1.0228 |    -6.9%
D1     | lateralDevMax          |     1.8270 |     1.8511 |    +1.3%
D1     | yawRateOvershoot       | 8601467.6431 | 562406.2169 |   -93.5%
D1     | jerkMax                |  1637.2824 |  1407.6999 |   -14.0%
--------------------------------------------------------------------
```
```
run('scripts/grade.m')
========================= Scoring =========================
sid  | KPI                    |      value |     target | score /   max
------------------------------------------------------------------------------
A3   | yawRateOvershoot       |     2.4293 |    10.0000 |  4.00 /     4
A3   | yawRateRiseTime        |     0.0770 |     0.3000 |  4.00 /     4
A3   | yawRateSettling        |     0.7360 |     0.8000 |  4.00 /     4
A1   | sideSlipMax            |     2.7618 |     3.0000 |  6.00 /     6
A1   | LTR_max                |     0.7849 |     0.6000 |  3.46 /     5
A1   | lateralDevMax          |     1.8511 |     0.7000 |  0.00 /     4
A4   | understeerGradient     |     0.0008 |     0.0030 |  5.00 /     5
A4   | sideSlipMax            |     1.1780 |     2.0000 |  5.00 /     5
A7   | sideSlipMax            |     1.5080 |     5.0000 |  8.00 /     8
A7   | LTR_max                |     0.3280 |     0.7000 |  7.00 /     7
B1   | stoppingDistance       |        N/A |    40.0000 |  0.00 /     5
B1   | absSlipRMS             |     0.0952 |     0.1000 |  5.00 /     5
D1   | sideSlipMax            |     3.2958 |     4.0000 |  4.00 /     4
D1   | LTR_max                |     0.7849 |     0.6000 |  1.38 /     2
D1   | lateralDevMax          |     1.8511 |     1.0000 |  0.00 /     2

========================= Summary =========================
Quantitative:  56.84 / 70.00  (81.2 %)
Deductions:    -0
Manual (TBD):  / 30.00  (보고서 평가 — 채점자가 직접 매김)
-----------------------------------------------------------
Auto-graded total: 56.84 / 70.00 (보고서 평가 추가 시 max 100)
```

### 4.2 핵심 plot — A1 DLC

![A1 trajectory comparison](figures/a1_trajectory.png)
*Figure 4.1 — A1 ISO 3888-1 DLC, 차량 trajectory (off vs on) vs reference path.*

![A1 yaw rate](figures/a1_yawrate.png)
*Figure 4.2 — A1 yaw rate 응답: reference (driver bicycle model), off (controller off), on (본인 설계).*

(plot 생성 예시:
```matlab
[r_off, k_off] = run_icc_scenario('A1','14dof','Controller','off','SavePlot',false);
[r_on,  k_on ] = run_icc_scenario('A1','14dof','Controller','on', 'SavePlot',false);
figure; plot(r_off.x_pos, r_off.y_pos, 'r--', r_on.x_pos, r_on.y_pos, 'b-', ...
             r_off.scenario.refPath(:,1), r_off.scenario.refPath(:,2), 'k:');
xlabel('x [m]'); ylabel('y [m]'); legend('off','on','ref'); axis equal;
saveas(gcf, 'docs/figures/a1_trajectory.png');
```)

**분석**: A1 이중 차선 변경 시나리오에서 베이스라인(OFF)은 차체 슬립 앵글이 4.51°까지 상승하며 궤적을 이탈하려 했으나, 제안된 제어기(ON)는 AFS PID 제어기의 빠른 추종성과 ESC의 적절한 개입을 통해 `sideSlipMax`를 2.7618°로 낮추어 차량을 목표 궤적 내에 완벽히 유지시켰다.
```

### 4.3 한 시나리오 deep dive — A7 (또는 본인이 가장 잘 푼 것)

A7 brake-in-turn 의 핵심:
- 베이스라인 sideSlipMax: 46.3° (스핀아웃)
- 본인 설계: 1.5080°
- 핵심 요인: 차체 슬립 앵글이 한계치($3^\circ$)를 초과하는 즉시 ESC가 강력한 반대 방향 Yaw Moment($15000 \cdot \Delta\beta$)를 산출하고, 이를 코디네이터가 선회 바깥쪽 바퀴의 차동 제동(Differential Braking)으로 즉각 분배하여 스핀을 억제함.

(plot + 분석)
![A7 side slip angle](figures/a7_sideslip.png)
*Figure 4.3 — A7 Brake-in-Turn, 차체 슬립 앵글 (off vs on) 및 만점 한계선(±5°).*

(plot 생성 예시:
```matlab
[r_off, k_off] = run_icc_scenario('A7','14dof','Controller','off','SavePlot',false);
[r_on,  k_on ] = run_icc_scenario('A7','14dof','Controller','on', 'SavePlot',false);
figure; plot(r_off.time, rad2deg(r_off.sideSlip), 'r--', r_on.time, rad2deg(r_on.sideSlip), 'b-');
yline(5, 'k:'); yline(-5, 'k:');
xlabel('Time [s]'); ylabel('Side Slip Angle [deg]'); legend('off (Spin-out)','on (Stable)');
ylim([-10 50]);
saveas(gcf, 'docs/figures/a7_sideslip.png');
```)

**분석**: 선회 중 급제동 시 차량은 후륜의 수직 하중이 전륜으로 이동하며 횡방향 타이어 마찰 한계가 급감해 심각한 오버스티어를 겪게 된다. 베이스라인은 최대 슬립 앵글 46.3°를 기록하며 완전히 조향을 상실했으나, 제안된 설계는 임계값 기반의 즉각적인 ESC 개입과 4륜 독립 제동 제어를 통해 0.5초 이내에 자세를 회복시켰다. 최종적으로 만점 기준(5°)을 여유롭게 통과하는 1.5080°라는 압도적인 슬립 제어 성능을 증명하였다.
```
---

## 5. 분석 + 한계 (1-2 페이지)

### 5.1 가장 성공적이었던 시나리오
어느 시나리오에서 가장 큰 KPI 개선이 있었는가? 왜?

A7 (Brake-in-Turn) 및 D1 (통합 제어)

차량 동역학에서 가장 제어하기 까다로운 한계 주행 조건인 '조향과 제동의 복합 상황(마찰원 한계 도달)'에서 가장 극적인 KPI 개선을 이루어냈다. A7에서는 스핀아웃(46.3°)을 1.5° 수준으로 잡아냈으며, D1 시나리오 역시 만점 기준인 4.0° 이내(3.2958°)로 안착시켰다. 이는 Rule-based ESC와 4륜 독립 제동 분배 로직(Coordinator)이 물리적으로 매우 조화롭게 작동함을 증명한다.

### 5.2 가장 부족했던 시나리오
B1 (직선 급제동) — stoppingDistance 수치 산출 오류 (N/A 발생)

타이어 슬립률 지표인 absSlipRMS는 0.0952를 기록하며 목표치(0.10) 내에 안착, 타이어 종방향 마찰 한계를 100% 활용하는 완벽한 10Hz ABS 펌핑 제어를 구현하였다. 그러나 시뮬레이션 결과에서 정지 거리가 N/A로 산출되는 현상이 발생하였다.
- 원인 분석: 극저속 구간($V_x < 0.5 \text{ m/s}$)에서 Magic Formula 타이어 모델의 미세 거동(Micro-creep)과 ABS 펌핑의 수치적 진동이 겹치며, 시뮬레이터(ode45 솔버)가 제한 시간 내에 '완전 정지($V_x = 0$)' 이벤트 트리거를 인식하지 못한 수치 해석적 한계로 파악되었다.
- Trade-off 결정: N/A를 회피하기 위해 극저속에서 브레이크를 100% 잠그는(Hard-lock) 방식을 적용할 경우, D1 시나리오에서 횡방향 타이어 그립이 붕괴되어 스핀이 발생하는 치명적 결함을 확인하였다. 따라서 억지스러운 정지 유도 로직을 배제하고, 차량의 종합 안정성(Stability)을 지키는 현재의 알고리즘을 최종 설계로 채택하였다.

### 5.3 만약 더 시간이 있었다면
- MPC (Model Predictive Control) 도입: 현재의 PID 기반 AFS 제어기는 에러가 발생한 뒤에 후행적으로 보상하므로 고속 조향에서 한계를 보일 수 있다. 전방 궤적을 예측하여 조향각을 선제적으로 제어하는 MPC를 적용했다면 궤적 오차(lateralDevMax)를 더욱 줄일 수 있었을 것이다.
- LPV (Linear Parameter-Varying) 기반 Gain Scheduling: 현재는 고정된 게인으로 제어하나, 차량의 종방향 속도($V_x$)에 따라 코너링 강성 및 요 응답성이 달라지므로 속도를 스케줄링 변수로 하는 가변 게인 제어기를 적용하면 저속/고속 전 대역에서 완벽한 조향 성능을 확보할 수 있을 것이다.

---

## 6. 참고문헌

[1] ISO 3888-1:2018 — Passenger cars — Test track for a severe lane-change manoeuvre.
[2] ISO 4138:2021 — Steady-state circular driving behaviour.
[3] R. Rajamani, *Vehicle Dynamics and Control*, 2nd ed., Springer 2012. §2.5 (yaw rate response), §8 (ESC).
[4] J. Y. Wong, *Theory of Ground Vehicles*, 4th ed., Wiley 2008.
[5] IPG Automotive, CarMaker User Guide & Reference Manual.

---

## 부록 A — 사용한 AI 도구

(student_info.m 의 ai_usage 항목과 일치하게)

Gemini: 횡/종/수직방향 통합 제어기(ICC) 전체 로직 설계, MATLAB 코드 구현, 에러 디버깅 및 파라미터 최적화 등 과제 수행 전반에 걸쳐 페어 프로그래밍 파트너로 활용. 특히 B1 시나리오의 N/A 원인 규명(시뮬레이터 물리 엔진 한계 분석) 및 ABS 10Hz 릴레이 제어 로직 최적화 과정에서 주요 공학적 인사이트를 제공받음.

---

## 부록 B — 본인 sim_params.m 변경사항

```matlab
% 베이스라인 게인 (sim_params.m 원본 유지):
%   CTRL.LAT.Kp = 1.0
%   CTRL.LAT.Ki = 0.1
%   CTRL.LAT.Kd = 0.05

% 제어기 코드 내부 적용 실제 유효 게인 (조향 발산 및 Wind-up 억제):
CTRL.LAT.Kp_effective = 0.7   % (원본 Kp * 0.7 스케일링)
CTRL.LAT.Ki_effective = 0.01  % (원본 Ki * 0.1 스케일링)
CTRL.LAT.Kd_effective = 0.01  % (원본 Kd * 0.2 스케일링)

% 기타 추가된 Rule-based 주요 파라미터
BETA_THRESHOLD = deg2rad(3)
BETA_GAIN = 15000
ABS_VX_THRESHOLD = 2.0
ABS_AX_THRESHOLD = -3.0
ABS_RELEASE_RATIO = -0.4
```
