# Maknae Whole-Body Control (MuJoCo Sim + Real-Robot Architecture + RL Env)

Maknae(차동구동 베이스 + SO-101 5자유도 팔)의 **전신 제어(Whole-Body Control, WBC)** 패키지입니다.  
실제 하드웨어 인터페이스(`/cmd_vel` 속도 루프 + Feetech STS3215 위치 서보)와 동일한 추상화 계층(`RobotBackend`) 위에 설계되어 MuJoCo 시뮬레이션, RL 학습, 실기 sim2real 배포까지 제어 코어를 그대로 공유합니다.

## 아키텍처

```text
software/whole_body_control/
├── config/maknae_wbc.yaml          # 실기 치수·모터 한계(JGB37-520, STS3215)·QP 가중치 단일 정본
├── assets/cabinet_drawer/model.xml # mujoco-audit 통과 고마찰 서랍장 MJCF 에셋
├── src/maknae_wbc/
│   ├── interfaces/                 # WholeBodyState, WholeBodyCommand, RobotBackend, Ros2HardwareBackend
│   ├── model/                      # WholeBodyKinematics (비홀로노믹 6x7 야코비안, 중력/외력 추정)
│   ├── controllers/
│   │   ├── wbc_qp.py               # 50 Hz OSQP 전신 속도 제어기 (태스크 프레임 컴플라이언스 + 토크 완화 어드미턴스)
│   │   └── decoupled_baseline.py   # 기존 방식(베이스 정지 → 팔 단독 IK) 공정 비교 베이스라인
│   ├── tasks/drawer_opening.py     # 서랍 열기 FSM (PRE_GRASP -> INSERT -> CLOSE -> PULL -> RELEASE -> RETRACT)
│   ├── sim/                        # as-built mobile_robot.xml 업그레이드 MjSpec 빌더 & MuJoCo 백엔드 (서랍 + 미니 냉장고)
│   ├── envs/
│   │   ├── drawer_env.py           # 서랍 열기 RL용 Gymnasium 환경
│   │   └── fridge_env.py           # 미니 냉장고(472×492×450 mm) 비대칭 Actor-Critic RL 환경 + 4단계 자석 패킹 커리큘럼
│   └── rl/ppo.py                   # PyTorch 비대칭 PPO + RPi5 배포용 순수 NumPy Actor(.npz) 익스포터
├── scripts/
│   ├── run_drawer_benchmark.py     # 서랍 분리 제어 vs 전신 제어 정량 비교 및 MP4 녹화
│   ├── train_fridge_ppo.py         # 벡터화 MuJoCo + GPU Asymmetric PPO 학습기 (TensorBoard/W&B/MP4)
│   └── eval_fridge_policy.py       # 학습된 .pt / RPi5 .npz 정책 평가 및 영상 녹화
├── seraph/                         # KHU Seraph (Aurora) Slurm 원클릭 업로드·학습·다운로드 스크립트
├── studio/                         # MuJoCo Studio 실시간 3D 뷰어/튜닝 플러그인
└── tests/                          # 야코비안 유한차분·QP 제약·RL 환경·NumPy 정합·물리 통합 테스트
```

## 핵심 설계 포인트

1. **기존 조립 모델(`hardware/mobile_base/models/sim/mobile_robot.xml`) 재사용 및 물리 보강** (`sim/robot_spec.py`)
   - 원본 STL 메시를 중복 복사하지 않고 `MjSpec`으로 읽어 시뮬레이션용 물리를 보강합니다.
   - 캐스터를 1.2 mm 올려 스프링 구동 바퀴가 차체 무게의 ~84%(80.6 N)를 받도록 보정했습니다.
   - SO-101 고정/가동 집게 충돌체를 실제 STL 단면에 맞춘 다중 박스로 교체해 `DetachableJoint` 없이 순수 강체 접촉으로 손잡이를 파지합니다.
   - 구동기는 실기 기준(바퀴 속도 제어 `±0.76 m/s`, `±3.5 N·m`, 팔 STS3215 `±1.8 N·m`)으로 설정했습니다.
2. **비홀로노믹 7-DOF 전신 QP 제어** (`controllers/wbc_qp.py`)
   - 차동구동 구속 $(\dot{x}, \dot{y}, \dot{\theta}) = (\cos\theta\, v, \sin\theta\, v, \omega)$을 반영한 정확한 $J_{\text{wb}} \in \mathbb{R}^{6 \times 7}$ 야코비안을 사용합니다.
   - 무거운 서랍을 당길 때(`HEAVY_PULL`):
     - 어깨-팔꿈치-손목-손잡이를 일직선 인장 자세(`arm_pull_brace_q`)로 정렬해 굽힘 모멘트 팔을 최소화합니다.
     - 레일 수직·횡방향·피치 강성을 낮추고 관절 토크 완화 어드미턴스($\dot{q}_{\text{unload}} = -k_\tau(\tau - \tau_g)$)를 적용해 레일 끼임(internal wrench)을 제거하고 당기는 힘을 베이스 바퀴로 넘깁니다.
     - 바퀴 속도 폴리토프 $|v \pm \frac{L}{2}\omega| \le v_{\text{wheel,max}}$, 관절 위치 배리어(CBF), 가속도 한계를 하드 제약으로 보장합니다.
3. **RL 및 Sim2Real 확장 경로** (`envs/drawer_env.py`, `interfaces/ros2_backend.py`)
   - `MaknaeDrawerEnv(action_mode="wbc_residual")`는 정책의 6-D 태스크 공간 residual 액션을 `WholeBodyQPController`에 통과시켜 탐색 중에도 안전 제약과 비홀로노믹 기구학을 유지합니다.

## 실행 방법

```bash
# 1. 단위·통합 테스트
~/.venvs/mujoco-studio/bin/pytest -v software/whole_body_control/tests

# 2. 서랍 분리 제어 vs 전신 제어 벤치마크 (+ MP4 녹화)
~/.venvs/mujoco-studio/bin/python software/whole_body_control/scripts/run_drawer_benchmark.py --friction 16.0
~/.venvs/mujoco-studio/bin/python software/whole_body_control/scripts/run_drawer_benchmark.py --friction 24.0 --out-dir /tmp/wbc_videos

# 3. 미니 냉장고 RL (로컬 테스트 / Seraph RTX 3090 원클릭 배포)
software/whole_body_control/seraph/deploy_and_train.sh
# 옵션 예시: TOTAL_STEPS=30000000 NUM_ENVS=16 software/whole_body_control/seraph/deploy_and_train.sh

# 4. 학습 완료 후 체크포인트(.pt + RPi5 .npz) 다운로드 및 로컬 평가
software/whole_body_control/seraph/download_checkpoint.sh
~/.venvs/mujoco-studio/bin/python software/whole_body_control/scripts/eval_fridge_policy.py \
  software/whole_body_control/outputs/fridge_ppo/best_policy.pt --video-dir /tmp/fridge_eval
```
