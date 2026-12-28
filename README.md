# Isaac Sim 6.2 & ROS 2 Multi-Robot Warehouse FMS + SLAM/AMCL

> **단일 로봇 SLAM/Nav2 실험에서 출발해, Isaac Sim 6.2 3D 물류창고에서 다중 산업용 AMR이 RTX 2D LiDAR + AMCL 자기위치 추정만으로 협업 주행하는 물류 관제 시스템(FMS) 테스트베드**

- **Portfolio Web Page (GitHub Pages)**: `docs/index.html` *(GitHub Pages 활성화 후 `https://<username>.github.io/<repo>/` 로 바로 접속 가능)*

---

## Key Highlights

- **Dual-Backend Architecture**: 고속 벤치마크용으로 직접 구현한 경량 2D 기구학 시뮬레이터(`sim/sim2d_node.py`, 1~8대)와 물리 기반 3D 시뮬레이터(`Isaac Sim 6.2`, Industrial Lift AMR)가 **동일한 ROS 2 토픽 인터페이스**를 공유
- **MRTA & MAPF Algorithms**:
  - 작업 할당(MRTA): `round_robin`, `nearest`, `cost_based`, `hungarian` (`scipy.optimize.linear_sum_assignment`), 긴급 주문 즉시 선점(`Urgent Preemption`)
  - 교통 관제(MAPF): `none`, `zone_lock`, `space_time` (Prioritized A*), 2-Level `cbs` (Conflict-Based Search), Wait-For Graph DFS + Smart Yield 교착 해소
- **VDA 5050 v2.0 over Mosquitto MQTT & Control Room UI**: 실제 MQTT 브로커(`localhost:1883`) 기반 4종 표준 토픽(`order`, `state`, `instantActions`, `connection` + LWT) 분산 제어, 로봇 측 브리지 에이전트(`vda5050_robot_agent.py`), 3D/2D 실시간 웹 관제 대시보드
- **Sensor-Only Closed-Loop (No Ground Truth)**: AMR에 장착한 360° RTX 2D LiDAR + 노이즈 휠 오도메트리로 3D 창고 SLAM 지도(`411×283 @ 0.05m`)를 직접 구축하고, 다중 `nav2_amcl` 추정 위치(**평균 오차 2.8~3.7cm**)만으로 FMS 폐루프 주행 검증

---

## Quantitative Benchmark Summary

| 실험 단계 | 비교 대상 | 핵심 실측 결과 |
| --- | --- | --- |
| **1. 인프라 & 교착 해소** | 양방통행 → 일방통행 + Idle 대피 (`nearest + zone_lock`, 3대 10건) | 완료 `8/10 → 10/10`, 처리량 **2.4x** (`5.33 → 12.69/분`), 대기 **-72%** (`175.1s → 48.5s`), 교착 `0` |
| **2. 작업 할당 (MRTA)** | `cost_based` (Greedy) → `hungarian` (일괄 주문 20건 · 5건씩 동시 투입, 5대) | 공차 주행 **-23%** (`167.0m → 129.2m`), 누적 대기 **-38%** (`146.0s → 89.8s`) |
| **3. 경로 계획 (MAPF)** | `space_time` → 2-Level `cbs` (양방통행 5대, 60s) | 공차 주행 **-52%** (`193.7m → 93.4m`), 교착 **-63%** (`83 → 31`), 계획 시간 `0.172ms → 2.710ms` (`zone_lock` `0.017ms`) |
| **4. 3D AMCL 폐루프** | Isaac Sim RTX LiDAR + 노이즈 휠 Odom + 다중 `nav2_amcl` (3대) | 230초+ 연속 주행 평균 AMCL 오차 **2.8~3.7cm**, 근접 경고 `0` |

---

## System Architecture

```text
[Sim2D Kinematic Sim]    ──┐
                           ├── ROS 2 Jazzy (/scan, /odom, /amcl_pose, /cmd_vel, /carrying, /fleet_viz)
[Isaac Sim 6.2 PhysX 3D] ──┘
                                    │
                                    ▼
                 [Central Warehouse FMS (fms/fms_server.py)]
                   ├── Task Dispatcher  : round_robin / nearest / cost_based / hungarian + Preemption
                   ├── Traffic Manager  : none / zone_lock / space_time / cbs + WFG Smart Yield
                   ├── VDA 5050 Adapter : v2.0 Base/Horizon Order & State JSON
                   └── Control Room UI  : Live 2D Map · Fleet Cards · Order Queue · AMCL Error (cm)
```

---

## Quick Start

### Environment
- Ubuntu 24.04 LTS, NVIDIA RTX GPU (tested on RTX 5070 12GB)
- ROS 2 Jazzy (`rmw_fastrtps_cpp`), `slam_toolbox`, `nav2_map_server`, `nav2_amcl`, `nav2_lifecycle_manager`
- Isaac Sim 6.2.0 (`/home/jw/isaacsim`), Python 3.12 (`scipy`, `numpy`, `pyyaml`)

### 1. Fast 2D Simulation & Benchmark (`Sim2D`)
```bash
# 5대 로봇 + 일방통행 + Hungarian 배차 + 웹 대시보드 (http://localhost:8080)
./run_fms.sh --sim sim2d --graph oneway --robots 5 --dispatch hungarian --traffic zone_lock

# 정책별 정량 벤치마크 실행
python3 fms/run_benchmark.py --graph oneway --robots 5 --scenario burst20
```

### 2. 3D Warehouse SLAM Mapping (Isaac Sim RTX LiDAR + `slam_toolbox`)
```bash
# GUI + RViz2 자동 매핑 (일시정지 상태로 시작 -> Isaac Sim ▶ 버튼 클릭 시 주행 시작)
./run_warehouse_slam.sh --auto

# 헤드리스 고속 자동 매핑 -> maps/warehouse_realistic.{pgm,yaml} 저장
./run_warehouse_slam.sh --auto --headless
```

### 3. Isaac Sim 3D + Multi-Robot AMCL + Real MQTT VDA 5050 Closed-Loop (Recommended)
```bash
# 정답 좌표 없이 RTX LiDAR + AMCL 추정 위치 + 실제 Mosquitto MQTT VDA 5050 분산 제어
./run_fms.sh --sim isaac --realistic --robots 3 --dispatch hungarian --traffic zone_lock --amcl --vda-mqtt

# (별도 터미널) 실시간 VDA 5050 MQTT JSON 패킷 모니터링
mosquitto_sub -h localhost -p 1883 -t 'uagv/v2/#' -v
```

---

## Repository Structure

```text
WarehouseFMS/
├── config/
│   ├── warehouse_graph.yaml        # 양방통행 기본 맵
│   ├── warehouse_oneway.yaml       # 일방통행 + Batch Burst 20 시나리오
│   ├── warehouse_realistic.yaml    # 리얼 3D 창고 (좁은 ~1.15m 단일 차선 통로)
│   ├── slam_warehouse.yaml         # slam_toolbox 파라미터
│   └── warehouse_slam.rviz         # 3D 창고 매핑 전용 RViz2 설정
├── fms/
│   ├── fms_server.py               # 중앙 FMS 서버 + HTTP/REST API + AMCL/GT 오차 계측
│   ├── task_dispatcher.py          # MRTA (round_robin / nearest / cost_based / hungarian)
│   ├── traffic_manager.py          # MAPF (none / zone_lock / space_time / cbs) + WFG DFS
│   ├── cbs_planner.py              # 2-Level Conflict-Based Search
│   ├── vda5050_adapter.py          # VDA 5050 v2.0 Base/Horizon/InstantActions/Connection 빌더
│   ├── vda5050_robot_agent.py      # 로봇 측 VDA 5050 MQTT <-> ROS 2 브리지 에이전트 (LWT 지원)
│   ├── robot_controller.py         # 차동 구동 제어기 (물리 관성·AMCL 튜닝)
│   ├── amcl_fleet_launch.py        # 다중 로봇 nav2_amcl + map_server 런치
│   └── run_benchmark.py            # 자동 정량 벤치마크 러너
├── sim/
│   ├── sim2d_node.py               # 고속 2D 기구학 시뮬레이터
│   ├── isaac_fleet_sim.py          # Isaac Sim 6.2 다중 로봇 + RTX LiDAR + 3D 경로/화물
│   ├── amr_builder.py              # 산업용 Lift AMR PhysX Articulation 빌더
│   ├── warehouse_props.py          # 3단 랙·컨베이어·충전소·일방통행 바닥 화살표
│   └── odom_noise.py               # 바퀴 엔코더 언래핑 & 슬립 노이즈 모델
├── dashboard/index.html            # 실시간 웹 관제 대시보드 (Control Room)
├── maps/                           # SLAM으로 생성된 실제 3D 창고 지도 (.pgm/.yaml)
├── tools/auto_map_warehouse.py     # 17-웨이포인트 자동 SLAM 매핑 드라이버
└── docs/                           # GitHub Pages 포트폴리오 웹페이지 (index.html + 경량 미디어)
```
