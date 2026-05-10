# Design: ESP32 Bridge

## Meta

- **Created**: 2026-05-09
- **Status**: drafting
- **Approved by**: (pending)
- **Approved at**: (pending)

---

## Goal

ESP32-S3 가 데이터 허브 역할을 한다. 좌승법으로 로봇 절대 위치를 추정하고, 카메라 정렬 정보를 OpenMV 에서 SPI 로 받아 STM32 모터 제어부에 UART 로 명령을 송신한다.

## Confirmed Goal

ESP32-S3 가:
1. BU01 UWB 4개 앵커로부터의 거리 측정값을 최소좌승법으로 풀어 (x, y) 절대 위치를 추정한다
2. OpenMV H7 (SPI 슬레이브) 으로부터 AprilTag 정렬 정보(태그 ID, yaw, 거리, 정렬 플래그)를 100ms 주기로 폴링한다
3. STM32 F411RE (UART) 에 (현재 좌표, 목표 좌표, 모드, 정렬 yaw) 패킷을 50~100ms 주기로 송신한다
4. 위 통신/연산이 서로 차단하지 않게 비동기적으로 동작한다

## Non-goals

- ESP32 가 직접 모터 PWM/PID 제어 — STM32 책임
- ESP32 가 직접 카메라/AprilTag 인식 — OpenMV 책임
- 칼만 필터 / 센서 퓨전 — 1차 안정화 이후로 미룸
- IMU 자이로 기반 헤딩 추정 — 1차에서는 미적용 (D4 참조)
- 다중 로봇 / 무선 통신 — 범위 외

---

## Research

### 시스템 구조

```
[BU01 Anchor 1~4]
     │ UWB 레인징 (거리)
     ↓
[BU01 Tag (모바일, ESP32 와 함께)]
     │
     ↓
[ESP32-S3] ─── SPI ───→ [OpenMV H7]   (AprilTag 정렬)
     │
     └── UART ───→ [STM32 F411RE]      (모터 제어, Go-To-Point)
                       │
                       ↓
                   디퍼렌셜 드라이브 로봇 (0.3 m/s)
```

### 결정에 영향을 준 요소

- 로봇 속도 0.3 m/s (느림) → 100ms 동안 30mm 이동
- UWB 정확도 ~±100mm → 노이즈가 단기 이동량을 압도
- ESP32 가 좌승법 + SPI + UART 모두 담당 → 부하 분산 필요
- STM32 F411RE 는 100MHz Cortex-M4F (Go-To-Point 짤 여력 충분)
- 디퍼렌셜 드라이브 → "향한 방향 = 진행 방향" 특성, 회전 후 전진 가능
- 로봇 속도가 느리므로 SPI 1MHz 로 충분, 100ms 폴링 주기로 위치 갱신 충분

### 헤딩 추정 옵션 비교

| 옵션 | 장점 | 단점 | 채택 |
|------|------|------|------|
| AprilTag yaw | OpenMV 이미 구현, 절대값 | 시야 제약 (멀리서 못 봄) | 부분 (정렬용만) |
| 위치 변화 기반 | 추가 센서 X | 0.3 m/s + UWB 노이즈 → 부정확 | 미채택 |
| IMU 자이로 | 정밀, 시야 무관 | 드리프트, 하드웨어 추가 | 보류 (2차 검토) |
| 듀얼 UWB Tag | 정확, 절대값 | 하드웨어 추가, 거리 작으면 노이즈 | 미채택 |
| STM32 가 자체 처리 | ESP32 헤딩 불필요 | STM32 가 atan2 + 회전 제어 필요 | **채택** |

---

## Decisions

### D1: STM32 가 Go-To-Point 담당 (고수준 인터페이스)

- **Status**: provisional (STM32 팀 합의 대기)
- **Rationale**:
  - ESP32 부하 분산 (좌승법 + 양방향 통신 이미 무거움)
  - STM32 F411RE 는 100MHz Cortex-M4F 로 Go-To-Point 충분 처리 가능
  - 디퍼렌셜 드라이브 + Go-To-Point 는 흔한 검증된 패턴
  - 인터페이스가 단순 (절대 좌표 4개)

### D2: STM32 가 융합 추정 (엔코더 + UWB 보정)

- **Status**: provisional
- **Rationale**:
  - STM32 측에 모터 엔코더 존재 확인 → 활용 가치 높음
  - 엔코더 단독: 단기 정확, 장기 드리프트
  - UWB 단독: 장기 절대값, 단기 jitter
  - 두 센서를 STM32 에서 융합하면 "단기 부드러움 + 장기 절대값" 동시 달성
  - ESP32 는 거의 raw UWB 좌표를 송신 (LPF 약하게 또는 없이)
  - STM32 가 매 ms 단위 엔코더 오도메트리, 매 100ms ESP32 UWB 값으로 보정
  - 헤딩(θ) 도 엔코더 오도메트리에서 자동 산출 (D4 와 연동)

### D3: SPI 마스터-폴링 패턴 (ESP32 → OpenMV)

- **Status**: resolved
- **Rationale**:
  - ESP32 가 SPI 마스터, OpenMV 가 슬레이브 (이미 결선/검증 완료)
  - 100ms 폴링 주기 — 0.3 m/s 속도 대비 충분한 갱신율
  - SPI 모드 0, MSBFIRST, 1MHz (1차 검증된 설정)
  - OpenMV 슬레이브 측 `spi.recv()` 짧은 timeout 으로 카메라 처리 차단 최소화

### D4: 헤딩은 STM32 가 엔코더 오도메트리로 자체 추정

- **Status**: provisional
- **Rationale**:
  - D2 갱신으로 STM32 가 엔코더 오도메트리 수행 → 헤딩(θ) 자동 산출
  - 디퍼렌셜 운동학: θ = ∫(v_R - v_L) / L dt
  - ESP32 는 헤딩 추정 책임 없음 (UWB만으로는 어차피 불가)
  - AprilTag yaw 는 정렬 모드(2)에서 STM32 의 엔코더 헤딩과 비교/보정용으로 활용
  - 추후 IMU 도입 시 자이로로 엔코더 헤딩의 슬립 보정 가능 (D7 의 P3 단계)

### D5: SPI/UART 비차단 운용

- **Status**: provisional (구현 미정)
- **Rationale**:
  - 좌승법 연산이 통신에 의해 차단되면 안 됨
  - 후보: ESP32-S3 듀얼 코어 활용 / DMA / 태스크 분리(FreeRTOS)
  - 1차에서는 가장 단순한 방식부터, 충돌 시 단계적 고도화

### D6: 패킷 포맷 — 고정 길이, Big-Endian

- **Status**: provisional
- **Rationale**:
  - SPI: 6바이트 고정 (헤더 없음, CS 엣지로 동기화)
  - UART: 헤더 + 페이로드 + CRC 가변 (UART 는 동기 신호 없음)
  - Big-Endian: hex 덤프가 사람이 읽기 쉬움
  - 정수 스케일링 (× 10) 으로 부동소수점 회피

### D7: 엔코더 + UWB 융합 전략 — 단계적 적용

- **Status**: provisional
- **Rationale**:
  - 1차에 칼만 필터 들어가면 디버깅 어려움 → 단순 → 복잡 단계적 적용
  - **P1 (1차 구동)**: STM32 가 단순 가중평균 — 예: pos = 0.7 × encoder_pos + 0.3 × uwb_pos (UWB 갱신 시점에만 보정 갱신)
  - **P2 (정밀화)**: 칼만 필터 도입, 각 센서 분산에 따라 가중치 자동
  - **P3 (강건화)**: 슬립/이상치 감지, IMU 추가 시 자이로 융합
  - P1 으로 일단 동작 검증 → 실측 데이터로 P2 도입 여부 결정

---

## Constraints

### 통신
- SPI 마스터: ESP32 (확정)
- SPI 슬레이브: OpenMV H7
- SPI 모드: SPI_MODE0, MSBFIRST, 초기 1 MHz
- UART 송신측: ESP32 (마스터적 역할)
- UART 수신측: STM32 F411RE
- UART baudrate: 미정 (STM32 팀 합의 시 결정, 기본 115200 제안)

### 하드웨어
- ESP32-S3 (ESP32-S3 DevKitC-1)
- OpenMV H7 / H7 Plus
- STM32 F411RE (Nucleo or 자체 보드)
- BU01 UWB 모듈 (앵커 4 + 태그 1)
- 디퍼렌셜 드라이브 로봇

### 성능 / 환경
- 로봇 속도: 0.3 m/s
- UWB 위치 정확도: ~±100mm 가정
- SPI 폴링 주기: 100 ms (10 Hz)
- UART 송신 주기: 50 ~ 100 ms

### 시스템
- 좌승법 연산이 통신으로 인해 차단되지 않을 것
- 카메라 처리(OpenMV)가 SPI 슬레이브 응답으로 인해 멈추지 않을 것

---

## Known Gaps

- STM32 팀과 D1, D2 합의 필요 (가장 큰 미결 의존성)
- BU01 UWB Tag 와 ESP32 간 통신 방식 (UART? SPI?) 확정 안 됨 — 별도 명세 필요 시 추가
- "정렬 모드" 로 전환하는 조건 정의 필요 (목표까지 거리 임계값?)
- AprilTag 미감지 시 STM32 측 동작 정의 필요 (정지? 마지막 명령 유지?)
- D4 채택 시 회전 명령의 부드러움 — STM32 의 회전 → 전진 전환에서 jerk 발생 가능
- D5 의 구체적 구현 방식 결정 필요 (단일 코어 + 인터럽트 vs 듀얼 코어 + 태스크)
