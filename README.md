# 🏎️ PC-Relay Wireless RC Car with RTOS-based Autonomous Control

> **STM32 MCU 2개와 Python 중계 시스템을 활용한 원격 텔레메트리 및 자율 충돌 방지 시스템**

본 프로젝트는 단순한 RC카 제어를 넘어, **조이스틱 신호의 전처리(ADC/DMA/Filter)**, **PC를 통한 데이터 중계(Relay)**, 그리고 **실시간 운영체제(FreeRTOS)를 활용한 지능형 주행 제어**를 통합한 시스템입니다.

---

## 🏗️ System Architecture

전체 시스템은 **[조작부] - [중계부] - [구동부]**의 3단계 파이프라인으로 구성됩니다.

1. **조작부 (STM32-1):** 조이스틱 아날로그 신호를 ADC(DMA)로 수신 및 필터링 후 PC로 전송
2. **중계부 (PC Python):** 시리얼 데이터를 수신하여 실시간 모니터링(GUI) 및 블루투스 중계
3. **구동부 (STM32-2):** FreeRTOS 기반 멀티태스킹으로 주행 제어 및 초음파 기반 자율 충돌 방지

---

## 🛠️ Key Technical Features

### 1. Robust Signal Processing (STM32-1)
* **DMA 기반 ADC 샘플링:** CPU 개입 없이 조이스틱의 X, Y 좌표를 연속 샘플링하여 효율성 극대화
* **Moving Average Filter:** 8개 샘플의 이동평균 필터를 소프트웨어적으로 구현하여 아날로그 신호의 지터(Jitter) 제거
* **Deadzone Calibration:** 조이스틱의 물리적 오차를 고려한 소프트웨어 보정 로직 적용

### 2. Multi-threaded PC Relay (Python)
* **Real-time Monitoring:** `Matplotlib`을 활용하여 RC카로부터 수신된 센서 데이터를 실시간 그래프로 시각화
* **Command Relay:** 조이스틱 좌표 데이터를 분석하여 무선 주행 명령으로 변환 및 블루투스 송신 (`PySerial`, `Threading`)

### 3. Intelligent RTOS Control (STM32-2)
* **FreeRTOS Task Management:** 주행, 센서 측정, HMI(LCD), 통신 태스크를 독립적으로 운용
* **Autonomous Safety Layer:** 초음파 센서 감지 시 사용자 명령보다 우선하는 **전진 차단(Emergency Stop)** 로직 구현
* **Peripheral Control:** PWM(모터 속도), UART(무선 통신), SPI(ST7735 LCD) 제어

---

## 🔥 Troubleshooting: RTOS Task Scheduling Optimization

### **[Issue] 단일 태스크 집중으로 인한 시스템 정지**
* **현상:** 초기 설계 시 하나의 태스크에 모든 기능을 배치하자, 초음파 센서의 Echo 대기 시간으로 인해 **LCD 화면이 꺼지거나 모터 제어가 지연**되는 현상 발생
* **원인:** 특정 작업의 대기 시간이 전체 루프를 점유하여 다른 실시간 작업이 실행되지 못하는 **자원 기아(Starvation) 현상**

### **[Solution] 기능별 태스크 분리 및 우선순위 최적화**
* **개선:** 작업을 4개의 독립 태스크로 분리하고 중요도에 따라 우선순위 부여
    * **Sensor Task (High):** 실시간 거리 측정 (안전 직결)
    * **Control Task (Mid):** 주행 명령 처리
    * **Comm Task (Mid):** 데이터 송수신
    * **HMI Task (Low):** UI 업데이트 (LCD)
* **결과:** 시스템 응답 속도가 비약적으로 향상되었으며, 데이터 부하 상황에서도 LCD 꺼짐 및 제어 지연 문제 완전 해결

---


## 💻 Environment
* Hardware: NUCLEO-F103RB (x2), HC-06 Bluetooth, HC-SR04, L298N, ST7735 LCD
* Toolchain: STM32CubeIDE, CubeMX, VS Code (Python)
* OS: FreeRTOS
