# STM32F103RB ADC·PWM·UART 통합 시스템

가변저항·함수발생기 같은 아날로그 입력을 ADC로 읽어 20회 평균한 뒤, 입력 비율과 같은 듀티의 20 kHz PWM을 출력하고 LED 3개와 UART로 상태를 보여주는 프로젝트입니다.

## 1. 프로젝트 개요

- **프로젝트명**: STM32F103RB ADC·PWM·UART 통합 시스템
- **한 줄 요약**: TIM3 트리거로 20 kHz 샘플링한 ADC 값을 DMA로 모아 평균하고, 1 kHz마다 PWM 듀티를 갱신한다.
- **작성자**: GitHub ID `ksw020511`
- **검증**: Proteus 시뮬레이션(STM32F103C8)과 실보드(NUCLEO-F103RB, Analog Discovery 2 측정)

## 2. 스펙

필수 주변장치 3종(ADC, PWM 타이머, UART)과 후보 주변장치 2종(GPIO, DMA)을 사용했다.

| 항목 | 값 |
|---|---|
| 보드 / MCU | NUCLEO-F103RB / STM32F103RB |
| 시스템 클럭 | HSI 8 MHz ÷ 2 × PLL 16 = 64 MHz (APB1 32 MHz, 타이머 64 MHz) |
| ADC | ADC1, IN0(PA0, PWM 제어용)·IN1(PA1, 터미널 표시용) 스캔 2채널, 샘플링 시간 55.5 사이클, 변환 클럭 10.667 MHz |
| ADC 트리거 | TIM3 업데이트 이벤트(TRGO), 20 kHz |
| DMA | DMA1 채널 1, 버퍼 `adc_buf[80]` (20 스캔 × 2채널), 반 버퍼·전체 완료 콜백 |
| 평균 | 20 스캔 평균, 채널당 1 kHz 갱신 |
| PWM | TIM3 CH1 (PA6), 20 kHz, PSC 0, ARR 3199 |
| 듀티 계산 | CCR = 평균(CH0) × 3199 / 4095 |
| GPIO 출력 | PA7: 콜백마다 토글(500 Hz, 샘플링 주기 확인용), PB0·PB1·PB2: LED 막대 |
| UART | USART2, 115200 bps, 8N1, TX(PA2) |

## 3. 동작 요약

```
입력 전압 → ADC1(PA0, PA1) ← TIM3 TRGO 20 kHz
          → DMA1 → adc_buf[80]
          → 콜백(1 ms마다): 20 스캔 평균
              ├ CCR 갱신 → PWM 20 kHz (PA6)
              └ PA7 토글 (500 Hz)
          → 메인 루프
              ├ 20 ms마다: CH0 > 1024 / 2048 / 3072 → LED PB0 / PB1 / PB2
              └ 300 ms마다: USART2로 CH0, CH1, PWM, LED 상태 출력
```

1. TIM3가 20 kHz로 ADC1 변환을 시작시킨다. 한 번에 CH0, CH1 두 채널을 변환한다.
2. DMA가 변환 결과를 `adc_buf`에 쌓는다. 20 스캔(1 ms)이 차면 콜백이 호출된다.
3. 콜백에서 PA7을 토글하고, 20 스캔을 평균해 CCR을 갱신한다. 입력이 커지면 PWM 듀티도 같은 비율로 커진다.
4. 메인 루프에서 CH0 값에 따라 LED가 0~3개 켜지고(20 ms마다), 측정값이 UART로 한 줄씩 출력된다(300 ms마다).
   예: `CH0=2088 CH1=2047 | PWM=1631/3199 | LED:**-`

**결과 예 (입력 → 동작)**

| 입력(Wavegen DC) | CH0(실보드) | LED | PWM 듀티 |
|---|---|---|---|
| 0.3 V | 약 420 | 0개 | 약 10 % |
| 0.825 V | 약 1060~1070 | 1개 | 약 26 % |
| 1.65 V | 약 2090 | 2개 | 약 51 % |
| 2.475 V | 약 3110 | 3개 | 약 76 % |

실보드 측정(Analog Discovery 2): PWM 20.008\~20.011 kHz, PA7 500.12\~500.19 Hz. 사인파(0.5 Hz) 입력에서도 듀티가 입력을 따라가며, 입력 대비 오차는 0.25~0.65 %p였다. 계산 근거와 디버깅 과정은 최종 보고서에 있다.

## 4. 시연 동영상

- https://youtu.be/fskTRjWpSsw (전체 공개)

## 5. 저장소 구성

| 경로 | 내용 |
|---|---|
| `Core/`, `Drivers/` | 펌웨어 소스와 STM32 HAL (사용자 코드는 `USER CODE` 구간 안) |
| `Project.ioc` | CubeMX 설정 |
| `platformio.ini` | PlatformIO 빌드 설정 |
| `project.pdsprj` | Proteus 프로젝트 |
| `schematic.PDF` | 회로도 |

## 6. 빌드와 시뮬레이션

- **실보드**: PlatformIO에서 `nucleo_f103rb` 환경을 빌드해 업로드한다.
- **Proteus**: 먼저 PlatformIO로 빌드하면 `.pio/build/nucleo_f103rb/firmware.elf`가 만들어진다. `project.pdsprj`의 U2(STM32F103C8) Program File이 이 파일을 읽는다. 빌드 산출물은 `.gitignore`로 제외했다.

## 7. 시뮬레이션 불가 항목과 알려진 한계

- Proteus에는 STM32F103RB 모델이 없어 설정이 같은 STM32F103C8(48핀)로 시뮬레이션했다. 48핀에는 PC0\~PC12, PD2가 없지만 이 프로젝트가 쓰는 핀(PA0, PA1, PA2, PA6, PA7, PB0\~PB2)은 모두 있다.
- Analog Discovery 2는 실장비라 Proteus에서 재현할 수 없고, 실보드로만 확인했다.
- 실보드의 CH0가 이상값보다 +33~48 LSB 높게 나온다. Proteus의 ADC는 이상적이라 재현되지 않는다. 원인은 ADC 입력단(함수발생기 출력, 배선, GND)으로 좁혔고 확정하지는 못했다.
- PC 부하가 클 때 Proteus에 "실시간으로 실행되지 않는다"는 경고가 뜬다. 값은 시뮬레이션 시간 기준이라 유효하다.
- 결과 갱신이 1 kHz라서 입력은 100 Hz 이하까지만 따라간다.
