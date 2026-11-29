# stage2/rpi — Stage 2 RPi 5 벤치 (A단계)

배선은 `docs/PINMAP.md`. 벤치 스크립트 시작 전에 항상:

```bash
python3 s2_hw.py                      # 또는 S2_URT1_PORT=/dev/serial/by-id/... python3 s2_hw.py
```

- 벤치에서는 STM32 USART1(PA9/PA10) 선을 FE-URT-1에서 뺀다 (한 버스 마스터 둘 금지).
- 포트는 `/dev/ttyACM0` 고정 대신 `s2_hw.find_urt1_port()`를 쓴다 (Nucleo VCP와 구분).
- 명령은 ID 3·4·5에만. ID 1·2(Stage 1)에는 토크·ID·EEPROM 쓰기 금지.
