# =====================================================
# OpenMV H7 SPI Slave 테스트
# ESP32-S3 마스터에서 "HELLO" 5바이트 수신 확인용
#
# 배선 (OpenMV H7 SPI2):
#   P0 = MOSI  <- ESP32 GPIO11
#   P1 = MISO  -> ESP32 GPIO13
#   P2 = SCK   <- ESP32 GPIO12
#   P3 = NSS   <- ESP32 GPIO10
#   GND        <-> ESP32 GND   (필수)
#
# ESP32 master 설정과 일치해야 함:
#   SPI_MODE0  (polarity=0, phase=0)
#   MSBFIRST
#   1 MHz
# =====================================================
import pyb
from pyb import SPI

# SPI2를 슬레이브 모드로 초기화
# - polarity=0, phase=0  → ESP32의 SPI_MODE0과 동일
# - bits=8               → 1바이트 단위 전송
# - firstbit=SPI.MSB     → 마스터의 MSBFIRST와 동일
spi = SPI(2, SPI.SLAVE, polarity=0, phase=0, bits=8, firstbit=SPI.MSB)

print("[OpenMV Slave] SPI ready. Waiting for master...")

# 수신 시 깜빡일 LED
led = pyb.LED(2)  # 2 = green

# ESP32가 한 번에 보내는 길이 (HELLO = 5바이트)
MSG_LEN = 5

while True:
    rx_buf = bytearray(MSG_LEN)
    try:
        # 마스터의 클럭에 동기화해서 MSG_LEN 바이트 수신
        # timeout 단위는 ms — 5초 동안 클럭이 없으면 OSError
        spi.recv(rx_buf, timeout=5000)

        led.toggle()

        # 바이트 배열을 문자열로도 보여주기
        try:
            text = rx_buf.decode("utf-8")
        except Exception:
            text = "(decode err)"

        # HEX 덤프
        hex_str = " ".join("{:02X}".format(b) for b in rx_buf)

        print('RX="{}"  HEX: {}'.format(text, hex_str))

    except OSError as e:
        # 마스터가 아직 안 보내면 timeout으로 여기 들어옴 — 정상
        print("waiting... (", e, ")")
