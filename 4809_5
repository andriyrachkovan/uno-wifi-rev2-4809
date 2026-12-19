#include <Arduino.h>
#include <avr/io.h>
#include <avr/wdt.h>
#include <EEPROM.h>

// Настройка протокола и буферов
constexpr uint8_t CMD_READ_ALL = 0x00;
constexpr uint8_t CMD_WRITE_PIN_BLOCK = 0x01;
constexpr uint8_t MAX_FRAME_LEN = 31;   // байт LEN строго меньше 32
constexpr uint8_t MAX_PAYLOAD_LEN = 24;
constexpr size_t MAX_TEXT_CMD_LEN = 64;

extern int __heap_start;
extern void* __brkval;

// Порядок портов ATmega4809: PORTA..PORTF (6 портов)
struct PortMapEntry {
  PORT_t* port;
};

const PortMapEntry ALL_PORTS[6] = {
  { reinterpret_cast<PORT_t*>(&PORTA) },
  { reinterpret_cast<PORT_t*>(&PORTB) },
  { reinterpret_cast<PORT_t*>(&PORTC) },
  { reinterpret_cast<PORT_t*>(&PORTD) },
  { reinterpret_cast<PORT_t*>(&PORTE) },
  { reinterpret_cast<PORT_t*>(&PORTF) },
};

// Соответствие аналоговых входов A0..A2 каналам ADC0 (AIN0, AIN1, AIN2).
const ADC_MUXPOS_t ADC_CHANNELS[3] = {
  ADC_MUXPOS_AIN0_gc, // A0 -> PD0
  ADC_MUXPOS_AIN1_gc, // A1 -> PD1
  ADC_MUXPOS_AIN2_gc, // A2 -> PD2
};

uint8_t binFrameBuf[MAX_FRAME_LEN + 1];
uint8_t binFramePos = 0;
uint8_t binExpectedLen = 0;

char textCmdBuf[MAX_TEXT_CMD_LEN];
size_t textCmdPos = 0;

// Перевод модуля NINA в нормальный режим работы при старте
void initNinaNormalMode() {
 
  
  pinMode(NINA_GPIO0, OUTPUT);
  pinMode(NINA_RESETN, OUTPUT);

  digitalWrite(NINA_GPIO0, HIGH);
  digitalWrite(NINA_RESETN, LOW);
  delay(100);
  digitalWrite(NINA_RESETN, HIGH);
  delay(100);
  digitalWrite(NINA_RESETN, LOW);
  delay(1000);
}

// CRC-8 по полиному 0x07, начальное значение 0x00
uint8_t calcCrc8(const uint8_t* data, size_t len) {
  uint8_t crc = 0x00;
  for (size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (uint8_t bit = 0; bit < 8; ++bit) {
      if (crc & 0x80) {
        crc = (uint8_t)((crc << 1) ^ 0x07);
      } else {
        crc = (uint8_t)(crc << 1);
      }
    }
  }
  return crc;
}

// Низкоуровневая инициализация ADC0 для 10-битного чтения без лишних абстракций
void initAdcLowLevel() {
  ADC0.CTRLC = ADC_PRESC_DIV16_gc | ADC_REFSEL_VDDREF_gc;
  ADC0.CTRLA = ADC_ENABLE_bm | ADC_RESSEL_10BIT_gc;
}

// Чтение одного канала ADC0 напрямую через регистры периферии
uint16_t readAdcChannelLowLevel(ADC_MUXPOS_t muxpos) {
  ADC0.MUXPOS = muxpos;
  ADC0.COMMAND = ADC_STCONV_bm;
  while (ADC0.COMMAND & ADC_STCONV_bm) {
    // ожидание завершения преобразования
  }
  uint16_t result = ADC0.RES;
  ADC0.INTFLAGS = ADC_RESRDY_bm;
  return result;
}

int getFreeSramBytes() {
  int v;
  return (int)&v - (__brkval == 0 ? (int)&__heap_start : (int)__brkval);
}

void sendMcuInfo(Stream& outStream) {
  uint8_t sig0 = SIGROW.DEVICEID0;
  uint8_t sig1 = SIGROW.DEVICEID1;
  uint8_t sig2 = SIGROW.DEVICEID2;
  uint8_t revId = SYSCFG.REVID;
  uint8_t rstFlags = RSTCTRL.RSTFR;

  outStream.print(F("MCU: ATmega4809\n"));
  outStream.print(F("Device ID: 0x"));
  if (sig0 < 0x10) outStream.print('0');
  outStream.print(sig0, HEX);
  if (sig1 < 0x10) outStream.print('0');
  outStream.print(sig1, HEX);
  if (sig2 < 0x10) outStream.print('0');
  outStream.print(sig2, HEX);
  outStream.print(F("\nRevision ID: 0x"));
  outStream.print(revId, HEX);
  outStream.print(F("\nCPU Freq Hz: "));
  outStream.print(F_CPU);
  outStream.print(F("\nFlash Size bytes: 49152\n"));
  outStream.print(F("SRAM Size bytes: 6144\n"));
  outStream.print(F("Free SRAM bytes: "));
  outStream.print(getFreeSramBytes());
  outStream.print(F("\nEEPROM Size bytes: "));
  outStream.print(EEPROM.length());
  outStream.print(F("\nReset Flags: 0x"));
  outStream.print(rstFlags, HEX);
  outStream.print(F("\nUptime ms: "));
  outStream.print(millis());
  outStream.print(F("\n"));
  outStream.flush();
}

void processTextCommand(char* line) {
  while (*line == ' ' || *line == '\t' || *line == '\r') {
    ++line;
  }
  size_t len = strlen(line);
  while (len > 0 && (line[len - 1] == ' ' || line[len - 1] == '\t' || line[len - 1] == '\r')) {
    line[--len] = '\0';
  }
  if (len == 0) {
    return;
  }

  if (strcasecmp(line, "info") == 0) {
    sendMcuInfo(SerialNina);
  }
}

static void setSinglePinPullUp(volatile uint8_t* reg, bool enabled) {
  uint8_t ctrl = *reg;
  if (enabled) {
    ctrl |= PORT_PULLUPEN_bm;
  } else {
    ctrl &= (uint8_t)~PORT_PULLUPEN_bm;
  }
  *reg = ctrl;
}

static bool getSinglePinPullUp(const volatile uint8_t* reg) {
  return ((*reg) & PORT_PULLUPEN_bm) != 0;
}

uint8_t readPortPullUpMask(PORT_t* port) {
  uint8_t pullMask = 0;
  if (getSinglePinPullUp(&port->PIN0CTRL)) pullMask |= (1U << 0);
  if (getSinglePinPullUp(&port->PIN1CTRL)) pullMask |= (1U << 1);
  if (getSinglePinPullUp(&port->PIN2CTRL)) pullMask |= (1U << 2);
  if (getSinglePinPullUp(&port->PIN3CTRL)) pullMask |= (1U << 3);
  if (getSinglePinPullUp(&port->PIN4CTRL)) pullMask |= (1U << 4);
  if (getSinglePinPullUp(&port->PIN5CTRL)) pullMask |= (1U << 5);
  if (getSinglePinPullUp(&port->PIN6CTRL)) pullMask |= (1U << 6);
  if (getSinglePinPullUp(&port->PIN7CTRL)) pullMask |= (1U << 7);
  return pullMask;
}

void writePortPullUpMask(PORT_t* port, uint8_t pullMask) {
  setSinglePinPullUp(&port->PIN0CTRL, (pullMask & (1U << 0)) != 0);
  setSinglePinPullUp(&port->PIN1CTRL, (pullMask & (1U << 1)) != 0);
  setSinglePinPullUp(&port->PIN2CTRL, (pullMask & (1U << 2)) != 0);
  setSinglePinPullUp(&port->PIN3CTRL, (pullMask & (1U << 3)) != 0);
  setSinglePinPullUp(&port->PIN4CTRL, (pullMask & (1U << 4)) != 0);
  setSinglePinPullUp(&port->PIN5CTRL, (pullMask & (1U << 5)) != 0);
  setSinglePinPullUp(&port->PIN6CTRL, (pullMask & (1U << 6)) != 0);
  setSinglePinPullUp(&port->PIN7CTRL, (pullMask & (1U << 7)) != 0);
}

void applyPinDataBlock(const uint8_t* dataBlock, uint8_t dataLen) {
  if (dataBlock == nullptr || dataLen < 18) {
    return;
  }

  for (uint8_t p = 0; p < 6; ++p) {
    uint8_t outMask = dataBlock[p];
    uint8_t dirMask = dataBlock[6 + p];
    uint8_t pullMask = dataBlock[12 + p];

    const PortMapEntry& entry = ALL_PORTS[p];
    entry.port->OUT = outMask;
    writePortPullUpMask(entry.port, pullMask);
    entry.port->DIR = dirMask;
  }
}

// Формирование 24 байт данных:
// [0..5]   : 6 байт состояний пинов (PORTx.IN для PORTA..PORTF)
// [6..11]  : 6 байт направлений пинов (PORTx.DIR для PORTA..PORTF)
// [12..17] : 6 байт состояния pull-up (PORTx.PINnCTRL & PORT_PULLUPEN_bm для PORTA..PORTF)
// [18..23] : 3 аналоговых канала (A0..A2) по 2 байта в порядке little-endian
uint8_t buildTelemetryPayload(uint8_t* outPayload, size_t maxOut) {
  if (maxOut < MAX_PAYLOAD_LEN) {
    return 0;
  }

  for (uint8_t p = 0; p < 6; ++p) {
    const PortMapEntry& entry = ALL_PORTS[p];
    outPayload[p] = entry.port->IN;
    outPayload[6 + p] = entry.port->DIR;
    outPayload[12 + p] = readPortPullUpMask(entry.port);
  }

  uint8_t idx = 18;
  for (uint8_t ch = 0; ch < 3; ++ch) {
    uint16_t rawAdc = readAdcChannelLowLevel(ADC_CHANNELS[ch]);
    outPayload[idx++] = (uint8_t)(rawAdc & 0xFF);
    outPayload[idx++] = (uint8_t)((rawAdc >> 8) & 0xFF);
  }

  return idx; // 24 байта полезной нагрузки
}

// Формирование и отправка полного фрейма:
// [LEN] [24 байта данных: 6B IN + 6B DIR + 6B PULLUP + 6B ADC(A0..A2)] [CRC8]
// где LEN = 25 (24 байта данных + 1 байт CRC)
void sendTelemetryFrame(Stream& outStream) {
  uint8_t payload[MAX_PAYLOAD_LEN];
  uint8_t payloadLen = buildTelemetryPayload(payload, sizeof(payload));
  if (payloadLen == 0) {
    return;
  }

  uint8_t lenByte = (uint8_t)(payloadLen + 1); // 25 последующих байтов (24 данных + 1 CRC8)
  if (lenByte >= 32) {
    return;
  }

  // Буфер для расчёта CRC: [LEN] + [PAYLOAD]
  uint8_t crcInput[1 + MAX_PAYLOAD_LEN];
  crcInput[0] = lenByte;
  for (uint8_t i = 0; i < payloadLen; ++i) {
    crcInput[i + 1] = payload[i];
  }
  uint8_t crc = calcCrc8(crcInput, sizeof(crcInput));

  // Сборка кадра: LEN, PAYLOAD, CRC
  uint8_t frame[1 + MAX_PAYLOAD_LEN + 1];
  frame[0] = lenByte;
  for (uint8_t i = 0; i < payloadLen; ++i) {
    frame[i + 1] = payload[i];
  }
  frame[1 + payloadLen] = crc;

  outStream.write(frame, sizeof(frame));
}

void processBinaryFrame(const uint8_t* frame, uint8_t len) {
  if (len < 2 || len >= 32) {
    return;
  }

  // frame[0] — команда, frame[1..len-2] — данные, frame[len-1] — принятый CRC-8
  uint8_t receivedCrc = frame[len - 1];

  uint8_t crcCheckBuf[32];
  crcCheckBuf[0] = len;
  for (uint8_t i = 0; i < (uint8_t)(len - 1); ++i) {
    crcCheckBuf[i + 1] = frame[i];
  }
  uint8_t expectedCrc = calcCrc8(crcCheckBuf, len);

  if (expectedCrc != receivedCrc) {
    Serial.print(F("4809 BIN CRC ERR: got=0x"));
    Serial.print(receivedCrc, HEX);
    Serial.print(F(" exp=0x"));
    Serial.println(expectedCrc, HEX);
    return;
  }

  uint8_t cmd = frame[0];
  Serial.print(F("4809 BIN OK: len="));
  Serial.print(len);
  Serial.print(F(" cmd=0x"));
  Serial.print(cmd, HEX);
  Serial.print(F(" crc=0x"));
  Serial.println(receivedCrc, HEX);

  switch (cmd) {
    case CMD_READ_ALL:
      sendTelemetryFrame(SerialNina);
      break;

    case CMD_WRITE_PIN_BLOCK: {
      uint8_t dataLen = (uint8_t)(len - 2);
      applyPinDataBlock(&frame[1], dataLen);
      break;
    }

    default:
      Serial.print(F("4809 BIN UNKNOWN CMD: 0x"));
      Serial.println(cmd, HEX);
      break;
  }
}

void handleNinaIncoming() {
  while (SerialNina.available() > 0) {
    uint8_t rawByte = (uint8_t)SerialNina.read();

    if (binFramePos > 0) {
      binFrameBuf[binFramePos++] = rawByte;
      // Всего в кадре 1 байт LEN + binExpectedLen байт (CMD + DATA + CRC)
      if (binFramePos >= (uint8_t)(binExpectedLen + 1)) {
        processBinaryFrame(&binFrameBuf[1], binExpectedLen);
        binFramePos = 0;
        binExpectedLen = 0;
      }
      continue;
    }

    char c = (char)rawByte;
    if (textCmdPos == 0 && rawByte > 0 && rawByte < 32 && rawByte != '\r' && rawByte != '\n' && rawByte != '\t') {
      // Первый байт бинарного кадра — LEN (0 < LEN < 32)
      binExpectedLen = rawByte;
      binFrameBuf[0] = rawByte;
      binFramePos = 1;
      continue;
    }

    if (c == '\n') {
      textCmdBuf[textCmdPos] = '\0';
      processTextCommand(textCmdBuf);
      textCmdPos = 0;
    } else if (textCmdPos < MAX_TEXT_CMD_LEN - 1) {
      textCmdBuf[textCmdPos++] = c;
    } else {
      textCmdPos = 0;
    }
  }
}

void setup() {
  initNinaNormalMode();
  Serial.begin(9600);
  SerialNina.begin(9600);
  initAdcLowLevel();

}

void loop() {
  handleNinaIncoming();
}
