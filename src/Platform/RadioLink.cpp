#if defined(ARDUINO)

#include "Platform/RadioLink.h"

#include <HardwareSerial.h>

#include "RadioConfigs.h"

namespace {

HardwareSerial gRadioSerial(RADIO_SERIAL_RX, RADIO_SERIAL_TX);
const char* const kCallsign = "KV0R";
// variant_MARSV21.h swaps RADIO_M0 (PB2) and RADIO_M1 (PF12) relative to the
// E22 module on the PCB: PB2=1, PF12=0 puts the E22 into Mode 2 (Program) and
// returns C1 00 09 ..., whereas PB2=0, PF12=1 enters WOR (no UART reply).
constexpr uint8_t kE22M0Pin = RADIO_M1;  // PF12 -> E22 M0
constexpr uint8_t kE22M1Pin = RADIO_M0;  // PB2  -> E22 M1
LoRaE22 gRadio(&gRadioSerial, kE22M0Pin, kE22M1Pin, RADIO_AUX, kCallsign);

// The E22's baud rates follow no pattern, hence the switch.
bool changeSerialPortConfig(RadioConfigTypes::SerialSpeeds baudRate, RadioConfigTypes::ParityConfig parity) {
  gRadioSerial.end();  // safe even when the port is not open
  uint32_t baud = 0;
  uint16_t parityConfig = 0;
  switch (baudRate) {
    case RadioConfigTypes::SerialSpeeds::BAUD_1200: baud = 1200; break;
    case RadioConfigTypes::SerialSpeeds::BAUD_2400: baud = 2400; break;
    case RadioConfigTypes::SerialSpeeds::BAUD_4800: baud = 4800; break;
    case RadioConfigTypes::SerialSpeeds::BAUD_9600: baud = 9600; break;
    case RadioConfigTypes::SerialSpeeds::BAUD_19200: baud = 19200; break;
    case RadioConfigTypes::SerialSpeeds::BAUD_38400: baud = 38400; break;
    case RadioConfigTypes::SerialSpeeds::BAUD_57600: baud = 57600; break;
    case RadioConfigTypes::SerialSpeeds::BAUD_115200: baud = 115200; break;
  }
  switch (parity) {
    case RadioConfigTypes::ParityConfig::Parity_8N1: parityConfig = SERIAL_8N1; break;
    case RadioConfigTypes::ParityConfig::Parity_8E1: parityConfig = SERIAL_8E1; break;
    case RadioConfigTypes::ParityConfig::Parity_8O1: parityConfig = SERIAL_8O1; break;
  }
  gRadioSerial.begin(baud, parityConfig);
  while (gRadioSerial.available()) gRadioSerial.read();
  return true;
}

int8_t gInitCode = -99;
int gAuxBoot = -1;
int gAuxAfterInit = -1;

}  // namespace

LoRaE22& radioLink() { return gRadio; }

int radioTxRoom() { return gRadioSerial.availableForWrite(); }

int8_t radioInitCode() { return gInitCode; }

bool radioLinkBegin() {
  pinMode(RADIO_AUX, INPUT);
  gAuxBoot = digitalRead(RADIO_AUX);
  RadioConfig config;
  config.address = ADDRESS;
  config.networkId = NETWORKID;
  config.encryptionKey = ENCRYPTIONKEY;
  config.parityConfig = PARITYCONFIG;
  config.serialSpeed = SERIALSPEED;
  config.airDataRate = AIRDATARATE;
  config.packetSize = PACKETSIZE;
  config.worMode = WORMODE;
  config.worPeriod = WORPERIOD;
  config.relayMode = RELAYMODE;
  config.destination = DESTINATIONMODE;
  config.txPower = dBm33;
  config.ambientRSSIEnabled = AMBIENTRSSI;
  config.rssiReadingsEnabled = RSSIREADINGS;
  config.listenBeforeTxEnable = LISTENBEFORETX;
  gRadio.setConfig(config);
  gRadio.setFrequency(FREQUENCY);
  gRadio.changeSerialPortCallback(changeSerialPortConfig);
  gRadio.setTimeout(2000);
  gInitCode = gRadio.init(3);
  gRadio.setMode(RadioMode::Normal);
  gAuxAfterInit = digitalRead(RADIO_AUX);
  return gInitCode >= 0;
}

void radioPrintDiag() {
  SerialUSB.printf("#RADIODIAG boot_code=%d aux_boot=%d aux_after=%d aux_now=%d\n",
                   static_cast<int>(gInitCode), gAuxBoot, gAuxAfterInit,
                   digitalRead(RADIO_AUX));
  // Query E22 registers in Mode 2 (M0=0, M1=1 on physical E22 pins) at 9600,
  // then return cleanly to Normal mode at 115200 baud.
  gRadio.setMode(RadioMode::Program);
  delay(30);
  gRadioSerial.end();
  gRadioSerial.begin(9600, SERIAL_8N1);
  delay(10);
  while (gRadioSerial.available()) gRadioSerial.read();
  const uint8_t cmd[3] = {0xC1, 0x00, 0x09};
  gRadioSerial.write(cmd, 3);
  gRadioSerial.flush();
  delay(80);
  SerialUSB.printf("#RADIODIAG avail=%d rx:", gRadioSerial.available());
  while (gRadioSerial.available()) {
    SerialUSB.printf(" %02X", static_cast<unsigned>(gRadioSerial.read() & 0xFF));
  }
  SerialUSB.println();
  gRadio.setMode(RadioMode::Normal);
  delay(20);
  gRadioSerial.end();
  gRadioSerial.begin(115200, SERIAL_8N1);
}

#endif  // ARDUINO
