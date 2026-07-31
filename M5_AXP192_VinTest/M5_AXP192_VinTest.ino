#include <M5StickCPlus.h>

// 外部5V入力の判定値
constexpr float VIN_MIN_VALID = 4.8f;
constexpr float VIN_MAX_VALID = 5.5f;
constexpr float VIN_DETECT    = 4.0f;

void setup() {
  M5.begin();
  Serial.begin(115200);

  M5.Axp.ScreenBreath(10);

  M5.Lcd.setRotation(1);
  M5.Lcd.fillScreen(TFT_BLACK);
  M5.Lcd.setTextColor(TFT_WHITE, TFT_BLACK);

  M5.Lcd.setTextSize(2);
  M5.Lcd.setCursor(8, 5);
  M5.Lcd.println("5V VIN TEST");

  Serial.println();
  Serial.println("==========================");
  Serial.println(" M5StickC Plus 5V VIN TEST");
  Serial.println("==========================");
}

void loop() {
  M5.update();

  // 外部5V入力
  const float vinVoltage = M5.Axp.GetVinVoltage();
  const float vinCurrent = M5.Axp.GetVinCurrent();

  // USB入力
  const float usbVoltage = M5.Axp.GetVBusVoltage();
  const float usbCurrent = M5.Axp.GetVBusCurrent();

  // 内蔵バッテリー
  const float batVoltage = M5.Axp.GetBatVoltage();
  const float batCurrent = M5.Axp.GetBatCurrent();

  const char* resultText;
  uint16_t resultColor;

  if (vinVoltage < VIN_DETECT) {
    resultText  = "5V VIN NOT FOUND";
    resultColor = TFT_RED;
  } else if (vinVoltage < VIN_MIN_VALID) {
    resultText  = "VIN TOO LOW";
    resultColor = TFT_YELLOW;
  } else if (vinVoltage > VIN_MAX_VALID) {
    resultText  = "VIN TOO HIGH";
    resultColor = TFT_RED;
  } else {
    resultText  = "5V VIN OK";
    resultColor = TFT_GREEN;
  }

  // シリアル出力
  Serial.println("--------------------------");
  Serial.printf(
    "5V VIN : %.3f V / %.1f mA\n",
    vinVoltage,
    vinCurrent
  );

  Serial.printf(
    "USB    : %.3f V / %.1f mA\n",
    usbVoltage,
    usbCurrent
  );

  Serial.printf(
    "BAT    : %.3f V / %.1f mA\n",
    batVoltage,
    batCurrent
  );

  Serial.printf("RESULT : %s\n", resultText);

  // LCDの測定値部分だけ消去
  M5.Lcd.fillRect(0, 28, 240, 107, TFT_BLACK);

  M5.Lcd.setTextSize(1);
  M5.Lcd.setTextColor(TFT_WHITE, TFT_BLACK);

  M5.Lcd.setCursor(5, 32);
  M5.Lcd.printf(
    "VIN  %.3f V  %.1f mA",
    vinVoltage,
    vinCurrent
  );

  M5.Lcd.setCursor(5, 52);
  M5.Lcd.printf(
    "USB  %.3f V  %.1f mA",
    usbVoltage,
    usbCurrent
  );

  M5.Lcd.setCursor(5, 72);
  M5.Lcd.printf(
    "BAT  %.3f V  %.1f mA",
    batVoltage,
    batCurrent
  );

  M5.Lcd.setTextSize(2);
  M5.Lcd.setTextColor(resultColor, TFT_BLACK);
  M5.Lcd.setCursor(5, 98);
  M5.Lcd.print(resultText);

  delay(1000);
}
