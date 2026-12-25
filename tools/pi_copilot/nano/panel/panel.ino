// Cockpit panel: shows two lines from the Pi on the LCD, sends the joystick to the Pi.
// LCD: RS 7, E 8, D4-D7 9-12.   Joystick: VRx A0, VRy A1, SW 2.   Off button: 3 to GND.   Active buzzer: 4 to GND.
#include <LiquidCrystal.h>

LiquidCrystal lcd(7, 8, 9, 10, 11, 12);
char line[20];
byte used = 0;
unsigned long lastSend = 0, lastHeard = 0;
bool waiting = true;

// Sounds: milliseconds on, off, on, ... and 0 at the end. The Pi asks with "3" and a letter.
const unsigned int WARNING[] = {120, 60, 120, 60, 120, 60, 120, 60, 120, 60, 400, 0};
const unsigned int CAUTION[] = {150, 120, 150, 0};
const unsigned int GOOD[] = {60, 60, 60, 60, 250, 0};
const unsigned int TICK[] = {40, 0};
const unsigned int *sound = 0;
unsigned long soundFrom = 0;
bool buzz = false;

void play(const unsigned int *what) {
  sound = what;
  soundFrom = millis();
  buzz = true;
  digitalWrite(4, HIGH);
}

void show(byte row, const char *text) {
  lcd.setCursor(0, row);
  byte i = 0;
  for (; i < 16 && text[i]; i++) lcd.write(text[i]);
  for (; i < 16; i++) lcd.write(' ');
}

void setup() {
  pinMode(2, INPUT_PULLUP);
  pinMode(3, INPUT_PULLUP);
  pinMode(4, OUTPUT);
  Serial.begin(115200);
  lcd.begin(16, 2);
  show(0, "Panel ready");
  show(1, "Waiting for Pi");
  play(TICK);
}

void loop() {
  if (sound && millis() - soundFrom >= *sound) {
    soundFrom = millis();
    sound++;
    if (*sound == 0) sound = 0;
    buzz = sound && !buzz;
    digitalWrite(4, buzz ? HIGH : LOW);
  }
  while (Serial.available()) {            // from the Pi: "1some text" or "2some text"
    char c = Serial.read();
    if (c == '\n') {
      line[used] = 0;
      if (used && (line[0] == '1' || line[0] == '2')) {
        show(line[0] - '1', line + 1);
        lastHeard = millis();
        waiting = false;
      }
      if (used == 2 && line[0] == '3') {
        if (line[1] == 'w') play(WARNING);
        if (line[1] == 'c') play(CAUTION);
        if (line[1] == 'g') play(GOOD);
        if (line[1] == 't') play(TICK);
      }
      used = 0;
    } else if (c >= ' ' && c <= '~' && used < sizeof(line) - 1) {
      line[used++] = c;
    }
  }
  if (!waiting && millis() - lastHeard > 5000) {
    waiting = true;
    show(0, "No data from Pi");
    show(1, "");
  }
  if (millis() - lastSend >= 40) {        // to the Pi, 25 times a second: "J x y pressed off"
    lastSend = millis();
    Serial.print("J ");
    Serial.print(analogRead(A0));
    Serial.print(' ');
    Serial.print(analogRead(A1));
    Serial.print(' ');
    Serial.print(digitalRead(2) == LOW ? 1 : 0);
    Serial.print(' ');
    Serial.println(digitalRead(3) == LOW ? 1 : 0);
  }
}
