/*
  LiDAR Scanner: a VL53L1X laser distance sensor on a servo.

  When you send START, the servo sweeps the sensor from 0 to 180 degrees and back,
  in 2-degree steps, over and over. After each step the ESP32 takes one distance
  reading and sends it to the laptop over USB as one line of text:

      angle_degrees,distance_mm,ok,status     for example:  90,1234,1,0

  ok = 1 if the reading is valid, 0 if not.
  status is the sensor's own "range status" code, which says WHY a reading failed:
    0 = valid        2 = signal fail (usually nothing within range)
    3 = closer than the sensor's minimum range (about 4 cm), distance clipped
    13 = minimum range fail (something is right in front of the sensor)
    255 = no reading in time
  (Other codes are other kinds of failures.) The website uses 3 and 13 to show an
  object that is too close, instead of treating it as empty space.
  After each sweep it sends:  SWEEP_END
  When you send STOP, it stops and goes back to its resting position: the servo
  at 90 degrees, pointing straight ahead.
  The LiDAR Mapper website ("Real sensor" mode) sends the commands, reads the lines
  and builds a map.

  ---------------------------------------------------------------------------
  COMMANDS (one per line, at 115200 baud; upper or lower case both work)
  ---------------------------------------------------------------------------
    START   start sweeping           -> replies STATUS,SCANNING
    STOP    stop and rest at 90 deg  -> replies STATUS,STOPPED
    STATUS  ask what it is doing     -> replies STATUS,SCANNING or STATUS,STOPPED
  At power-on it rests at 90 degrees, prints READY, then STATUS,STOPPED,
  and waits for START.

  ---------------------------------------------------------------------------
  HOW TO UPLOAD THIS WITH THE ARDUINO IDE
  ---------------------------------------------------------------------------
  1. Install the Arduino IDE (version 2) from arduino.cc.
  2. Add ESP32 support:
       File > Preferences > "Additional boards manager URLs", paste:
         https://espressif.github.io/arduino-esp32/package_esp32_index.json
       Then Tools > Board > Boards Manager, search "esp32", install
       "esp32 by Espressif Systems".
  3. Install the two libraries:
       Tools > Manage Libraries, search and install
         "Adafruit_VL53L1X"  (by Adafruit)
         "ESP32Servo"        (by Kevin Harrington)
  4. Plug the ESP32 into the computer with a USB-C DATA cable.
     If no port shows up, install the CP2102 driver
     ("CP210x USB to UART Bridge VCP driver" from silabs.com) and try again.
  5. Tools > Board > esp32 > "ESP32 Dev Module".
     Tools > Port > pick the new port (COM3, /dev/cu.SLAB_USBtoUART, ...).
  6. Open this file and click Upload (the right arrow).
     If it gets stuck on "Connecting....", hold the BOOT button on the board
     until the upload starts.
  7. After the upload the servo turns to 90 degrees (the resting position).
     If the servo arm is not pointing straight ahead, take it off and put it
     back on pointing straight ahead.

  ---------------------------------------------------------------------------
  HOW TO TEST THE COMMANDS IN THE ARDUINO SERIAL MONITOR
  ---------------------------------------------------------------------------
  1. Tools > Serial Monitor. At the bottom right, set the speed to 115200 baud
     and the line ending to "Newline".
  2. Press the EN (reset) button on the ESP32. You should see READY and then
     STATUS,STOPPED.
  3. Type START in the box at the top and press Enter. You should see
     STATUS,SCANNING, then lines like "90,1234,1,0", and SWEEP_END after each sweep.
  4. Type STOP and press Enter. The servo should stop straight away, go back to
     90 degrees, and you should see STATUS,STOPPED.
  5. Type STATUS and press Enter to see what it is doing.
  IMPORTANT: close the Serial Monitor before using the website,
  because only one program can use the USB port at a time.

  Wiring:
    VL53L1X VIN -> ESP32 3V3     VL53L1X GND -> ESP32 GND
    VL53L1X SDA -> GPIO21        VL53L1X SCL -> GPIO22
    Servo signal (orange) -> GPIO18
    Servo power  (red)    -> VIN (5 V from USB)
    Servo ground (brown)  -> GND
*/

#include <Wire.h>
#include <Adafruit_VL53L1X.h>
#include <ESP32Servo.h>

// ----- Pins -----
const int SDA_PIN = 21;
const int SCL_PIN = 22;
const int SERVO_PIN = 18;

// ----- Settings -----
const int REST_ANGLE = 90;        // the resting position: pointing straight ahead
const int STEP_DEGREES = 2;       // move 2 degrees between readings
const int SETTLE_MS = 40;         // wait this long after each move so the servo stops shaking
const int FIRST_SETTLE_MS = 300;  // the move to the starting angle is big, so wait longer
const int READING_TIMEOUT_MS = 150; // give up on a reading after this long
const int TIMING_BUDGET_MS = 50;  // how long the sensor spends on each measurement

Adafruit_VL53L1X sensor;
Servo servo;

// ----- What the scanner is doing -----
bool scanning = false;      // true = sweeping, false = resting at 90 degrees
int angle = 0;              // the angle the servo is at now
int direction = 1;          // +1 = going up to 180, -1 = going back down to 0
bool waitingForData = false; // false = waiting for the servo to settle, true = waiting for the sensor
unsigned long stepStart = 0; // when the current wait started (milliseconds)
int settleMs = SETTLE_MS;   // how long to wait after the latest move

String command = "";        // the command being typed in, letter by letter

// Print the status line: STATUS,SCANNING or STATUS,STOPPED.
void printStatus() {
  Serial.println(scanning ? "STATUS,SCANNING" : "STATUS,STOPPED");
}

// Move the servo, and start the wait for it to settle.
void moveTo(int newAngle, int waitMs) {
  angle = newAngle;
  servo.write(angle);
  settleMs = waitMs;
  waitingForData = false;
  stepStart = millis();
}

// START: begin sweeping from 0 degrees.
void startScanning() {
  scanning = true;
  direction = 1;
  moveTo(0, FIRST_SETTLE_MS);
  printStatus();
}

// STOP: stop right away and rest at 90 degrees.
void stopScanning() {
  scanning = false;
  servo.write(REST_ANGLE);
  printStatus();
}

// Act on one complete command.
void runCommand(String cmd) {
  if (cmd == "START") {
    if (!scanning) startScanning();
    else printStatus(); // already scanning: just say so
  } else if (cmd == "STOP") {
    stopScanning();
  } else if (cmd == "STATUS") {
    printStatus();
  }
  // Anything else is ignored.
}

// Read any letters that have arrived over USB. This never waits.
void checkForCommands() {
  while (Serial.available() > 0) {
    char ch = Serial.read();
    if (ch == '\n') {
      runCommand(command);
      command = "";
    } else if (ch == '\r' || ch == ' ' || ch == '\t') {
      // ignore \r and spaces
    } else if (command.length() < 20) {
      command += (char)toupper(ch); // upper case, so "start" works too
    }
  }
}

// The sensor's "no reading in time" code (not a real sensor code).
const int STATUS_TIMEOUT = 255;

// Send one reading: angle_degrees,distance_mm,ok,status
// The distance is sent even when the reading is not valid, so you can see what
// the sensor measured.
void sendReading(int mm, bool ok, int status) {
  Serial.print(angle);
  Serial.print(",");
  Serial.print(mm);
  Serial.print(",");
  Serial.print(ok ? 1 : 0);
  Serial.print(",");
  Serial.println(status);
}

// Go to the next angle. At the end of a sweep, send SWEEP_END and turn around.
void nextStep() {
  int next = angle + direction * STEP_DEGREES;
  if (next > 180 || next < 0) {
    Serial.println("SWEEP_END");
    direction = -direction;
    next = angle; // the next sweep starts at the same end angle, like before
  }
  moveTo(next, SETTLE_MS);
}

// One small piece of the sweep. It never waits: it checks the clock and returns.
void scanStep() {
  unsigned long now = millis();

  if (!waitingForData) {
    // Waiting for the servo to settle.
    if (now - stepStart < (unsigned long)settleMs) return;
    // Settled. Throw away any old reading taken while the servo was moving,
    // then wait for a fresh one.
    sensor.clearInterrupt();
    waitingForData = true;
    stepStart = now;
    return;
  }

  // Waiting for the sensor.
  if (sensor.dataReady()) {
    // Read the range status (why a reading failed) and the distance.
    // (The library's distance() gives just -1 for every kind of failure,
    // so we read both ourselves.)
    uint8_t status = STATUS_TIMEOUT;
    uint16_t mm = 0;
    bool readOk = sensor.VL53L1X_GetRangeStatus(&status) == 0 &&
                  sensor.VL53L1X_GetDistance(&mm) == 0;
    sensor.clearInterrupt();
    if (!readOk) {
      sendReading(0, false, STATUS_TIMEOUT); // could not talk to the sensor
    } else {
      sendReading(mm, status == 0 && mm > 0, status); // valid only if status is 0
    }
    nextStep();
  } else if (now - stepStart > (unsigned long)READING_TIMEOUT_MS) {
    sendReading(0, false, STATUS_TIMEOUT); // no reading in time
    nextStep();
  }
}

// Does the sensor answer on the I2C bus? (A quick "hello" to address 0x29.)
bool sensorAnswers() {
  Wire.beginTransmission(0x29);
  return Wire.endTransmission() == 0;
}

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("LiDAR scanner starting");

  // The servo: 50 pulses per second, 500-2400 microseconds covers 0-180 degrees.
  servo.setPeriodHertz(50);
  servo.attach(SERVO_PIN, 500, 2400);
  servo.write(REST_ANGLE); // the resting position: straight ahead

  // Start the I2C bus and look for the sensor.
  // First check that something answers at the sensor's address (0x29). If nothing
  // does (a loose wire), the library's begin() would wait for it forever, and this
  // error message would never be printed.
  Wire.begin(SDA_PIN, SCL_PIN);
  while (!sensorAnswers() || !sensor.begin(0x29, &Wire)) {
    // Not found: keep telling the user every second.
    Serial.println("ERROR: VL53L1X sensor not found. Check the wiring: "
                   "VIN->3V3, GND->GND, SDA->GPIO21, SCL->GPIO22.");
    delay(1000);
  }
  Serial.println("VL53L1X sensor found");

  // Long distance mode (2 = long, up to about 4 m) and a 50 ms timing budget.
  // The distance mode must be set before the timing budget.
  sensor.VL53L1X_SetDistanceMode(2);
  sensor.setTimingBudget(TIMING_BUDGET_MS);
  sensor.VL53L1X_SetInterMeasurementInMs(TIMING_BUDGET_MS); // measure again straight away
  sensor.startRanging();

  // Ready, resting at 90 degrees. Wait for START.
  Serial.println("READY");
  printStatus();
}

void loop() {
  checkForCommands();          // between every step, so STOP works quickly
  if (scanning) scanStep();
}
