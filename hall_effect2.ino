#include <Arduino.h>
#include <avr/pgmspace.h>

//hall effect tick counters
volatile int32_t ticksLF = 0;
volatile int32_t ticksLB = 0;
volatile int32_t ticksRF = 0;
volatile int32_t ticksRB = 0;

//hall effect last tick times
volatile uint32_t lastTickLF = 0;
volatile uint32_t lastTickLB = 0;
volatile uint32_t lastTickRF = 0;
volatile uint32_t lastTickRB = 0;

//debounce time in micros for RPM at 300
const uint32_t debounceTime = 2000;
// hall effect interrupt pins
// Left Front
const uint8_t LF_A = 2;   // interrupt pin
const uint8_t LF_B = 4;
// Left Rear
const uint8_t LR_A = 3;   // interrupt pin
const uint8_t LR_B = 5;
// Right Front
const uint8_t RF_A = 18;  // interrupt pin
const uint8_t RF_B = 6;
// Right Rear
const uint8_t RR_A = 19;  // interrupt pin
const uint8_t RR_B = 7;
//hall effect tick interrupt handlers
void LF_ISR() {
  uint32_t now = micros();
  if (now - lastTickLF >= debounceTime) {
    if (digitalRead(LF_B) == LOW) ticksLF++;
    else ticksLF--;
    lastTickLF = now;
  }
}
void LR_ISR() {
  uint32_t now = micros();
  if (now - lastTickLB >= debounceTime) {
    if (digitalRead(LR_B) == LOW) ticksLB++;
    else ticksLB--;
    lastTickLB = now;
  }
}
void RF_ISR() {
  uint32_t now = micros();
  if (now - lastTickRF >= debounceTime) {
    if (digitalRead(RF_B) == LOW) ticksRF++;
    else ticksRF--;
    lastTickRF = now;
  }
}
void RR_ISR() {
  uint32_t now = micros();
  if (now - lastTickRB >= debounceTime) {
    if (digitalRead(RR_B) == LOW) ticksRB++;
    else ticksRB--;
    lastTickRB = now;
  }
}

//robot params
const uint8_t ticksPerRevolution = 20; //hall effect ticks per wheel revolution
const uint32_t scalingFactor = 1000000; //for RPM calculation
const uint32_t wheelDiameterscaled = 70000; //wheel diameter for fixed point math (in um, scaled by 1000)
const uint32_t wheelRadiusscaled = wheelDiameterscaled / 2; //wheel radius for fixed point math (in um, scaled by 1000)
const uint64_t wheelCircumferencescaled = wheelDiameterscaled * 3141592; //wheel circumference for fixed point math (in um, scaled by 1000*1000)
const uint64_t distancePerTickscaled = wheelCircumferencescaled / ticksPerRevolution; //distance per tick in um, scaled by 1000*1000
const uint32_t P = 400000; //ICR parameter (refer documentation)

// EKF parameters
uint64_t x_um = 0; // x position in um
uint64_t y_um = 0; // y position in um
int32_t theta_mdeg = 0; // orientation in mdeg

//P matrix scaled to avoid floating point by scaling things to um and mdeg
int64_t Pxx = 1000000; // variance in x
int64_t Pyy = 1000000; // variance in y
int64_t Ptt = 25000000; // variance in theta

int64_t Pxy = 0; // covariance x-y
int64_t Pxt = 0; // covariance x-theta
int64_t Pyt = 0; // covariance y-theta
int64_t Ptx = 0; // covariance theta-x
int64_t Pty = 0; // covariance theta-y
int64_t Pyx = 0; // covariance theta-theta

//w matrix scaled to avoid floating point by scaling things to um and mdeg
int64_t Wxx = 250000; // white noise in x
int64_t Wyy = 250000; // white noise in y
int64_t Wtt = 10000000; // white noise in theta

//q matrix scaled to avoid floating point by scaling things to um and mdeg
int64_t Qrr = 1000000; // process noise in right wheel
int64_t Qll = 1000000; // process noise in left wheel

int32_t wrapDegrees360(int32_t angle_mdeg) {
    angle_mdeg %= 360000;           // modulo 360° in mdeg
    if (angle_mdeg < 0) angle_mdeg += 360000;
    return angle_mdeg;
}

// sin and cos lookup table for theta in mrad
const int32_t sinLUT[360] PROGMEM = {
    0, 1144, 2287, 3430, 4572, 5712, 6850, 7987, 9121, 10252,
    11380, 12505, 13626, 14742, 15855, 16962, 18064, 19161, 20252, 21336,
    22415, 23486, 24550, 25607, 26656, 27697, 28729, 29753, 30767, 31772,
    32768, 33754, 34729, 35693, 36647, 37590, 38521, 39441, 40348, 41243,
    42126, 42995, 43852, 44695, 45525, 46341, 47143, 47930, 48703, 49461,
    50203, 50931, 51643, 52339, 53020, 53684, 54332, 54963, 55578, 56175,
    56756, 57319, 57865, 58393, 58903, 59396, 59870, 60326, 60764, 61183,
    61584, 61966, 62328, 62672, 62997, 63303, 63589, 63856, 64104, 64332,
    64540, 64729, 64898, 65048, 65177, 65287, 65376, 65446, 65496, 65526,
    65536, 65526, 65496, 65446, 65376, 65287, 65177, 65048, 64898, 64729,
    64540, 64332, 64104, 63856, 63589, 63303, 62997, 62672, 62328, 61966,
    61584, 61183, 60764, 60326, 59870, 59396, 58903, 58393, 57865, 57319,
    56756, 56175, 55578, 54963, 54332, 53684, 53020, 52339, 51643, 50931,
    50203, 49461, 48703, 47930, 47143, 46341, 45525, 44695, 43852, 42995,
    42126, 41243, 40348, 39441, 38521, 37590, 36647, 35693, 34729, 33754,
    32768, 31772, 30767, 29753, 28729, 27697, 26656, 25607, 24550, 23486,
    22415, 21336, 20252, 19161, 18064, 16962, 15855, 14742, 13626, 12505,
    11380, 10252, 9121, 7987, 6850, 5712, 4572, 3430, 2287, 1144,
    0, -1144, -2287, -3430, -4572, -5712, -6850, -7987, -9121, -10252,
    -11380, -12505, -13626, -14742, -15855, -16962, -18064, -19161, -20252, -21336,
    -22415, -23486, -24550, -25607, -26656, -27697, -28729, -29753, -30767, -31772,
    -32768, -33754, -34729, -35693, -36647, -37590, -38521, -39441, -40348, -41243,
    -42126, -42995, -43852, -44695, -45525, -46341, -47143, -47930, -48703, -49461,
    -50203, -50931, -51643, -52339, -53020, -53684, -54332, -54963, -55578, -56175,
    -56756, -57319, -57865, -58393, -58903, -59396, -59870, -60326, -60764, -61183,
    -61584, -61966, -62328, -62672, -62997, -63303, -63589, -63856, -64104, -64332,
    -64540, -64729, -64898, -65048, -65177, -65287, -65376, -65446, -65496, -65526,
    -65536, -65526, -65496, -65446, -65376, -65287, -65177, -65048, -64898, -64729,
    -64540, -64332, -64104, -63856, -63589, -63303, -62997, -62672, -62328, -61966,
    -61584, -61183, -60764, -60326, -59870, -59396, -58903, -58393, -57865, -57319,
    -56756, -56175, -55578, -54963, -54332, -53684, -53020, -52339, -51643, -50931,
    -50203, -49461, -48703, -47930, -47143, -46341, -45525, -44695, -43852, -42995,
    -42126, -41243, -40348, -39441, -38521, -37590, -36647, -35693, -34729, -33754,
    -32768, -31772, -30767, -29753, -28729, -27697, -26656, -25607, -24550, -23486,
    -22415, -21336, -20252, -19161, -18064, -16962, -15855, -14742, -13626, -12505,
    -11380, -10252, -9121, -7987, -6850, -5712, -4572, -3430, -2287, -1144
};

const int32_t cosLUT[360] PROGMEM = {
    65536, 65526, 65496, 65446, 65376, 65287, 65177, 65048, 64898, 64729,
    64540, 64332, 64104, 63856, 63589, 63303, 62997, 62672, 62328, 61966,
    61584, 61183, 60764, 60326, 59870, 59396, 58903, 58393, 57865, 57319,
    56756, 56175, 55578, 54963, 54332, 53684, 53020, 52339, 51643, 50931,
    50203, 49461, 48703, 47930, 47143, 46341, 45525, 44695, 43852, 42995,
    42126, 41243, 40348, 39441, 38521, 37590, 36647, 35693, 34729, 33754,
    32768, 31772, 30767, 29753, 28729, 27697, 26656, 25607, 24550, 23486,
    22415, 21336, 20252, 19161, 18064, 16962, 15855, 14742, 13626, 12505,
    11380, 10252, 9121, 7987, 6850, 5712, 4572, 3430, 2287, 1144,
    0, -1144, -2287, -3430, -4572, -5712, -6850, -7987, -9121, -10252,
    -11380, -12505, -13626, -14742, -15855, -16962, -18064, -19161, -20252, -21336,
    -22415, -23486, -24550, -25607, -26656, -27697, -28729, -29753, -30767, -31772,
    -32768, -33754, -34729, -35693, -36647, -37590, -38521, -39441, -40348, -41243,
    -42126, -42995, -43852, -44695, -45525, -46341, -47143, -47930, -48703, -49461,
    -50203, -50931, -51643, -52339, -53020, -53684, -54332, -54963, -55578, -56175,
    -56756, -57319, -57865, -58393, -58903, -59396, -59870, -60326, -60764, -61183,
    -61584, -61966, -62328, -62672, -62997, -63303, -63589, -63856, -64104, -64332,
    -64540, -64729, -64898, -65048, -65177, -65287, -65376, -65446, -65496, -65526,
    -65536, -65526, -65496, -65446, -65376, -65287, -65177, -65048, -64898, -64729,
    -64540, -64332, -64104, -63856, -63589, -63303, -62997, -62672, -62328, -61966,
    -61584, -61183, -60764, -60326, -59870, -59396, -58903, -58393, -57865, -57319,
    -56756, -56175, -55578, -54963, -54332, -53684, -53020, -52339, -51643, -50931,
    -50203, -49461, -48703, -47930, -47143, -46341, -45525, -44695, -43852, -42995,
    -42126, -41243, -40348, -39441, -38521, -37590, -36647, -35693, -34729, -33754,
    -32768, -31772, -30767, -29753, -28729, -27697, -26656, -25607, -24550, -23486,
    -22415, -21336, -20252, -19161, -18064, -16962, -15855, -14742, -13626, -12505,
    -11380, -10252, -9121, -7987, -6850, -5712, -4572, -3430, -2287, -1144,
    0, 1144, 2287, 3430, 4572, 5712, 6850, 7987, 9121, 10252,
    11380, 12505, 13626, 14742, 15855, 16962, 18064, 19161, 20252, 21336,
    22415, 23486, 24550, 25607, 26656, 27697, 28729, 29753, 30767, 31772,
    32768, 33754, 34729, 35693, 36647, 37590, 38521, 39441, 40348, 41243,
    42126, 42995, 43852, 44695, 45525, 46341, 47143, 47930, 48703, 49461,
    50203, 50931, 51643, 52339, 53020, 53684, 54332, 54963, 55578, 56175,
    56756, 57319, 57865, 58393, 58903, 59396, 59870, 60326, 60764, 61183,
    61584, 61966, 62328, 62672, 62997, 63303, 63589, 63856, 64104, 64332,
    64540, 64729, 64898, 65048, 65177, 65287, 65376, 65446, 65496, 65526
};

// looking up sin and cos from mdeg (0.001 degree) using PROGMEM

int32_t getSinFromMdeg(int32_t theta_mdeg) {
    // convert mdeg to degrees with rounding
    int32_t deg = (theta_mdeg + 500) / 1000;
    // wrap to 0..359
    deg = (deg % 360 + 360) % 360;
    // read from PROGMEM
    return pgm_read_dword(&sinLUT[deg]);
}

int32_t getCosFromMdeg(int32_t theta_mdeg) {
    int32_t deg = (theta_mdeg + 500) / 1000;
    deg = (deg % 360 + 360) % 360;
    return pgm_read_dword(&cosLUT[deg]);
}

//sampling time
const uint16_t sampling_time = 20; //in ms
uint32_t last_time = 0;

//previous tick counts
int32_t prevTicksLF = 0;
int32_t prevTicksLB = 0;
int32_t prevTicksRF = 0;
int32_t prevTicksRB = 0;

void setup() {
    Serial.begin(115200);
    // configure hall effect pins
    pinMode(LF_A, INPUT_PULLUP);
    pinMode(LF_B, INPUT_PULLUP);
    pinMode(LR_A, INPUT_PULLUP);
    pinMode(LR_B, INPUT_PULLUP);
    pinMode(RF_A, INPUT_PULLUP);
    pinMode(RF_B, INPUT_PULLUP);
    pinMode(RR_A, INPUT_PULLUP);
    pinMode(RR_B, INPUT_PULLUP);

    // attach interrupts
    attachInterrupt(digitalPinToInterrupt(LF_A), LF_ISR, RISING);
    attachInterrupt(digitalPinToInterrupt(LR_A), LR_ISR, RISING);
    attachInterrupt(digitalPinToInterrupt(RF_A), RF_ISR, RISING);
    attachInterrupt(digitalPinToInterrupt(RR_A), RR_ISR, RISING);

    last_time = millis();
}

void loop(){
    uint32_t current_time = millis();
    if (current_time - last_time >= sampling_time) {
        last_time = current_time;
        // copy tick counts atomically
        noInterrupts();
        int32_t currentTicksLF = ticksLF;
        int32_t currentTicksLB = ticksLB;
        int32_t currentTicksRF = ticksRF;
        int32_t currentTicksRB = ticksRB;
        interrupts();
        // compute delta ticks
        int32_t deltaTicksLF = currentTicksLF - prevTicksLF;
        int32_t deltaTicksLB = currentTicksLB - prevTicksLB;
        int32_t deltaTicksRF = currentTicksRF - prevTicksRF;
        int32_t deltaTicksRB = currentTicksRB - prevTicksRB;
        // update previous tick counts
        prevTicksLF = currentTicksLF;
        prevTicksLB = currentTicksLB;
        prevTicksRF = currentTicksRF;
        prevTicksRB = currentTicksRB;
        // compute wheel displacements in um
        int64_t dLF_um = (int64_t)deltaTicksLF * distancePerTickscaled;
        int64_t dLB_um = (int64_t)deltaTicksLB * distancePerTickscaled;
        int64_t dRF_um = (int64_t)deltaTicksRF * distancePerTickscaled;
        int64_t dRB_um = (int64_t)deltaTicksRB * distancePerTickscaled;
        // compute speeds in um/s
        int64_t vLF_um_s = dLF_um * 1000 / sampling_time;
        int64_t vLB_um_s = dLB_um * 1000 / sampling_time;
        int64_t vRF_um_s = dRF_um * 1000 / sampling_time;
        int64_t vRB_um_s = dRB_um * 1000 / sampling_time;
        //left average speed
        int64_t vL_um_s = (vLF_um_s + vLB_um_s) / 2;
        //right average speed
        int64_t vR_um_s = (vRF_um_s + vRB_um_s) / 2;
        //linear and angular velocities
        int64_t v_um_s = (vL_um_s + vR_um_s) / 2;
        int64_t w_mdeg_s = ((vR_um_s - vL_um_s) * 1000) / (2*P); //in mdeg/s
        w_mdeg_s = wrapDegrees360(w_mdeg_s);
        // updating P matrix
        Pxx = v_um_s * v_um_s * getSinFromMdeg(theta_mdeg) * getSinFromMdeg(theta_mdeg) * Ptt + (wheelRadiusscaled * wheelRadiusscaled * getCosFromMdeg(theta_mdeg) * getCosFromMdeg(theta_mdeg) * (Qrr + Qll))/4;
        Pyy = v_um_s * v_um_s * getCosFromMdeg(theta_mdeg) * getCosFromMdeg(theta_mdeg) * Ptt + (wheelRadiusscaled * wheelRadiusscaled * getSinFromMdeg(theta_mdeg) * getSinFromMdeg(theta_mdeg) * (Qrr + Qll))/4;
        Ptt = (wheelRadiusscaled * wheelRadiusscaled * (Qrr + Qll)) / (4 * P * P);
        Pxy = -v_um_s * v_um_s * getSinFromMdeg(theta_mdeg) * getCosFromMdeg(theta_mdeg) * Ptt + (wheelRadiusscaled * wheelRadiusscaled * getSinFromMdeg(theta_mdeg) * getCosFromMdeg(theta_mdeg) * (Qrr + Qll))/4;
        Pyx = Pxy;
        Pxt = wheelRadiusscaled * wheelRadiusscaled * getCosFromMdeg(theta_mdeg) * (Qrr - Qll) / (4 * P); 
        Ptx = Pxt;
        Pyt = wheelRadiusscaled * wheelRadiusscaled * getSinFromMdeg(theta_mdeg) * (Qrr - Qll) / (4 * P);
        Pty = Pyt;
        // updating state
        x_um += v_um_s * (int64_t)sampling_time * getCosFromMdeg(w_mdeg_s) / 1000 + Wxx; //in um
        y_um += v_um_s * (int64_t)sampling_time * getSinFromMdeg(w_mdeg_s) / 1000 + Wyy; //in um
        theta_mdeg += w_mdeg_s * (int32_t)sampling_time / 1000 + (int32_t)Wtt; //in mdeg
        theta_mdeg = wrapDegrees360(theta_mdeg);
        // print results
        Serial.print("x (m): ");
        Serial.print(x_um / 1000000.0, 6);   // convert µm → m, print with 6 decimals

        Serial.print(", y (m): ");
        Serial.print(y_um / 1000000.0, 6);   // convert µm → m, print with 6 decimals

        Serial.print(", theta (deg): ");
        Serial.print(theta_mdeg / 1000.0, 3); // convert mdeg → deg, print with 3 decimals

        Serial.print(" uncertainty in x (m): ");
        Serial.print(sqrt((double)Pxx) / 1000000.0, 6); // std dev from variance
        Serial.print(", uncertainty in y (m): ");
        Serial.print(sqrt((double)Pyy) / 1000000.0, 6);
        Serial.print(", uncertainty in θ (deg): ");
        Serial.print(sqrt((double)Ptt) / 1000.0, 3); // std dev in degrees
    }
}