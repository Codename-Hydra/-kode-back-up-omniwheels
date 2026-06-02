#include <Arduino.h>
#include <math.h>

// ============================================
// Motor Pin Mapping
// Layout robot segi-8 (dilihat dari atas):
//   M1(FL) ---- M2(FR)
//      \          /
//       \        /
//        \      /
//       /        \
//      /          \
//   M3(BL) ---- M4(BR)
// ============================================

#define M1_PWM_R 16   // Front-Left
#define M1_PWM_L 4

#define M2_PWM_R 18   // Front-Right
#define M2_PWM_L 19

#define M3_PWM_R 5    // Back-Left
#define M3_PWM_L 17

#define M4_PWM_R 15   // Back-Right
#define M4_PWM_L 2

const int maxPWM = 255;

// -------------------

void setMotor(int motor, int speed) {
    int pwmR = (speed > 0) ? speed : 0;
    int pwmL = (speed < 0) ? -speed : 0;
    if (pwmR > maxPWM) pwmR = maxPWM;
    if (pwmL > maxPWM) pwmL = maxPWM;
    switch(motor) {
        case 1: analogWrite(M1_PWM_R, pwmR); analogWrite(M1_PWM_L, pwmL); break;
        case 2: analogWrite(M2_PWM_R, pwmR); analogWrite(M2_PWM_L, pwmL); break;
        case 3: analogWrite(M3_PWM_R, pwmR); analogWrite(M3_PWM_L, pwmL); break;
        case 4: analogWrite(M4_PWM_R, pwmR); analogWrite(M4_PWM_L, pwmL); break;
    }
}

void Inverse_Kinematics(double Vx, double Vy, double W) {
    double R = 7.6; // Jarak pusat robot ke roda (cm)

    // H-Drive Omniwheel IK
    // M1=FL, M2=FR, M3=BL, M4=BR
    // Vy = maju(+)/mundur(-), Vx = kanan(+)/kiri(-)
    // W  = putar (positif = CCW)
    double M1 = Vy + Vx - R*W;   // Front-Left
    double M2 = Vy - Vx + R*W;   // Front-Right
    double M3 = Vy - Vx - R*W;   // Back-Left
    double M4 = Vy + Vx + R*W;   // Back-Right

    // Normalisasi ke maxPWM
    double maxVal = max(fabs(M1), max(fabs(M2), max(fabs(M3), fabs(M4))));
    if(maxVal > maxPWM) {
        M1 = M1/maxVal*maxPWM;
        M2 = M2/maxVal*maxPWM;
        M3 = M3/maxVal*maxPWM;
        M4 = M4/maxVal*maxPWM;
    }

    setMotor(1,(int)M1);
    setMotor(2,(int)M2);
    setMotor(3,(int)M3);
    setMotor(4,(int)M4);
}

// -------------------

void setup() {
    Serial.begin(115200);
    
    pinMode(M1_PWM_R, OUTPUT); pinMode(M1_PWM_L, OUTPUT);
    pinMode(M2_PWM_R, OUTPUT); pinMode(M2_PWM_L, OUTPUT);
    pinMode(M3_PWM_R, OUTPUT); pinMode(M3_PWM_L, OUTPUT);
    pinMode(M4_PWM_R, OUTPUT); pinMode(M4_PWM_L, OUTPUT);
    
    Serial.println("ESP Ready - H-Drive IK");
}

String inputString = "";
boolean stringComplete = false;

void loop() {
    // Baca data serial
    while (Serial.available()) {
        char inChar = (char)Serial.read();
        if (inChar == '<') {
            inputString = ""; // Mulai paket baru
        } else if (inChar == '>') {
            stringComplete = true; // Selesai paket
            break; // Keluar while untuk proses
        } else {
            inputString += inChar;
        }
    }

    if (stringComplete) {
        // Format: x,y,b6,b7
        // x = strafe (0-255, 127=center)
        // y = forward (0-255, 127=center)
        
        int firstComma = inputString.indexOf(',');
        int secondComma = inputString.indexOf(',', firstComma + 1);
        int thirdComma = inputString.indexOf(',', secondComma + 1);
        
        if (firstComma > 0 && secondComma > 0 && thirdComma > 0) {
            String sX = inputString.substring(0, firstComma);
            String sY = inputString.substring(firstComma + 1, secondComma);
            String sB6 = inputString.substring(secondComma + 1, thirdComma);
            String sB7 = inputString.substring(thirdComma + 1);
            
            int rawX = sX.toInt();
            int rawY = sY.toInt();
            int b6 = sB6.toInt();
            int b7 = sB7.toInt();
            
            // Mapping langsung (TANPA swap):
            // rawX = strafe,  rawY = forward
            double Vx = (double)(rawX - 127);  // Strafe: positif = kanan
            double Vy = (double)(rawY - 127);  // Forward: positif = maju
            
            // Deadband
            if (abs(Vx) < 10) Vx = 0;
            if (abs(Vy) < 10) Vy = 0;
            
            // Rotasi: b6 = CCW, b7 = CW
            double W = 0;
            if (b6 == 1) W =  5.0;  // CCW (positif)
            if (b7 == 1) W = -5.0;  // CW  (negatif)
            Serial.print("Vx:"); Serial.print(Vx, 1);
            Serial.print(" Vy:"); Serial.print(Vy, 1);
            Serial.print(" W:"); Serial.println(W, 1);
            Inverse_Kinematics(Vx, Vy, W);
        }
        
        inputString = "";
        stringComplete = false;
    }
}
