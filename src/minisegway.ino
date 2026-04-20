#include <Adafruit_BNO08x.h>
#include <Arduino.h>
#include <stdio.h>
#include <math.h>
#define BNO08X_RESET -1

// Webserver librairies
#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>  //Try also <ESPAsyncWebSrv.h> if it doesn't work

// Encoders
#include <ESP32Encoder.h>  // Bibliothèque des encodeurs : https://github.com/madhephaestus/ESP32Encoder.git

ESP32Encoder encoder1;
ESP32Encoder encoder2;


// WiFi
const char* ssid = "iPhone de Chaimae (2)";  // Remplace par le nom de ton WiFi
const char* password = "chaimae123";
AsyncWebServer server(80);

// Constants
const float pi = 3.14159265;
const int gear_ratio = 29;       // rapport de réduction (GP16A)
const int encoder_PPR = 32;      // pulses Per Revolution (MR type M 32)
const float R = 3.1;             // rayon de roue 
const float rayon = 19.2 / 2.0;  // empattement/2 

// Counters for path planning
int cntr_yaw = 2;
int cntr_pos = 3;


float rad1 = 0;
float rad2 = 0;
float pos_1 = 0;
float pos_2 = 0;
float pos;
float yaw = 0;
float yaw_cmmd = 0;
float x_cmmd = 0;
float spd = 0;


// Time Measurement and other constants
unsigned long loopTime;
unsigned long previousTime = 0;
unsigned long deltaTime = 0;
float pos_prev = 0;


const int max_v = 255;  // Valeur maximale de commande moteur

const int max_speed = 80;  // Maximal Running Speeed

// === Variables PID ===
float pitch_err = 0;
float pre_error = 0;
float sum_error = 0;
bool start = false;  // Indique si le robot est en mouvement$

float sum_p_error = 0;
float sum_y_error = 0;

float pos_ref = 0;
float pitch = 0.0;
float pitch_ref = 0.0;
float yaw_ref = 0;


// Path points
const int numPoints1 = 21;
const int numPoints2 = 13;
const int numPoints3 = 14;
const int numPoints4 = 17;
const int numPoints5 = 9;



// PID field
const char* P_input_S = "KPS";
const char* P_input_M = "KPM";
const char* I_input = "KI";
const char* D_input_S = "KDS";
const char* D_input_M = "KDM";
const char* PB_input = "PB";
const char* KPpos_input = "KPp";
const char* KIpos_input = "KIp";
const char* KPyaw_input = "KPy";
const char* KIyaw_input = "KIy";
const char* KfD_input = "KfD";  // NEW!
const char* KsP_input = "KsP";  // NEW!

// === Définition des moteurs ===
const int M1A = 27;
const int M1B = 33;
const int M2A = 15;
const int M2B = 32;


// Controllers parameters
float K_P = 0;  //value that switches between K_P_stable and K_P_move, not web modifiable
float K_P_stable = 11;
float K_P_move = 7.5;
float K_I = 1;
float K_I_stable = 1;
float K_I_move = 1;
float K_D = 0;  //value that switches between K_D_stable and K_D_move, not web modifiable
float K_D_stable = 30;
float K_D_move = 30;
float pitch_bias = 0.0;
float yaw_bias = 0;
float Kp_P = 0.02;  //0.5;
float Kp_I = 12;    //0.1;
float Ky_P = 18;    //0.5;
float Ky_I = 0.15;  //1;
float Kf_D = 0.8;
float Ks_P = 2.8;  


bool reset = false;

float yaw_corrected;


// PID values (text)
String P_val_S = String(K_P_stable);
String P_val_M = String(K_P_move);
String I_val = String(K_I);
String D_val_S = String(K_D_stable);
String D_val_M = String(K_D_move);
String PitchBias_val = String(pitch_bias);
String YawBias_val = String(yaw_bias);
String Kp_P_val = String(Kp_P);
String Kp_I_val = String(Kp_I);
String Ky_P_val = String(Ky_P);
String Ky_I_val = String(Ky_I);
String Kf_D_val = String(Kf_D);  // NEW!
String Ks_P_val = String(Ks_P);  // NEW!

// === Définition du capteur IMU ===
Adafruit_BNO08x bno08x;
struct euler_t {
  float yaw;
  float pitch;
  float roll;
} ypr;

// Fonction pour convertir un quaternion en angles d'Euler
void quaternionToEuler(float qr, float qi, float qj, float qk, euler_t* ypr, bool degrees = true) {
  float sqr = sq(qr);
  float sqi = sq(qi);
  float sqj = sq(qj);
  float sqk = sq(qk);

  ypr->yaw = atan2(2.0 * (qi * qj + qk * qr), (sqi - sqj - sqk + sqr));

  ypr->pitch = asin(-2.0 * (qi * qk - qj * qr) / (sqi + sqj + sqk + sqr));
  //ypr->pitch = asin(2.0 * (qj * qr - qi * qk));

  ypr->roll = atan2(2.0 * (qj * qk + qi * qr), (-sqi - sqj + sqk + sqr));

  if (degrees) {
    ypr->yaw *= RAD_TO_DEG;
    ypr->pitch *= RAD_TO_DEG;
    ypr->roll *= RAD_TO_DEG;
  }
}


// ===== CONTROLLERS ======

float normalizeAngle(float angle) {
  while (angle > 180.0) angle -= 360.0;
  while (angle < -180.0) angle += 360.0;
  return angle;
}


// Computes the error on position and returns the new pitch reference
float Kp_prop;
float Kp_int;
float PI_p_feedback(float Kp_P, float Kp_I, float spd, float spd_ref) {

  float error_spd = spd_ref - spd;
  sum_p_error += error_spd;     //add the current error to the previous one
  Kp_prop = Kp_P * error_spd;   //Proportional part
  Kp_int = Kp_I * sum_p_error;  //Integral part
  sum_p_error *= 0.98;          //leaky integrator

  // ARW
  Kp_int = constrain(Kp_int, -2, 2);

  float pitch_cmmd = Kp_prop + Kp_int;

  pitch_cmmd = constrain(pitch_cmmd, -7, 7);  // limitation on pitch_ref -> change accordingly! 

  return (pitch_cmmd);
}



// Feed-forward control: derivative term for start-up and stopping
float D_fwd_term;
float pre_pos_ref = 0;

float D_fwd_pitch_ref(float Kf_D, float pos_ref) {
  float K_diff = Kf_D * (pos_ref - pre_pos_ref);  // Terme dérivé
  pre_pos_ref = pos_ref;
  return K_diff;
}



// Proportional controller: computes required speed_ref
float spd_ref;
float P_spd_ref(float Ks_P, float pos, float pos_ref) {  // TO MODIFY WITH SATURATION
  float error_pos = pos_ref - pos;
  //float error_pos = pos_ref - pos;
  spd_ref = Ks_P * error_pos;                           //Proportional part
  spd_ref = constrain(spd_ref, -max_speed, max_speed);  // limitation on spd_ref -> change accordingly!
  return spd_ref;
}

// Pitch Stabilisation (static AND movement): PID for motor command
int PID_feedback(float pitch_err, float K_P, float K_I, float K_D) {
  float error = pitch_err;
  if (abs(error) > 0.1) sum_error += error;  // Accumulation des erreurs
  sum_error *= 0.98;                         // Réduction progressive de l'erreur intégrale

  float K_prop = K_P * error;                   // Terme proportionnel
  float K_int = K_I * sum_error;                // Terme intégral 
  float K_diff = K_D * (error - pre_error);     // Terme dérivé

  pre_error = error;
  int feedback = round(K_prop + K_int + K_diff);

  if (abs(feedback) > max_v) feedback = (feedback > 0 ? 1 : -1) * max_v;  // Saturation
  return feedback;
}


//Function which compute the error on the yaw
//and return the a command to turn
float Ky_prop;
float Ky_int;
float PI_y_feedback(float Ky_P, float Ky_I, float yaw, float yaw_ref) {
  float error_yaw = normalizeAngle(yaw - yaw_ref);
  if (abs(error_yaw) > 0.1) sum_y_error -= error_yaw;  //add the current error to the previous one
  sum_y_error *= 0.98;                                 //leaky integrator

  Ky_prop = Ky_P * error_yaw;   //Proportional part
  Ky_int = Ky_I * sum_y_error;  //Integral part

  int turn_cmd = round(Ky_prop + Ky_int);

  return (turn_cmd);
}


void Travel(int x_command, int turn_command) {
  int l = x_command - turn_command / 2;
  int r = x_command + turn_command / 2;

  if (l >= 0 && r >= 0) {
    analogWrite(M1A, l);
    analogWrite(M1B, 0);
    analogWrite(M2A, r);
    analogWrite(M2B, 0);
  } else if (l < 0 && r >= 0) {
    analogWrite(M1A, 0);
    analogWrite(M1B, -l);
    analogWrite(M2A, r);
    analogWrite(M2B, 0);
  } else if (l >= 0 && r < 0) {
    analogWrite(M1A, l);
    analogWrite(M1B, 0);
    analogWrite(M2A, 0);
    analogWrite(M2B, -r);
  } else {
    analogWrite(M1A, 0);
    analogWrite(M1B, -l);
    analogWrite(M2A, 0);
    analogWrite(M2B, -r);
  }
}






//---------------------------------------- FUNCTIONS USED TO DETERMINE THE LIST OF COMMANDS TO FOLLOW A GIVEN PATH

struct Coordinates {
  double x;
  double y;
};

struct Output {
  char action;      // 'F' for forward, 'B' for backward, 'L' for left, 'R' for right
  double angle;     // angle to turn left or right
  double distance;  // distance to travel forward or backward
};

// Function to calculate distance between two points
double distance(struct Coordinates p1, struct Coordinates p2) {
  return sqrt(pow(p2.x - p1.x, 2) + pow(p2.y - p1.y, 2));
}

// Function to calculate angle between two points without considering initial orientation
double angle(struct Coordinates p1, struct Coordinates p2) {
  double ang = 0;
  double angReturn = 0;
  int angleSign;
  int diffPoint = 1;
  if (distance(p1, p2) < 0.1) {  //Check if p1 and p2 are the same
    diffPoint = 0;
  }
  if ((p2.y - p1.y) < 0) {  //Check if the final angle will be negative or positive
    angleSign = -1;
  } else {
    angleSign = 1;
    diffPoint = 1;
  }
  ang = diffPoint * angleSign * acos(((p2.x - p1.x) * 1 + (p2.y - p1.y) * 0) / (sqrt(pow((p2.x - p1.x), 2) + pow((p2.y - p1.y), 2)) * 1)) * 180 / pi;  //dot product
  angReturn = round(ang);
  return angReturn;
}


// Function to generate commands for the robot
void generateCommands(struct Coordinates points[], int numPoints, struct Output commands[], int* numCommands) {

  // initialization :
  commands[0].action = 'R';  // not relevant
  commands[0].angle = 0;     // robot aligned with the reference axis (x)
  commands[1].action = 'F';  // the robot is forward-facing
  commands[1].distance = 0;  // not relevant

  *numCommands = 2;
  struct Coordinates currentPosition = points[0];
  double previousAngle = 0;

  for (int i = 1; i < numPoints; i++) {  // Calculate distance and angle between current position and next point
    double dist = distance(currentPosition, points[i]);
    double ang = angle(currentPosition, points[i]);

    // Update current position
    currentPosition = points[i];

    // Determine whether to turn left or right, and whether to move forward or backward
    char turnAction;
    char moveAction;
    double turnAngle;

    double newAngle = ang - previousAngle;  //considering initial angle
    while (newAngle > 180) newAngle -= 360;
    while (newAngle < -180) newAngle += 360;

    if ((0 <= newAngle) && (newAngle <= 90)) {
      turnAction = 'L';
      turnAngle = newAngle;
      moveAction = 'F';
      if (commands[*numCommands - 1].action == 'B') moveAction = 'B';
      // Line above : considering if the robot came forward or backward and adjust the direction
    } else if ((90 < newAngle) && (newAngle <= 180)) {
      turnAction = 'R';
      turnAngle = 180 - newAngle;
      moveAction = 'B';
      if (commands[*numCommands - 1].action == 'B') moveAction = 'F';
    } else if ((-90 <= newAngle) && (newAngle < 0)) {
      turnAction = 'R';
      turnAngle = -newAngle;
      moveAction = 'F';
      if (commands[*numCommands - 1].action == 'B') moveAction = 'B';
    } else if ((-180 <= newAngle) && (newAngle < -90)) {
      turnAction = 'L';
      turnAngle = newAngle + 180;
      moveAction = 'B';
      if (commands[*numCommands - 1].action == 'B') moveAction = 'F';
    }

    // Store the turn command
    commands[*numCommands].action = turnAction;
    commands[*numCommands].angle = turnAngle;
    (*numCommands)++;

    // Store the forward/backward command
    commands[*numCommands].action = moveAction;
    commands[*numCommands].distance = dist;
    (*numCommands)++;
    previousAngle = ang;
  }
}
//---------------------------------------- END OF THE PART "FUNCTIONS USED TO DETERMINE THE LIST OF COMMANDS"


// --------------------------------------- NEW FUNCTION yaw_ref and pos_ref

void funct_yaw_ref(struct Output command) {
  if (command.action == 'L') {
    yaw_ref += command.angle;  // Rotation of command.angle° to the left
  } else if (command.action == 'R') {
    yaw_ref -= command.angle;  // Rotation of command.angle° to the right
  }
  yaw_ref = normalizeAngle(yaw_ref);
}

void funct_pos_ref(struct Output command) {
  if (command.action == 'F') {
    pos_ref -= command.distance;  // Positon ref is now +command.distance cm if we press Forward
  } else if (command.action == 'B') {
    pos_ref += command.distance;  // Positon ref is now -command.distance cm if we press Backward
  }
}



//---------------------------------------- PREDIFINIED PATHS

//PATH 0
struct Coordinates path1[numPoints1] = { { 0, 0 }, { 75, 0 }, { 150, 0 }, { 200, 50 }, { 150, 100 }, { 25, 130 }, { 25, 200 }, { -50, 250 }, { -110, 250 }, { -120, 125 }, { -90, 30 }, { 150, 10 }, { 200, 60 }, { 150, 110 }, { 25, 140 }, { 25, 240 }, { -50, 290 }, { -110, 290 }, { -120, 135 }, { -90, 40 }, { 300, 30 } };  // Path 0 : points list
struct Output commands1[2 * numPoints1];                                                                                                                                                                                                                                                                                           // Maximum number of useful commands is twice the number of points minus 2 as commands1[0] and commands2[1] are initializations

//PATH 1
struct Coordinates path2[numPoints2] = { {0, 0}, {50, 0}, {16, 12}, {15, 48}, {-6, 19}, {-40, 29}, {-20, 0}, {-40, -29}, {-6, -19}, {15, -48}, {16, -12}, {50, 0}, {16, 12} };
struct Output commands2[2 * numPoints2];

//PATH 2
struct Coordinates path3[numPoints3] = { { 0, 0 }, { 50, 0 }, { 0, 0 }, { 15, 48 }, { 0, 0 }, { -40, 29 }, { 0, 0 }, { -40, -29 }, { 0, 0 }, { 15, -48 }, { 0, 0 }, { 50, 0 }, { 0, 0 } };  //Path 2
struct Output commands3[2 * numPoints3];

//PATH 3
struct Coordinates path4[numPoints4] = { { 0, 0 }, { 50, 0 }, { 34, 16 }, { 31, 39 }, { 8, 37 }, { -11, 49 }, { -23, 29 }, { -45, 22 }, { -38, 0 }, { -45, -22 }, { -23, -29 }, { -11, -49 }, { 8, -37 }, { 31, -39 }, { 34, -16 }, { 50, 0 }, { 34, 16 } };  //Path 3
struct Output commands4[2 * numPoints4];

//PATH 4
struct Coordinates path5[numPoints5] = { { 0, 0 }, { 50, 0 }, { 5, 9 }, { -25, 43 }, { -10, 0 }, { -25, -43 }, { 5, -9 }, { 50, 0 }, { 5, 9 } };  //Path 4
struct Output commands5[2 * numPoints5];

int numCommands1 = 0, numCommands2 = 0, numCommands3, numCommands4, numCommands5;
int numCommandsChosen = 2;
struct Output* chosenPathCommands;

int* numCmd[5];
struct Output* chosenCommands[5];





// --------------------------------------- HTML

// NEW : new sendcmmd function and new buttons (<div class="container">)

// HTML root page
const char index_html[] PROGMEM = R"rawliteral(
  <!DOCTYPE HTML><html>
  <head>
    <meta name="viewport" content="width=device-width, initial-scale=1">
    <title>PID web tuning</title>
    <style>
      .container {
        display: flex;
        justify-content: center;
        align-items: center;
        height: 10vh;
      }
      .button {
        font-size: 24px;
        padding: 16px;
        margin: 8px;
      }
    </style>
  </head>
  <body>
    <h2>PID web tuning</h2>
    
    <p><span id="textPropValS">Proportional gain for stabilization(current: %PPS%) </span>
    <input type="number" id="KPS" value="%PPS%" min="0" max="100" step="1">
    <button onclick="implement_P_S()">Submit</button></p>

    <p><span id="textPropValM">Proportional gain for motion(current: %PPM%) </span>
    <input type="number" id="KPM" value="%PPM%" min="0" max="100" step="1">
    <button onclick="implement_P_M()">Submit</button></p>
    
    <p><span id="textIntVal">Integral gain (current: %II%) </span>
    <input type="number" id="KI" value="%II%" min="0" max="10" step="0.1">
    <button onclick="implement_I()">Submit</button></p>
    
    <p><span id="textDerValS">Derivative gain for stabilization(current: %DDS%) </span>
    <input type="number" id="KDS" value="%DDS%" min="0" max="100" step="1">
    <button onclick="implement_D_S()">Submit</button></p>

    <p><span id="textDerValM">Derivative gain for motion(current: %DDM%) </span>
    <input type="number" id="KDM" value="%DDM%" min="0" max="100" step="1">
    <button onclick="implement_D_M()">Submit</button></p>
    
    <p><span id="textPitchBiasVal">Pitch Bias (current: %BB%) </span>
    <input type="number" id="PB" value="%BB%" min="-45" max="45" step="0.1">
    <button onclick="implement_B()">Submit</button></p>

    <p><span id="textYawBiasVal">Yaw Bias (current: %YB%) </span>
    <input type="number" id="YB" value="%YB%" min="-180" max="180" step="0.1">
    <button onclick="implement_YB()">Submit</button></p>

    <p><span id="textKPpVal">Pos. Proportional gain (current: %KPp%) </span>
    <input type="number" id="KPp" value="%KPp%" min="0" max="100" step="0.01">
    <button onclick="implement_KpP()">Submit</button></p>

    <p><span id="textKIpVal">Pos. Integral gain (current: %KIp%) </span>
    <input type="number" id="KIp" value="%KIp%" min="0" max="10" step="0.01">
    <button onclick="implement_KpI()">Submit</button></p>

    <p><span id="textKPyVal">Yaw Proportional gain (current: %KPy%) </span>
    <input type="number" id="KPy" value="%KPy%" min="0" max="10" step="0.01">
    <button onclick="implement_KyP()">Submit</button></p>

    <p><span id="textKIyVal">Yaw Integral gain (current: %KIy%) </span>
    <input type="number" id="KIy" value="%KIy%" min="0" max="10" step="0.01">
    <button onclick="implement_KyI()">Submit</button></p>

    <p><span id="textKfDVal">Feed-Forward Derivative gain (current: %Kf_D%) </span>
    <input type="number" id="Kf_D" value="%Kf_D%" min="0" max="30" step="0.01">
    <button onclick="implement_Kf_D()">Submit</button></p>

    <p><span id="textKsPVal">Speed-ref Proportional gain (current: %Ks_P%) </span>
    <input type="number" id="Ks_P" value="%Ks_P%" min="0" max="30" step="0.01">
    <button onclick="implement_Ks_P()">Submit</button></p>



    <p><strong>Orientation</strong></p>
    <p>Yaw: <span id="yaw">0</span>°</p>
    <p>Pitch: <span id="pitch">0</span>°</p>
    <p>Roll: <span id="roll">0</span>°</p>

    <p><strong>Position et vitesse</strong></p>
    <p>Pos: <span id="pos">0</span> cm</p>
    <p>Pos ref: <span id="pos_ref">0</span> cm</p>
    <p>Vitesse: <span id="spd">0</span> cm/s</p>
    <p>Vitesse ref: <span id="spd_ref">0</span> cm/s</p>
    <p>Kp_prop: <span id="Kp_prop">0</span></p>
    <p>Kp_int: <span id="Kp_int">0</span></p>
    <p>pitch_ref: <span id="pitch_ref">0</span> °</p>
    <p>Yaw: <span id="yaw">0</span>°</p>
    <p>Yaw ref: <span id="yaw_ref">0</span>°</p>
    <p>Yaw corrigé: <span id="yaw_corrected">0</span>°</p>



  <p><strong>Debug Contrôleurs</strong></p>
  <p>pitch_cmmd: <span id="pitch_cmmd">0</span></p>
  <p>D_fwd_term: <span id="D_fwd_term">0</span></p>
  <p>speed_ref: <span id="speed_ref">0</span></p>
  <p>pitch_ref: <span id="pitch_ref_debug">0</span></p> <!-- pour éviter conflit avec ancien id -->





    <div class="container">
      <button class="button" onclick="sendcmmd('1')">Path 0</button>
      <button class="button" onclick="sendcmmd('2')">Path 1</button>
    </div>

    <div class="container">
      <button class="button" onclick="sendcmmd('3')">Path 2</button>
      <button class="button" onclick="sendcmmd('4')">Path 3</button>
      <button class="button" onclick="sendcmmd('5')">Path 4</button>
    </div>

    <div class="container">
      <button class="button" onclick="sendcmmd('W')">Forward</button>
    </div>

    <div class="container">
      <button class="button" onclick="sendcmmd('A')">Left</button>
      <button class="button" onclick="sendcmmd('X')">Stop</button>
      <button class="button" onclick="sendcmmd('D')">Right</button>
    </div>

    <div class="container">
      <button class="button" onclick="sendcmmd('S')">Backward</button>
    </div>

  <script>

  function implement_P_S()
  {
    var P_val_S = document.getElementById("KPS").value;
    document.getElementById("textPropValS").innerHTML = "Proportional gain for stabilization(current: " + P_val_S + ") ";
    console.log(P_val_S);
    var xhr = new XMLHttpRequest();
    xhr.open("GET", "/proportionalS?KPS="+P_val_S, true);
    xhr.send();
  }

  function implement_P_M()
  {
    var P_val_M = document.getElementById("KPM").value;
    document.getElementById("textPropValM").innerHTML = "Proportional gain for motion(current: " + P_val_M + ") ";
    console.log(P_val_M);
    var xhr = new XMLHttpRequest();
    xhr.open("GET", "/proportionalM?KPM="+P_val_M, true);
    xhr.send();
  }

  function implement_I()
  {
    var I_val = document.getElementById("KI").value;
    document.getElementById("textIntVal").innerHTML = "Integral gain (current: " + I_val + ") ";
    console.log(I_val);
    var xhr = new XMLHttpRequest();
    xhr.open("GET", "/integral?KI="+I_val, true);
    xhr.send();
  }


  function implement_D_S()
  {
    var D_val_S = document.getElementById("KDS").value;
    document.getElementById("textDerValS").innerHTML = "Derivative gain for stabilization(current: " + D_val_S + ") ";
    console.log(D_val_S);
    var xhr = new XMLHttpRequest();
    xhr.open("GET", "/derivativeS?KDS="+D_val_S, true);
    xhr.send();
  }

  function implement_D_M()
  {
    var D_val_M = document.getElementById("KDM").value;
    document.getElementById("textDerValM").innerHTML = "Derivative gain for motion(current: " + D_val_M + ") ";
    console.log(D_val_M);
    var xhr = new XMLHttpRequest();
    xhr.open("GET", "/derivativeM?KDM="+D_val_M, true);
    xhr.send();
  }

  function implement_B()
  {
    var PitchBias_val = document.getElementById("PB").value;
    document.getElementById("textPitchBiasVal").innerHTML = "Pitch Bias (current: " + PitchBias_val + ") ";
    console.log(PitchBias_val);
    var xhr = new XMLHttpRequest();
    xhr.open("GET", "/pitchbias?PB="+PitchBias_val, true);
    xhr.send();
  }


  function implement_YB()
  {
    var YawBias_val = document.getElementById("YB").value;
    document.getElementById("textYawBiasVal").innerHTML = "Yaw Bias (current: " + YawBias_val + ") ";
    console.log(YawBias_val);
    var xhr = new XMLHttpRequest();
    xhr.open("GET", "/yawbias?YB=" + YawBias_val, true);
    xhr.send();
  }




  function implement_KpP()
  {
    var Kp_P_val = document.getElementById("KPp").value;
    document.getElementById("textKPpVal").innerHTML = "Pos. Proportional gain (current: " + Kp_P_val + ") ";
    console.log(Kp_P_val);
    var xhr = new XMLHttpRequest();
    xhr.open("GET", "/kppos?ET="+Kp_P_val, true);
    xhr.send();
  }

  function implement_KpI()
  {
    var Kp_I_val = document.getElementById("KIp").value;
    document.getElementById("textKIpVal").innerHTML = "Pos. Integral gain (current: " + Kp_I_val + ") ";
    console.log(Kp_I_val);
    var xhr = new XMLHttpRequest();
    xhr.open("GET", "/kipos?ET="+Kp_I_val, true);
    xhr.send();
  }

  function implement_KyP()
  {
    var Ky_P_val = document.getElementById("KPy").value;
    document.getElementById("textKPyVal").innerHTML = "Yaw Proportional gain (current: " + Ky_P_val + ") ";
    console.log(Ky_P_val);
    var xhr = new XMLHttpRequest();
    xhr.open("GET", "/kpyaw?ET="+Ky_P_val, true);
    xhr.send();
  }

  function implement_KyI()
  {
    var Ky_I_val = document.getElementById("KIy").value;
    document.getElementById("textKIyVal").innerHTML = "Yaw Integral gain (current: " + Ky_I_val + ") ";
    console.log(Ky_I_val);
    var xhr = new XMLHttpRequest();
    xhr.open("GET", "/kiyaw?ET="+Ky_I_val, true);
    xhr.send();
  }

  function implement_Kf_D()
  {
    var Kf_D_val = document.getElementById("Kf_D").value;
    document.getElementById("textKfDVal").innerHTML = "Feed-Forward Derivative gain (current: " + Kf_D_val + ") ";
    console.log(Kf_D_val);
    var xhr = new XMLHttpRequest();
    xhr.open("GET", "/kfd?ET="+Kf_D_val, true);
    xhr.send();
  }

  function implement_Ks_P()
  {
    var Ks_P_val = document.getElementById("Ks_P").value;
    document.getElementById("textKsPVal").innerHTML = "Speed-ref Proportional gain (current: " + Ks_P_val + ") ";
    console.log(Ks_P_val);
    var xhr = new XMLHttpRequest();
    xhr.open("GET", "/ksp?ET="+Ks_P_val, true);
    xhr.send();
  }

  function sendcmmd(cmmd)
  {
        var xhr = new XMLHttpRequest();
        xhr.open("GET", "/cmmd?cmd=" + cmmd, true);
        xhr.send();

  }



  setInterval(() => {
  fetch("/angles")
    .then(response => response.json())
    .then(data => {
      document.getElementById("yaw").textContent = data.yaw.toFixed(2);
      document.getElementById("pitch").textContent = data.pitch.toFixed(2);
      document.getElementById("roll").textContent = data.roll.toFixed(2);

      document.getElementById("pos").textContent = data.pos.toFixed(2);
      document.getElementById("pos_ref").textContent = data.pos_ref.toFixed(2);
      document.getElementById("spd").textContent = data.spd.toFixed(2);
      document.getElementById("spd_ref").textContent = data.spd_ref.toFixed(2);

      document.getElementById("Kp_prop").textContent = data.Kp_prop.toFixed(2);
      document.getElementById("Kp_int").textContent = data.Kp_int.toFixed(2);
      document.getElementById("pitch_ref").textContent = data.pitch_ref.toFixed(2); 

      document.getElementById("pitch_cmmd").textContent = data.pitch_cmmd.toFixed(2);
      document.getElementById("D_fwd_term").textContent = data.D_fwd_term.toFixed(2);
      document.getElementById("speed_ref").textContent = data.speed_ref.toFixed(2);
      document.getElementById("pitch_ref_debug").textContent = data.pitch_ref.toFixed(2); 


      document.getElementById("yaw").textContent = data.yaw.toFixed(2);
      document.getElementById("yaw_ref").textContent = data.yaw_ref.toFixed(2);
      document.getElementById("yaw_corrected").textContent = data.yaw_corrected.toFixed(2);



    })
    .catch(error => console.error("Erreur angles:", error));
  }, 500);


  </script>
  </body>
  </html>
  )rawliteral";


// Replaces placeholder with button section in your web page
String processor(const String& var) {
  if (var == "PPS") {
    return P_val_S;
  } else if (var == "PPM") {
    return P_val_M;
  } else if (var == "II") {
    return I_val;
  } else if (var == "DDS") {
    return D_val_S;
  } else if (var == "DDM") {
    return D_val_M;
  } else if (var == "BB") {
    return PitchBias_val;
  } else if (var == "YB") {
    return YawBias_val;
  } else if (var == "KPp") {
    return Kp_P_val;
  } else if (var == "KIp") {
    return Kp_I_val;
  } else if (var == "KPy") {
    return Ky_P_val;
  } else if (var == "KIy") {
    return Ky_I_val;
  } else if (var == "KfD") {
    return Kf_D_val;
  } else if (var == "KsP") {
    return Ks_P_val;
  }

  return String();
}




// Initialisation du système
void setup() {

  yaw_bias = ypr.yaw;

  generateCommands(path1, numPoints1, commands1, &numCommands1);
  generateCommands(path2, numPoints2, commands2, &numCommands2);
  generateCommands(path3, numPoints3, commands3, &numCommands3);
  generateCommands(path4, numPoints4, commands4, &numCommands4);
  generateCommands(path5, numPoints5, commands5, &numCommands5);

  // --------------------------------------- PATH COMMANDS GENERATED

  numCmd[0] = &numCommands1;
  numCmd[1] = &numCommands2;
  numCmd[2] = &numCommands3;
  numCmd[3] = &numCommands4;
  numCmd[4] = &numCommands5;

  chosenCommands[0] = &commands1[0];
  chosenCommands[1] = &commands2[0];
  chosenCommands[2] = &commands3[0];
  chosenCommands[3] = &commands4[0];
  chosenCommands[4] = &commands5[0];


  Serial.begin(115200);
  while (!Serial) delay(10);
  delay(1000);

  //ESP32Encoder::useInternalWeakPullResistors = UP; // Optionnel, dépend de ton câblage
  encoder1.attachFullQuad(A1, A2);
  encoder2.attachFullQuad(A3, A4);
  encoder1.setCount(0);
  encoder2.setCount(0);

  delay(100);
  // Setup BNO08x sensor
  Serial.println("Initialisation du capteur BNO08x...");

  while (!bno08x.begin_I2C()) {
    Serial.println("Failed to initialize BNO08x");
    delay(10);
  }
  Serial.println("BNO08x initialized");

  // Activation du rapport pour récupérer les données d'orientation
  if (!bno08x.enableReport(SH2_ARVR_STABILIZED_RV, 5000)) {
    Serial.println("Erreur : Impossible d'activer le rapport d'orientation !");
  }


  // Setup WiFi Connection
  WiFi.begin(ssid, password);
  Serial.println("Connexion au WiFi...");

  int attempts = 0;
  while (WiFi.status() != WL_CONNECTED) {
    delay(50);
    //Serial.print("."); // Affiche un point toutes les 500ms pour voir la progression
    //attempts++;
    Serial.println(WiFi.status());
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\n Connecté au WiFi !");
    Serial.print(" Adresse IP: ");
    Serial.println(WiFi.localIP());  // Affiche l'adresse IP du module
  } else {
    Serial.println("\n Échec de connexion !");
  }

  pinMode(M1A, OUTPUT);
  pinMode(M1B, OUTPUT);
  pinMode(M2A, OUTPUT);
  pinMode(M2B, OUTPUT);


  // Server Initialisation
  server.on("/", HTTP_GET, [](AsyncWebServerRequest* request) {
    request->send_P(200, "text/html", index_html, processor);
  });

  // Send a GET request to <ESP_IP>/proportional?KP=<inputMessage>
  server.on("/proportionalS", HTTP_GET, [](AsyncWebServerRequest* request) {
    String inputMessage;
    // GET input1 value on <ESP_IP>/proportional?KP=<inputMessage>
    if (request->hasParam(P_input_S)) {
      inputMessage = request->getParam(P_input_S)->value();
      P_val_S = inputMessage;
      K_P_stable = P_val_S.toFloat();
    } else {
      inputMessage = "No message sent";
    }
    request->send(200, "text/plain", "OK");
  });

  server.on("/proportionalM", HTTP_GET, [](AsyncWebServerRequest* request) {
    String inputMessage;
    // GET input1 value on <ESP_IP>/proportional?KP=<inputMessage>
    if (request->hasParam(P_input_M)) {
      inputMessage = request->getParam(P_input_M)->value();
      P_val_M = inputMessage;
      K_P_move = P_val_M.toFloat();
    } else {
      inputMessage = "No message sent";
    }
    request->send(200, "text/plain", "OK");
  });

  server.on("/integral", HTTP_GET, [](AsyncWebServerRequest* request) {
    String inputMessage;
    // GET input1 value on <ESP_IP>/proportional?KP=<inputMessage>
    if (request->hasParam(I_input)) {
      inputMessage = request->getParam(I_input)->value();
      I_val = inputMessage;
      K_I = I_val.toFloat();
    } else {
      inputMessage = "No message sent";
    }
    request->send(200, "text/plain", "OK");
  });

  server.on("/derivativeS", HTTP_GET, [](AsyncWebServerRequest* request) {
    String inputMessage;
    // GET input1 value on <ESP_IP>/proportional?KP=<inputMessage>
    if (request->hasParam(D_input_S)) {
      inputMessage = request->getParam(D_input_S)->value();
      D_val_S = inputMessage;
      K_D_stable = D_val_S.toFloat();
    } else {
      inputMessage = "No message sent";
    }
    request->send(200, "text/plain", "OK");
  });

  server.on("/derivativeM", HTTP_GET, [](AsyncWebServerRequest* request) {
    String inputMessage;
    // GET input1 value on <ESP_IP>/proportional?KP=<inputMessage>
    if (request->hasParam(D_input_M)) {
      inputMessage = request->getParam(D_input_M)->value();
      D_val_M = inputMessage;
      K_D_move = D_val_M.toFloat();
    } else {
      inputMessage = "No message sent";
    }
    request->send(200, "text/plain", "OK");
  });

  // Route for updating Kp_P
  server.on("/kppos", HTTP_GET, [](AsyncWebServerRequest* request) {
    if (request->hasParam("ET")) {
      Kp_P = request->getParam("ET")->value().toFloat();
      Kp_P_val = String(Kp_P);
    }
    request->send(200);
  });

  // Route for updating Kp_I
  server.on("/kipos", HTTP_GET, [](AsyncWebServerRequest* request) {
    if (request->hasParam("ET")) {
      Kp_I = request->getParam("ET")->value().toFloat();
      Kp_I_val = String(Kp_I);
    }
    request->send(200);
  });

  // Route for updating Ky_P
  server.on("/kpyaw", HTTP_GET, [](AsyncWebServerRequest* request) {
    if (request->hasParam("ET")) {
      Ky_P = request->getParam("ET")->value().toFloat();
      Ky_P_val = String(Ky_P);
    }
    request->send(200);
  });

  // Route for updating Ky_I
  server.on("/kiyaw", HTTP_GET, [](AsyncWebServerRequest* request) {
    if (request->hasParam("ET")) {
      Ky_I = request->getParam("ET")->value().toFloat();
      Ky_I_val = String(Ky_I);
    }
    request->send(200);
  });

  // Route for updating Kf_D
  server.on("/kfd", HTTP_GET, [](AsyncWebServerRequest* request) {  // NEW!
    String inputMessage;
    if (request->hasParam("ET")) {
      Kf_D = request->getParam("ET")->value().toFloat();
      Kf_D_val = String(Kf_D);
    }
    request->send(200);
  });

  // Route for updating Ks_P
  server.on("/ksp", HTTP_GET, [](AsyncWebServerRequest* request) {  // NEW!
    String inputMessage;
    if (request->hasParam("ET")) {
      Ks_P = request->getParam("ET")->value().toFloat();
      Ks_P_val = String(Ks_P);
    }
    request->send(200);
  });


  server.on("/yawbias", HTTP_GET, [](AsyncWebServerRequest* request) {
    String inputMessage;
    if (request->hasParam("YB")) {
      inputMessage = request->getParam("YB")->value();
      YawBias_val = inputMessage;
      yaw_bias = YawBias_val.toFloat();
    } else {
      inputMessage = "No message sent";
    }
    request->send(200, "text/plain", "OK");
  });



  // Send a GET request to <ESP_IP>/pitchbias?PB=<inputMessage>
  server.on("/pitchbias", HTTP_GET, [](AsyncWebServerRequest* request) {
    String inputMessage;
    // GET input1 value on <ESP_IP>/pitchbias?PB=<inputMessage>
    if (request->hasParam(PB_input)) {
      inputMessage = request->getParam(PB_input)->value();
      PitchBias_val = inputMessage;
      pitch_bias = PitchBias_val.toFloat();
    } else {
      inputMessage = "No message sent";
    }
    request->send(200, "text/plain", "OK");
  });


  // Commands
  server.on("/cmmd", HTTP_GET, [](AsyncWebServerRequest* request) {
    String inputMessage;
    if (request->hasParam("cmd")) {
      inputMessage = request->getParam("cmd")->value();

      if (inputMessage == "W") {
        pos_ref += 50;  // Positon ref if now +50 cm if we press Forward
        start = true;
      } else if (inputMessage == "S") {
        pos_ref -= 50;  // Positon ref if now -50 cm if we press Backward
        start = true;
      } else if (inputMessage == "X") {
        reset = true;  // Reset all quantities related to segway position to 0 and stop the segway
        numCommandsChosen = 0;
        //start = false;
      } else if (inputMessage == "A") {
        yaw_ref += 90;  // Rotation of 90° to the left
        yaw_ref = normalizeAngle(yaw_ref);
        start = true;
      } else if (inputMessage == "D") {
        yaw_ref -= 90;  // Rotation of 90° to the right
        yaw_ref = normalizeAngle(yaw_ref);
        start = true;
      }
      
      else if (inputMessage == "1") { //PATH0: RACE
        chosenPathCommands = chosenCommands[0];
        numCommandsChosen = *numCmd[0];
        start = true;  
        cntr_yaw = 2;
        cntr_pos = 3;

      } else if (inputMessage == "2") { //PATH 1
        chosenPathCommands = chosenCommands[1];
        numCommandsChosen = *numCmd[1];
        start = true;  
        cntr_yaw = 2;
        cntr_pos = 3;
  
      } else if (inputMessage == "3") { //PATH 2
        chosenPathCommands = chosenCommands[2];
        numCommandsChosen = *numCmd[2];
        start = true;  
        cntr_yaw = 2;
        cntr_pos = 3;

      } else if (inputMessage == "4") { //PATH 3
        chosenPathCommands = chosenCommands[3];
        numCommandsChosen = *numCmd[3];
        start = true;  
        cntr_yaw = 2;
        cntr_pos = 3;

      } else if (inputMessage == "5") { //PATH 4
        chosenPathCommands = chosenCommands[4];
        numCommandsChosen = *numCmd[4];
        start = true;  
        cntr_yaw = 2;
        cntr_pos = 3;
      }
    }
    request->send(200, "text/plain", "OK");
  });

  server.on("/angles", HTTP_GET, [](AsyncWebServerRequest* request) {
    String json = "{";
    json += "\"yaw\":" + String(ypr.yaw, 2) + ",";
    json += "\"pitch\":" + String(ypr.pitch, 2) + ",";
    json += "\"roll\":" + String(ypr.roll, 2) + ",";
    json += "\"pos\":" + String(pos, 2) + ",";
    json += "\"pos_ref\":" + String(pos_ref, 2) + ",";
    json += "\"spd\":" + String(spd, 2) + ",";
    json += "\"spd_ref\":" + String(spd_ref, 2) + ",";
    json += "\"Kp_prop\":" + String(Kp_prop, 2) + ",";
    json += "\"Kp_int\":" + String(Kp_int, 2) + ",";
    json += "\"pitch_ref\":" + String(pitch_ref, 2);
    json += ",\"pitch_cmmd\":" + String(pitch_ref, 2);
    json += ",\"D_fwd_term\":" + String(D_fwd_term, 2);
    json += ",\"speed_ref\":" + String(spd_ref, 2);
    json += ",\"yaw_ref\":" + String(yaw_ref, 2);
    json += ",\"yaw_corrected\":" + String(yaw_corrected, 2);

    //json += "\"yaw\":" + String(ypr.yaw, 2);
    json += "}";
    request->send(200, "application/json", json);
  });



  server.begin();

  // ---
}



// ===== LOOP =====
void loop() {


  // Loop Time Determination
  unsigned long currentTime = micros();
  deltaTime = currentTime - previousTime;
  previousTime = currentTime;


  // Reset Protocol
  if (reset) {
    // Remise à zéro des encodeurs
    encoder1.setCount(0);
    encoder2.setCount(0);

    // Remise à zéro des consignes
    pos_ref = 0;
    yaw_ref = 0;
    rad1 = 0;
    rad2 = 0;
    pos_1 = 0;
    pos_2 = 0;
    pos = 0;
    yaw = 0;

    // Réinitialisation des erreurs PID
    sum_error = 0;
    sum_p_error = 0;
    sum_y_error = 0;
    pitch_err = 0;
    pre_error = 0;

    // Remettre l'état initial
    start = false;

    pitch_ref = 0; 
    yaw_cmmd = 0;

    cntr_yaw = 2;
    cntr_pos = 3;

    // Arrêter les moteurs
    Travel(0, 0);
    delay(50); // pause de stabilisation 

    // Fin du reset
    reset = false;
  }



  // Sensor Sanity-Check
  if (bno08x.wasReset()) {
    Serial.println("Sensor was reset");
  }

  sh2_SensorValue_t sensorValue;
  if (bno08x.getSensorEvent(&sensorValue)) {
    quaternionToEuler(sensorValue.un.arvrStabilizedRV.real, sensorValue.un.arvrStabilizedRV.i, sensorValue.un.arvrStabilizedRV.j, sensorValue.un.arvrStabilizedRV.k, &ypr);
  }



  // ====== POSITIONS SEGWAY ======
  // Lecture encodeurs
  rad1 = -(encoder1.getCount() / 4.0) * 2.0 * pi / (encoder_PPR * gear_ratio);
  rad2 = (encoder2.getCount() / 4.0) * 2.0 * pi / (encoder_PPR * gear_ratio);

  // Positions des roues
  pos_1 = rad1 * R;
  pos_2 = rad2 * R;

  // Position moyenne (en cm)
  pos = (pos_1 + pos_2) / 2.0;

  // Yaw estimé (en degrés)
  yaw = (pos_1 - pos_2) / (2.0 * rayon) * 360.0 / (2.0 * pi);
  spd = (pos - pos_prev) / (deltaTime / 1000000.0);  

  pos_prev = pos;


  if (numCommandsChosen > 2) {
    start = true;
    if (cntr_yaw == 2) {
      funct_yaw_ref(*(chosenPathCommands + cntr_yaw));  //[0] and [1] are ignored as they are initializations (cntr_yaw_pos starts at 2)
      cntr_yaw += 2;
    }
    if ((abs(normalizeAngle(yaw_corrected - yaw_ref)) < 2) && cntr_pos == 3) {
      funct_pos_ref(*(chosenPathCommands + cntr_pos));
      cntr_pos += 2;
    }
    if ((abs(pos - pos_ref) < 1.5) && (cntr_yaw < cntr_pos) && (cntr_yaw < numCommandsChosen)) {  //When position error is small, the segway is at the correct position so it starts to turn in the direction of the next point
      funct_yaw_ref(*(chosenPathCommands + cntr_yaw));
      cntr_yaw += 2;
    }
    if ((abs(normalizeAngle(yaw_corrected - yaw_ref)) < 2) && (cntr_pos < cntr_yaw) && (cntr_pos < numCommandsChosen)) {  //When yaw error is small, the segway is at the correct angle so it starts to move in the direction of the next point
      funct_pos_ref(*(chosenPathCommands + cntr_pos));
      cntr_pos += 2;
    }
    if ((cntr_yaw == numCommandsChosen) && (cntr_pos == numCommandsChosen + 1) && (abs(pos - pos_ref) < 1.5)) {
      reset = true;
    }
  }





  // Determination of segway status => type of stability mode
  if (start) {
    K_P = K_P_move;
    K_D = K_D_move;
    K_I = K_I_move;

  } else {
    K_P = K_P_stable;
    K_D = K_D_stable;
    K_I = K_I_stable;
  }


  D_fwd_term = D_fwd_pitch_ref(Kf_D, pos_ref);
  spd_ref = P_spd_ref(Ks_P, pos, pos_ref);
  pitch_ref = PI_p_feedback(Kp_P, Kp_I, spd, spd_ref) + D_fwd_term;

  float pitch = ypr.pitch - pitch_bias;  // Récupération de l'angle d'inclinaison
  pitch_err = pitch - pitch_ref;
  yaw_corrected = ypr.yaw - yaw_bias;

  // Optionnel : remap pour rester dans [-180, 180]
  if (yaw_corrected > 180) yaw_corrected -= 360;
  if (yaw_corrected < -180) yaw_corrected += 360;


  x_cmmd = PID_feedback(pitch_err, start ? K_P_move : K_P_stable, K_I, start ? K_D_move : K_D_stable);
  yaw_cmmd = PI_y_feedback(Ky_P, Ky_I, yaw_corrected, yaw_ref);

  int avail_turn = (255 - abs(x_cmmd)) * 2;
  if (abs(yaw_cmmd) > avail_turn) yaw_cmmd = (yaw_cmmd > 0 ? 1 : -1) * avail_turn;



  if (abs(pitch) < 50) {  // Si l'angle est raisonnable, appliquer la correction
    Travel(x_cmmd, yaw_cmmd);
  } else {
    Travel(0, 0);  // Stop both motors
  }


  // Time Measurement and Incrementation
  loopTime = (micros() - previousTime) / 1000;
  if (loopTime < 10) { delay(10 - loopTime); }
  
}
