/* ============= MAIN PROGRAM FOR THE SLAVE CONTROLLER ============= */

/* 
KEY THINGS TO NOTE: //Put these into a variable
- ..._DIR = HIGH = CW rotation: conveyor moves forward, blade goes down, claws open, and rolling pin spins the right way
*/

/* ============= PIN ASSIGNMENTS ============= */ 
const int LS_TOP = 2;
const int LS_BOTTOM = 3;
const int MOT_DR_RICE_EN = 22;
const int MOT_DR_RICE_STEP = 23;
const int MOT_DR_RICE_DIR = 24;
const int MOT_DR_CLAW_EN = 33;
const int MOT_DR_CLAW_STEP = 34;
const int MOT_DR_CLAW_DIR = 35;
const int MOT_DR_SLICE_EN = 38;
const int MOT_DR_SLICE_STEP = 39;
const int MOT_DR_SLICE_DIR = 40;

/* ============= TUNING PARAMETERS ============= */
const unsigned long RICE_STEP_INTERVAL = 1700; // speed of rice roller
const unsigned long CLAW_STEP_INTERVAL = 900; // speed of claw rollers
const unsigned long SLICE_STEP_INTERVAL = 900; // speed of slicer
const int SERIAL_TIMEOUT = 50; // how long [ms] a Serial blocking function will wait before giving up
const int NUM_PULSES = 488; // how many pulses are needed to open/close claws

/* ============= INITIALIZE VARIABLES/OBJECTS ============= */
#define MOT_DR_EN_ON LOW // a digital LOW signal to a motor's EN bit turns it ON
#define MOT_DR_EN_OFF HIGH // a digital HIGH signal to a motor's EN bit turns it OFF
#define MOT_DR_RICE_ROLLING HIGH // a digital HIGH signal makes the rolling pin spin the right way
#define MOT_DR_CLAW_OPEN HIGH // a digital HIGH signal makes the claws open
#define MOT_DR_CLAW_CLOSE LOW // a digital LOW signal makes the claws close
#define MOT_DR_SLICE_DOWN HIGH // a digital HIGH signal makes the slicer go down
#define MOT_DR_SLICE_UP LOW // a digital LOW signal makes the slicer go up

bool ACTIVE_LS_TOP = false; // flag that tell you if top limit switch was met (active HIGH)
bool ACTIVE_LS_BOTTOM = false; // flag that tell you if bottom limit switch was met (active HIGH)
bool ACTIVE_START_RICE = false; // flag that tells you if the "START RICE" message was received
bool ACTIVE_STOP_RICE = false; // flag that tells you if the "STOP RICE" message was received
bool ACTIVE_CLOSE_CLAWS = false; // flag that tells you if the "CLOSE CLAWS" message was received
bool ACTIVE_START_SLICER = false; // flag that tells you if the "START SLICER" message was received
bool ACTIVE_OPEN_CLAWS = false; // flag that tells you if the "OPEN CLAWS" message was received

enum State { // gives a number to each state of the system
  ST_IDLE,
  ST_START_RICE_ROLLING,
  ST_CONFIRM_RICE_STOPPED,
  ST_CLOSE_CLAWS,
  ST_CONFIRM_CLOSED_CLAWS,
  ST_MOVE_SLICER_DOWN,
  ST_MOVE_SLICER_UP,
  ST_CONFIRM_SLICER_DONE,
  ST_OPEN_CLAWS,
  ST_CONFIRM_OPENED_CLAWS
};

State currentState; // the actual current state of the system
bool stepLevel = false; // boolean that will be toggled and written to the STEP bit to create pulses
unsigned long timeLastStep = 0; // long that measures the time between the pulses
int countPulses = 0;

/* ============= SETUP ============= */
void setup() {
  // Initialize Serial monitor communication, and Master/Slave Arduino communication
  Serial.begin(115200);
  Serial3.begin(115200);
  Serial3.setTimeout(SERIAL_TIMEOUT);

  // Set input pins
  pinMode(LS_TOP, INPUT_PULLUP);
  pinMode(LS_BOTTOM, INPUT_PULLUP);

  // Set output pins
  pinMode(MOT_DR_RICE_EN, OUTPUT);
  pinMode(MOT_DR_RICE_STEP, OUTPUT);
  pinMode(MOT_DR_RICE_DIR, OUTPUT);
  pinMode(MOT_DR_CLAW_EN, OUTPUT);
  pinMode(MOT_DR_CLAW_STEP, OUTPUT);
  pinMode(MOT_DR_CLAW_DIR, OUTPUT);
  pinMode(MOT_DR_SLICE_EN, OUTPUT);
  pinMode(MOT_DR_SLICE_STEP, OUTPUT);
  pinMode(MOT_DR_SLICE_DIR, OUTPUT);

  // Set initial startup outputs
  digitalWrite(MOT_DR_RICE_EN, MOT_DR_EN_OFF);
  digitalWrite(MOT_DR_RICE_STEP, LOW);
  digitalWrite(MOT_DR_RICE_DIR, MOT_DR_RICE_ROLLING);
  digitalWrite(MOT_DR_CLAW_EN, MOT_DR_EN_OFF);
  digitalWrite(MOT_DR_CLAW_STEP, LOW);
  digitalWrite(MOT_DR_CLAW_DIR, MOT_DR_CLAW_CLOSE);
  digitalWrite(MOT_DR_SLICE_EN, MOT_DR_EN_OFF);
  digitalWrite(MOT_DR_SLICE_STEP, LOW);
  digitalWrite(MOT_DR_SLICE_DIR, MOT_DR_SLICE_DOWN);

  // Clear Serial3 buffer just in case
  delay(100); // let Master Arduino boot up
  while (Serial3.available() > 0) { // discard anything already received
    Serial3.read();
  }

  // System begins in the IDLE state
  changeState(ST_IDLE);
}

/* ============= MAIN LOOP ============= */
void loop() {
  // Reads every input into the Arduino and stores them in a variable
  updateVariables();

  // Runs every loop; meant for recurring outputs within a state
  switch (currentState) {
    case ST_IDLE:
      if (ACTIVE_START_RICE) changeState(ST_START_RICE_ROLLING); // if "START RICE" message received, move onto ST_START_RICE_ROLLING state
      else if (ACTIVE_CLOSE_CLAWS) changeState(ST_CLOSE_CLAWS); // if "CLOSE CLAWS" message received, move onto ST_CLOSE_CLAWS state
      else if (ACTIVE_START_SLICER) changeState(ST_MOVE_SLICER_DOWN); // if "START SLICER" message received, move onto ST_MOVE_SLICER_DOWN state
      else if (ACTIVE_OPEN_CLAWS) changeState(ST_OPEN_CLAWS); // if "OPEN CLAWS" message received, move onto ST_OPEN_CLAWS state
      break;

    case ST_START_RICE_ROLLING:
      if (ACTIVE_STOP_RICE) changeState(ST_CONFIRM_RICE_STOPPED); // if "STOP RICE" message received, move onto ST_CONFIRM_RICE_STOPPED state
      else if (micros() - timeLastStep >= RICE_STEP_INTERVAL) { // toggle the stepLevel bool being sent to STEP bit to create pulses every RICE_STEP_INTERVAL microseconds
        stepOnce(MOT_DR_RICE_STEP, RICE_STEP_INTERVAL);
      }
      break;

    case ST_CONFIRM_RICE_STOPPED:
      changeState(ST_IDLE); // move onto ST_IDLE state
      break;

    case ST_CLOSE_CLAWS:
      if (countPulses >= NUM_PULSES) changeState(ST_CONFIRM_CLOSED_CLAWS); // once the pulse count surpasses the number of pulses required to make the claw close, move onto ST_CONFIRM_CLOSED_CLAWS state
      else if (micros() - timeLastStep >= CLAW_STEP_INTERVAL) { // toggle the stepLevel bool being sent to STEP bit to create pulses every CLAW_STEP_INTERVAL microseconds
        stepOnce(MOT_DR_CLAW_STEP, CLAW_STEP_INTERVAL);
        countPulses++;
      }
      break;

    case ST_CONFIRM_CLOSED_CLAWS:
      changeState(ST_IDLE); // move onto ST_IDLE state
      break;

    case ST_MOVE_SLICER_DOWN:
      if (ACTIVE_LS_BOTTOM) changeState(ST_MOVE_SLICER_UP); // if LS_BOTTOM is pressed, move onto ST_MOVE_SLICER_UP state
      else if (micros() - timeLastStep >= SLICE_STEP_INTERVAL) { // toggle the stepLevel bool being sent to STEP bit to create pulses every SLICE_STEP_INTERVAL microseconds
        stepOnce(MOT_DR_SLICE_STEP, SLICE_STEP_INTERVAL);
      }
      break;

    case ST_MOVE_SLICER_UP:
      if (ACTIVE_LS_TOP) changeState(ST_CONFIRM_SLICER_DONE); // if LS_TOP is pressed, move onto ST_CONFIRM_SLICER_DONE state
      else if (micros() - timeLastStep >= SLICE_STEP_INTERVAL) { // toggle the stepLevel bool being sent to STEP bit to create pulses every SLICE_STEP_INTERVAL microseconds
        stepOnce(MOT_DR_SLICE_STEP, SLICE_STEP_INTERVAL);
      }
      break;

    case ST_CONFIRM_SLICER_DONE:
      changeState(ST_IDLE); // move onto ST_IDLE state
      break;

    case ST_OPEN_CLAWS:
      if (countPulses >= NUM_PULSES) changeState(ST_CONFIRM_OPENED_CLAWS); // once the pulse count surpasses the number of pulses required to make the claw open, move onto ST_CONFIRM_OPENED_CLAWS state
      else if (micros() - timeLastStep >= CLAW_STEP_INTERVAL) { // toggle the stepLevel bool being sent to STEP bit to create pulses every CLAW_STEP_INTERVAL microseconds
        stepOnce(MOT_DR_CLAW_STEP, CLAW_STEP_INTERVAL);
        countPulses++;
      }
      break;

    case ST_CONFIRM_OPENED_CLAWS:
      changeState(ST_IDLE); // move onto ST_IDLE state
      break;

  }
}

/* ============= CHANGE STATE FUNCTION ============= */
void changeState(State nextState) {
  currentState = nextState; // update the current state to what we just changed it to

  // Runs once when the entry condition is true; meant for one-time actions that occur only upon state entry
  switch (currentState) {
    case ST_IDLE:
      Serial.println("ST_IDLE: Idling...");
      digitalWrite(MOT_DR_RICE_EN, MOT_DR_EN_OFF); // rice roller is turned off during IDLE state to save energy (holding torque not needed)
      digitalWrite(MOT_DR_RICE_STEP, LOW);
      digitalWrite(MOT_DR_RICE_DIR, MOT_DR_RICE_ROLLING);
      digitalWrite(MOT_DR_CLAW_EN, MOT_DR_EN_ON); 
      digitalWrite(MOT_DR_CLAW_STEP, LOW);
      digitalWrite(MOT_DR_CLAW_DIR, MOT_DR_CLAW_CLOSE);
      digitalWrite(MOT_DR_SLICE_EN, MOT_DR_EN_ON);
      digitalWrite(MOT_DR_SLICE_STEP, LOW);
      digitalWrite(MOT_DR_SLICE_DIR, MOT_DR_SLICE_DOWN);
      break;
      
    case ST_START_RICE_ROLLING:
      Serial.println("ST_START_RICE_ROLLing: Starting rice roller...");
      Serial3.println("ACK START RICE"); // send acknowledgement to Master

      stepLevel = false; // stepLevel bool is reset to false;
      digitalWrite(MOT_DR_RICE_EN, MOT_DR_EN_ON); // ensure EN bit is ON
      digitalWrite(MOT_DR_RICE_STEP, stepLevel); // STEP is reset to LOW to begin
      digitalWrite(MOT_DR_RICE_DIR, MOT_DR_RICE_ROLLING); // ensure DIR bit is set to roll the right way
      timeLastStep = micros(); //timeLastStep is reset to current time
      break;
      
    case ST_CONFIRM_RICE_STOPPED:
      Serial.println("ST_CONFIRM_RICE_STOPPED: Stopping rice roller...");
      Serial3.println("ACK STOP RICE");
      break;
      
    case ST_CLOSE_CLAWS:
      Serial.println("ST_CLOSE_CLAWS: Closing claws...");
      Serial3.println("ACK CLOSE CLAWS"); // send acknowledgement to Master

      stepLevel = false; // stepLevel bool is reset to false;
      digitalWrite(MOT_DR_CLAW_EN, MOT_DR_EN_ON); // ensure EN bit is ON
      digitalWrite(MOT_DR_CLAW_STEP, stepLevel); // STEP is reset to LOW to begin
      digitalWrite(MOT_DR_CLAW_DIR, MOT_DR_CLAW_CLOSE); // DIR bit is set to close claws
      timeLastStep = micros(); // timeLastStep is reset to current time
      countPulses = 0; // count of pulses is reset to 0
      break;
      
    case ST_CONFIRM_CLOSED_CLAWS:
      Serial.println("ST_CONFIRM_CLOSED_CLAWS: Confirming claws are closed...");
      Serial3.println("DONE CLOSE CLAWS"); // send command to Master
      break;
      
    case ST_MOVE_SLICER_DOWN:
      Serial.println("ST_MOVE_SLICER_DOWN: Lowering slicer...");
      Serial3.println("ACK START SLICER"); // send acknowledgement to Master

      stepLevel = false; // stepLevel bool is reset to false;
      digitalWrite(MOT_DR_SLICE_EN, MOT_DR_EN_ON); // ensure EN bit is ON
      digitalWrite(MOT_DR_SLICE_STEP, stepLevel); // STEP is reset to LOW to begin
      digitalWrite(MOT_DR_SLICE_DIR, MOT_DR_SLICE_DOWN); // DIR bit is set to lower slicer
      timeLastStep = micros(); // timeLastStep is reset to current time
      break;
      
    case ST_MOVE_SLICER_UP:
      Serial.println("ST_MOVE_SLICER_UP: Raising slicer...");

      stepLevel = false; // stepLevel bool is reset to false;
      digitalWrite(MOT_DR_SLICE_EN, MOT_DR_EN_ON); // ensure EN bit is ON
      digitalWrite(MOT_DR_SLICE_STEP, stepLevel); // STEP is reset to LOW to begin
      digitalWrite(MOT_DR_SLICE_DIR, MOT_DR_SLICE_UP); // DIR bit is set to raise slicer
      timeLastStep = micros(); // timeLastStep is reset to current time
      break;
      
    case ST_CONFIRM_SLICER_DONE:
      Serial.println("ST_CONFIRM_SLICER_DONE: Confirming slicer is back up...");
      Serial3.println("DONE SLICER"); // send command to Master
      break;
      
    case ST_OPEN_CLAWS:
      Serial.println("ST_OPEN_CLAWS: Opening claws...");
      Serial3.println("ACK OPEN CLAWS"); // send acknowledgement to Master

      stepLevel = false; // stepLevel bool is reset to false;
      digitalWrite(MOT_DR_CLAW_EN, MOT_DR_EN_ON); // ensure EN bit is ON
      digitalWrite(MOT_DR_CLAW_STEP, stepLevel); // STEP is reset to LOW to begin
      digitalWrite(MOT_DR_CLAW_DIR, MOT_DR_CLAW_OPEN); // DIR bit is set to open claws
      timeLastStep = micros(); // timeLastStep is reset to current time
      countPulses = 0; // count of pulses is reset to 0
      break;
      
    case ST_CONFIRM_OPENED_CLAWS:
      Serial.println("ST_CONFIRM_OPENED_CLAWS: Confirming claws are opened...");
      Serial3.println("DONE OPEN CLAWS"); // send command to Master
      break;
      
  }
}

/* ============= UPDATE VARIABLES FUNCTION ============= */
void updateVariables() {
  ACTIVE_LS_TOP = (digitalRead(LS_TOP) == HIGH); // flag that tell you if top limit switch as met (active HIGH)
  ACTIVE_LS_BOTTOM = (digitalRead(LS_BOTTOM) == HIGH); // flag that tell you if bottom limit switch as met (active HIGH)

  clearSerialFlags();
  if (Serial3.available() > 0) {
    String msg = Serial3.readStringUntil('\n');
    msg.trim();
    if (msg == "START RICE") ACTIVE_START_RICE = true;
    else if (msg == "STOP RICE") ACTIVE_STOP_RICE = true;
    else if (msg == "CLOSE CLAWS") ACTIVE_CLOSE_CLAWS = true;
    else if (msg == "OPEN CLAWS") ACTIVE_OPEN_CLAWS = true;
    else if (msg == "START SLICER") ACTIVE_START_SLICER = true;
  } 
}

/* ============= CLEAR SERIAL FLAGS FUNCTION ============= */
void clearSerialFlags() {
  ACTIVE_START_RICE = false; // flag that tells you if the "START RICE" message was received
  ACTIVE_STOP_RICE = false; // flag that tells you if the "STOP RICE" message was received
  ACTIVE_CLOSE_CLAWS = false; // flag that tells you if the "CLOSE CLAWS" message was received
  ACTIVE_START_SLICER = false; // flag that tells you if the "START SLICER" message was received
  ACTIVE_OPEN_CLAWS = false; // flag that tells you if the "OPEN CLAWS" message was received
}

/* ============= STEP ONCE FUNCTION ============= */
void stepOnce(int motorPin, unsigned long stepInterval) {
  timeLastStep = timeLastStep + stepInterval;
  stepLevel = !stepLevel;
  digitalWrite(motorPin, stepLevel);
}
