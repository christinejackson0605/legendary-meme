# legendary-meme
//=====================================================================
//  Room controller - register-level version (Arduino Mega 2560 / ATmega2560)
//
//  GPIO        : DDRx / PORTx / PINx registers
//  ADC         : ADMUX / ADCSRA / ADC registers
//  UART        : UBRR0 / UCSR0A / UCSR0B / UCSR0C / UDR0 registers (replaces Serial)
//  PWM         : Timer0 (fan, OC0B) and Timer2 (room LED, OC2B) compare registers
//  Time base   : Timer5 1 ms interrupt (replaces millis/delay), Timer1 free-running (echo timing)
//  Interrupts  : attachInterrupt() for the three buttons (see note near setup())
//  Libraries   : DHT, RTClib (Wire) and LiquidCrystal are still used for those devices
//
//  Pin map (Mega 2560):
//    White LED  pin 52 = PB1      Yellow LED pin 53 = PB0
//    Green LED  pin 50 = PB3      Red LED    pin 51 = PB2
//    ON button  pin 2  = PE4 (INT4)   OFF button pin 18 = PD3 (INT3)   RESET button pin 19 = PD2 (INT2)
//    Room LED   pin 9  = PH6 (OC2B)
//    Fan EN     pin 4  = PG5 (OC0B)   IN1 pin 5 = PE3   IN2 pin 6 = PH3
//    Ultrasonic TRIG pin 7 = PH4      ECHO pin 8 = PH5
//    Photoresistor A0 = PF0 (ADC0)
//    DHT11 pin 3 (library)            LCD pins 22-27 (library)
//=====================================================================
#include <DHT.h>
#include <Wire.h>
#include "RTClib.h"
#include <LiquidCrystal.h>
#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>

#define DHT_PIN 3
#define DHT_TYPE DHT11

//Register bit helpers
#define SET_BIT(reg, bit)        ((reg) |=  (1 << (bit)))
#define CLR_BIT(reg, bit)        ((reg) &= ~(1 << (bit)))
#define READ_BIT(reg, bit)       (((reg) >> (bit)) & 1)
#define WRITE_BIT(reg, bit, on)  do { if(on) SET_BIT(reg, bit); else CLR_BIT(reg, bit); } while(0)

//Button pins (only used to attach the interrupts; pin setup is done with registers)
const int ON_BUTTON = 2;                                   //Turns the system ON   (back to IDLE)
const int OFF_BUTTON = 18;                                 //Turns the system OFF
const int RESET_BUTTON = 19;                               //Resets the system     (clears ERROR, goes to IDLE)

//LCD pins
const int LCD_RS = 22;
const int LCD_E = 23;
const int LCD_D4 = 24;
const int LCD_D5 = 25;
const int LCD_D6 = 26;
const int LCD_D7 = 27;

//System states (drive the status LEDs, the state log and the LCD)
const int ST_NONE = 0;                                     //before the first loop
const int ST_OFF = 1;
const int ST_IDLE = 2;
const int ST_ACTIVE = 3;
const int ST_ERROR = 4;
int currentState = ST_NONE;

//System flags
bool systemEnabled = true;                                 //starts in IDLE at power-up; only the OFF button turns it off
bool systemError = false;                                  //set when a sensor fault is detected
const char* errorReason = "";                              //what caused the fault (for the log)
volatile bool onFlag = false;
volatile bool offFlag = false;
volatile bool resetFlag = false;

const int THRESHOLD = 600;                                 //light reading below this = dark

//Thresholds
const int TEMP_ON = 70;                                    //degree F - fan turns on above this
const int TEMP_OFF = 68;                                   //degree F - fan turns off below this
const int FAN_SPEED = 180;                                 //0-255 PWM duty, capped for 5V motor
const int OCCUPIED_CM = 150;                               //Within this distance is occupied
const int NEAR_CM = 5;                                     //Closer than this is ignored
const int HUMIDITY_HIGH = 60;                              //%RH, fan on above this
const int HUMIDITY_LOW = 57;                               //%RH, fan off below this (hysteresis)
const int MIN_BRIGHTNESS = 80;                             //0-255, lowest LED level when it is on

//Fault detection (ERROR state)
const int FAULT_LIMIT = 3;                                 //consecutive bad readings before ERROR
const float TEMP_MIN_VALID = 32.0;                         //degree F - DHT11 rated range is 0-50 C
const float TEMP_MAX_VALID = 122.0;
const int ADC_MIN_VALID = 2;                               //light reading stuck at the rails = open/shorted sensor
const int ADC_MAX_VALID = 1021;
const unsigned long STUCK_TIMEOUT_MS = 60000UL;            //light reading never changes this long = sensor dead
int dhtFailCount = 0;
int adcBadCount = 0;
int lastLight = -1;
unsigned long lastLightChange = 0;

DHT dht(DHT_PIN, DHT_TYPE);
LiquidCrystal lcd(LCD_RS, LCD_E, LCD_D4, LCD_D5, LCD_D6, LCD_D7);
RTC_DS1307 rtc;
bool fanOn = false;
bool ledLogged = false;                                    //last LED state written to the log
bool fanLogged = false;                                    //last fan state written to the log

//=====================================================================
//  UART0 (9600 baud, 8N1, transmit and receive)
//=====================================================================
void uartInit(unsigned long baud){
  unsigned int ubrr = (F_CPU / 16 / baud) - 1;             //103 for 9600 @ 16 MHz
  UCSR0A = 0;
  UBRR0H = (unsigned char)(ubrr >> 8);
  UBRR0L = (unsigned char)ubrr;
  UCSR0B = (1 << TXEN0) | (1 << RXEN0);                                   //transmitter and receiver on
  UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);                  //8 data bits, no parity, 1 stop bit
}

void uartPutc(char c){
  while(!(UCSR0A & (1 << UDRE0)));                         //wait for the transmit buffer to empty
  UDR0 = c;
}

void uartPuts(const char* s){
  while(*s) uartPutc(*s++);
}

void uartNewline(){
  uartPutc('\r');
  uartPutc('\n');
}

void uartPutInt(long v){
  if(v < 0){ uartPutc('-'); v = -v; }
  char buf[11];
  int n = 0;
  if(v == 0) buf[n++] = '0';
  while(v > 0){ buf[n++] = '0' + (v % 10); v /= 10; }
  while(n > 0) uartPutc(buf[--n]);
}

bool uartAvailable(){
  return UCSR0A & (1 << RXC0);                             //a received byte is waiting
}

char uartGetc(){
  return UDR0;
}

void uartPutFloat(float v){                                //one decimal place
  if(v < 0){ uartPutc('-'); v = -v; }
  long whole = (long)v;
  int frac = (int)((v - whole) * 10 + 0.5);
  if(frac >= 10){ whole++; frac = 0; }
  uartPutInt(whole);
  uartPutc('.');
  uartPutc('0' + frac);
}

//=====================================================================
//  Time base: Timer5 = 1 ms tick, Timer1 = free-running 0.5 us counter
//=====================================================================
volatile unsigned long msTicks = 0;

ISR(TIMER5_COMPA_vect){
  msTicks++;
}

unsigned long nowMs(){
  unsigned char sreg = SREG;
  cli();
  unsigned long m = msTicks;
  SREG = sreg;
  return m;
}

void delayMs(unsigned long n){
  unsigned long start = nowMs();
  while(nowMs() - start < n);
}

//=====================================================================
//  ADC (channel 0 = photoresistor on A0)
//=====================================================================
void adcInit(){
  ADMUX = (1 << REFS0);                                    //AVcc reference, right-adjusted, channel 0
  ADCSRB = 0;
  ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0);   //enable, clock/128 = 125 kHz
  DIDR0 |= (1 << ADC0D);                                   //disable the digital input buffer on ADC0
}

unsigned int adcRead(unsigned char channel){
  ADMUX = (1 << REFS0) | (channel & 0x07);
  ADCSRB &= ~(1 << MUX5);
  ADCSRA |= (1 << ADSC);                                   //start conversion
  while(ADCSRA & (1 << ADSC));                             //wait until it finishes
  return ADC;                                              //0 = dark, 1023 = bright
}

//=====================================================================
//  GPIO and PWM
//=====================================================================
void gpioInit(){
  //Status LEDs (outputs): PB0 yellow, PB1 white, PB2 red, PB3 green
  DDRB |= (1 << PB0) | (1 << PB1) | (1 << PB2) | (1 << PB3);

  //Buttons (inputs with pull-ups): PE4 on, PD3 off, PD2 reset
  DDRE &= ~(1 << PE4);
  PORTE |= (1 << PE4);
  DDRD &= ~((1 << PD3) | (1 << PD2));
  PORTD |= (1 << PD3) | (1 << PD2);

  //Room LED PH6, motor IN2 PH3, ultrasonic TRIG PH4 (outputs); ECHO PH5 (input)
  DDRH |= (1 << PH6) | (1 << PH3) | (1 << PH4);
  DDRH &= ~(1 << PH5);

  //Motor driver: EN PG5, IN1 PE3 (outputs)
  DDRG |= (1 << PG5);
  DDRE |= (1 << PE3);

  //Photoresistor PF0 (input)
  DDRF &= ~(1 << PF0);
}

void timersInit(){
  //Timer5: CTC, clock/64 = 250 kHz, compare at 249 -> interrupt every 1 ms
  TCCR5A = 0;
  TCCR5B = (1 << WGM52) | (1 << CS51) | (1 << CS50);
  OCR5A = 249;
  TCNT5 = 0;
  TIMSK5 = (1 << OCIE5A);

  //Timer1: normal mode, clock/8 = 2 MHz (0.5 us per tick), used to time the ultrasonic echo
  TCCR1A = 0;
  TCCR1B = (1 << CS11);

  //Timer2: phase-correct 8-bit PWM, clock/64 (room LED on OC2B). Output connected on demand.
  TCCR2A = (1 << WGM20);
  TCCR2B = (1 << CS22);
  //Timer0 is left in the mode the Arduino core sets (fast PWM); only OC0B (fan) is connected on demand.
}

//Room LED: duty 0-255 on pin 9 (OC2B)
void ledPWM(unsigned char duty){
  if(duty == 0){
    TCCR2A &= ~(1 << COM2B1);                              //disconnect PWM from the pin
    CLR_BIT(PORTH, PH6);                                   //drive it low
  }else{
    OCR2B = duty;
    TCCR2A |= (1 << COM2B1);                               //non-inverting PWM on OC2B
  }
}

//Fan: duty 0-255 on pin 4 (OC0B)
void fanPWM(unsigned char duty){
  if(duty == 0){
    TCCR0A &= ~(1 << COM0B1);
    CLR_BIT(PORTG, PG5);
  }else{
    OCR0B = duty;
    TCCR0A |= (1 << COM0B1);                               //non-inverting PWM on OC0B
  }
}

void motorForward(){
  SET_BIT(PORTE, PE3);                                     //IN1 high
  CLR_BIT(PORTH, PH3);                                     //IN2 low
}

//One LED per state: white = OFF, yellow = IDLE, green = ACTIVE, red = ERROR
void updateStatusLEDs(int s){
  WRITE_BIT(PORTB, PB1, s == ST_OFF);
  WRITE_BIT(PORTB, PB0, s == ST_IDLE);
  WRITE_BIT(PORTB, PB3, s == ST_ACTIVE);
  WRITE_BIT(PORTB, PB2, s == ST_ERROR);
}

//Ultrasonic distance in cm (999 = no echo within 30 ms)
long readDistanceCM(){
  CLR_BIT(PORTH, PH4);
  _delay_us(2);
  SET_BIT(PORTH, PH4);                                     //10 us trigger pulse
  _delay_us(10);
  CLR_BIT(PORTH, PH4);

  unsigned int t0 = TCNT1;
  while(!READ_BIT(PINH, PH5)){                             //wait for the echo to go high
    if((unsigned int)(TCNT1 - t0) > 60000) return 999;     //60000 ticks = 30 ms
  }
  unsigned int start = TCNT1;
  while(READ_BIT(PINH, PH5)){                              //time how long it stays high
    if((unsigned int)(TCNT1 - start) > 60000) return 999;
  }
  unsigned int ticks = TCNT1 - start;                      //0.5 us per tick
  return ticks / 116;                                      //(ticks / 2) us / 58 us per cm
}

//=====================================================================
//  Button interrupts: each press must still be LOW 2 ms later (filters motor noise) and 50 ms apart
//=====================================================================
void onButtonISR(){
  static unsigned long last = 0;
  unsigned long t = msTicks;
  if(t - last > 50){
    _delay_us(2000);
    if(!READ_BIT(PINE, PE4)){ onFlag = true; last = t; }
  }
}

void offButtonISR(){
  static unsigned long last = 0;
  unsigned long t = msTicks;
  if(t - last > 50){
    _delay_us(2000);
    if(!READ_BIT(PIND, PD3)){ offFlag = true; last = t; }
  }
}

void resetButtonISR(){
  static unsigned long last = 0;
  unsigned long t = msTicks;
  if(t - last > 50){
    _delay_us(2000);
    if(!READ_BIT(PIND, PD2)){ resetFlag = true; last = t; }
  }
}

//=====================================================================
//  Logging helpers (UART, timestamped from the RTC)
//=====================================================================
//Reads the RTC and rejects corrupted reads (e.g. I2C noise when the motor switches).
//Retries up to 3 times, then falls back to the last good time instead of logging garbage.
bool timeValid(const DateTime& t){
  return t.year() >= 2020 && t.year() <= 2099 &&
         t.month() >= 1 && t.month() <= 12 &&
         t.day() >= 1 && t.day() <= 31 &&
         t.hour() < 24 && t.minute() < 60 && t.second() < 60;
}

DateTime getTime(){
  static DateTime lastGoodTime;
  for(int i = 0; i < 3; i++){
    DateTime t = rtc.now();
    if(timeValid(t)){
      lastGoodTime = t;
      return t;
    }
  }
  return lastGoodTime;
}

void print2(int v){
  if(v < 10) uartPutc('0');
  uartPutInt(v);
}

void printTimestamp(){
  DateTime t = getTime();
  uartPutc('[');
  uartPutInt(t.year());
  uartPutc('-');
  print2(t.month());
  uartPutc('-');
  print2(t.day());
  uartPutc(' ');
  print2(t.hour());
  uartPutc(':');
  print2(t.minute());
  uartPutc(':');
  print2(t.second());
  uartPutc(']');
}

const char* stateName(int s){
  switch(s){
    case ST_OFF:    return "OFF";
    case ST_IDLE:   return "IDLE";
    case ST_ACTIVE: return "ACTIVE";
    case ST_ERROR:  return "ERROR";
  }
  return "?";
}

//Switches state, updates the status LED and logs the entry with a timestamp (only when the state changes)
void changeState(int s){
  if(s == currentState) return;
  currentState = s;
  updateStatusLEDs(s);

  printTimestamp();
  uartPuts(" STATE -> ");
  uartPuts(stateName(s));
  if(s == ST_ERROR){
    uartPuts(" (");
    uartPuts(errorReason);
    uartPuts(") - press RESET");
  }
  uartNewline();
}

//Logs an actuator ON/OFF event with a timestamp, only when its state actually changes
void logActuators(bool led, bool fan){
  if(led != ledLogged){
    ledLogged = led;
    printTimestamp();
    uartPuts(led ? " ACTUATOR Room LED -> ON" : " ACTUATOR Room LED -> OFF");
    uartNewline();
  }
  if(fan != fanLogged){
    fanLogged = fan;
    printTimestamp();
    uartPuts(fan ? " ACTUATOR Fan -> ON" : " ACTUATOR Fan -> OFF");
    uartNewline();
  }
}

//=====================================================================
//  Safe state / fault helpers
//=====================================================================
void stopActuators(){
  ledPWM(0);                                               //room LED off
  fanPWM(0);                                               //fan off
  motorForward();                                          //forward direction for next start
  fanOn = false;
  logActuators(false, false);                              //log the actuators turning OFF
}

void resetFaultTracking(){
  dhtFailCount = 0;
  adcBadCount = 0;
  lastLight = -1;
  lastLightChange = nowMs();
}

//Actuators off immediately, red LED, log with timestamp. System stays here until RESET.
void enterError(const char* reason){
  systemError = true;
  errorReason = reason;
  stopActuators();
  changeState(ST_ERROR);
}

void handleButtons(){
  if(onFlag){                                              //ISR fired: ON button was pressed
    onFlag = false;                                        //clear the flag so this runs only once per press
    systemEnabled = true;                                  //enable the system; sensors and actuators resume
    printTimestamp();
    uartPuts(" EVENT: ON button pressed");
    uartNewline();
  }

  if(offFlag){                                             //ISR fired: OFF button was pressed
    offFlag = false;
    systemEnabled = false;                                 //loop() will show the OFF state
    printTimestamp();
    uartPuts(" EVENT: OFF button pressed");
    uartNewline();
    stopActuators();
    lcd.clear();                                           //wipe the LCD so the next loop() redraws it
  }

  if(resetFlag){                                           //ISR fired: RESET button was pressed
    resetFlag = false;

    systemError = false;                                   //clear the fault
    printTimestamp();
    uartPuts(" EVENT: RESET button pressed");
    uartNewline();
    errorReason = "";
    stopActuators();
    resetFaultTracking();
    systemEnabled = true;                                  //enabled + actuators off = IDLE

    lcd.clear();
    lcd.setCursor(0,0);
    lcd.print("Status: Idle    ");                         //16 chars
    lcd.setCursor(0,1);
    lcd.print("System reset    ");                         //16 chars

    changeState(ST_IDLE);                                  //yellow LED right away, logged with timestamp
    delayMs(1000);
  }
}

//=====================================================================
//  setup / loop
//=====================================================================
void setup() {
  uartInit(9600);                                          //UART0 registers (no Serial object)
  gpioInit();                                              //DDRx / PORTx
  adcInit();                                               //ADC registers
  timersInit();                                            //Timer5 tick, Timer1 echo timer, Timer2 PWM

  motorForward();
  fanPWM(0);
  ledPWM(0);

  dht.begin();
  lcd.begin(16,2);

  if(!rtc.begin()){
    uartPuts("Couldn't find RTC");
    uartNewline();
    while(1);
  }
  if(!rtc.isrunning()) rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));

  //Buttons: pins are set up with registers above. The Arduino core already owns the INT2/INT3/INT4
  //interrupt vectors, so a custom ISR(INTx_vect) would not link; attachInterrupt() just registers
  //the handlers for the vectors the core provides.
  EIFR = (1 << INTF4) | (1 << INTF3) | (1 << INTF2);       //clear any pending flags
  attachInterrupt(digitalPinToInterrupt(ON_BUTTON), onButtonISR, FALLING);
  attachInterrupt(digitalPinToInterrupt(OFF_BUTTON), offButtonISR, FALLING);
  attachInterrupt(digitalPinToInterrupt(RESET_BUTTON), resetButtonISR, FALLING);
}

void loop() {
  handleButtons();

  //Test command: send 'e' from the Serial Monitor to force the ERROR state (RESET clears it)
  while(uartAvailable()){
    char c = uartGetc();
    if((c == 'e' || c == 'E') && systemEnabled && !systemError){
      printTimestamp();
      uartPuts(" EVENT: manual error test (UART 'e')");
      uartNewline();
      enterError("Manual test command");
    }
  }

  //---------- ERROR: actuators off, red LED, stays here until RESET ----------
  if(systemError){
    stopActuators();
    changeState(ST_ERROR);

    lcd.setCursor(0,0);
    lcd.print("ERROR:          ");
    lcd.setCursor(0,1);
    if((nowMs() / 2000) % 2 == 0) lcd.print("Sensor Fault    ");
    else                          lcd.print("Press RESET     ");

    delayMs(500);
    return;
  }

  //---------- OFF ----------
  if(!systemEnabled){
    stopActuators();
    resetFaultTracking();                                  //so a long OFF period can't look like a stuck sensor
    changeState(ST_OFF);

    lcd.setCursor(0,0);
    lcd.print("Status: OFF     ");                         //padded to overwrite leftovers
    lcd.setCursor(0,1);
    lcd.print("System disabled ");

    delayMs(500);
    return;
  }

  //---------- Read sensors ----------
  int lightlevel = adcRead(0);                             //0 = dark, 1023 = bright
  float temp = dht.readTemperature(true);                  //degree F
  float humidity = dht.readHumidity();
  long dist = readDistanceCM();

  //---------- Fault checks ----------
  //DHT11: no data (disconnected), checksum failure (corrupted) or impossible values
  bool dhtBad = isnan(temp) || isnan(humidity) ||
                temp < TEMP_MIN_VALID || temp > TEMP_MAX_VALID ||
                humidity < 0 || humidity > 100;
  if(dhtBad){
    dhtFailCount++;
    printTimestamp();
    uartPuts(" DHT read invalid");
    uartNewline();
    if(dhtFailCount >= FAULT_LIMIT){
      enterError("DHT11 no/invalid data");
      return;
    }
    delayMs(1000);                                         //skip this cycle, don't act on bad data
    return;
  }
  dhtFailCount = 0;

  //Light sensor: ADC reading outside the expected range (open or shorted sensor)
  if(lightlevel < ADC_MIN_VALID || lightlevel > ADC_MAX_VALID){
    adcBadCount++;
    printTimestamp();
    uartPuts(" Light ADC out of range: ");
    uartPutInt(lightlevel);
    uartNewline();
    if(adcBadCount >= FAULT_LIMIT){
      enterError("Light sensor out of range");
      return;
    }
  }else{
    adcBadCount = 0;
  }

  //Light sensor: no variation for an extended time
  if(lightlevel != lastLight){
    lastLight = lightlevel;
    lastLightChange = nowMs();
  }else if(nowMs() - lastLightChange > STUCK_TIMEOUT_MS){
    enterError("Light sensor not changing");
    return;
  }

  //---------- Conditions ----------
  DateTime now = getTime();
  bool roomOccupied = (dist > NEAR_CM && dist < OCCUPIED_CM);        //from ultrasonic

  int brightness = 255 - (lightlevel >> 2);                //0-1023 -> 255-0: darker = brighter LED
  bool roomDark = lightlevel < THRESHOLD;                  //low reading = dark

  //---------- Actuators ----------
  //LED on only when someone is within range AND the room is dark; bright light turns it off
  bool lightOn = roomOccupied && roomDark;
  if(lightOn){
    ledPWM(brightness < MIN_BRIGHTNESS ? MIN_BRIGHTNESS : brightness);
  }else{
    ledPWM(0);
  }

  //Fan: needs presence (distance in range) AND temperature or humidity over its threshold (with hysteresis)
  if(fanOn && (!roomOccupied || (temp < TEMP_OFF && humidity < HUMIDITY_LOW))){
    fanOn = false;                                         //room empty, or both readings back in the safe range
  }else if(!fanOn && roomOccupied && (temp > TEMP_ON || humidity > HUMIDITY_HIGH)){
    fanOn = true;                                          //someone in range AND a threshold exceeded
  }

  fanPWM(fanOn ? FAN_SPEED : 0);

  logActuators(lightOn, fanOn);                            //log LED / fan ON-OFF changes

  //---------- State: ACTIVE while any actuator is on, IDLE when both are off ----------
  changeState((fanOn || lightOn) ? ST_ACTIVE : ST_IDLE);
  const char* status = (currentState == ST_ACTIVE) ? "Active" : "Idle";

  //LCD row 1: status
  lcd.setCursor(0,0);
  lcd.print("Status: ");
  lcd.print(status);
  lcd.print("      ");                                      //clear leftover characters

  //LCD row 2 rotates every 3 s: page 0 = temp/humidity, page 1 = light/distance, page 2 = date/time
  int page = (nowMs() / 3000) % 3;
  lcd.setCursor(0,1);
  lcd.print("                ");                            //blank the row so pages don't leave leftovers
  lcd.setCursor(0,1);
  if(page == 0){
    lcd.print("T:");
    lcd.print((int)temp);
    lcd.print("F H:");
    lcd.print((int)humidity);
    lcd.print("%");
  }else if(page == 1){
    lcd.print("Lt:");
    lcd.print(lightlevel);
    lcd.print(" D:");
    lcd.print(dist);
    lcd.print("cm");
  }else{
    lcd.print(now.month());
    lcd.print("/");
    lcd.print(now.day());
    lcd.print("/");
    lcd.print(now.year() - 2000);
    lcd.print(" ");
    if(now.hour() < 10) lcd.print("0");
    lcd.print(now.hour());
    lcd.print(":");
    if(now.minute() < 10) lcd.print("0");
    lcd.print(now.minute());
  }

  //---------- UART log: one timestamped line per reading ----------
  printTimestamp();
  uartPuts(" State: ");
  uartPuts(stateName(currentState));
  uartPuts(" Light: ");
  uartPutInt(lightlevel);
  uartPuts(" Dark: ");
  uartPuts(roomDark ? "Y" : "N");
  uartPuts(" Temp: ");
  uartPutFloat(temp);
  uartPuts(" F Hum: ");
  uartPutFloat(humidity);
  uartPuts(" % Dist: ");
  uartPutInt(dist);
  uartPuts(" cm Occupied: ");
  uartPuts(roomOccupied ? "YES" : "NO");
  uartPuts(" Fan: ");
  uartPuts(fanOn ? "ON" : "OFF");
  uartPuts(" LED: ");
  uartPuts(lightOn ? "ON" : "OFF");
  uartNewline();

  delayMs(1000);                                           //Pause before reading again
}
