CPE 301 Final Project: Temperature-Controlled Fan System

Group: 8
Team members: Gabriel Poechmann

Demo Video
(https://drive.google.com/file/d/1taXewMKTVdpoNTLrLzDHJ07yhMFlzOmS/view?usp=sharing)

Files
[Final Project CPE 301.pdf](https://github.com/user-attachments/files/35931240/Final.Project.CPE.301.pdf)

Code:
```
//Team Members: Gabriel Poechmann

// GPIO
volatile unsigned char *port_a = (unsigned char *)0x22;
volatile unsigned char *ddr_a  = (unsigned char *)0x21;
volatile unsigned char *port_b = (unsigned char *)0x25;
volatile unsigned char *ddr_b  = (unsigned char *)0x24;
volatile unsigned char *pin_b  = (unsigned char *)0x23;
volatile unsigned char *port_e = (unsigned char *)0x2E;
volatile unsigned char *ddr_e  = (unsigned char *)0x2D;
// UART0
volatile unsigned char *myUCSR0A = (unsigned char *)0x00C0;
volatile unsigned char *myUCSR0B = (unsigned char *)0x00C1;
volatile unsigned char *myUCSR0C = (unsigned char *)0x00C2;
volatile unsigned int  *myUBRR0  = (unsigned int *)0x00C4;
volatile unsigned char *myUDR0   = (unsigned char *)0x00C6;
// ADC
volatile unsigned char *my_ADMUX  = (unsigned char *)0x7C;
volatile unsigned char *my_ADCSRB = (unsigned char *)0x7B;
volatile unsigned char *my_ADCSRA = (unsigned char *)0x7A;
volatile unsigned int  *my_ADC    = (unsigned int *)0x78;

#include <LiquidCrystal.h>
#include <Wire.h>
#include <RTClib.h>
#include <math.h>

#define RDA 0x80   
#define TBE 0x20   
#define LED_YELLOW 0x01 // Disabled
#define LED_GREEN  0x02 // Idle
#define LED_BLUE   0x04 // Running 
#define LED_RED    0x08 // Error
#define FAN_BIT    0x10
#define STOP_BTN   0x02
#define RESET_BTN  0x01
#define START_BTN  0x10

const float R_FIXED   = 10000.0;
const float R_NOMINAL = 10000.0;
const float T_NOMINAL = 298.15;   // 25 C in kelvin
const float BETA      = 3950.0;

LiquidCrystal lcd(7, 8, 9, 10, 11, 12);
const unsigned long DISPLAY_INTERVAL = 60000UL;   // 1 minute
unsigned long lastDisplay = 0;
bool displayNow = true;

enum State { DISABLED, IDLE, RUNNING, ERROR_ST };
volatile State state = DISABLED;

volatile bool startFlag = false;

RTC_DS1307 rtc;
State prevState = DISABLED;

void startISR() {
  if (state == DISABLED) {   // only valid in DISABLED
    startFlag = true;
  }
}

void U0Init(int U0baud)
{
 unsigned long FCPU = 16000000;
 unsigned int tbaud;
 tbaud = (FCPU / 16 / U0baud - 1);
 // Same as (FCPU / (16 * U0baud)) - 1;
 *myUCSR0A = 0x20;
 *myUCSR0B = 0x18;
 *myUCSR0C = 0x06;
 *myUBRR0  = tbaud;
}

void adc_init() 
{
  *my_ADCSRA |= 0b10000000;
  *my_ADCSRA &= 0b11011111;
  *my_ADCSRA &= 0b11110111;
  *my_ADCSRA &= 0b11111000;
  *my_ADCSRA |= 0b00000111;
  *my_ADCSRB &= 0b11110111;
  *my_ADCSRB &= 0b11111000;
  *my_ADMUX &= 0b01111111;
  *my_ADMUX |= 0b01000000;
  *my_ADMUX &= 0b11011111;
  *my_ADMUX &= 0b11100000;
}

unsigned int adc_read(unsigned char adc_channel_num) //work with channel 0
{
  *my_ADMUX &= 0b11100000;
  *my_ADCSRB &= 0b11110111;
  *my_ADMUX |= (adc_channel_num & 0b00000111);
  *my_ADCSRA |= 0b01000000;
  while((*my_ADCSRA & 0x40) != 0);
  unsigned int val = (*my_ADC & 0x03FF);
  return val;
}

bool readTemperature(float &tempC) {
  unsigned int raw = adc_read(0);          // channel 0 = A0
  if (raw < 10 || raw > 1013) return false;
  float r = R_FIXED * (float)raw / (1023.0 - (float)raw);
  float k = 1.0 / ((1.0 / T_NOMINAL) + (log(r / R_NOMINAL) / BETA));
  tempC = k - 273.15;
  return true;
}

unsigned long lastRead = 0;
int threshold = 22;

bool stopPressed()  { return !(*pin_b & STOP_BTN);  }   // active low (pull-up)
bool resetPressed() { return !(*pin_b & RESET_BTN); }

void printTwo(unsigned int n) {
  if (n < 10) U0putchar('0');
  printNum(n);
}

void printTimestamp() {
  DateTime now = rtc.now();
  printNum(now.year());   U0putchar('-');
  printTwo(now.month());  U0putchar('-');
  printTwo(now.day());    U0putchar(' ');
  printTwo(now.hour());   U0putchar(':');
  printTwo(now.minute()); U0putchar(':');
  printTwo(now.second());
}

void logState(State s) {
  const char *names[] = {"DISABLED", "IDLE", "RUNNING", "ERROR"};
  printTimestamp();
  printString("  State -> ");
  printString(names[s]);
  if (s == RUNNING)              printString("  (fan ON)");
  else if (prevState == RUNNING) printString("  (fan OFF)");
  printString("\n");
}

void setState(State s) {
  state = s;
  
  *port_a &= ~(LED_YELLOW | LED_GREEN | LED_BLUE | LED_RED | FAN_BIT);
  switch (s) {
    case DISABLED: *port_a |= LED_YELLOW;             break;
    case IDLE:     *port_a |= LED_GREEN;              break;
    case RUNNING:  *port_a |= LED_BLUE | FAN_BIT;     break;
    case ERROR_ST: *port_a |= LED_RED;                break;
  }
  logState(s);
  prevState = s;
  displayNow = true;                 // refresh the LCD right away on any state change
  if (s == DISABLED) {
    lcd.clear();
    lcd.print("System DISABLED");
  }
}

void updateDisplay(float tempC) {
  lcd.clear();
  lcd.setCursor(0, 0);
  if (state == ERROR_ST) {
    lcd.print("ERROR: SENSOR");
    lcd.setCursor(0, 1);
    lcd.print("Press RESET");
    return;
  }
  lcd.print("Temp: ");
  lcd.print(tempC, 1);
  lcd.print((char)223);          // degree symbol
  lcd.print("C");
  lcd.setCursor(0, 1);
  lcd.print(state == RUNNING ? "Fan: ON" : "Fan: OFF");
}


void setup() {
  adc_init();
  U0Init(9600);

  Wire.begin();
  rtc.begin();
  if (!rtc.isrunning()) {
    rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
  }

  // LEDs and fan driver: PA0-PA4 as outputs, all starting LOW
  *ddr_a  |=  (LED_YELLOW | LED_GREEN | LED_BLUE | LED_RED | FAN_BIT);
  *port_a &= ~(LED_YELLOW | LED_GREEN | LED_BLUE | LED_RED | FAN_BIT);

  // Stop (PB1) and Reset (PB0) buttons: inputs with internal pull-ups
  *ddr_b  &= ~(STOP_BTN | RESET_BTN);
  *port_b |=  (STOP_BTN | RESET_BTN);

  // Start button (PE4 / pin 2): input with pull-up, falling-edge interrupt
  *ddr_e  &= ~START_BTN;
  *port_e |=  START_BTN;
  attachInterrupt(digitalPinToInterrupt(2), startISR, FALLING);
  lcd.begin(16, 2);
  // Begin in DISABLED (yellow LED on, fan off)
  setState(DISABLED);
}

void loop() {
if (startFlag) {
  startFlag = false;
  if (state == DISABLED) setState(IDLE);
}
if (state != DISABLED && stopPressed()) {
  setState(DISABLED);
  return;
}
if (state == DISABLED) return;

float tempC;
bool ok = readTemperature(tempC);

switch (state) {
    case IDLE:
      if (!ok)                    setState(ERROR_ST);
      else if (tempC > threshold) setState(RUNNING);
      break;
    case RUNNING:
      if (!ok)                    setState(ERROR_ST);
      else if (tempC <= threshold - 1) setState(IDLE);
      break;
    case ERROR_ST:
      if (resetPressed() && ok)   setState(IDLE);
      break;
    default: break;
  }
  if (displayNow || (millis() - lastDisplay >= DISPLAY_INTERVAL)) {
    lastDisplay = millis();
    displayNow = false;
    updateDisplay(tempC);
  }
}
  









unsigned char U0kbhit()
{
  return *myUCSR0A & RDA;
}
unsigned char U0getchar()
{
  return *myUDR0;
}
void U0putchar(unsigned char U0pdata)
{
  while((*myUCSR0A & TBE)==0);
  *myUDR0 = U0pdata;
}
void printNum (unsigned int num){
  int i = 0;
  char buff[5];
  if(num == 0){
    U0putchar('0');
    return;
  }
  while(num > 0){
    buff[i++] = '0' + (num % 10);
    num /= 10;
  }
  while(i > 0){
    U0putchar(buff[--i]);
  }
}

void printString(const char *s){
  while(*s){
    U0putchar(*s++);
  }
}





void printTemp(float t) {                   // prints like 27.3
  long tenths = (long)(t * 10.0 + 0.5);     // round to nearest tenth
  if (tenths < 0) { U0putchar('-'); tenths = -tenths; }
  printNum(tenths / 10);
  U0putchar('.');
  printNum(tenths % 10);
}

```
