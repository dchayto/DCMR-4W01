/*							ultrasonic.hpp								//
					USS parameters and helper functions
	
	auth: @dchayto
*/

constexpr unsigned long US_PULSEWIDTH_us = 10;
constexpr unsigned long US_PERIOD_ms = 100;

unsigned long sendTime;	// time of message send
unsigned long t_ussF, t_ussR, t_ussL, t_ussB;	// time of recieved msg

inline constexpr double USS_DIST_CM(long t_recieve)	{
	return (t_recieve - sendTime) / 58.0;
}

inline double getFrontUSScm()	{ return USS_DIST_CM(t_ussF); }
inline double getRightUSScm()	{ return USS_DIST_CM(t_ussR); }
inline double getLeftUSScm()	{ return USS_DIST_CM(t_ussL); }
inline double getBackUSScm()	{ return USS_DIST_CM(t_ussB); }

void USSFonPULSE()	{ t_ussF = micros(); CMD_FLAG |= F_USS_REC; }
void USSRonPULSE()	{ t_ussR = micros(); CMD_FLAG |= R_USS_REC; }
void USSLonPULSE()	{ t_ussL = micros(); CMD_FLAG |= L_USS_REC; }
void USSBonPULSE()	{ t_ussB = micros(); CMD_FLAG |= B_USS_REC; }

void sendUSS()	{
	US_F_TRIG = HIGH;
	US_R_TRIG = HIGH;
	US_L_TRIG = HIGH;
	US_B_TRIG = HIGH;
	CMD_FLAG &= ~(F_USS_REC & R_USS_REC & L_USS_REC & B_USS_REC);
	sendTime = micros();
}

void stopUSS()	{
	US_F_TRIG = LOW;
	US_R_TRIG = LOW;
	US_L_TRIG = LOW;
	US_B_TRIG = LOW;
}

void initUSS()	{
	pinMode(US_F_TRIG, OUTPUT);
	pinMode(US_F_ECHO, INPUT);
	attachInterrupt(digitalPinToInterrupt(US_F_ECHO), USSFonPULSE, FALLING);

	pinMode(US_R_TRIG, OUTPUT);
	pinMode(US_R_ECHO, INPUT);
	attachInterrupt(digitalPinToInterrupt(US_R_ECHO), USSRonPULSE, FALLING);

	pinMode(US_L_TRIG, OUTPUT);
	pinMode(US_L_ECHO, INPUT);
	attachInterrupt(digitalPinToInterrupt(US_L_ECHO), USSLonPULSE, FALLING);

	pinMode(US_B_TRIG, OUTPUT);
	pinMode(US_B_ECHO, INPUT);
	attachInterrupt(digitalPinToInterrupt(US_B_ECHO), USSBonPULSE, FALLING);

	stopUSS();
}
