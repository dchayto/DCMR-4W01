/* 								pin_defines.hpp								//
	pin definitions for due hookups (GPIO array). probably going to want to 
	change a lot of these when wiring is done

	NOTE: FR is driver 1 motor A,  FL is driver 1 motor B,  BR -> 2B, BL -> 2A

	auth: @dchayto
*/

#ifndef DUE_PIN_DEFINES
#define DUE_PIN DEFINES

/////////////////////////////// PWM DEFINES //////////////////////////////////
// motor driver PWM/bridge controls (fwd/reverse). wired flipped left-right, 
// since driving direction relative to wheel direction is inverted - taking 
// IN1=FWD for right, IN2=FWD for left, but may need to swap
constexpr int FR_FWD = 4;	// FR_PWM1	
constexpr int FR_REV = 5;	// FR_PWM2

constexpr int FL_FWD = 3;	// FL_PWM2
constexpr int FL_REV = 2;	// FL_PWM1

constexpr int BR_FWD = 6;	// BR_PWM1
constexpr int BR_REV = 7;	// BR_PWM2

// REASSIGNED THE FOLLOWING PINS TO MAKE UP FOR SHIFTED CONNECTOR ON BRD REV00
constexpr int BL_FWD = 10;	// BL_PWM2			SHOULD BE 9 
constexpr int BL_REV = 9;	// BL_PWM1			SHOULD BE 8

constexpr int LED_PWM = 11;	// LED_DRIVE_PWM	SHOULD BE 10
//////////////////////////// END OF PWM DEFINES ///////////////////////////////

////////////////////////////// SENSOR SIGNALS /////////////////////////////////
// encoder signals (receive)
constexpr int FR_ENCA = 51;	// FR_ENCA_SH
constexpr int FR_ENCB = 53;	// FR_ENCB_SH

constexpr int FL_ENCA = 23;	// FL_ENCA_SH
constexpr int FL_ENCB = 25;	// FL_ENCB_SH

constexpr int BR_ENCA = 40;	// BR_ENCA_SH
constexpr int BR_ENCB = 38;	// BR_ENCB_SH

constexpr int BL_ENCA = 36;	// BL_ENCA_SH
constexpr int BL_ENCB = 34;	// BL_ENCB_SH

// ultrasonic sensor signals
constexpr int US_F_TRIG = 37;
constexpr int US_F_ECHO = 39;

constexpr int US_L_TRIG = 22;
constexpr int US_L_ECHO = 24;

constexpr int US_R_TRIG = 50;
constexpr int US_R_ECHO = 52;

constexpr int US_B_TRIG = 44;
constexpr int US_B_ECHO = 42;
//////////////////////////// END OF SENSOR SIGNALS ///////////////////////////

#endif

