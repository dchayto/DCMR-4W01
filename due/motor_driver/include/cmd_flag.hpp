//								cmd_flag.hpp
// bit field var for setting command states
static unsigned char CMD_FLAG { 0b00000000 };	

// bit field definitions (to be used with CMD_FLAG)
const unsigned char WHEELCMD_RECEIVED 	{ 0b00000001 };
const unsigned char ENCODER_DATA_READ	{ 0b00000010 };
const unsigned char LIGHTCMD_RECEIVED	{ 0b00000100 };

const unsigned char F_USS_REC			{ 0b10000000 };
const unsigned char R_USS_REC			{ 0b01000000 };
const unsigned char L_USS_REC			{ 0b00100000 };
const unsigned char B_USS_REC			{ 0b00010000 };
